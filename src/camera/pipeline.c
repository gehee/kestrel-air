// Hi3516CV610 HAL: MIPI -> VI -> ISP -> VPSS -> VENC on the Caddx Ascent air
// unit (CV2004 sensor), set up the way the stock air app runs it - the whole
// chain online and low-delay, the encoder handing out each slice as it is
// done. The bring-up order and the board's values (VI device 1, 2+2 MIPI
// lanes on port 1, the fusion group, the early-end interrupts, VPSS low
// delay) are the stock firmware's.
//
// Runs on the stock air firmware in place of the stock air app: the vendor's
// kernel modules stay loaded, and the MPI libraries are the same
// HI3516CV610_MPP_V1.0.2.0 B051 build the modules are. The sensor
// drivers (libsns_*.so) are installed next to kestrel-air.

#include "kestrel_air.h"
#include "camera/camlock.h"
#include "camera/pipeline.h"
#include "camera/aspect.h"
#include "camera/wiring.h"
#include "platform/platform.h"

#include <sys/prctl.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#include "sdk/cv610.h"
#include "common/clock.h"
#include "app/settings.h"
#include "video/video.h"
#include "unit/model.h"


// The sensor: the Ascent Lites ship with either of two, both 1920x1080 on I2C
// 0x36 with 16-bit register addresses, on two MIPI lanes; the GT Pro 4W with a
// PS5280, 1080p at 60 fps and no more, on all four; it also takes a Lite's
// camera, on two of them (camera/wiring.h). The Lites are only asked for their
// own two. The capture is the full 1080p but at 120
// fps (864p120: a window of each, see camera_has_864p120) and 144 (864p144:
// the OS02K10's 1536x864 window, camera_has_864p144); VPSS scales to the
// encoded size. They are told apart as the stock app
// does, by two ID registers, the CV2004 first.
typedef struct {
    const char *name, *lib, *obj;
    int id;                       // the ISP's sensor id (what the driver registers)
    unsigned id_reg;              // two consecutive ID registers ...
    unsigned char id_val[2];      // ... and what they read
    int type;                     // the sensor type the stock app reports to the ground
    int angle_tuning;             // the tuning bins' names carry the orientation
    int bayer_follows_angle;      // the ISP's bayer order turns with the orientation
    int win120_w, win120_h;       // ours: its window at 120 fps (864p120)
    int win144_w, win144_h;       // ours: its window at 144 fps (864p144; 0: none)
    int gt_pro;                   // the GT Pro 4W's own camera, on no other board
    int addr, reg8;               // I2C address; 8-bit registers behind a bank select
    int mhz;                      // its clock
} camera_sensor;
static const camera_sensor sensors[] = {
    { "cv2004",  "libsns_cv2004.so",  "g_sns_cv2004_obj",  2004, 0x3002, { 0x04, 0x20 }, 1, 1, 1, 1536, 864, 0, 0,
      0, 0x36, 0, 24 },
    // Stock leaves the ISP's order at BGGR at both orientations.
    { "os02k10", "libsns_os02k10.so", "g_sns_os02k10_obj", 1480, 0x300a, { 0x53, 0x02 }, 7, 0, 0, 1856, 1044, 1536, 864,
      0, 0x36, 0, 24 },
    // BGGR at both orientations. The ID is bank 0's.
    { "ps5280",  "libsns_ps5280.so",  "g_sns_ps5280_obj",  5280, 0x00,   { 0x52, 0x80 }, 2, 0, 0, 0, 0, 0, 0,
      1, 0x48, 1, 27 },
};
static const camera_sensor *sns = &sensors[0];
#define OS02K10    (&sensors[1])
#define PS5280     (&sensors[2])
static camera_wiring wire = WIRING_LITE;   // where the sensor found is, set with sns
static void sensor_use(const camera_sensor *c) {
    sns = c;
    wire = wiring_of(model_gt_pro(), c == PS5280);
    const char *w = getenv("KA_CAM_WIRING");   // bench
    if (w && !wiring_parse(w, &wire)) printf("camera: KA_CAM_WIRING=%s not understood\n", w);
}
const char *camera_sensor_name(void) { return sns->name; }
int camera_sensor_type(void) { return sns->type; }
int camera_sensor_angle_tuning(void) { return sns->angle_tuning; }
int camera_sensor_60fps(void) { return sns == PS5280; }
#define SNS_I2C    0
// Ours: the sensor's output - its whole 1920x1080, or at 120 or 144 fps its
// driver's window (camera_has_864p120, camera_has_864p144) - or the middle of
// it the MIPI receiver keeps of the sensor's sns_w x sns_h (window_4x3).
static int cap_w = 1920, cap_h = 1080;
static int sns_w = 1920, sns_h = 1080;
#define CAP_W      cap_w
#define CAP_H      cap_h

#define MIPI_DEV   ((combo_dev_t)wire.dev)
#define VI_DEV     (wire.dev)
#define VI_PIPE    0
#define VI_CHN     0
#define VPSS_GRP   0
#define VPSS_CHN   0
// Stock encodes the live view on channel 1. Channel 0 is left alone.
#define VENC_CHN   1

#define CHECK(expr) do { \
        td_s32 _r = (expr); \
        if (_r != TD_SUCCESS) { \
            fprintf(stderr, "camera: %s failed: 0x%x\n", #expr, _r); \
            return _r; \
        } \
    } while (0)

static short out_w, out_h;
static int fps;
static void *sns_handle;
static ot_isp_sns_obj *sns_obj;
static ot_isp_3a_alg_lib ae_lib  = { .id = VI_PIPE, .lib_name = "ot_ae_lib" };
static ot_isp_3a_alg_lib awb_lib = { .id = VI_PIPE, .lib_name = "ot_awb_lib" };
static pthread_t isp_thread;
static int isp_running;

static int sns_angle = -1;   // orientation to set before sensor init, -1: leave

// The sensor's orientation, as stock sets it: before the sensor is
// initialised, 0 normal, else mirror+flip.
void camera_set_sensor_angle(int angle) { sns_angle = angle; }

static int ld_lines = 64;    // VPSS low delay, see vpss_setup
void camera_set_low_delay_lines(int lines) { ld_lines = lines; }

// Kernel-side MPP state outlives the process that made it. The vendor app we
// replace - or a run of ours that died - leaves SYS, VB and ISP set up, and
// nothing below can be configured until they are released.
static void release_previous(void) {
    ss_mpi_venc_stop_chn(VENC_CHN);
    ss_mpi_venc_destroy_chn(VENC_CHN);
    ss_mpi_vpss_stop_grp(VPSS_GRP);
    ss_mpi_vpss_disable_chn(VPSS_GRP, VPSS_CHN);
    ss_mpi_vpss_destroy_grp(VPSS_GRP);
    ss_mpi_isp_exit(VI_PIPE);
    ss_mpi_vi_disable_chn(VI_PIPE, VI_CHN);
    ss_mpi_vi_stop_pipe(VI_PIPE);
    ss_mpi_vi_destroy_pipe(VI_PIPE);
    ss_mpi_vi_unbind(VI_DEV, VI_PIPE);
    ss_mpi_vi_disable_dev(VI_DEV);
    ss_mpi_sys_exit();
    ss_mpi_vb_exit();
}

static int sys_setup(void) {
    ot_vb_cfg vb;
    ot_vb_supplement_cfg sup;
    ot_vi_vpss_mode mode;

    release_previous();

    // MPP timestamps on CLOCK_MONOTONIC, as stock sets them: the capture
    // time carried to the ground is then comparable with anything else
    // stamped on this unit.
    CHECK(ss_mpi_sys_init_pts_base(mono_us()));

    // Stock's pools: online VI -> VPSS needs no raw frames, only six
    // 1080p YUV 4:2:0 pictures.
    memset(&vb, 0, sizeof(vb));
    vb.max_pool_cnt = 128;
    vb.common_pool[0].blk_size = (td_u64)CAP_W * CAP_H * 3 / 2;
    vb.common_pool[0].blk_cnt  = 6;
    if (out_w * out_h < CAP_W * CAP_H) {
        vb.common_pool[1].blk_size = (td_u64)out_w * out_h * 3 / 2;
        vb.common_pool[1].blk_cnt  = 4;
    }
    CHECK(ss_mpi_vb_set_cfg(&vb));
    // Motion data for the 3DNR, as stock asks for it.
    memset(&sup, 0, sizeof(sup));
    sup.supplement_cfg = OT_VB_SUPPLEMENT_MOTION_DATA_MASK | OT_VB_SUPPLEMENT_BNR_MOT_MASK;
    CHECK(ss_mpi_vb_set_supplement_cfg(&sup));
    CHECK(ss_mpi_vb_init());
    CHECK(ss_mpi_sys_init());

    memset(&mode, 0, sizeof(mode));
    for (int i = 0; i < OT_VI_MAX_PIPE_NUM; i++) mode.mode[i] = OT_VI_OFFLINE_VPSS_OFFLINE;
    mode.mode[VI_PIPE] = OT_VI_ONLINE_VPSS_ONLINE;
    CHECK(ss_mpi_sys_set_vi_vpss_mode(&mode));
    CHECK(ss_mpi_sys_set_vi_aiisp_mode(VI_PIPE, OT_VI_AIISP_MODE_DEFAULT));
    return 0;
}

static int mipi_setup(void) {
    combo_dev_attr_t attr;
    combo_dev_t dev = MIPI_DEV, clk_dev = 0;
    sns_clk_source_t sns_clk = 0;
    sns_rst_source_t sns_rst = 0;
    lane_divide_mode_t hs = (lane_divide_mode_t)wire.hs_mode;
    ext_data_type_t ext;
    int fd, ok = 1;

    memset(&attr, 0, sizeof(attr));
    attr.devno = dev;
    attr.input_mode = INPUT_MODE_MIPI;
    attr.data_rate = MIPI_DATA_RATE_X1;
    attr.img_rect.x = (sns_w - CAP_W) / 2;    // even, both: the Bayer order stays
    attr.img_rect.y = (sns_h - CAP_H) / 2;
    attr.img_rect.width = CAP_W;
    attr.img_rect.height = CAP_H;
    attr.mipi_attr.input_data_type = DATA_TYPE_RAW_10BIT;
    attr.mipi_attr.wdr_mode = OT_MIPI_WDR_MODE_NONE;
    for (int i = 0; i < MIPI_LANE_NUM; i++)
        attr.mipi_attr.lane_id[i] = wire.lanes[i];
    memset(&ext, 0, sizeof(ext));
    ext.devno = dev;
    ext.num = 3;
    for (int i = 0; i < 3; i++) {
        ext.ext_data_bit_width[i] = 12;
        ext.ext_data_type[i] = 0x2c;
    }

    if ((fd = open("/dev/ot_mipi_rx", O_RDWR)) < 0) {
        fprintf(stderr, "camera: open /dev/ot_mipi_rx: %s\n", strerror(errno));
        return -1;
    }
#define MIPI(req, arg) \
    if (ok && ioctl(fd, (req), (arg)) < 0) { \
        fprintf(stderr, "camera: mipi %s: %s\n", #req, strerror(errno)); ok = 0; }
    // Stock's sequence, request for request: the sensor clock and reset on
    // source 0, the MIPI clock and reset on combo device 0 (the 2+2 split's
    // two ports share it), the attributes on device 1, and the embedded
    // data types the CV2004 sends alongside the picture.
    platform_sensor_clock(sns->mhz);
    MIPI(OT_MIPI_SET_HS_MODE, &hs);
    MIPI(OT_MIPI_ENABLE_SENSOR_CLOCK, &sns_clk);
    MIPI(OT_MIPI_RESET_SENSOR, &sns_rst);
    MIPI(OT_MIPI_UNRESET_SENSOR, &sns_rst);
    MIPI(OT_MIPI_ENABLE_MIPI_CLOCK, &clk_dev);
    MIPI(OT_MIPI_RESET_MIPI, &clk_dev);
    MIPI(OT_MIPI_SET_DEV_ATTR, &attr);
    MIPI(OT_MIPI_SET_EXT_DATA_TYPE, &ext);
    MIPI(OT_MIPI_UNRESET_MIPI, &clk_dev);
#undef MIPI
    close(fd);
    return ok ? 0 : -1;
}

static int vi_setup(void) {
    ot_vi_dev_attr dev;
    ot_vi_pipe_attr pipe;
    ot_vi_chn_attr chn;
    ot_vi_wdr_fusion_grp_attr fusion;
    ot_frame_interrupt_attr irq;
    ot_3dnr_attr nr;
    ot_vi_pipe_param param;

    memset(&dev, 0, sizeof(dev));
    dev.intf_mode = OT_VI_INTF_MODE_MIPI;
    dev.work_mode = OT_VI_WORK_MODE_MULTIPLEX_1;
    dev.component_mask[0] = 0xFFF00000;
    dev.scan_mode = OT_VI_SCAN_PROGRESSIVE;
    for (int i = 0; i < 4; i++) dev.ad_chn_id[i] = -1;
    dev.data_seq = OT_VI_DATA_SEQ_YVYU;
    dev.sync_cfg.vsync_valid = OT_VI_VSYNC_VALID_SIG;
    dev.data_type = OT_VI_DATA_TYPE_RAW;
    dev.in_size.width = CAP_W;
    dev.in_size.height = CAP_H;
    dev.data_rate = OT_DATA_RATE_X1;
    CHECK(ss_mpi_vi_set_dev_attr(VI_DEV, &dev));
    CHECK(ss_mpi_vi_enable_dev(VI_DEV));
    CHECK(ss_mpi_vi_bind(VI_DEV, VI_PIPE));

    // Online VI -> VPSS needs the pipe named as a (single-pipe, linear)
    // fusion group, or VPSS faults every frame it is handed.
    memset(&fusion, 0, sizeof(fusion));
    fusion.wdr_mode = OT_WDR_MODE_NONE;
    fusion.cache_line = CAP_H;
    fusion.pipe_id[0] = VI_PIPE;
    CHECK(ss_mpi_vi_set_wdr_fusion_grp_attr(VI_PIPE, &fusion));

    memset(&pipe, 0, sizeof(pipe));
    pipe.pipe_bypass_mode = OT_VI_PIPE_BYPASS_NONE;
    pipe.size.width = CAP_W;
    pipe.size.height = CAP_H;
    pipe.pixel_format = OT_PIXEL_FORMAT_RGB_BAYER_10BPP;
    pipe.compress_mode = OT_COMPRESS_MODE_NONE;
    pipe.frame_rate_ctrl.src_frame_rate = OT_VI_INVALID_FRAME_RATE;
    pipe.frame_rate_ctrl.dst_frame_rate = OT_VI_INVALID_FRAME_RATE;
    CHECK(ss_mpi_vi_create_pipe(VI_PIPE, &pipe));
    // Stock's pixel clock for the online pipe, and its plain (not
    // "advanced") noise-reduction effect.
    CHECK(ss_mpi_vi_set_pipe_online_clock(VI_PIPE, 264000000));
    CHECK(ss_mpi_vi_get_pipe_param(VI_PIPE, &param));
    param.nr_effect_mode = OT_VI_NR_EFFECT_MODE_NORM;
    CHECK(ss_mpi_vi_set_pipe_param(VI_PIPE, &param));

    // Hand the frame on 100 lines before its end, as stock does: the next
    // stage starts while the last rows are still arriving.
    memset(&irq, 0, sizeof(irq));
    irq.interrupt_type = OT_FRAME_INTERRUPT_EARLY_END;
    irq.early_line = CAP_H - 100;
    CHECK(ss_mpi_vi_set_pipe_frame_interrupt_attr(VI_PIPE, &irq));
    CHECK(ss_mpi_vi_start_pipe(VI_PIPE));

    memset(&chn, 0, sizeof(chn));
    chn.size.width = CAP_W;
    chn.size.height = CAP_H;
    chn.pixel_format = OT_PIXEL_FORMAT_YVU_SEMIPLANAR_420;   // the only 420 VI takes
    chn.dynamic_range = OT_DYNAMIC_RANGE_SDR8;
    chn.video_format = OT_VIDEO_FORMAT_LINEAR;
    chn.compress_mode = OT_COMPRESS_MODE_NONE;
    chn.frame_rate_ctrl.src_frame_rate = OT_VI_INVALID_FRAME_RATE;
    chn.frame_rate_ctrl.dst_frame_rate = OT_VI_INVALID_FRAME_RATE;
    CHECK(ss_mpi_vi_set_chn_attr(VI_PIPE, VI_CHN, &chn));
    CHECK(ss_mpi_vi_enable_chn(VI_PIPE, VI_CHN));

    memset(&nr, 0, sizeof(nr));
    nr.enable = TD_TRUE;
    nr.nr_type = OT_NR_TYPE_VIDEO_NORM;
    nr.compress_mode = OT_COMPRESS_MODE_NONE;
    nr.nr_motion_mode = OT_NR_MOTION_MODE_NORM;
    CHECK(ss_mpi_vi_set_pipe_3dnr_attr(VI_PIPE, &nr));
    return 0;
}

static void *isp_run(void *arg) {
    prctl(PR_SET_NAME, "ka-isp");   // its name in top and /proc
    (void)arg;
    ss_mpi_isp_run(VI_PIPE);   // returns only after ss_mpi_isp_exit()
    return NULL;
}

// The sensor, found the way the stock app does: each candidate's two ID
// registers, in order. A unit with neither is not supported: the camera does
// not start on it.
static int sensor_read(int fd, const camera_sensor *c, unsigned reg) {
    unsigned char a[2] = { reg >> 8, reg & 0xff }, v = 0;
    const int n = c->reg8 ? 1 : 2;
    if (write(fd, a + 2 - n, (size_t)n) != n || read(fd, &v, 1) != 1) return -1;
    return v;
}

static int sensor_is(int fd, const camera_sensor *c) {
    if (ioctl(fd, 0x0706 /* I2C_SLAVE_FORCE */, c->addr) != 0) return 0;
    if (c->reg8) {       // to the ID's bank: it is left in another one while it runs
        static const unsigned char bank0[2] = { 0xef, 0 };
        if (write(fd, bank0, 2) != 2) { /* the ID read says so */ }
    }
    const int id0 = sensor_read(fd, c, c->id_reg), id1 = sensor_read(fd, c, c->id_reg + 1);
    const int is = id0 == c->id_val[0] && id1 == c->id_val[1];
    if (id0 < 0 || id1 < 0) printf("camera: no %s at 0x%02x\n", c->name, c->addr);
    else printf("camera: sensor id 0x%x/%x = %02x %02x: %s\n", c->id_reg, c->id_reg + 1, id0, id1, is ? c->name : "not it");
    return is;
}

static int sensor_detect(void) {
    char dev[16];
    int fd;

    snprintf(dev, sizeof(dev), "/dev/i2c-%d", SNS_I2C);
    if ((fd = open(dev, O_RDWR)) < 0) return 1;
    // The GT Pro's own first, then the Lites' two, which it takes as well.
    const int n = (int)(sizeof(sensors) / sizeof(sensors[0]));
    for (int gt = model_gt_pro() ? 1 : 0; gt >= 0; gt--)
        for (int i = 0; i < n; i++)
            if (sensors[i].gt_pro == gt && sensor_is(fd, &sensors[i])) {
                close(fd);
                sensor_use(&sensors[i]);
                return 1;
            }
    fprintf(stderr, "camera: an image sensor kestrel-air does not know, or none\n");
    close(fd);
    return 0;
}

void camera_capture_size(int *w, int *h) { *w = cap_w; *h = cap_h; }

// Ours: how long the sensor takes to read the picture's rows (the capture's,
// whole or window), us: its row time by its line length - the CV2004's 624
// (8.889 us), the OS02K10's 831 at 108.3 MHz (7.673 us; 805 in its 120 and
// 144 fps window modes) - times the rows. The VI's own line measure agrees
// (4221 and 3654 ticks of its 475 MHz, 2026-10-12). The ground splits its
// "Enc" into this and the rest.
uint32_t camera_readout_us(void) {
    double row_us;
    if (sns == &sensors[0]) {
        row_us = 8.8889;
    } else if (sns == PS5280) {
        row_us = 1e6 / 60 / 1124;      // its frame at 60 fps is 1124 lines, at 50 1349: the same line
    } else {
        row_us = (fps == 144 || fps == 120 ? 805.0 : 831.0) / 108.3;   // its window modes' line
    }
    return (uint32_t)(row_us * cap_h + 0.5);
}

// Ours: 864p120 - 1536x864 at 120 fps, from a window of the sensor read at
// 120 fps: the CV2004's 1536x864 (80%: 864 rows fit its 120 fps frame where
// 1080 do not), the OS02K10's 1856x1044 (97%: the ISP takes ~250 Mpx a second
// of a line, which a whole 1920 pixels exceed at 120 fps), scaled. Only
// fpvOS's drivers have those modes (they say so with cv2004_864p120 and
// os02k10_120fps); the sensor is the one found last (camera_sensor_probe finds
// it before the first pipeline).
int camera_has_864p120(void) {
    if (!sns->win120_w) return 0;
    static const char *const mark[] = { "cv2004_864p120", "os02k10_120fps" };
    static int known[] = { -1, -1 };
    const int i = (int)(sns - sensors);
    if (known[i] < 0) {
        void *h = dlopen(sns->lib, RTLD_NOW);
        known[i] = h && dlsym(h, mark[i]) != NULL;
        if (h) dlclose(h);
        printf("camera: 864p120 %s (%s)\n", known[i] ? "available" : "not in this driver", sns->name);
    }
    return known[i];
}

// Ours: 4:3 - the middle of the picture (aspect.h). The OS02K10 reads it as a
// window of its own, 1408x1056, at the rates fpvOS's driver lists (os02k10_4x3:
// 100 and 120 fps, a later one 50 and 60 too). The others run one of their 16:9 modes and the MIPI receiver
// cuts the sides off (window_4x3), nothing of the sensor's changed: 1408x1056 of
// the whole 1080p, or 1152x864 of the CV2004's 120 fps window. VPSS makes the
// smaller sizes from those.
// The first of each list is what a size it has not runs as (aspect_pick).
const char *camera_modes_4x3(void) {
    static const char *known[] = { NULL, NULL, NULL };
    static char m[160];
    const int i = (int)(sns - sensors);
    if (!known[i]) {
        if (sns == OS02K10) {
            void *h = dlopen(sns->lib, RTLD_NOW);
            const char *has = h ? (const char *)dlsym(h, "os02k10_4x3") : NULL;
            if (has)
                snprintf(m, sizeof(m), "1408x1056@100,1408x1056@120,1152x864@120,960x720@120%s%s",
                         aspect_has(has, 1408, 1056, 60) ? ",1408x1056@60,960x720@60" : "",
                         aspect_has(has, 1408, 1056, 50) ? ",1408x1056@50,960x720@50" : "");
            known[i] = m;
            if (h) dlclose(h);
        } else if (sns == PS5280) {     // the middle of its two whole pictures
            known[i] = "1408x1056@60,960x720@60,1408x1056@50,960x720@50";
        } else {
            snprintf(m, sizeof(m), "1408x1056@100%s,960x720@100,1408x1056@60,960x720@60,1408x1056@50,960x720@50",
                     camera_has_864p120() ? ",1152x864@120" : "");
            known[i] = m;
        }
        printf("camera: 4:3 (%s): %s\n", sns->name, *known[i] ? known[i] : "not in this sensor's driver");
    }
    return known[i];
}

// The camera's side of a 4:3 mode: what the sensor sends (sw x sh) and the
// middle of it that is kept (cw x ch), the picture before VPSS.
static void window_4x3(int h, int rate, int *sw, int *sh, int *cw, int *ch) {
    *cw = 1408; *ch = 1056;
    if (sns == OS02K10) { *sw = *cw; *sh = *ch; return; }
    if (h == 864) { *cw = 1152; *ch = 864; }
    *sw = rate == 120 ? sns->win120_w : 1920;
    *sh = rate == 120 ? sns->win120_h : 1080;
}

// Ours: 864p144 - 1536x864 at 144 fps, for 144 Hz screens: the OS02K10's
// 1536x864 window (80%, centred) read at 144 fps, where fpvOS's driver has it
// (os02k10_144fps). The CV2004 has none: at its fixed row time a 144 fps
// frame holds ~780 rows, and a window must end before the frame does - a
// 720-row one would sit well above the centre.
// Ours: 720p90 - these sensors run a 720p request at 100 fps (app_ch0_remap).
int camera_has_720p90(void) { return 0; }
int camera_has_scaled_720p(void) { return 0; }
int camera_has_720p100(void) { return 0; }
// The Ascents: 1080p and 720p are the sensor's whole 1920 columns, scaled;
// 864p120 and 864p144 its window at those rates (camera_has_864p120/144).
int camera_mode_fov(int w, int h, int fps) {
    if (w == 1536 && h == 864) {
        const int ww = fps >= 144 ? sns->win144_w : sns->win120_w;
        return ww > 0 ? (ww * 100 + 960) / 1920 : 0;
    }
    if (w == KA_1080P120_W && h == KA_1080P120_H) return (w * 100 + 960) / 1920;
    if (aspect_is_4x3(w, h)) {
        if (!aspect_has(camera_modes_4x3(), w, h, fps)) return 0;
        int sw, sh, cw, ch;
        window_4x3(h, fps, &sw, &sh, &cw, &ch);
        return (cw * 100 + 960) / 1920;
    }
    return (w == 1920 && h == 1080) || (w == 1280 && h == 720) || (w == 2560 && h == 1440) ? 100 : 0;
}

int camera_has_864p144(void) {
    if (!sns->win120_w) return 0;
    static int known[] = { -1, -1 };
    const int i = (int)(sns - sensors);
    if (known[i] < 0) {
        known[i] = 0;
        if (sns->win144_w) {
            void *h = dlopen(sns->lib, RTLD_NOW);
            known[i] = h && dlsym(h, "os02k10_144fps") != NULL;
            if (h) dlclose(h);
        }
        printf("camera: 864p144 %s (%s)\n", known[i] ? "available" : sns->win144_w ? "not in this driver" : "not on this sensor",
               sns->name);
    }
    return known[i];
}

// Ours: 1080p120 - the OS02K10's 120 fps window (1856x1044, 97%) encoded at
// its own size: online VPSS cannot scale up, and a whole 1920-pixel line is
// more than the ISP takes at 120 fps. The same driver mode as 864p120. The
// encoder keeps up only in its fast mode, so not where that is missing or was
// refused. Not on the CV2004: its 120 fps window is 1536x864.
int camera_has_1080p120(void) {
    return sns->win120_w == KA_1080P120_W && sns->win120_h == KA_1080P120_H &&
           camera_has_864p120() && video_has_fast_encode();
}

// Ours: 50 fps, whole and scaled. Both sensors' drivers have the mode, with 1%
// over it for the camera lock, and stock has a tuning bin for it.
int camera_has_50fps(void) { return 1; }

// Before the first pipeline: which sensor this is, so what it can run is
// known (864p120). Its clock and reset first, as stock does and as
// mipi_setup does again later. 0: a sensor kestrel-air does not know.
int camera_sensor_probe(void) {
    sensor_use(model_gt_pro() ? PS5280 : &sensors[0]);   // also when none answers: its lanes and modes
    int fd = open("/dev/ot_mipi_rx", O_RDWR);
    if (fd >= 0) {
        lane_divide_mode_t hs = (lane_divide_mode_t)wire.hs_mode;
        sns_clk_source_t clk = 0;
        sns_rst_source_t rst = 0;
        if (ioctl(fd, OT_MIPI_SET_HS_MODE, &hs) || ioctl(fd, OT_MIPI_ENABLE_SENSOR_CLOCK, &clk) ||
            ioctl(fd, OT_MIPI_RESET_SENSOR, &rst) || ioctl(fd, OT_MIPI_UNRESET_SENSOR, &rst))
            fprintf(stderr, "camera: sensor clock for the probe: %s\n", strerror(errno));
        close(fd);
        usleep(50000);
    }
    const int found = sensor_detect();
    printf("camera: %s%s, %d MHz, MIPI device %d, lane mode %d, lanes %d,%d,%d,%d\n", sns->name, found ? "" : " assumed",
           sns->mhz, wire.dev, wire.hs_mode, wire.lanes[0], wire.lanes[1], wire.lanes[2], wire.lanes[3]);
    return found;
}

// Ours: the attributes set at start, set again with another frame rate by
// camera_set_frame_rate (the camera lock, camera/camlock.c): the sensor driver
// turns the rate into its frame length, a line at a time. Under rate_mtx, so
// a rate is never set into a pipeline being taken down.
static pthread_mutex_t rate_mtx = PTHREAD_MUTEX_INITIALIZER;
static ot_isp_pub_attr pub_saved;
static int pub_saved_ok;

// Ours: the most the running mode can be sped up to (fpvOS's drivers say, with
// <sensor>_fastest_fps: a little over 120 in the 120 fps windows). A rate over
// it the driver refuses without a word and keeps the last one. 0: not known
// (another driver, or no pipeline).
static float (*sns_fastest)(int pipe);

int camera_rate_settable(void) { return 1; }

float camera_fastest_fps(void) {
    pthread_mutex_lock(&rate_mtx);
    float (*f)(int) = sns_fastest;
    const float v = f && pub_saved_ok ? f(VI_PIPE) : 0;
    pthread_mutex_unlock(&rate_mtx);
    return v > 0 ? v : 0;
}

int camera_set_frame_rate(float rate) {
    pthread_mutex_lock(&rate_mtx);
    int r = -1;
    if (pub_saved_ok) {
        pub_saved.frame_rate = rate;
        r = ss_mpi_isp_set_pub_attr(VI_PIPE, &pub_saved);
        if (r) printf("camera: frame rate %.3f -> %#x\n", rate, (unsigned)r);
    }
    pthread_mutex_unlock(&rate_mtx);
    return r;
}

static int isp_setup(void) {
    ot_isp_sns_commbus bus;
    ot_isp_bind_attr bind;
    ot_isp_pub_attr pub;
    ot_isp_ctrl_param ctrl;

    const camera_sensor *set_up = sns;
    if (!sensor_detect()) return -1;
    if (sns != set_up) {   // answers only now: the next try has its clock and lanes
        fprintf(stderr, "camera: %s, set up as %s\n", sns->name, set_up->name);
        return -1;
    }
    if (!(sns_handle = dlopen(sns->lib, RTLD_NOW | RTLD_GLOBAL))) {
        fprintf(stderr, "camera: %s\n", dlerror());
        return -1;
    }
    if (!(sns_obj = (ot_isp_sns_obj *)dlsym(sns_handle, sns->obj))) {
        fprintf(stderr, "camera: %s\n", dlerror());
        return -1;
    }
    {
        char name[32];
        snprintf(name, sizeof(name), "%s_fastest_fps", sns->name);
        pthread_mutex_lock(&rate_mtx);
        sns_fastest = (float (*)(int))dlsym(sns_handle, name);
        pthread_mutex_unlock(&rate_mtx);
    }
    // Stock's order: the orientation (the driver only records it; the
    // sensor init writes it), the sensor's callbacks, its bus, then AE/AWB.
    if (sns_angle >= 0 && sns_obj->pfn_mirror_flip)
        sns_obj->pfn_mirror_flip(VI_PIPE, sns_angle ? ISP_SNS_MIRROR_FLIP : ISP_SNS_NORMAL);
    CHECK(sns_obj->pfn_register_callback(VI_PIPE, &ae_lib, &awb_lib));
    if (sns_obj->pfn_set_bus_info) {
        bus.i2c_dev = SNS_I2C;
        CHECK(sns_obj->pfn_set_bus_info(VI_PIPE, bus));
    }
    CHECK(ss_mpi_ae_register(VI_PIPE, &ae_lib));
    CHECK(ss_mpi_awb_register(VI_PIPE, &awb_lib));

    memset(&bind, 0, sizeof(bind));
    bind.sns_id = sns->id;
    bind.ae_lib = ae_lib;
    bind.awb_lib = awb_lib;
    CHECK(ss_mpi_isp_set_bind_attr(VI_PIPE, &bind));
    // Stock reads the control parameters back and sets them unchanged.
    CHECK(ss_mpi_isp_get_ctrl_param(VI_PIPE, &ctrl));
    CHECK(ss_mpi_isp_set_ctrl_param(VI_PIPE, &ctrl));
    CHECK(ss_mpi_isp_mem_init(VI_PIPE));

    memset(&pub, 0, sizeof(pub));
    pub.wnd_rect.width = CAP_W;
    pub.wnd_rect.height = CAP_H;
    pub.sns_size.width = sns_w;    // and from this
    pub.sns_size.height = sns_h;
    pub.frame_rate = fps;          // the sensor driver picks its mode from this
    // Read out turned by 180 degrees, the CV2004's RGGB starts on blue.
    pub.bayer_format = (!sns->bayer_follows_angle || sns_angle > 0) ? OT_ISP_BAYER_BGGR : OT_ISP_BAYER_RGGB;
    pub.wdr_mode = OT_WDR_MODE_NONE;
    pub.mipi_crop_attr.mipi_crop_offset.width = CAP_W;    // unused (crop off), as stock fills it
    pub.mipi_crop_attr.mipi_crop_offset.height = CAP_H;
    CHECK(ss_mpi_isp_set_pub_attr(VI_PIPE, &pub));
    CHECK(ss_mpi_isp_init(VI_PIPE));
    pthread_mutex_lock(&rate_mtx);
    pub_saved = pub;            // for camera_set_frame_rate (the SDK stubs have no getter)
    pub_saved_ok = 1;
    pthread_mutex_unlock(&rate_mtx);
    return 0;
}

static int vpss_setup(void) {
    ot_frame_interrupt_attr irq;
    ot_vpss_grp_attr grp;
    ot_vpss_chn_attr chn;
    ot_low_delay_info ld;
    ot_mpp_chn src = { OT_ID_VI, VI_PIPE, VI_CHN };
    ot_mpp_chn dst = { OT_ID_VPSS, VPSS_GRP, 0 };

    memset(&irq, 0, sizeof(irq));
    irq.interrupt_type = OT_FRAME_INTERRUPT_EARLY_END;
    irq.early_line = CAP_H - 100;
    CHECK(ss_mpi_vpss_set_grp_frame_interrupt_attr(VPSS_GRP, &irq));

    memset(&grp, 0, sizeof(grp));
    grp.max_width = CAP_W;
    grp.max_height = CAP_H;
    grp.pixel_format = OT_PIXEL_FORMAT_YVU_SEMIPLANAR_420;
    grp.dynamic_range = OT_DYNAMIC_RANGE_SDR8;
    grp.dei_mode = OT_VPSS_DEI_MODE_OFF;
    grp.frame_rate.src_frame_rate = fps;
    grp.frame_rate.dst_frame_rate = fps;
    CHECK(ss_mpi_vpss_create_grp(VPSS_GRP, &grp));

    memset(&chn, 0, sizeof(chn));
    chn.width = out_w;
    chn.height = out_h;
    chn.pixel_format = OT_PIXEL_FORMAT_YVU_SEMIPLANAR_420;
    chn.dynamic_range = OT_DYNAMIC_RANGE_SDR8;
    chn.video_format = OT_VIDEO_FORMAT_LINEAR;
    chn.compress_mode = OT_COMPRESS_MODE_NONE;
    chn.chn_mode = OT_VPSS_CHN_MODE_USER;
    chn.frame_rate.src_frame_rate = -1;
    chn.frame_rate.dst_frame_rate = -1;
    chn.border_attr.bottom_width = 1;   // border off; stock's value
    CHECK(ss_mpi_vpss_set_chn_attr(VPSS_GRP, VPSS_CHN, &chn));
    CHECK(ss_mpi_vpss_enable_chn(VPSS_GRP, VPSS_CHN));
    CHECK(ss_mpi_vpss_start_grp(VPSS_GRP));

    // The encoder hears about a picture's lines every ld_lines out of VPSS, not
    // once the whole picture is. 32 is one CTU row, the least it can start on:
    // stock's 128 held each slice back ~0.5 ms (2026-10-04, by the radio clock:
    // capture -> first slice out 6.9 -> 6.2 ms, last 11.4 -> 10.9 ms, at
    // 1080p100). But at 32 the encoder sometimes kept only every other picture
    // (50 fps) - always with intra refresh - so the caller sets 64, or 128 with
    // intra refresh (camera_set_low_delay_lines; 64: first slice out 6.3 ms).
    // KA_LD_LINES overrides it.
    memset(&ld, 0, sizeof(ld));
    ld.enable = TD_TRUE;
    ld.line_cnt = env_int("KA_LD_LINES", ld_lines);
    CHECK(ss_mpi_vpss_set_chn_low_delay(VPSS_GRP, VPSS_CHN, &ld));

    CHECK(ss_mpi_sys_bind(&src, &dst));
    return 0;
}

int camera_pipeline_create(char sensor, short width, short height, char framerate, int slice_count) {
    (void)sensor; (void)slice_count;
    out_w = width;
    out_h = height;
    fps = (unsigned char)framerate;
    cap_w = fps == 144 && sns->win144_w ? sns->win144_w : fps == 120 ? sns->win120_w : 1920;
    cap_h = fps == 144 && sns->win144_w ? sns->win144_h : fps == 120 ? sns->win120_h : 1080;
    sns_w = cap_w; sns_h = cap_h;
    if (aspect_is_4x3(width, height)) window_4x3(height, fps, &sns_w, &sns_h, &cap_w, &cap_h);
    printf("camera: capture %dx%d@%d", CAP_W, CAP_H, fps);
    if (sns_w != cap_w || sns_h != cap_h) printf(" of the sensor's %dx%d", sns_w, sns_h);
    printf(" -> %dx%d\n", out_w, out_h);

    if (sys_setup() || mipi_setup() || vi_setup() || isp_setup() || vpss_setup())
        return -1;
    if (pthread_create(&isp_thread, NULL, isp_run, NULL))
        return -1;
    isp_running = 1;
    camlock_nominal_fps(fps);       // ours: the sensor runs its mode's rate again
    return 0;
}

void camera_pipeline_destroy(void) {
    ot_mpp_chn src = { OT_ID_VI, VI_PIPE, VI_CHN };
    ot_mpp_chn dst = { OT_ID_VPSS, VPSS_GRP, 0 };

    pthread_mutex_lock(&rate_mtx);  // ours: no more rates set into this pipeline
    pub_saved_ok = 0;
    sns_fastest = NULL;
    pthread_mutex_unlock(&rate_mtx);
    ss_mpi_sys_unbind(&src, &dst);
    ss_mpi_vpss_stop_grp(VPSS_GRP);
    ss_mpi_vpss_disable_chn(VPSS_GRP, VPSS_CHN);
    ss_mpi_vpss_destroy_grp(VPSS_GRP);
    ss_mpi_isp_exit(VI_PIPE);
    if (isp_running) {
        pthread_join(isp_thread, NULL);
        isp_running = 0;
    }
    ss_mpi_awb_unregister(VI_PIPE, &awb_lib);
    ss_mpi_ae_unregister(VI_PIPE, &ae_lib);
    if (sns_obj && sns_obj->pfn_un_register_callback)
        sns_obj->pfn_un_register_callback(VI_PIPE, &ae_lib, &awb_lib);
    ss_mpi_vi_disable_chn(VI_PIPE, VI_CHN);
    ss_mpi_vi_stop_pipe(VI_PIPE);
    ss_mpi_vi_destroy_pipe(VI_PIPE);
    ss_mpi_vi_unbind(VI_DEV, VI_PIPE);
    ss_mpi_vi_disable_dev(VI_DEV);
    if (sns_handle) {
        dlclose(sns_handle);
        sns_handle = NULL;
        sns_obj = NULL;
    }
}

void camera_system_deinit(void) {
    ss_mpi_sys_exit();
    ss_mpi_vb_exit();
}
