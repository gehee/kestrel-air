// The stock-compatible air runtime: brings up the camera pipeline, then the
// radio, video, ground messages and flight controller link, in the order
// the stock air app does, and runs until asked to stop. Ours: the board (the
// pairing key, the LEDs) comes first, and a camera that fails leaves the unit
// running without video, the radio up to pair, the camera retried.

#include "app/app.h"
#include "video/camtest.h"
#include "video/video.h"
#include "camera/image.h"
#include "imu/imu.h"
#include "ground/ground.h"
#include "unit/board.h"
#include "unit/model.h"
#include "unit/fc.h"
#include "platform/platform.h"

#include <fcntl.h>
#include <errno.h>
#include <limits.h>
#include <pthread.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <unistd.h>

#include "camera/pipeline.h"
#include "radio/radio.h"
#include "app/config.h"
#include "app/settings.h"
#include "app/state.h"
#include "app/thermal.h"

// The camera between the ground's new output sizes (app_set_sensor_res) and
// heat protection switching it off and on.
static pthread_mutex_t camera_mtx = PTHREAD_MUTEX_INITIALIZER;

/* Optional OS readiness marker: camera initialization and radio startup have
 * completed. It does not claim an RF link or a frame has been transmitted. */
static void ready(int available) {
    const char *path = getenv("KA_READY_FILE");
    if (!path || !*path) return;
    if (!available) { unlink(path); return; }
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (fd < 0) { perror("app readiness"); return; }
    char text[32];
    int n = snprintf(text, sizeof(text), "%ld\n", (long)getpid());
    if (write(fd, text, n) != n) { perror("app readiness"); unlink(path); }
    close(fd);
}

static int flying(void) { return fc_flying(); }

// The radio's hooks into the encoder, which exists only with a camera.
static int no_camera(void) { return atomic_load(&shared.camera_failed) || atomic_load(&shared.camera_hot); }
static void set_bitrate(int kbps) { if (!no_camera()) video_set_bitrate(kbps); }
static int tgt_fps(void) { return no_camera() ? 0 : video_tgt_fps(); }

// /tmp/devinfo2.txt, as stock writes it once the sensor has answered.
static void sensor_devinfo(void) {
    char cmd[80];
    snprintf(cmd, sizeof(cmd), "echo \"sensor_name=%s\n\" > /tmp/devinfo2.txt", camera_sensor_name());
    if (system(cmd) != 0) { /* as stock */ }
}

// Output sizes: the sensors run 1080p, 720p and 1440p requests at
// up to 100 fps; anything else passes through, at up to 100 fps too. Ours:
// 864p120 (1536x864 at 120, KA_FEAT_864P120) and 864p144 (at 144, the info's
// 864p144=1) where the camera has them, and 1080p120 (1856x1044 at 120, the
// info's 1080p120=1). 50 fps passes through (the info's 50fps=1).
void app_ch0_remap(int *w, int *h, int *fps) { platform_format(w, h, fps); }

// VI/ISP/VPSS with the sensor turned as configured, the tuning bin and the
// image settings; the encoder waits for the ground. Torn down again if any of
// it fails, so it can be tried again.
#define CAMERA_RETRY_S 30
static int camera_up(int w, int h, int f, int sf, int angle) {
    camera_set_sensor_angle(angle);
    camera_set_low_delay_lines(video_low_delay_lines());
    if (camera_pipeline_create(0, w, h, (char)sf, 0)) {
        fprintf(stderr, "app: camera pipeline failed\n");
        camera_pipeline_destroy();
        camera_system_deinit();
        return -1;
    }
    sensor_devinfo();
    video_set_format(w, h, f, sf);
    if (image_start(sf, angle)) {
        camera_pipeline_destroy();
        camera_system_deinit();
        return -1;
    }
    image_apply_all();
    platform_record_init();
    return 0;
}

// The sensor's mode for a rate: its 60 and 50 fps modes (both sensors have 50, 60 and 100) when asked for
// exactly those, its 100 fps mode otherwise (the encoder drops the rest). Ours: 120, a window,
// only for 864p120 and 1080p120, and 144, the OS02K10's window, only for 864p144 (app_ch0_remap).
// A new output size or rate: tear the whole pipeline down and bring it up
// again at the new output size and rate, with the sensor turned for angle.
// The encoder has to be stopped first (video_send_stop).
int app_set_sensor_res(int w, int h, int fps, int angle) {
    printf("app: new output %dx%d@%d, angle %d\n", w, h, fps, angle);
    pthread_mutex_lock(&camera_mtx);
    // Off for heat: the stored settings are what it comes back in.
    if (atomic_load(&shared.camera_hot)) {
        pthread_mutex_unlock(&camera_mtx);
        puts("app: the camera is off for heat: the new output size when it is back");
        return 0;
    }
    // None yet: app_run's retry brings it up in the stored settings.
    if (atomic_load(&shared.camera_failed)) {
        pthread_mutex_unlock(&camera_mtx);
        puts("app: no camera: the new output size when it comes up");
        return 0;
    }
    int sf = platform_sensor_fps(fps);
    image_pause();
    camera_pipeline_destroy();
    camera_system_deinit();
    camera_set_sensor_angle(angle);
    camera_set_low_delay_lines(video_low_delay_lines());
    if (camera_pipeline_create(0, w, h, (char)sf, 0)) {
        pthread_mutex_unlock(&camera_mtx);
        fprintf(stderr, "app: camera pipeline restart failed\n");
        return -1;
    }
    video_set_format(w, h, fps, sf);
    image_restart(sf, angle);
    pthread_mutex_unlock(&camera_mtx);
    puts("app: new output size, done");
    return 0;
}

// Heat protection's camera off (app/thermal.h): the encoder gone first (the
// video thread, on camera_hot), then the AE and AWB services, then the board's
// camera drivers. A failure leaves the camera running, as it was.
static int thermal_camera_off(void) {
    pthread_mutex_lock(&camera_mtx);
    atomic_store(&shared.camera_hot, 1);
    for (int i = 0; i < 200 && atomic_load(&shared.venc_running); i++) usleep(10000);
    int r = -1;
    if (!atomic_load(&shared.venc_running)) {
        image_pause();
        camera_pipeline_destroy();
        camera_system_deinit();
        r = platform_camera_power_off();
    }
    if (r) atomic_store(&shared.camera_hot, 0);
    pthread_mutex_unlock(&camera_mtx);
    return r;
}

// And on again, in the output size the ground last set; the video thread
// starts the encoder again if the ground still wants video.
static int thermal_camera_on(void) {
    int w = cfg_get("ch0_width", 1920), h = cfg_get("ch0_height", 1080), f = cfg_get("ch0_fps", 120);
    const int angle = cfg_get("angle", 0);
    app_ch0_remap(&w, &h, &f);
    const int sf = platform_sensor_fps(f);
    pthread_mutex_lock(&camera_mtx);
    camera_set_low_delay_lines(video_low_delay_lines());
    int r = camera_pipeline_create(0, w, h, (char)sf, 0);
    if (!r) {
        camera_set_sensor_angle(angle);   // the drivers are new: their mirror and flip too
        video_set_format(w, h, f, sf);
        image_restart(sf, angle);
        atomic_store(&shared.camera_hot, 0);
    }
    pthread_mutex_unlock(&camera_mtx);
    return r;
}

// The launcher's file for a radio switched off for heat (KA_THERMAL_HOLD):
// the temperature, in C, below which it is to start kestrel-air again.
static const char *thermal_hold(void) {
    const char *path = getenv("KA_THERMAL_HOLD");
    return path && *path ? path : NULL;
}

// Once a second. THERMAL_EXIT_RADIO when the radio is to go off, else 0.
static int thermal_poll(int camera) {
    static int camera_retry_s;
    if (camera_retry_s > 0) camera_retry_s--;
    const int t = atomic_load(&shared.cpu_temp_x100);
    thermal_inputs in = {
        .temp_x100 = t, .armed = fc_flying(), .camera_off = atomic_load(&shared.camera_hot),
        .camera_c = cfg_get("sys_thermal_camera_c", 95), .radio_c = cfg_get("sys_thermal_radio_c", 100),
        .can_camera = camera && platform_camera_can_power_off(), .can_radio = thermal_hold() != NULL,
    };
    switch (thermal_decide(&in)) {
    case THERMAL_CAMERA_OFF:
        printf("app: SoC at %d.%02d C, not armed: the camera off until %d C\n", t / 100, t % 100,
               in.camera_c - THERMAL_HYSTERESIS_C);
        if (thermal_camera_off()) fprintf(stderr, "app: the camera could not be switched off\n");
        break;
    case THERMAL_CAMERA_ON:
        if (camera_retry_s) break;
        if (t == INT_MIN) printf("app: the camera on again (%s)\n", in.armed ? "armed" : "no temperature reading");
        else printf("app: SoC at %d.%02d C%s: the camera on again\n", t / 100, t % 100, in.armed ? ", armed" : "");
        if (thermal_camera_on()) {
            fprintf(stderr, "app: the camera did not come back: tried again in %d s\n", CAMERA_RETRY_S);
            camera_retry_s = CAMERA_RETRY_S;
        }
        break;
    case THERMAL_RADIO_OFF: {
        const int resume = in.radio_c - THERMAL_HYSTERESIS_C;
        FILE *f = fopen(thermal_hold(), "w");
        int bad = !f;
        if (f) {
            bad = fprintf(f, "%d\n", resume) < 0;
            if (fclose(f)) bad = 1;
        }
        if (bad) { perror("app: thermal hold"); break; }
        printf("app: SoC at %d.%02d C, not armed: the radio off until %d C\n", t / 100, t % 100, resume);
        return THERMAL_EXIT_RADIO;
    }
    case THERMAL_NONE:
        break;
    }
    return 0;
}

int app_run(volatile sig_atomic_t *keep_running) {
    printf("app: kestrel-air %s\n", KA_VERSION);
    settings_log();
    if (model_init(BOARD_TYPE_FILE)) {
        // air/start.sh only starts kestrel-air on a Lite or Lite+. Exit 0: no reboot.
        fprintf(stderr, "app: not an air unit kestrel-air runs on\n");
        return 0;
    }
    board_leds_boot();
    if (cfg_load()) printf("app: no %s, wrote the defaults\n", CFG_PATH);
    platform_sensor_boot();
    // Ours: the sensor before the first pipeline, so that a stored 864p120 is
    // run the way this sensor runs it (the pipeline fails on an unknown one).
    camera_sensor_probe();
    int w = cfg_get("ch0_width", 1920), h = cfg_get("ch0_height", 1080), f = cfg_get("ch0_fps", 120);
    int angle = cfg_get("angle", 0);
    app_ch0_remap(&w, &h, &f);
    // A backend with one mode stores it, so that the goggle is told the mode
    // that runs. The others keep the request and clamp it again at each start:
    // a 1080p120 request stays 120, an 864p144 one stays for a camera that has it.
    if (platform_fixed_format()) { cfg_set("ch0_width", w); cfg_set("ch0_height", h); cfg_set("ch0_fps", f); }
    int sf = platform_sensor_fps(f);

    // Ours: the key, the LEDs and the debug port before anything that can
    // fail, so the unit pairs and shows what is wrong whatever comes next.
    board_start();

    int camera = camera_up(w, h, f, sf, angle) == 0;
    if (!camera) {
        atomic_store(&shared.camera_failed, 1);
        fprintf(stderr, "app: camera failed: no video; the radio and the pair key still run, the camera tried again every %d s\n",
                CAMERA_RETRY_S);
    }

    // Ours, not stock's: wake the IMU. Without it the video simply carries no SEI.
    // IMU data (--imu), from where this board has it: the camera's own IMU (cam-imu, the
    // Lite), else the flight controller's, polled over MSP (fc-imu, the Lite+ and the P1).
    // A camera IMU that does not answer falls back to the flight controller's. None
    // without a flight controller link (a P1 kernel without its UART): nothing to poll.
    if (imu_dev && !model_cam_imu()) {
        imu_dev = NULL;
        fc_imu = platform_fc_device() != NULL;
        if (fc_imu) printf("app: IMU data from the flight controller (%s: no IMU on the camera)\n", model_name());
        else printf("app: no IMU data (%s: no IMU on the camera, no flight controller link)\n", model_name());
    } else if (imu_dev && imu_start(imu_dev)) {
        imu_dev = NULL;
        fc_imu = platform_fc_device() != NULL;
        puts(fc_imu ? "app: the camera's IMU does not answer: IMU data from the flight controller instead"
                    : "app: the camera's IMU does not answer, and no flight controller link: no IMU data");
    }

    // The radio. A radio that will not come up leaves the unit running,
    // with the LEDs saying so, as stock does. Video waits for a camera;
    // the ground's reports do not: the info tab (status, power options)
    // needs no video.
    radio_hooks hooks = { set_bitrate, tgt_fps, flying };
    if (radio_start(&hooks)) {
        fprintf(stderr, "app: radio setup failed\n");
        radio_init_failed = 1;
    } else {
        if (camera) video_start();
        ground_start();
    }
    if (platform_fc_device()) fc_start(platform_fc_device());
    if (!radio_init_failed && camera) ready(1);

    int status = 0;
    const char *camtest = env_str("KA_CAMTEST");
    if (camtest) {
        // Without a radio only: no test while a ground may be flying on it.
        if (!radio_init_failed) puts("app: KA_CAMTEST ignored: the radio is up");
        else status = camera ? camtest_run(camtest, keep_running) : 1;
    }
    const int only_test = camtest && radio_init_failed;
    for (int waited = 0, tick = 0; *keep_running && !only_test; waited++) {
        usleep(100000);
        // Heat protection, once a second (app/thermal.h).
        if (++tick >= 10) {
            tick = 0;
            if ((status = thermal_poll(camera))) break;
        }
        // Without a camera: try it again now and then, never while pairing.
        if (camera || waited < CAMERA_RETRY_S * 10 || board_pairing()) continue;
        waited = 0;
        // The ground may have set another size, rate or angle since the start.
        w = cfg_get("ch0_width", 1920); h = cfg_get("ch0_height", 1080); f = cfg_get("ch0_fps", 120);
        angle = cfg_get("angle", 0);
        app_ch0_remap(&w, &h, &f);
        sf = platform_sensor_fps(f);
        pthread_mutex_lock(&camera_mtx);
        camera = camera_up(w, h, f, sf, angle) == 0;
        if (camera) atomic_store(&shared.camera_failed, 0);
        pthread_mutex_unlock(&camera_mtx);
        if (!camera) continue;
        puts("app: camera up");
        if (!radio_init_failed) {
            video_start();
            ready(1);
        }
    }

    ready(0);
    printf("app: stop streaming\n");
    if (camera) video_stop();
    imu_stop();
    if (camera) {
        image_pause();
        camera_pipeline_destroy();
        camera_system_deinit();
    }
    return status;
}
