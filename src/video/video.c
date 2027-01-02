// Video, as the stock air app sends it: each slice the encoder hands out
// (encoder.c) packed in stock's framing into the local packet ring (ring.c),
// and a sender thread writing the ring to radio socket port 3, its pace and
// the encoder's rate following the radio. Reverse-engineered from the stock
// app and checked against its traces.
//
// The packet around each slice, and which header bytes are ours, are in
// protocol/kestrel_air.h. With KA_FEAT_APCLOCK the radio clock in the header is
// taken when the encoder handed the slice out (stock: whole ms when the packet
// was built), so the ground, which reads the same clock, has the capture on its
// own clock: the stamp minus the encoder time (KA_H_T_ENC).
// With --imu the last slice of each picture carries, after the slice, the IMU
// samples taken since the previous picture as suffix-SEI NAL units (imu.c).
#include "video/video.h"
#include "video/internal.h"
#include "video/ring.h"
#include "video/stats.h"
#include "audio/audio.h"
#include "audio/sei.h"
#include "camera/camlock.h"
#include "camera/image.h"
#include "imu/imu.h"
#include "unit/fc.h"
#include "app/state.h"
#include "radio/frameclock.h"
#include "video/aptrack.h"
#include "video/backlog.h"
#include "radio/radio.h"
#include "kestrel_air.h"

#include <sys/prctl.h>
#include <sys/syscall.h>
#include <dirent.h>
#include <sched.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdlib.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "radio/radio.h"
#include "app/config.h"
#include "common/clock.h"
#include "app/settings.h"

#define HDR (KA_PKT_START + KA_HDR_LEN)
#define EXT KA_EXT_LEN
#define PKT_MAX 0x80000

int video_verbose;
int video_window = 1;   // --bb-window: unacknowledged video writes allowed (1 = stock)
volatile int video_stream_flag = -1;   // 1 got a packet, 0 a 50 ms wait came up empty

int width = 1920, height = 1080, fps = 100, src_fps = 100;   // fps: encoded, src_fps: sensor
pthread_mutex_t venc_mtx = PTHREAD_MUTEX_INITIALIZER;
volatile int venc_running, venc_kbps, venc_fps;
volatile int venc_recreate;      // ours: tune_poll asks the read loop for a new channel
// Focus Mode changed by the ground: the read loop takes it at its next turn,
// not when the bitrate next settles (its ask of roi_update), which a link
// that keeps resending may put off for minutes.
static volatile int focus_changed;
void video_focus_changed(void) { focus_changed = 1; }
int roi_cache[4] = { -1, -1, -1, -1 };
volatile uint32_t left_frames;   // encoder backlog, as the drop thread sees it
volatile int busy;               // bit1 local backlog, bit2 link down
static volatile int send_enabled = 1;
volatile int cmd_req, cmd_enable;   // send start / stop, taken by the read thread
uint16_t fc_bitmap = 0xffff;     // flow-control bitmap
static int fps_coef = 10;


// The local backlog marks the send path
// busy (the drop thread then pauses the encoder) or trims the bitrate.
static void cache_monitor(void) {
    static int cnt5;
    int n = ring_count();
    if (n >= 16) {
        busy |= 2;
    } else if (n >= 10) {
        if (!(fc_bitmap & 8)) return;
        if (cnt5 == 0) {
            if (video_verbose) printf("video: bitrate down, %d pictures queued in the encoder\n", n);
            venc_down(1);
        }
        cnt5 = (cnt5 + 1) % 5;
    } else {
        busy &= ~2;
    }
    // Through a relay, its own video backlog counts too.
    if (radio_relay_mode()) {
        static int c;
        int fb = venc_fps ? radio_tgt_bitrate() * 128 / venc_fps : 0;
        int v = radio_relay_vbuf();
        if (fb && v > 3 * fb) {
            busy |= 2;
        } else if (fb && v > fb * 11 / 10) {
            if (video_verbose) printf("video: bitrate down, local backlog (%d)\n", c);
            if (c > 3) { c = 0; venc_down(1); }
            c++;
        }
    }
}

// The radio clock: now - offset, the offset (now - AP time) refreshed every
// 2 s and averaged over ten samples.
static uint32_t radio_offset(uint32_t now) {
    static uint32_t last, off, samples[10];
    static int n, idx, reconnects = -1;
    if (last && now - last < 2000) return off;
    last = now;
    if (reconnects != radio_reconnect_count()) { reconnects = radio_reconnect_count(); n = 0; }
    uint32_t ap;
    if (radio_wireless_time(&ap) != 0) return off;
    uint32_t o = now - ap;
    if (n < 3) {
        for (int i = 0; i < 10; i++) samples[i] = o;
        n++;
        off = o;
    } else {
        samples[++idx % 10] = o;
        uint64_t sum = 0;
        for (int i = 0; i < 10; i++) sum += samples[i];
        off = (uint32_t)(sum / 10);
    }
    return off;
}

// Ours (KA_FEAT_APCLOCK): the radio clock against CLOCK_MONOTONIC in us, for
// stamps finer than its whole ms. A sample is the middle of the request minus
// the middle of the ms it answered; a slow answer (over 2 ms) is skipped. One
// a second, averaged 1/8 per sample, started again on a jump of over 20 ms or
// a reconnect: a new link is a new clock. 0 until the first sample.
// It keeps reading while the frame clock is good too, though nothing uses
// it then: left alone through minutes of good clock its offset drifts some
// 10-20 us a second, and when the frame clock lets go the stamps would start
// from that stale offset and take ~10 s of 1/8 steps to come back - a step
// the ground sees in its latency and screen-sync figures.
static int ap_valid;
static int64_t ap_off_us;
static void ap_track(int clock_ok);

// The radio clock at our time t, us: on the frame's edges when they are
// known (radio/frameclock.c), else from the ms readings below. 0: known. The
// ground reads its own radio's edges the same way, so the two agree to some
// 10-20 us instead of drifting apart between ms re-syncs.
static int ap_at(uint64_t t, uint64_t *ap) {
    if (frameclock_ap_us(t, ap) == 0) { ap_track(1); return 0; }
    ap_track(0);
    if (!ap_valid) return -1;
    *ap = t - (uint64_t)ap_off_us;
    return 0;
}

static void ap_track(int clock_ok) {
    static uint64_t last;
    static int reconnects = -1;
    uint64_t t0 = mono_us();
    if (!ap_track_due(ap_valid, clock_ok, t0, last)) return;
    last = t0;
    if (reconnects != radio_reconnect_count()) { reconnects = radio_reconnect_count(); ap_valid = 0; }
    uint32_t ap;
    if (radio_wireless_time(&ap) != 0) return;
    uint64_t t1 = mono_us();
    if (t1 - t0 > 2000) return;
    int64_t o = (int64_t)((t0 + t1) / 2) - ((int64_t)ap * 1000 + 500);
    if (!ap_valid || o - ap_off_us > 20000 || o - ap_off_us < -20000) {
        ap_off_us = o;
        ap_valid = 1;
    } else {
        ap_off_us += (o - ap_off_us) / 8;
    }
}

static void *read_thread(void *arg) {
    prctl(PR_SET_NAME, "ka-read");   // its name in top and /proc
    (void)arg;
    static uint8_t stash[0x7d000];
    uint32_t stash_len = 0, p_bytes = 0;
    uint16_t seq = 0;
    int cnt = 0, slice_idx = 0, first = 1;
    uint8_t *pkt = NULL;
    uint32_t coef_t = 0;

    for (;;) {
        if (cmd_req) {
            if (!cmd_enable) {
                if (venc_running) venc_stop_destroy();
                roi_cache[0] = -1;
                send_enabled = 0;
            } else {
                send_enabled = 1;
            }
            cmd_req = 0;
        }
        // The camera off for heat (app/thermal.h), or down to try its other
        // lanes (camera/picwatch.h): no encoder, so that its
        // drivers can go; the ground's start or stop is kept for its return.
        if (atomic_load(&shared.camera_hot) || atomic_load(&shared.camera_rewire)) {
            if (venc_running) venc_stop_destroy();
            roi_cache[0] = -1;
            usleep(10000);
            continue;
        }
        if (!send_enabled) { usleep(10000); continue; }
        if (!radio_connected()) {
            if (venc_running) {
                venc_stop_destroy();
                ring_flush(2500);
                shared.stream_pause = 1;
                roi_cache[0] = -1;
            }
            busy &= ~2;
            usleep(20000);
            continue;
        }
        if (!venc_running) {
            if (shared.stream_pause) { usleep(20000); continue; }
            ring_flush(1500);
            int tgt = radio_tgt_bitrate();
            tune_poll();       // ours: a corrected tune file counts at once
            venc_recreate = 0;
            if (venc_create((int)(tgt * 0.8)) == 0) {
                venc_start();
                roi_update(1);
            } else {
                usleep(100000);   // refused (a bad tune value?): not a busy loop
            }
            cnt = 0;
            first = 1;
            stash_len = 0;
            slice_idx = 0;        // ours: the new channel starts a new picture
            p_bytes = 0;
            continue;
        }

        tune_poll();
        if (venc_recreate && slice_idx == 0) {   // ours: a new channel, between pictures
            venc_recreate = 0;
            if (venc_running) {
                venc_stop_destroy();
                roi_cache[0] = -1;
            }
            continue;
        }
        if (focus_changed) {
            focus_changed = 0;
            roi_update(1);
        }

        // The rate: up by 512 kbps at a time towards the target, down to
        // 70% of it at once.
        int cur = venc_kbps, want = radio_tgt_bitrate();
        if (cur < want) {
            cnt++;
            if (cnt == 1 || cnt > (first ? 20 : 48)) {
                if (radio_retx_too_many()) {
                    int nk = (int)((double)cur - (double)want * 0.1);
                    if (nk >= want / 2) set_venc_bitrate(0, nk, 3);
                } else {
                    set_venc_bitrate(0, cur + 512 < want ? cur + 512 : want, 3);
                }
                cnt = 1;
            }
        } else if (want < cur) {
            set_venc_bitrate(0, (int)(radio_tgt_bitrate() * 0.7), 4);
            cnt = 0;
        } else {
            roi_update(1);
            cnt = 0;
        }

        if (!pkt && !(pkt = ring_reserve(PKT_MAX))) { usleep(2000); continue; }
        cache_monitor();
        vframe f = {0};
        uint8_t *payload = pkt + HDR + EXT;
        int r = stream_get(payload + stash_len, PKT_MAX - HDR - EXT - 4 - stash_len, &f, 50);
        uint64_t t_got = mono_us();
        if (r < 1) {
            shared.venc_get_fail++;
            usleep(5000);
            continue;
        }
        first = 0;
        if (f.type == 3) {                   // parameter sets: in front of the keyframe
            if (stash_len + f.len < sizeof(stash)) {
                memcpy(stash + stash_len, payload + stash_len, f.len);
                stash_len += f.len;
            } else {
                stash_len = 0;
            }
            continue;
        }
        uint32_t len = f.len;
        if (f.type == 1 && stash_len) {
            memcpy(payload, stash, stash_len);
            len += stash_len;
        } else if (stash_len) {
            memmove(payload, payload + stash_len, f.len);
        }
        stash_len = 0;
        if (slice_idx == 0) seq++;
        if (slice_idx == 0) {
            camlock_capture(f.pts);   // ours: the camera lock's sample
            shared.pictures++;
        }

        // Ours: after the picture's last slice, the IMU samples as SEI NAL
        // units. plen is what goes on the radio; len stays the video's own.
        uint32_t plen = len;
        if (f.frame_end && imu_dev && len + 512 < PKT_MAX - HDR - EXT - 4)
            plen += imu_sei(payload + len, PKT_MAX - HDR - EXT - 4 - len, f.pts, seq);
        // And the flight controller's answers that came meanwhile, each with its own time.
        if (f.frame_end && plen + 512 < PKT_MAX - HDR - EXT - 4)
            plen += fc_sei(payload + plen, PKT_MAX - HDR - EXT - 4 - plen, f.pts, seq);
        // And the microphone's sound since the last picture (KA_CMD_AUDIO), after all else:
        // a ground cuts it off the picture's end.
        if (f.frame_end && plen + 512 < PKT_MAX - HDR - EXT - 4)
            plen += audio_sei(payload + plen, PKT_MAX - HDR - EXT - 4 - plen, f.pts, seq);

        uint32_t now = raw_ms();
        uint8_t *h = pkt + 4;
        memset(pkt, 0, HDR + EXT);
        h[KA_H_TYPE] = (uint8_t)f.type;
        memcpy(h + KA_H_LEN, &plen, 4);
        h[KA_H_FPS] = (uint8_t)fps;
        memcpy(h + KA_H_PIC, &seq, 2);
        uint16_t w16 = (uint16_t)width, h16 = (uint16_t)height;
        memcpy(h + KA_H_WIDTH, &w16, 2);
        memcpy(h + KA_H_HEIGHT, &h16, 2);
        memcpy(h + KA_H_PTS, &f.pts, 8);
        uint32_t rt;
        if (lat_info()) {
            // Ours: the radio clock when the encoder handed the slice out, to 1/256 ms.
            uint64_t ap = 0;
            if (ap_at(t_got, &ap) == 0) {
                rt = (uint32_t)(ap / 1000);
                h[KA_H_APFRAC] = (uint8_t)(ap % 1000 * 256 / 1000);
            } else {
                rt = now - radio_offset(now), h[KA_H_APFRAC] = 128;
            }
        } else {
            rt = now - radio_offset(now);
        }
        memcpy(h + KA_H_RADIO_MS, &rt, 4);
        h[KA_H_CAP_MS] = (uint8_t)(now - (uint32_t)(f.pts / 1000));
        h[KA_H_EXT_LEN] = EXT;
        h[KA_H_SLICE] = (uint8_t)(slice_idx & KA_SLICE_INDEX) | (f.strip ? KA_SLICE_STRIP : 0);
        if (f.strip) h[KA_H_STRIP_OV] = (uint8_t)f.strip_ov;
        if (!f.frame_end) {
            h[KA_H_SLICE] |= KA_SLICE_MORE;
            if (++slice_idx > KA_SLICE_INDEX) printf("video: slice index %d\n", slice_idx);
        } else {
            h[KA_H_SLICE] |= KA_SLICE_LAST;
            slice_idx = 0;
        }
        h[KA_H_SET_FPS] = (uint8_t)cfg_get("ch0_fps", 120);
        if (lat_info()) {
            uint64_t enc = t_got > f.pts ? (t_got - f.pts) / 10 : 0;
            ka_put_t10(h + KA_H_T_ENC, enc);
            h[KA_H_TAG] = KA_TAG;    // the version message is only sent in some states: say it here too
            h[KA_H_PROTO] = KA_PROTOCOL;
            h[KA_H_FEAT] = video_features();
        }
        uint32_t x = ka_xor32(payload, plen);
        uint8_t *e = pkt + HDR;
        e[0] = 6; e[1] = KA_EXT_XOR;
        memcpy(e + 2, &x, 4);
        ring_put(pkt, HDR + EXT + plen + 4, t_got);
        pkt = NULL;

        // fps_coef: at 50/60 fps, long exposures lower the target.
        int cf = cfg_get("ch0_fps", 120);
        if (f.frame_end && now - coef_t >= 100) {
            coef_t = now;
            if (cf != 50 && cf != 60) {
                fps_coef = 10;
            } else {
                image_isp_info isp;
                image_get_info(&isp);
                uint32_t lim = cf == 50 ? 20000 : 16667;
                if (isp.exp_time_us > lim + 5000 || fps_coef == 10) {
                    int c = (int)((isp.exp_time_us * 10 + lim / 20) / lim);
                    if (c >= 13 && c != fps_coef) {
                        fps_coef = c;
                        fc_bitmap = c < 15 ? 0xffff : 0;
                    }
                } else {
                    fps_coef = 10;
                    fc_bitmap = 0xffff;
                }
            }
            radio_set_fps_coef(fps_coef);
        }
        // An oversized P-frame (over 1.2x the average frame) trims the rate.
        if ((fc_bitmap & 2) && f.type != 1) {
            p_bytes += len;
            if (f.frame_end) {
                int tgt = radio_tgt_bitrate();
                uint32_t lim = (uint32_t)((int)(tgt / (fps * 8.0) * 1024.0)) * 12 / 10;
                if (p_bytes > lim) {
                    if (video_verbose) printf("video: bitrate down, picture of %u bytes over the target %u\n", p_bytes, lim);
                    venc_down(1);
                }
                p_bytes = 0;
            }
        }
    }
    return NULL;
}

// ---- sending ---------------------------------------------------------------

// With --bb-window above 1: send without waiting for this packet's
// acknowledgement (the radio acknowledges in order; only the window
// limit makes us wait).
static int stream_send_async(uint8_t *p, uint32_t n) {
    if (!radio_connected()) return -1;
    return bbc_write_async(&radio_video, p, n, video_window, 1500) == 0 ? (int)n : -1;
}

static int stream_send(uint8_t *p, uint32_t n) {
    uint32_t off = 0;
    while (off < n) {
        if (!radio_connected()) return -1;
        int w = bbc_write(&radio_video, p + off, n - off, 1500);
        if (w <= 0) return -1;
        off += (uint32_t)w;
    }
    return (int)n;
}

// Stock's framing, on a packet about to go: the byte count since link-up, the
// checksum, the trailer - and ours, how long it waited here, the last write's
// time, the backlog. Returns its bytes on the radio.
static uint32_t frame_packet(uint8_t *p, uint64_t t_got, uint64_t write_us, int depth) {
    uint8_t *h = p + 4;
    uint32_t len;
    memcpy(&len, h + 4, 4);
    if (lat_info()) {
        uint64_t t_now = mono_us();
        ka_put_t10(h + KA_H_T_QUEUE, t_now > t_got ? (t_now - t_got) / 10 : 0);
        ka_put_t10(h + KA_H_T_WRITE, write_us / 10);
        h[KA_H_DEPTH] = (uint8_t)(depth > 255 ? 255 : depth);
    }
    uint32_t total = len + 50 + EXT;
    radio_total_video_send += total;
    uint32_t t = radio_total_video_send;
    uint8_t *e = p + HDR;
    for (int o = 0; o < EXT; o += e[o]) {
        if (e[o] == 0) {
            e[o] = 6; e[o + 1] = KA_EXT_TOTAL;
            memcpy(e + o + 2, &t, 4);
            break;
        }
    }
    p[0] = 0; p[1] = 0; p[2] = 0; p[3] = 1;
    h[KA_H_MAGIC] = 0x80;
    h[KA_H_SUM] = ka_hdr_sum(h);
    uint8_t *tr = p + HDR + EXT + len;
    tr[0] = 0xee; tr[1] = 0x29; tr[2] = 0x55; tr[3] = 0x9f;
    return total;
}

// Ours: with an Open8030 radio, a slice's writes go back to back, and so do the
// slices already waiting behind it, up to BBC_BURST bytes in all. One write at
// a time, each waiting for its answer, takes the Ascent GT Pro 4W ~3.4 ms: ~19
// Mbps at 100-120 fps, no more than the video itself, so any burst of it queued
// here for tens of ms with the radio's blocks going out empty (2026-12-25). A
// slice alone goes at once, as before. And none of them waits for the radio's
// answers, which the next send collects: of a 12 KB slice's 4.0 ms, 1.6 were
// the wait for them (the radio sends them one at a time, each read off it in
// turn), long over before the next slice. burst=0 in /tmp/ka-tune: one at a
// time (and always on the AR9311, whose tune values are all 0); ahead=0: back
// to back, but waiting for the answers.
#define BURST_N 16
static int send_burst(void) { return tune[T_BURST] != 0 && video_window <= 1 && r_is_open8030(); }

// A kernel thread's id by its name, 0 without one.
static int kthread_id(const char *name) {
    DIR *d = opendir("/proc");
    if (!d) return 0;
    int id = 0;
    for (struct dirent *e; !id && (e = readdir(d)); ) {
        const int pid = atoi(e->d_name);
        if (pid <= 0) continue;
        char path[40], comm[32] = "";
        snprintf(path, sizeof(path), "/proc/%d/comm", pid);
        FILE *f = fopen(path, "r");
        if (!f) continue;
        if (fgets(comm, sizeof(comm), f)) comm[strcspn(comm, "\n")] = 0;
        fclose(f);
        if (strcmp(comm, name) == 0) id = pid;
    }
    closedir(d);
    return id;
}

// The sending thread, and the SDIO driver's reader of the radio's answers, at
// the lowest real-time level. At normal priority a slice ready for the radio,
// or the read that frees the bus for it, waited for a core behind the camera's
// threads, about 1 ms at a time (GT Pro 1080p100, 2026-12-25: the worst wait
// in the ring in 5 s 2.1-4.2 ms, with this 1.6-2.1). Both sleep until there is
// something to hand over. Only these two: the kernel's shared workers at this
// level made it worse. /tmp/ka-tune sendrt=0 puts both back.
static void send_rt(int on) {
    static int is = -1;
    if (on == is) return;
    is = on;
    struct sched_param sp = { .sched_priority = on ? 1 : 0 };
    const int policy = on ? SCHED_FIFO : SCHED_OTHER;
    const int ours = syscall(SYS_sched_setscheduler, 0, policy, &sp);   // 0: this thread
    const int reader = kthread_id("arlink-sdio-rx");
    const int theirs = reader ? syscall(SYS_sched_setscheduler, reader, policy, &sp) : 0;
    printf("video: sending thread %s%s%s\n", on ? "real-time" : "at normal priority",
           reader ? ", the driver's reader with it" : "", ours || theirs ? " (refused)" : "");
}

static void *send_thread(void *arg) {
    prctl(PR_SET_NAME, "ka-send");   // its name in top and /proc
    (void)arg;
    uint32_t last_check = 0;
    // Debug: KA_DUMP=file writes the first KA_DUMP_KB (default 8192) KiB of what goes on
    // the radio, slices in order, as an Annex-B stream. It adds a write to each send.
    int dump_fd = -1;
    uint32_t dump_left = 0;
    if (env_str("KA_DUMP")) {
        dump_fd = open(env_str("KA_DUMP"), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        dump_left = (uint32_t)env_int("KA_DUMP_KB", 8192) * 1024u;
    }
    static uint8_t joined[BBC_BURST];        // several slices, one after the other
    uint64_t last_write_us = 0;
    for (;;) {
        uint32_t n;
        struct { uint8_t *p; uint32_t total; uint64_t t_got; } s[BURST_N];
        s[0].p = ring_get(&n, &s[0].t_got, 1000);
        if (!s[0].p) continue;
        uint8_t *h = s[0].p + 4;
        send_rt(tune[T_SENDRT] != 0);

        const int burst = send_burst(), depth = ring_count();
        int k = 1;
        uint32_t bytes = s[0].total = frame_packet(s[0].p, s[0].t_got, last_write_us, depth);
        while (burst && k < BURST_N) {
            s[k].p = ring_peek(k, &n, &s[k].t_got);
            if (!s[k].p || bytes + n > sizeof(joined)) break;
            bytes += s[k].total = frame_packet(s[k].p, s[k].t_got, last_write_us, depth - k);
            k++;
        }
        uint8_t *out = s[0].p;
        if (k > 1) {
            uint32_t o = 0;
            for (int i = 0; i < k; o += s[i++].total) memcpy(joined + o, s[i].p, s[i].total);
            out = joined;
        }
        uint64_t t_start = mono_us();
        if (!radio_connected()) bbc_burst_forget();
        int sent = burst ? (radio_connected() ? bbc_write_burst(&radio_video, out, bytes, tune[T_AHEAD] != 0, 1500) : -1)
                 : video_window > 1 ? stream_send_async(out, bytes) : stream_send(out, bytes);
        const uint64_t t_end = mono_us();
        last_write_us = (t_end - t_start) / (uint64_t)k;
        uint32_t end = 0;
        for (int i = 0; i < k; i++) {
            end += s[i].total;
            const int ok = sent > 0 && end <= (uint32_t)sent;
            if (!ok) shared.vsend_fail++;
            h = s[i].p + 4;
            const uint32_t len = s[i].total - 50 - EXT;
            if (dump_fd >= 0 && ok && dump_left >= len) {
                if (write(dump_fd, s[i].p + HDR + EXT, len) == (ssize_t)len) dump_left -= len;
                else dump_left = 0;
                if (!dump_left) { close(dump_fd); dump_fd = -1; puts("video: KA_DUMP full"); }
            }
            uint64_t pts;
            memcpy(&pts, h + 18, 8);
            tstat_add(pts, s[i].t_got, t_start, t_end, (h[KA_H_SLICE] & KA_SLICE_LAST) != 0);
        }
        const uint8_t last_flags = h[KA_H_SLICE], last_fps = h[KA_H_FPS];
        ring_release_n(k);

        // The radio's own backlog on port 3 trims the rate. Asked after the
        // write (backlog.h), where stock asks before a picture's last slice:
        // there the slice waited for the answer, about 1 ms, 20 times a second
        // (GT Pro 1080p100, 2026-12-25).
        const uint32_t now = raw_ms();
        if (cfg_get("video_strategy", 0) != 2 && radio_connected() && (fc_bitmap & 1) &&
            backlog_ask(now, last_check, last_flags, ring_count())) {
            last_check = now;
            int left = radio_ringbuf_left();
            if (left >= 0) {
                if (sent > 0) left = backlog_before(left, (uint32_t)sent);
                if (radio_relay_mode() && radio_relay_bb_left() > left) left = radio_relay_bb_left();
                const int lim = backlog_limit(radio_tgt_bitrate(), radio_mcs(), last_fps);
                if (left > lim) {
                    if (video_verbose) printf("video: bitrate down, radio queue limit %d, queued %d\n", lim, left);
                    set_venc_bitrate(0, (int)(venc_kbps * 0.8), 5);
                    usleep(2000);
                }
            }
        }
    }
    return NULL;
}

// Pause the encoder's input while its output or
// the send path is backed up. The 6-picture backlog is the CV610's: on the
// AR9311 left_frames is the pictures in the encoder, at most its 5 camera
// buffers (backends/ar9311/encoder.c), so only `busy` pauses it there - a full
// encoder already holds every camera buffer and capture waits for one back.
static void *drop_thread(void *arg) {
    prctl(PR_SET_NAME, "ka-drop");   // its name in top and /proc
    (void)arg;
    for (;;) {
        while (!venc_running) usleep(10000);
        int enabled = 1;
        while (venc_running) {
            pthread_mutex_lock(&venc_mtx);
            if (venc_running) {
                if (left_frames >= 6 || busy) {
                    if (enabled) venc_input_enable(0);
                    enabled = 0;
                } else if (!enabled) {
                    venc_input_enable(1);
                    enabled = 1;
                }
            }
            pthread_mutex_unlock(&venc_mtx);
            usleep(10000);
        }
    }
    return NULL;
}

void video_link(int up) {
    if (up) busy &= ~4;
    else busy |= 4;
    // Strips only for the ground that asked (KA_CMD_STRIPS): whatever ground
    // the link finds next asks again (video_strips_link).
    video_strips_link(up);
    if (!up) fc_set_ar(-1);    // likewise what it said of the AR gates (KA_CMD_AR)
    if (!up) audio_set_video(-1);   // and of the sound in the video (KA_CMD_AUDIO)
}

int video_start(void) {
    pthread_t t;
    if (ring_init()) return -1;
    if (pthread_create(&t, NULL, send_thread, NULL)) return -1;
    pthread_detach(t);
    if (pthread_create(&t, NULL, read_thread, NULL)) return -1;
    pthread_detach(t);
    if (pthread_create(&t, NULL, drop_thread, NULL)) return -1;
    pthread_detach(t);
    return 0;
}

void video_stop(void) {
    video_send_stop();
}
