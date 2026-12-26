// Ours: the camera locked to the ground's screen.
//
// A screen that takes no change of its timing cannot be held in step with the
// pictures (the ground's Refresh Sync NUDGE and FOLLOW move the screen): the
// camera's "120 fps" is not the screen's 120 Hz, so the pictures sweep through
// its refresh every few seconds, and where they land around the vblank some
// are shown late and some never. Here the camera follows instead (Refresh
// Sync LEAD): the ground works out when a picture has to be captured to reach
// its screen just before a vblank, and sends that as a grid on our own clock -
// a frame's length and one capture time on it (KA_CMD_CAM_LOCK), from the
// capture times the slices already carry. Nothing more goes over the link.
//
// Each capture's place on the grid is the error (camlock_capture, from the
// video thread); a thread of its own turns it into the sensor's frame rate
// through the ISP, so a slow sensor write never holds up the video. The
// sensor counts whole lines, so the rate asked sits where it changes from
// one line count to the next and the captures stay within some tens of us.
//
// Left alone, the camera's own rate is measured (its capture stamps at its
// mode's rate): a sensor's frame is a little off the one asked of it, and what
// it can reach is said to the ground by that (the info's camlock=). A lock
// asked for before that measure waits for it, a second after a new mode.
//
// The ground says it again every few seconds and whenever it moves. Without
// a word for CAMLOCK_TIMEOUT_MS, or with the link gone, the camera goes back
// to its mode's own rate.
#include "camera/camlock.h"
#include "camera/camlock_step.h"
#include "camera/pipeline.h"
#include "common/clock.h"
#include "radio/radio.h"

#include <sys/prctl.h>
#include <pthread.h>
#include <stdio.h>
#include <unistd.h>

#define CAMLOCK_TIMEOUT_MS 30000
#define CAMLOCK_SETTLE     8        // captures after a rate change that are not yet at the new rate

static pthread_mutex_t mtx = PTHREAD_MUTEX_INITIALIZER;
static int want, running, nominal_fps = 100;
static int restarted;               // a new pipeline: the sensor is at its mode's rate again
static double period_us;            // a frame of the grid
static uint64_t anchor;             // a capture time on it, our clock
static uint64_t heard_ms, last_pts;
static camlock_filter filt;
static int fresh;
// The camera's own rate: its captures while it runs its mode's rate.
static int at_nominal = 1, settle = CAMLOCK_SETTLE;
static uint64_t free_pts[CAMLOCK_FREE_N];
static int free_n;
static double scale = 1;            // its real frame over the one asked
static int scale_ok;

// The fastest rate the sensor takes in this mode: what its driver says
// (fpvOS's, <sensor>_fastest_fps - a little over the mode's rate), else the
// mode's own rate, which every driver takes. Under mtx.
static double fastest_asked(void) {
    const double f = camera_fastest_fps();
    return f > 0 ? f : nominal_fps;
}

double camlock_fastest_fps(void) {
    if (!camera_rate_settable()) return 0;
    pthread_mutex_lock(&mtx);
    const double f = fastest_asked() / scale;
    pthread_mutex_unlock(&mtx);
    return f;
}

// Tests: with /tmp/ka-camlock-trace there, each capture (C pts) and each rate
// asked of the sensor (R time fps error), our clock, us, into /tmp/ka-cl.trace.
static FILE *trace;

void camlock_capture(uint64_t pts_us) {
    pthread_mutex_lock(&mtx);
    last_pts = pts_us;
    if (want && period_us > 0) {
        camlock_filter_add(&filt, camlock_phase(pts_us, anchor, period_us));
        fresh = 1;
    }
    if (at_nominal && !scale_ok) {
        if (settle > 0) {
            settle--;
        } else {
            if (free_n < CAMLOCK_FREE_N) free_pts[free_n++] = pts_us;
            const double p = free_n >= CAMLOCK_FREE_MIN ? camlock_free_period(free_pts, free_n) : 0;
            if (p > 0) {
                scale = camlock_scale(p, nominal_fps);
                scale_ok = 1;
                printf("camlock: the camera's own frame %.3f us (%.3f fps for %d asked)\n", p, 1e6 / p, nominal_fps);
            } else if (free_n == CAMLOCK_FREE_N) {
                free_n = 0;             // no rate in them (pictures lost): again
            }
        }
    }
    if (trace) fprintf(trace, "C %llu\n", (unsigned long long)pts_us);
    pthread_mutex_unlock(&mtx);
}

// The sensor is at its mode's rate again (or leaves it). Under mtx.
static void nominal_now(int yes) {
    if (yes && !at_nominal) {
        settle = CAMLOCK_SETTLE;
        free_n = 0;
    }
    at_nominal = yes;
}

static void *control_thread(void *arg) {
    prctl(PR_SET_NAME, "ka-camlock");   // its name in top and /proc
    (void)arg;
    double applied = nominal_fps, logged_err = 0;
    camlock_state st = { 0 };
    int locked = 0, refused = 0;
    uint64_t log_ms = 0, set_ms = 0, trace_ms = 0;
    for (;;) {
        usleep(20000);
        if (mono_ms() - trace_ms >= 1000) {
            trace_ms = mono_ms();
            const int on_t = access("/tmp/ka-camlock-trace", F_OK) == 0;
            pthread_mutex_lock(&mtx);
            if (on_t && !trace) trace = fopen("/tmp/ka-cl.trace", "w");
            if (!on_t && trace) { fclose(trace); trace = NULL; }
            pthread_mutex_unlock(&mtx);
        }
        pthread_mutex_lock(&mtx);
        if (want && mono_ms() - heard_ms > CAMLOCK_TIMEOUT_MS) {
            puts("camlock: no word from the ground, the camera back at its own rate");
            want = 0;
        }
        if (want && !radio_connected()) {
            puts("camlock: the link went, the lock with it");
            want = 0;
        }
        if (restarted) {            // a new pipeline runs its mode's rate
            restarted = 0;
            applied = nominal_fps;
            locked = 0;
            st.integ = 0;
        }
        const double T = period_us, asked_max = fastest_asked(), sc = scale;
        const int nominal = nominal_fps;
        const int reach = camlock_in_reach(T, nominal, asked_max / sc);
        // Held at the last rate while the filter fills (the grid's frame
        // changed), and at the mode's until the camera's own rate is known:
        // back to the mode's rate only when the lock is off.
        const int active = want && reach;
        const int on = active && scale_ok && filt.n >= 3;
        const int had = fresh;
        const double e = on && had ? camlock_filter_median(&filt) : 0;
        fresh = 0;
        if (want && !reach && !refused)
            printf("camlock: a frame every %.2f us (%.3f fps) is out of this mode's reach (%d fps, %.3f at most)\n",
                   T, 1e6 / T, nominal, asked_max / sc);
        refused = want && !reach;
        pthread_mutex_unlock(&mtx);

        if (!active) {
            if (locked || applied != nominal) {
                if (camera_set_frame_rate((float)nominal) == 0) printf("camlock: off, %d fps\n", nominal);
                applied = nominal;
                locked = 0;
                st.integ = 0;
                pthread_mutex_lock(&mtx);
                nominal_now(1);
                pthread_mutex_unlock(&mtx);
            }
            continue;
        }
        if (!on || !had || mono_ms() - set_ms < CAMLOCK_WRITE_MS) continue;
        const double fps = camlock_rate(&st, e, T, asked_max, sc);
        if (fabs(fps - applied) > 0.002) {
            if (camera_set_frame_rate((float)fps) == 0) applied = fps;
            pthread_mutex_lock(&mtx);
            nominal_now(0);
            if (trace) fprintf(trace, "R %llu %.4f %.0f\n", (unsigned long long)mono_us(), fps, e);
            pthread_mutex_unlock(&mtx);
        }
        set_ms = mono_ms();
        if (!locked) {
            printf("camlock: holding the camera on a frame of %.3f us: %.3f fps (%.3f at most)\n",
                   T, 1e6 / T, asked_max / sc);
            locked = 1;
        }
        const uint64_t t = mono_ms();
        if (t - log_ms >= 5000 || fabs(e - logged_err) > 1000) {
            printf("camlock: captures %+.0f us from the grid, %.3f fps asked\n", e, applied);
            log_ms = t;
            logged_err = e;
        }
    }
    return NULL;
}

void camlock_set(int enable, uint32_t period_q8, uint32_t anchor_low) {
    if (!camera_rate_settable()) return;
    pthread_mutex_lock(&mtx);
    heard_ms = mono_ms();
    const double p = period_q8 / 256.0;
    const int on = enable && p > 1000 && p < 50000;
    const uint64_t a = camlock_anchor(anchor_low, last_pts ? last_pts : mono_us());
    // How far the grid moved: the errors kept were against the old one.
    // Mostly some tens of us, as the ground follows its screen.
    double moved = 0;
    if (want && on && period_us > 0) moved = camlock_phase(a, anchor, p);
    const int fresh_lock = on != want || fabs(p - period_us) > 0.5;
    const int said = fresh_lock || fabs(moved) > 200;
    if (fresh_lock) filt.n = filt.idx = 0;
    else camlock_filter_move(&filt, moved, p);
    want = on;
    period_us = on ? p : 0;
    anchor = a;
    if (!running && want) {
        pthread_t th;
        if (pthread_create(&th, NULL, control_thread, NULL) == 0) {
            pthread_detach(th);
            running = 1;
        }
    }
    pthread_mutex_unlock(&mtx);
    if (said) {
        if (on) printf("camlock: on, a frame every %.3f us, a capture at %llu us of ours\n", p, (unsigned long long)a);
        else puts("camlock: off");
    }
}

void camlock_nominal_fps(int fps) {
    pthread_mutex_lock(&mtx);
    nominal_fps = fps > 0 ? fps : 100;
    restarted = 1;
    filt.n = filt.idx = 0;
    fresh = 0;
    at_nominal = 1;                 // the new pipeline's own rate, to be measured
    settle = CAMLOCK_SETTLE;
    free_n = 0;
    scale = 1;
    scale_ok = 0;
    pthread_mutex_unlock(&mtx);
}
