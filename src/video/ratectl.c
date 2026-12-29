// The bitrate controller, from ar8030-transport's (tx/bitrate_ctl.c, PI mode),
// with the gains found on its flight logs and flown since.
//
//   rate = link x SHARE x k
//
// The link's own figure (its MCS and width) is followed at once, down as it
// drops, up no faster than SLEW_UP. k corrects it by the delay measured here,
// out of the encoder to taken by the radio: under the set point it creeps up,
// over it it comes down several times faster. The radio's resend alarms and
// pictures left waiting cut k before the delay shows them.
//
// A big picture alone costs nothing: it only counts by the delay it causes.
#include "video/ratectl.h"

#include <string.h>

#define SHARE 0.545             // of the link's figure, the part video really gets through on
#define K_MIN 0.2
#define K_MAX 1.1
#define KP_UP 0.006             // per ms of delay under the set point...
#define KP_DOWN 0.02            // ...and over it
#define KI_UP 0.01              // per ms and second
#define KI_DOWN 0.05
#define SLEW_UP 2.0             // the most the rate grows, x its own a second
#define RETX_WINDOW_MS 1000
#define RETX_SEVERE 6           // alarms in the window: the link is failing
#define SEVERE_K 0.5
#define MILD_TRIM 0.85          // a single alarm, at most one trim per...
#define DISTURB_HOLD_MS 500
#define BACKLOG_CUT 0.85
#define BACKLOG_HOLD_MS 250
#define MIN_UP 0.05             // smaller steps wait until a second has gone by
#define MIN_DOWN 0.03
#define STEP_EVERY_MS 1000

static double clamp(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }

static int cap_of(int max_kbps) {
    return max_kbps > 0 && max_kbps < RATE_MAX_KBPS ? max_kbps : RATE_MAX_KBPS;
}

void ratectl_init(ratectl *r, double set_ms, uint32_t retx_events) {
    memset(r, 0, sizeof(*r));
    r->k = r->k_i = 1.0;
    r->set_ms = set_ms;
    r->retx_seen = retx_events;
    r->why = "";
}

int ratectl_start(int link_kbps, int max_kbps) {
    return (int)clamp(link_kbps * SHARE * 0.8, RATE_MIN_KBPS, cap_of(max_kbps));
}

void ratectl_scale(ratectl *r, double by) {
    r->k_i = clamp((r->k < r->k_i ? r->k : r->k_i) * by, K_MIN, K_MAX);
}

static void disturbances(ratectl *r, const rate_in *in) {
    const uint32_t fresh = in->retx_events - r->retx_seen;
    r->retx_seen = in->retx_events;
    for (uint32_t i = 0; i < fresh && i < 8; i++) r->retx_ms[r->retx_pos++ % 8] = in->now_ms;
    int recent = 0;
    for (int i = 0; i < 8; i++) recent += r->retx_ms[i] && in->now_ms - r->retx_ms[i] < RETX_WINDOW_MS;
    if (recent >= RETX_SEVERE) {
        if (r->k_i > SEVERE_K) { r->k_i = SEVERE_K; r->why = "resends, many"; }
        r->disturb_ms = in->now_ms;
    } else if (fresh && (!r->disturb_ms || in->now_ms - r->disturb_ms >= DISTURB_HOLD_MS)) {
        r->k_i *= MILD_TRIM;
        r->disturb_ms = in->now_ms;
        r->why = "resends";
    }
    if (in->backlog && (!r->backlog_ms || in->now_ms - r->backlog_ms >= BACKLOG_HOLD_MS)) {
        ratectl_scale(r, BACKLOG_CUT);
        r->backlog_ms = in->now_ms;
        r->why = "pictures waiting";
    }
}

int ratectl_tick(ratectl *r, const rate_in *in) {
    // A tick long after the last one (no video for a while) is no long integration.
    const double dt = r->last_ms ? clamp((double)(in->now_ms - r->last_ms) / 1000.0, 0, 0.5) : 0;
    r->last_ms = in->now_ms;
    r->why = "";
    if (in->link_kbps <= 0) return in->cur_kbps;
    disturbances(r, in);

    const double base = in->link_kbps * SHARE, cap = cap_of(in->max_kbps);
    const double e = r->set_ms - in->delay_ms;
    // No winding up while the cap or the slew limit holds the rate, nor down
    // while it is at the bottom already.
    const int held = in->cur_kbps >= cap || in->cur_kbps < base * r->k * 0.9;
    if (e > 0 ? !held : in->cur_kbps > RATE_MIN_KBPS) r->k_i += (e > 0 ? KI_UP : KI_DOWN) * e * dt;
    r->k_i = clamp(r->k_i, K_MIN, K_MAX);
    r->k = clamp(r->k_i + (e > 0 ? KP_UP : KP_DOWN) * e, K_MIN, K_MAX);

    double t = base * r->k;
    const double up = in->cur_kbps * (1.0 + SLEW_UP * dt);
    if (t > up) t = up;
    t = clamp(t, RATE_MIN_KBPS, cap);

    const double by = in->cur_kbps > 0 ? (t - in->cur_kbps) / in->cur_kbps : 1;
    const int due = in->now_ms - r->apply_ms >= STEP_EVERY_MS;
    if (!due && !*r->why && by < MIN_UP && by > -MIN_DOWN && in->cur_kbps <= cap) return in->cur_kbps;
    r->apply_ms = in->now_ms;
    return (int)t;
}
