// The encoder's bitrate: a share of what the link carries, steered by how long
// the video waits for the radio (ratectl.c). No SDK, no clock and no radio of
// its own: the read thread feeds it, and so do the host tests.
#pragma once
#include <stdint.h>

#define RATE_TICK_MS 100        // the controller runs this often, and at once when the link drops
#define RATE_MIN_KBPS 128       // the encoder's own range
#define RATE_MAX_KBPS 40000

typedef struct {
    uint64_t now_ms;
    int link_kbps;              // what the link carries at its MCS now, 0 unknown
    int max_kbps;               // the goggle's cap, 0 none
    int cur_kbps;               // what the encoder runs at now
    double delay_ms;            // out of the encoder -> taken by the radio, smoothed
    uint32_t retx_events;       // the radio's resend alarms so far, a running count
    int backlog;                // whole pictures have been waiting here for a while
} rate_in;

typedef struct {
    double k, k_i;              // the rate is link x share x k; k_i its integrator
    double k_good, k_before;    // the k that worked before the link dropped; before the trouble now
    double k_lost;              // the k_good given up at bad_kbps, 0 none
    int bad_kbps;
    int link_kbps;              // the link's figure in the last tick
    double set_ms;              // the delay it steers to
    uint64_t last_ms, drop_ms, trouble_ms, disturb_ms, backlog_ms, apply_ms;
    uint32_t retx_seen;
    uint64_t retx_ms[8];        // when the last alarms came
    unsigned retx_pos;
    const char *why;            // what cut the rate in the last tick, "" nothing did
} ratectl;

void ratectl_init(ratectl *r, double set_ms, uint32_t retx_events);
int  ratectl_start(int link_kbps, int max_kbps);   // the rate of a new encoder
int  ratectl_tick(ratectl *r, const rate_in *in);  // the rate to run at: cur_kbps for no change
// Whether the encoder's input is to pause: the oldest slice here has waited
// wait_ms already, `paused` is the answer before. New pictures would only wait
// behind it, so a few are left out before they are encoded.
int  ratectl_pause(int paused, double wait_ms);
void ratectl_ask(ratectl *r, double by);           // the ground asks for less for now
