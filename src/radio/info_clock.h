// Ours: an Open8030 radio's clock and frame on our clock, from its frame info
// alone (request 0x0c5a0035) - no reads of the TDD state (radio/frame_edge.h).
//
// Each reply says the radio's clock at its latest frame interrupt (IRQ 5) and
// how long ago that was when it answered. The request went out at r0 on our
// clock, so that interrupt was no earlier than r0 - since: a bound that no
// delay on the way breaks, and one that is the interrupt itself, to IC_REQ_US,
// whenever a request reaches the radio as fast as it can - which some do every
// second or two, however busy the bus. (Ascent GT Pro 4W, 19 Mbps of video
// over the same SDIO, 308 reads in 100 s: the latest r0 - since of each 2 s,
// 16 reads, stayed within 80 us; the replies' way back, the other bound,
// scattered over 600. 2026-12-25.) So the frame's edge is the latest that the
// last two seconds' reads allow, and its period follows by a loop: 16 reads a
// second where the state's reads are 300, each a request on the bus the video
// goes over.
//
// The edge here is the end of the frame's video part, as frame_edge.h finds
// it: IC_IRQ_US before the IRQ 5 (the ground's reads of its own radio over USB
// put that interrupt 258 us after the edge). The radio's clock at an edge is,
// as in the clock read off the edges, its clock at that frame's IRQ 5.
// Plain C that is also C++.
#ifndef INFO_CLOCK_H
#define INFO_CLOCK_H

#include <math.h>
#include <string.h>

#define IC_KEEP   32           // reads kept
#define IC_AGE_US 2000000.0    // ... and used this long
#define IC_SEED   8            // reads to place the frame
#define IC_MIN    6            // reads a step needs
#define IC_REQ_US 200.0        // a request's way to the radio at its quickest
#define IC_IRQ_US 258.0        // IRQ 5 after the end of the video part
#define IC_UP     0.5          // share of the error taken a step when the edge is later than thought (a bound says so)
#define IC_DOWN   0.3          // ... and when no read reaches it,
#define IC_SLOW   40.0         // of this at most, us: they may all have been slow
#define IC_KI     0.05         // ... and into the period, per frame,
#define IC_KI_MAX 25.0         // of this at most, us
#define IC_LOST   20           // steps in a row that no read got near the edge: placed again
#define IC_WRONG  2            // ... or that a read put the edge well after it, or the newest ones
#define IC_ABSURD 20000.0      // this long before it, us (no request is that long on its way: another clock)

typedef struct {
    double edge;               // the edge of its IRQ 5 on our clock, at the earliest, us
    double ap;                 // the radio's clock at that IRQ 5, us
    double t;                  // when it went out
} ic_read;

typedef struct {
    ic_read rd[IC_KEEP];
    int n, at;
    int have;                  // the frame is placed
    double E, Tm, Tt, vE;      // an edge on our clock, the frame on our clock and on the radio's, the radio's clock at E
    double rate;               // our us a radio us, kept from one placing to the next
    double last;               // the last step
    double s;                  // the last step's error, us
    int used;                  // ... and its reads
    int good, misses, wrong;
} ic_clock;

static inline void ic_init(ic_clock *c) {
    memset(c, 0, sizeof(*c));
    c->rate = 1.0;
}

static inline void ic_drop(ic_clock *c) {
    c->have = c->n = c->at = c->good = c->misses = c->wrong = 0;
}

// A read: out at r0 on our clock (us), answered since_us after the radio's
// latest IRQ 5, the radio's clock ap at that interrupt (us, unwrapped), its
// frame Tt (us). 1: the frame was placed by it (anew: E, vE, Tm from here).
static inline int ic_add(ic_clock *c, double r0, double since_us, double ap, double Tt) {
    if (c->n && fabs(Tt - c->Tt) > 0.5) ic_drop(c);          // another frame: its edges from its own reads
    c->Tt = Tt;
    c->rd[c->at] = (ic_read){ r0 - since_us + IC_REQ_US - IC_IRQ_US, ap, r0 };
    c->at = (c->at + 1) % IC_KEEP;
    if (c->n < IC_KEEP) c->n++;
    if (c->have || c->n < IC_SEED) return 0;
    // Placed: on the read that puts its edge latest against the radio's clock.
    const ic_read *b = &c->rd[0];
    for (int i = 1; i < c->n; i++) {
        const ic_read *r = &c->rd[i];
        if (r->edge - b->edge - (r->ap - b->ap) * c->rate > 0) b = r;
    }
    c->E = b->edge;
    c->vE = b->ap;
    c->Tm = Tt * c->rate;
    c->last = r0;
    c->have = 1;
    c->good = c->misses = c->wrong = 0;
    return 1;
}

// A step, at t on our clock: the edge brought to the last one before t, then
// moved by the reads. 0: followed; 1: not this time; -1: lost, to be placed
// again by the next reads.
static inline int ic_step(ic_clock *c, double t) {
    if (!c->have) return 1;
    const double N = (t - c->last) / c->Tm;
    c->last = t;
    const double j = floor((t - c->E) / c->Tm);
    c->E += j * c->Tm;
    c->vE += j * c->Tt;
    double s = -1e18, newest = -1e18;
    int used = 0, n_new = 0;
    for (int i = 0; i < c->n; i++) {
        const ic_read *r = &c->rd[i];
        if (t - r->t > IC_AGE_US) continue;
        const double x = r->edge - (c->E + (r->ap - c->vE) * (c->Tm / c->Tt));
        if (x > s) s = x;
        used++;
        if (t - r->t > IC_AGE_US / 3) continue;
        if (x > newest) newest = x;
        n_new++;
    }
    c->used = used;
    const double far = c->good < 4 ? 1500.0 : 400.0;
    // A read that puts the edge well after ours: ours is wrong (the bound
    // holds whatever the delays), as it is when the newest are all far before
    // it. None near it: all slow, for now.
    if (used >= IC_MIN && (s >= far || (n_new >= 3 && newest < -IC_ABSURD))) {
        if (++c->wrong >= IC_WRONG) { ic_drop(c); return -1; }
        return 1;
    }
    c->wrong = 0;
    if (used >= IC_MIN && s > -far) {
        c->s = s;
        c->E += s > 0 ? IC_UP * s : IC_DOWN * fmax(s, -IC_SLOW);
        if (N > 1) c->Tm += IC_KI * fmax(-IC_KI_MAX, fmin(IC_KI_MAX, s)) / N;
        c->good++;
        c->misses = 0;
        if (c->good >= 8 && fabs(c->Tm / c->Tt - 1) < 200e-6) c->rate = c->Tm / c->Tt;
        return 0;
    }
    if (++c->misses >= IC_LOST) { ic_drop(c); return -1; }
    return 1;
}

// The radio's clock at t on ours, us.
static inline double ic_ap(const ic_clock *c, double t) {
    return c->vE + (t - c->E) * (c->Tt / c->Tm);
}

#endif
