// The radio's clock from simulated frame-info reads: each goes out at r0,
// reaches the radio after a delay that is rarely the shortest, and is answered
// with the radio's clock at its latest frame interrupt and the time since.
#include <math.h>
#include <stdint.h>

#include "check.h"
#include "radio/info_clock.h"

static uint32_t lcg = 2468;
static double rnd(void) {
    lcg = lcg * 1664525u + 1013904223u;
    return (double)(lcg >> 8) / (double)(1u << 24);
}

// The radio: its clock runs 1/rate of ours from ap0 at our t0; an IRQ 5 where
// its clock is irq0 + k Tt.
typedef struct { double rate, t0, ap0, Tt, irq0; } radio;

static double ours(const radio *r, double ap) { return r->t0 + (ap - r->ap0) * r->rate; }
static double theirs(const radio *r, double t) { return r->ap0 + (t - r->t0) / r->rate; }

// One read at r0 into the clock: the request takes 200 us, and most of the
// time up to `busy` more.
static int read_at(ic_clock *c, const radio *r, double r0, double busy) {
    const double delay = 200 + (rnd() < 0.15 ? rnd() * 40 : 100 + rnd() * busy);
    const double h = theirs(r, r0 + delay);                              // answered here on its clock
    const double irq = r->irq0 + floor((h - r->irq0) / r->Tt) * r->Tt;   // its latest IRQ 5
    return ic_add(c, r0, floor(h - irq), floor(irq), r->Tt);             // whole us, as the radio says them
}

// The edge before t, truly: 258 us before an IRQ 5.
static double true_edge(const radio *r, double t) {
    const double a = theirs(r, t) - r->irq0;
    double e = ours(r, r->irq0 + floor(a / r->Tt) * r->Tt) - 258;
    if (e > t) e -= r->Tt * r->rate;
    return e;
}

void test_info_clock(void) {
    // Frames of 3.25 and 5.63 ms, our clock 30 ppm slow and 12 fast, requests
    // held up by as much as 6 ms (longer than a frame).
    const double Tt[2] = { 3250.56, 5633.92 }, rate[2] = { 1.00003, 0.999988 };
    for (int f = 0; f < 2; f++) {
        const radio r = { rate[f], 5e6, 4.2e9 + 1e6 * f, Tt[f], 4.2e9 + 123.0 };
        ic_clock c;
        ic_init(&c);
        double t = 5e6, next_step = 0, worst = 0, worst_ap = 0;
        int placed = 0, lost = 0, steps = 0;
        for (int i = 0; i < 16 * 60; i++) {                 // a minute, 16 reads a second
            t += 60000 + rnd() * 3333;
            if (read_at(&c, &r, t, 6000)) { placed++; next_step = t + 500000; }
            if (!c.have || t < next_step) continue;
            next_step = t + 500000;
            const int rc = ic_step(&c, t);
            if (rc < 0) lost++;
            if (rc != 0) continue;
            steps++;
            if (t < 5e6 + 10e6) continue;                   // ten seconds to settle
            // The edge it has is one of the radio's, and the radio's clock at
            // any time comes out right.
            double e = fabs(c.E - true_edge(&r, t));
            if (e > c.Tm / 2) e = fabs(e - c.Tm);
            if (e > worst) worst = e;
            const double a = fabs(ic_ap(&c, t) - (theirs(&r, t) + 258 / r.rate));
            if (a > worst_ap) worst_ap = a;
        }
        CHECK(placed == 1);
        CHECK(lost == 0);
        CHECK(steps > 100);
        CHECK(worst < 60);
        CHECK(worst_ap < 60);
        CHECK(fabs(c.rate - rate[f]) < 2e-6);
        // Another frame: placed again from its own reads, on its own clock.
        radio r2 = r;
        r2.Tt = Tt[1 - f];
        int again = 0;
        for (int i = 0; i < 16; i++) {
            t += 60000;
            again += read_at(&c, &r2, t, 6000);
        }
        CHECK(again == 1 && c.have && fabs(c.Tt - r2.Tt) < 0.01);
        CHECK(fabs(ic_ap(&c, t) - theirs(&r2, t)) < 700);    // before any step: within the reads' delay
    }
    // Reads that stop: not followed, then lost and placed again.
    {
        const radio r = { 1.0, 0, 1e9, 3250.56, 1e9 + 50 };
        ic_clock c;
        ic_init(&c);
        double t = 1e6;
        for (int i = 0; i < 16; i++) { t += 60000; read_at(&c, &r, t, 2000); }
        CHECK(c.have && ic_step(&c, t) == 0);
        int rc = 0;
        int steps = 0;
        for (; steps < 40 && rc >= 0; steps++) { t += 500000; rc = ic_step(&c, t); }
        CHECK(rc == -1 && !c.have && steps >= IC_LOST && steps <= IC_LOST + 5);
        // Reads that put the edge a millisecond after ours, two steps in a
        // row: placed again at once.
        for (int k = 0; k < 6; k++) {
            for (int i = 0; i < 8; i++) { t += 60000; read_at(&c, &r, t, 2000); }
            CHECK(ic_step(&c, t) == 0);
        }
        CHECK(c.have && c.good >= 4);
        // (its clock a millisecond back: what it calls a time comes that much later)
        radio late = r;
        late.ap0 -= 1000;
        for (int i = 0; i < 8; i++) { t += 60000; read_at(&c, &late, t, 2000); }
        CHECK(ic_step(&c, t) == 1);
        for (int i = 0; i < 8; i++) { t += 60000; read_at(&c, &late, t, 2000); }
        CHECK(ic_step(&c, t) == -1 && !c.have);
        // ... and so when the radio's clock starts again from nothing: the
        // newest reads all far before the edge.
        for (int k = 0; k < 6; k++) {
            for (int i = 0; i < 8; i++) { t += 60000; read_at(&c, &late, t, 2000); }
            CHECK(ic_step(&c, t) == 0);
        }
        radio fresh = late;
        fresh.ap0 += 3e9;
        int rc2 = 0, n2 = 0;
        for (; n2 < 8 && rc2 >= 0; n2++) {
            for (int i = 0; i < 8; i++) { t += 60000; read_at(&c, &fresh, t, 2000); }
            rc2 = ic_step(&c, t);
        }
        CHECK(rc2 == -1 && n2 <= 3);
    }
}
