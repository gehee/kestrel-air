#include <string.h>

#include "video/ratectl.h"
#include "check.h"

// A link that carries `real` kbps, the encoder's video through it, a tick at a
// time: what waits, in ms of video, is the delay the controller sees.
typedef struct { ratectl r; uint64_t now; int kbps; double queue_kbit, delay; uint32_t retx; } sim;

static void run(sim *s, int ms, int figure, int real, int cap) {
    for (int t = 0; t < ms; t += RATE_TICK_MS) {
        s->now += RATE_TICK_MS;
        s->queue_kbit += (s->kbps - real) * (RATE_TICK_MS / 1000.0);
        if (s->queue_kbit < 0) s->queue_kbit = 0;
        const double own = 8.0 * s->kbps / real;            // a picture's own time on the radio
        s->delay += (own + s->queue_kbit * 1000.0 / real - s->delay) / 2;
        const rate_in in = { .now_ms = s->now, .link_kbps = figure, .max_kbps = cap, .cur_kbps = s->kbps,
                             .delay_ms = s->delay, .retx_events = s->retx };
        s->kbps = ratectl_tick(&s->r, &in);
    }
}

static sim fresh(int figure, int cap) {
    sim s = { .now = 100000 };
    ratectl_init(&s.r, 15, 0);
    s.kbps = ratectl_start(figure, cap);
    return s;
}

void test_ratectl(void) {
    // The encoder pauses once the oldest slice has waited twice the set
    // point, and until the wait is short again.
    CHECK(!ratectl_pause(0, 15) && !ratectl_pause(0, 29) && ratectl_pause(0, 31));
    CHECK(ratectl_pause(1, 20) && !ratectl_pause(1, 5));

    // A new encoder starts under the share; no link figure is the least.
    CHECK(ratectl_start(33880, 0) == (int)(33880 * 0.545 * 0.8));
    CHECK(ratectl_start(33880, 8000) == 8000);
    CHECK(ratectl_start(0, 0) == RATE_MIN_KBPS);

    // A steady link that carries it: up to 0.6 of the figure, and it stays.
    sim s = fresh(33880, 0);
    run(&s, 20000, 33880, 26000, 0);
    CHECK(s.kbps > 19400 && s.kbps <= 20311);
    const int steady = s.kbps;
    for (int i = 0; i < 100; i++) { run(&s, 100, 33880, 26000, 0); CHECK(s.kbps >= steady * 97 / 100); }

    // Down with the link in one tick, back up within some seconds.
    run(&s, 100, 6463, 5000, 0);
    CHECK(s.kbps <= 6463 * 0.545 * 1.1 + 1);
    run(&s, 10000, 33880, 26000, 0);
    CHECK(s.kbps > 18000);

    // The figure promises more than gets through: held by the delay.
    run(&s, 20000, 33880, 9000, 0);
    CHECK(s.kbps < 10000 && s.kbps > 7000);   // about what gets through
    CHECK(s.delay < 30);

    // A fade: the old pictures' wait takes the rate down, and it is back at
    // the share of the link that worked within two seconds. (Creeping, it
    // took over five.)
    s = fresh(23681, 0);
    run(&s, 10000, 23681, 18000, 0);
    run(&s, 300, 23681, 3000, 0);             // the figure lags the link
    run(&s, 300, 3866, 3000, 0);
    CHECK(s.r.k_i < 0.6 && s.delay > 30);
    run(&s, 2000, 3866, 3000, 0);
    CHECK(s.kbps > 3866 * 0.545 * 0.85 && s.delay < 20);
    run(&s, 3000, 23681, 18000, 0);
    CHECK(s.kbps > 23681 * 0.545 * 0.9);

    // A fade the figure does not show the whole of: what worked before does
    // not work now, and it is not gone back to again and again.
    s = fresh(23681, 0);
    run(&s, 10000, 23681, 18000, 0);
    run(&s, 10000, 3866, 1200, 0);
    for (int i = 0; i < 100; i++) { run(&s, 100, 3866, 1200, 0); CHECK(s.kbps < 1500 && s.delay < 60); }

    // Seconds at the edge, where even the least is too much, then a better
    // link: back at the share within two seconds, not creeping for twenty.
    s = fresh(23681, 0);
    run(&s, 5000, 23681, 18000, 0);
    run(&s, 8000, 495, 100, 0);
    CHECK(s.kbps == RATE_MIN_KBPS && s.r.k_good < 0.5);
    s.queue_kbit = 0;                       // the link was lost: all flushed
    run(&s, 3500, 2875, 2300, 0);
    CHECK(s.kbps > 2875 * 0.545 * 0.85);

    // The same with the link flickering up for a moment and down again first,
    // however long after the last trouble: the drop must not bring back the low
    // share from the edge.
    for (int ms = 8000; ms < 9200; ms += 100) {
        s = fresh(23681, 0);
        run(&s, 5000, 23681, 18000, 0);
        run(&s, ms, 495, 100, 0);
        s.queue_kbit = 0;
        run(&s, 300, 990, 800, 0);
        run(&s, 300, 495, 400, 0);
        CHECK(s.r.k_good > 0.9);
    }

    // A new encoder's keyframe waits long: the rate is back soon after it.
    s = fresh(1885, 0);
    s.queue_kbit = 500;
    run(&s, 700, 1885, 1500, 0);
    CHECK(s.kbps < 1885 * 0.545 * 0.6);
    run(&s, 2000, 1885, 1500, 0);
    CHECK(s.kbps > 1885 * 0.545 * 0.85);

    // The goggle's cap, at once and kept; lifted, up again.
    s = fresh(33880, 0);
    run(&s, 5000, 33880, 26000, 0);
    run(&s, 100, 33880, 26000, 8000);
    CHECK(s.kbps == 8000);
    run(&s, 5000, 33880, 26000, 8000);
    CHECK(s.kbps == 8000);
    run(&s, 5000, 33880, 26000, 0);
    CHECK(s.kbps > 18000);

    // One resend alarm trims, a second within 0.5 s does not again; six in a
    // second halve it.
    int was = s.kbps;
    s.retx++;
    run(&s, 100, 33880, 26000, 0);
    CHECK(!strcmp(s.r.why, "resends") && s.kbps < was * 95 / 100 && s.kbps > was * 80 / 100);
    was = s.kbps;
    s.retx++;
    run(&s, 100, 33880, 26000, 0);
    CHECK(s.kbps >= was * 97 / 100);
    s.retx += 6;
    run(&s, 100, 33880, 26000, 0);
    CHECK(s.r.k_i <= 0.51 && s.kbps < 33880 * 0.545 * 0.65);

    // Pictures left waiting: a cut, the next no sooner than 250 ms on.
    ratectl r;
    ratectl_init(&r, 15, 7);
    rate_in in = { .now_ms = 5000, .link_kbps = 33880, .cur_kbps = 18000, .delay_ms = 15, .retx_events = 7, .backlog = 1 };
    in.cur_kbps = ratectl_tick(&r, &in);
    CHECK(in.cur_kbps < 16000 && !strcmp(r.why, "pictures waiting"));
    in.now_ms += 100;
    ratectl_tick(&r, &in);
    CHECK(!*r.why);
    in.now_ms += 200;
    ratectl_tick(&r, &in);
    CHECK(!strcmp(r.why, "pictures waiting"));

    // No figure for the link: the rate is left alone.
    in.link_kbps = 0;
    CHECK(ratectl_tick(&r, &in) == in.cur_kbps);

    // The ground's ask for less: taken now, climbed back from.
    s = fresh(33880, 0);
    run(&s, 10000, 33880, 26000, 0);
    was = s.kbps;
    ratectl_ask(&s.r, 0.8);
    run(&s, 200, 33880, 26000, 0);
    CHECK(s.kbps < was * 90 / 100);

    // Never outside the encoder's range.
    s = fresh(200, 0);
    run(&s, 5000, 200, 50, 0);
    CHECK(s.kbps == RATE_MIN_KBPS);
    s = fresh(90000, 0);
    run(&s, 20000, 90000, 90000, 0);
    CHECK(s.kbps == RATE_MAX_KBPS);
}
