// The radio's own backlog of video (its queue on port 3) trims the encoder's
// rate: when to ask for it, and how much is too much. No SDK: the host tests
// use it.
#pragma once
#include <stdint.h>
#include "kestrel_air.h"

#define BACKLOG_EVERY_MS 49     // asked no sooner than this after the last time
#define BACKLOG_ANYWAY_MS 200   // and after this long even with slices waiting

// After a radio write: is the backlog asked for now? `flags` is the slice byte
// of the last slice in that write, `waiting` the slices left in our own ring.
// Only after a picture's last slice, and with nothing waiting: the question
// takes about 1 ms (its answer has to come back), which then falls in the gap
// before the next picture. With slices always waiting it is asked all the same
// every BACKLOG_ANYWAY_MS: that is when the radio is most likely to be full.
static inline int backlog_ask(uint32_t now_ms, uint32_t last_ms, uint8_t flags, int waiting) {
    const uint32_t since = now_ms - last_ms;
    if (since <= BACKLOG_EVERY_MS) return 0;
    if ((flags & (KA_SLICE_MORE | KA_SLICE_LAST)) == KA_SLICE_MORE) return 0;
    return waiting <= 0 || since > BACKLOG_ANYWAY_MS;
}

// Bytes the radio may hold: a sixtieth of a second of video at the target
// rate, 1.6 times that on the lowest MCS, 1.5 times at 60 fps and under.
static inline int backlog_limit(int tgt_kbps, int mcs, int fps) {
    int lim = (int)((tgt_kbps / 8.0) * 1024.0 / 60.0);
    if (mcs <= 0) lim = lim * 16 / 10;
    else if (fps <= 60) lim = lim * 15 / 10;
    return lim;
}

// The backlog as it was before a write of `sent` bytes, from the answer that
// came after it: asked after the write, the figure holds those bytes too.
static inline int backlog_before(int left, uint32_t sent) {
    return left > (int)sent ? left - (int)sent : 0;
}
