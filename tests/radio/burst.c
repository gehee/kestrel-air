// SPDX-License-Identifier: GPL-3.0-or-later
// Nothing the radio refuses in the middle of a burst is lost, twice or out of
// order (src/radio/burst.c): make test-burst ARLIBRE=<ar_libre checkout>. Once
// with the library in miniature, where the bus also stops and answers stay away,
// and once with the real one (REAL_LIB), its chip at the other end of a pty.
#undef NDEBUG
#define _GNU_SOURCE
#include "radio/burst.h"
#include <arlink.h>
#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static uint32_t seed = 7;
static uint32_t rnd(uint32_t n) { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; return seed % n; }

// ---- the chip ----
static uint64_t count;                          // bytes it has taken
static int queued, full_odds, stop_odds, stuck;
static int by_place = 1;                        // the bytes tell their place in the whole; or the burst they are of
static uint64_t bad;
static int run_v = -1; static uint32_t run_n, longest[256]; static int runs, back;
static uint8_t at_place(uint64_t p) { return (uint8_t)((p * 2654435761u) >> 13); }
static void chip_bytes(const uint8_t *d, uint32_t n) {
    for (uint32_t i = 0; i < n; i++) {
        if (by_place) bad += d[i] != at_place(count + i);
        else if (d[i] == run_v) run_n++;
        else { if (run_v >= 0) { if ((uint8_t)(d[i] - run_v) > 200) back++; if (run_n > longest[run_v]) longest[run_v] = run_n; } run_v = d[i]; run_n = 1; runs++; }
    }
    count += n;
}
// -263 full, -264 not where it is, else taken
static int chip_take(uint64_t hdr, const uint8_t *d, uint32_t n) {
    if (hdr != count) return -264;
    if (stuck || queued >= 5 || (full_odds && !rnd((uint32_t)full_odds))) return -263;
    queued++;
    chip_bytes(d, n);
    return (int)n;
}

#ifndef REAL_LIB
static int mute_odds;
// As ar_libre's arlink.c has it
static struct { uint32_t at, len; int sta; } batch[8];
static int nbatch;
static uint64_t written, base;
static arlink_write_cb wcb; static void *warg;
int arlink_socket_on_write(int fd, arlink_write_cb cb, void *user) { (void)fd; wcb = cb; warg = user; return 0; }
static uint32_t batch_send(const uint8_t *p, uint32_t len) {
    uint32_t sent = 0;
    base = written; nbatch = 0;
    while (sent < len && nbatch < 8) {
        uint32_t c = len - sent < BBC_WRITE_MAX ? len - sent : BBC_WRITE_MAX;
        if (stop_odds && !rnd((uint32_t)stop_odds)) break;
        int sta = chip_take(base + sent, p + sent, c);
        if (mute_odds && !rnd((uint32_t)mute_odds)) sta = -110;
        batch[nbatch].at = sent; batch[nbatch].len = c; batch[nbatch++].sta = sta;
        sent += c;
    }
    return sent;
}
static uint32_t batch_collect(void) {
    uint32_t took = 0; int failed = 0, told = 0;
    for (int k = 0; k < nbatch; k++) {
        if (batch[k].sta == -264) told = 1;
        if (!failed && batch[k].sta > 0) took += (uint32_t)batch[k].sta; else failed = 1;
        if (wcb) wcb(5, batch[k].len, batch[k].sta, 0, warg);
    }
    queued = 0;
    written = told ? count : base + took;
    nbatch = 0;
    return took;
}
int arlink_socket_write_nowait(int fd, const void *buf, uint32_t len, int t) { (void)fd; (void)buf; (void)t; assert(!len); if (nbatch) batch_collect(); return -1; }
int arlink_socket_write_all(int fd, const void *buf, uint32_t len, int t) {
    (void)fd; (void)t;
    if (nbatch) batch_collect();
    uint32_t done = 0;
    while (done < len) {
        uint32_t sent = batch_send((const uint8_t *)buf + done, len - done), took = sent ? batch_collect() : 0;
        done += took;
        if (!took || took < sent) break;
    }
    return done ? (int)done : -1;
}
static int ahead(int fd, const void *buf, uint32_t len, int t, uint32_t *before) {
    (void)fd; (void)t;
    if (nbatch) { uint32_t due = batch[nbatch - 1].at + batch[nbatch - 1].len; *before = due - batch_collect(); }
    uint32_t sent = batch_send(buf, len);
    return sent ? (int)sent : -1;
}
static int open_radio(void) { return 5; }
#else
#include <fcntl.h>
#include <termios.h>
#define ahead arlink_socket_write_ahead
static pthread_mutex_t cm = PTHREAD_MUTEX_INITIALIZER;
static int chip;
static void answer(uint32_t req, uint32_t msg, int32_t sta, const void *p, uint32_t n) {
    uint8_t f[64] = { 0xAA, (uint8_t)n, 0, 0, 0, req >> 24, req >> 16, req >> 8, req, msg >> 24, msg >> 16, msg >> 8, msg,
                      (uint32_t)sta >> 24, (uint32_t)sta >> 16, (uint32_t)sta >> 8, (uint32_t)sta };
    uint8_t x = 0xFF;
    for (int i = 0; i < 17; i++) x ^= f[i];
    f[17] = x;
    if (n) memcpy(f + 18, p, n);
    f[18 + n] = 0xBB;
    assert(write(chip, f, 19 + n) == (ssize_t)(19 + n));
}
static void *chip_thread(void *arg) {
    (void)arg;
    static uint8_t acc[1 << 17];
    size_t have = 0;
    for (;;) {
        ssize_t r = read(chip, acc + have, sizeof acc - have);
        if (r <= 0) return NULL;
        have += (size_t)r;
        size_t o = 0;
        while (have - o >= 19) {
            const uint8_t *f = acc + o;
            if (f[0] != 0xAA) { o++; continue; }
            uint32_t n = f[1] | f[2] << 8 | f[3] << 16 | (uint32_t)f[4] << 24;
            if (have - o < 19 + (size_t)n) break;
            uint32_t req = (uint32_t)f[5] << 24 | f[6] << 16 | f[7] << 8 | f[8], msg = (uint32_t)f[9] << 24 | f[10] << 16 | f[11] << 8 | f[12];
            static const uint8_t zero[16];
            if (req == 0xff000000u) answer(req, 0, 0, zero, 8);
            else if (req == 0xff000002u) answer(req, 0, 0, NULL, 0);
            else if (req == 0x04000003u) answer(req, msg, 0, NULL, 0);
            else if (req == 0x04010003u && n >= 8) {
                pthread_mutex_lock(&cm);
                uint64_t hdr; uint8_t pos[16];
                memcpy(&hdr, f + 18, 8);
                memcpy(pos, f + 18, 8);
                const int sta = chip_take(hdr, f + 26, n - 8);
                queued = 0;
                memcpy(pos + 8, &count, 8);
                if (sta > 0) answer(req, msg, -262, pos, 16);
                answer(req, msg, sta, pos, 16);
                pthread_mutex_unlock(&cm);
            }
            o += 19 + n;
        }
        memmove(acc, acc + o, have - o);
        have -= o;
    }
}
static int open_radio(void) {
    chip = posix_openpt(O_RDWR | O_NOCTTY);
    assert(chip >= 0 && !grantpt(chip) && !unlockpt(chip));
    const char *dev = ptsname(chip);
    int slave = open(dev, O_RDWR | O_NOCTTY);
    struct termios t;
    assert(slave >= 0 && !tcgetattr(slave, &t));
    cfmakeraw(&t);
    tcsetattr(slave, TCSANOW, &t);
    setenv("ARLINK_DEV", dev, 1);
    pthread_t th;
    pthread_create(&th, NULL, chip_thread, NULL);
    bb_host_t *h = NULL;
    assert(!bb_host_connect(&h, "127.0.0.1", 50000));
    bb_sock_opt_t opt = { .tx_buf_size = 0x8000, .rx_buf_size = 0x800 };
    const int fd = bb_socket_open(NULL, 0, 3, 0x23, &opt);
    assert(fd >= 0);
    return fd;
}
#endif

static bbc_burst b;
static uint8_t data[BBC_BURST];

int main(void) {
    const int fd = open_radio();
    uint64_t place = 0;
    uint32_t resumed = 0;
    // Refusals at every place, the bus stopping, with and without waiting for the answers: every byte once, in order.
    for (int mode = 0; mode < 4; mode++) {
        full_odds = mode ? 6 : 0;
        stop_odds = mode >= 2 ? 9 : 0;
        for (int i = 0; i < 250; i++) {
            const uint32_t len = 1 + rnd(i % 10 ? 9000 : BBC_BURST);
            for (uint32_t k = 0; k < len; k++) data[k] = at_place(place + k);
            assert(bbc_burst_write(&b, fd, data, len, mode == 3 && i % 2 ? NULL : ahead, 1500) == len);
            place += len;
            assert(!b.lost);
            if (!mode) assert(!b.resumed);
            memset(data, 0xEE, len);            // the caller's buffer is its own again
        }
        resumed += b.resumed;
        b.resumed = 0;
    }
    full_odds = stop_odds = 0;
    assert(bbc_burst_write(&b, fd, data, 0, NULL, 1500) == 0);      // the last answers in
    assert(count == place && !bad && resumed > 50000);

    // A radio that takes nothing: given up after a while, and the next goes on.
    stuck = 1;
    for (uint32_t k = 0; k < 5000; k++) data[k] = at_place(place + k);
    assert(bbc_burst_write(&b, fd, data, 5000, ahead, 1500) == 5000);
    assert(bbc_burst_write(&b, fd, data, 5000, ahead, 1500) == 5000 && b.lost == 5000);
    usleep(200000);                              // the chip has seen it, and refused
    stuck = 0;
    bbc_burst_drop(&b);                          // the link gone: nothing of it again
    assert(bbc_burst_write(&b, fd, data, 5000, ahead, 1500) == 5000);
    assert(bbc_burst_write(&b, fd, data, 0, NULL, 1500) == 0);
    assert(count == place + 5000 && !bad && !b.kept_len);

#ifndef REAL_LIB
    // Answers that never come: a burst may be lost, none is there twice or out of turn.
    by_place = 0; mute_odds = 20; full_odds = 12;
    static uint32_t lens[256];
    for (int i = 0; i < 4000; i++) {
        const uint32_t len = 1 + rnd(30000);
        if (i >= 200 && !(i % 200)) memset(longest, 0, sizeof longest);
        memset(data, i & 255, len);
        lens[i & 255] = len;
        b.lost = 0;
        const uint32_t w = bbc_burst_write(&b, fd, data, len, ahead, 1500);
        assert(w <= len);
        assert(run_v < 0 || run_n <= lens[run_v]);
    }
    assert(!back && runs > 3000);
#endif
    printf("burst: ok, %u bytes sent again\n", resumed);
    return 0;
}