// SPDX-License-Identifier: GPL-3.0-or-later
#include "radio/burst.h"
#include "common/clock.h"
#include <arlink.h>
#include <string.h>
#include <unistd.h>

// The radio's refusals (ar_libre's arlink.c): it has not got the write, for sure.
#define STA_FULL  (-263)         // its send queue is full
#define STA_COUNT (-264)         // one sent before it was refused
#define TRY_US    300000u        // a radio that takes nothing for this long: given up, as before

static void answered(int fd, uint32_t len, int32_t taken, uint64_t ns, void *arg) {
    (void)fd; (void)ns;
    bbc_burst *b = arg;
    if (taken <= 0 && taken != STA_FULL && taken != STA_COUNT) b->unsure = 1;
    // One behind a refused one, taken: our count was off by just that much (an
    // answer that never came before). Sent again, it would be there twice.
    if (taken > 0 && b->refused) b->unsure = 1;
    if (b->refused || b->unsure) return;
    if (taken > 0) b->took += (uint32_t)taken < len ? (uint32_t)taken : len;
    if (taken < (int32_t)len) b->refused = 1;
}

static void ask(bbc_burst *b) { b->took = 0; b->refused = b->unsure = 0; }

// The answers still due. Nothing is sent.
static void collect(bbc_burst *b, int timeout_ms) { arlink_socket_write_nowait(b->fd, "", 0, timeout_ms); }

// data from off on, until the radio has it all. Returns how far it came.
static uint32_t finish(bbc_burst *b, const uint8_t *data, uint32_t len, uint32_t off, int timeout_ms) {
    const uint64_t t0 = mono_us();
    while (off < len) {
        ask(b);
        arlink_socket_write_all(b->fd, data + off, len - off, timeout_ms);
        off += b->took;
        // Sent again without knowing, it could be there twice.
        if (b->unsure || off >= len || mono_us() - t0 > TRY_US) break;
        usleep(1000);
    }
    return off;
}

void bbc_burst_drop(bbc_burst *b) { b->kept_len = 0; }

uint32_t bbc_burst_write(bbc_burst *b, int fd, const void *data, uint32_t len, bbc_ahead_fn ahead, int timeout_ms) {
    if (len > BBC_BURST) return 0;
    if (!b->told || b->fd != fd) {
        b->told = 1;
        b->fd = fd;
        b->kept_len = 0;
        arlink_socket_on_write(fd, answered, b);
    }
    // The last one first: its answers, and what the radio refused of it.
    if (b->kept_len) {
        ask(b);
        collect(b, timeout_ms);
        const uint32_t had = b->took;
        uint32_t off = had;
        if (off < b->kept_len && !b->unsure && mono_us() - b->kept_us < TRY_US)
            off = finish(b, b->kept, b->kept_len, had, timeout_ms);
        b->resumed += off - had;
        b->lost += b->kept_len - off;
        b->kept_len = 0;
    }
    uint32_t off = 0;
    if (ahead) {
        ask(b);
        uint32_t before = 0;
        if (ahead(fd, data, len, timeout_ms, &before) == (int)len) {
            memcpy(b->kept, data, len);
            b->kept_len = len;
            b->kept_us = mono_us();
            return len;
        }
        // The bus stopped on the way: how much of it the radio has, then the rest.
        collect(b, timeout_ms);
        off = b->took;
        if (b->unsure) { b->lost += len - off; return off; }
    }
    const uint32_t had = off;
    off = finish(b, data, len, off, timeout_ms);
    if (ahead) b->resumed += off - had;
    b->lost += len - off;
    return off;
}