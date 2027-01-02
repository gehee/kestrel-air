// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdint.h>
#include "radio/client.h"

// Writes sent back to back that do not lose what the radio refuses. Its send
// queue can be full in the middle of a burst, and with arlink_socket_write_ahead
// that is only known at the next one: so the last burst is kept until its
// answers are in, and what was refused goes again, in order, before anything new.
typedef int (*bbc_ahead_fn)(int, const void *, uint32_t, int, uint32_t *);

typedef struct {
    int told, fd;                // the library tells us the answers, of this socket
    uint8_t kept[BBC_BURST];
    uint32_t kept_len;           // 0: nothing waits for its answers
    uint64_t kept_us;
    // The answers of the writes since the last reset, in order.
    uint32_t took;
    int refused, unsure;         // unsure: no answer, so nobody knows whether the radio has it
    // Until the caller takes them: bytes sent again or after a stop, bytes given up.
    uint32_t resumed, lost;
} bbc_burst;                     // all 0 to begin with

// The link is gone: what is kept belongs to the old one.
void bbc_burst_drop(bbc_burst *b);
// All of data (up to BBC_BURST bytes). ahead: NULL to wait for the answers.
// Returns the bytes handed over in order, 0 none.
uint32_t bbc_burst_write(bbc_burst *b, int fd, const void *data, uint32_t len, bbc_ahead_fn ahead, int timeout_ms);