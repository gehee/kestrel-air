// The local packet ring between the read and send threads (see ring.c).
#pragma once
#include <stdint.h>

int      ring_init(void);                                   // 0 ok, -1 out of memory
int      ring_count(void);                                  // packets queued
uint64_t ring_oldest(void);                                 // when the first of them came from the encoder, 0 none
uint8_t *ring_reserve(uint32_t n);                          // room for n bytes, contiguous; NULL if none
void     ring_put(uint8_t *p, uint32_t len, uint64_t t_got);   // queue what was reserved
uint8_t *ring_get(uint32_t *len, uint64_t *t_got, int timeout_ms);   // the oldest; NULL on timeout
uint8_t *ring_peek(int i, uint32_t *len, uint64_t *t_got);   // after ring_get: the i-th behind it (1..); NULL if none
void     ring_release(void);                                // done with what ring_get gave
void     ring_release_n(int n);                             // ... and with the n - 1 behind it
void     ring_flush(int ms);                                // wait for the sender, then drop all
