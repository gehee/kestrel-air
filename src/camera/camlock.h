#pragma once
#include <stdint.h>

// Ours: the camera's frames held on a grid the ground gives - its screen's
// refreshes (KA_CMD_CAM_LOCK, see camlock.c).

// From the ground: on/off, a frame of the grid (us x 256) and a capture time
// on it (us on our clock, the low 32 bits of one near now).
void camlock_set(int enable, uint32_t period_q8, uint32_t anchor_low);
// A picture was captured at pts (us, our clock).
void camlock_capture(uint64_t pts_us);
// The camera runs a mode of this rate now (a new pipeline): where the lock
// goes back to, and what the sensor runs at until it is set again.
void camlock_nominal_fps(int fps);
// The fastest the camera can be held at in the mode running now, fps; 0: its
// rate cannot be set (no lock on this camera). For the info's camlock=.
double camlock_fastest_fps(void);
