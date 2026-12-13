// The flight controller link (see fc.c).
#pragma once

// Set before fc_start: poll the flight controller's IMU (MSP_RAW_IMU) for the ground,
// the IMU data of a unit with none on its camera (KA_FEAT_FC_IMU: the Lite+, the P1).
extern int fc_imu;
// How many times a second (--fc-imu-hz, 1-100; FCPOLL_FC_IMU_HZ by default).
extern int fc_imu_hz;
extern int fc_acc_hz;               // with the camera's IMU, the flight controller's as well (--fc-acc-hz)

#include <stdint.h>

int  fc_start(const char *dev);
// The polled answers that came since the last call, each with its own time, as SEI NAL
// units to go after the last slice of picture `pic` (captured at `pts`); see fc.c.
// Returns the bytes written, 0 for none.
uint32_t fc_sei(uint8_t *dst, uint32_t room, uint64_t pts, uint16_t pic);
int  fc_flying(void);
// The AR gates (KA_CMD_AR): on, attitude, height and GPS polled often, with the flight
// controller's IMU (fc_acc_hz) beside the camera's, and every answer in the video's SEI
// (fc_sei). on: what the ground said, 1 or 0; -1 when the link drops: until a ground says,
// on only if the flight controller has a GPS (an older ground that races them says nothing).
void fc_set_ar(int on);
