// The flight controller link (see fc.c).
#pragma once

// Set before fc_start: poll the flight controller's IMU (MSP_RAW_IMU) for the ground,
// the IMU data of a unit with none on its camera (KA_FEAT_FC_IMU: the Lite+, the P1).
extern int fc_imu;
// How many times a second (--fc-imu-hz, 1-100; FCPOLL_FC_IMU_HZ by default).
extern int fc_imu_hz;

int  fc_start(const char *dev);
int  fc_flying(void);
