// What the air unit asks the flight controller (Betaflight, MSP) for, and when.
#pragma once
#include <stdint.h>

// MSP commands polled. The ground decodes the responses (kestrel-gnd).
enum {
    FCP_MSP_FC_VARIANT = 2, FCP_MSP_FC_VERSION = 3,
    FCP_MSP_STATUS = 101,           // armed, flight mode flags
    FCP_MSP_RAW_IMU = 102,          // the FC's accelerometer and gyro: the HUD's motion without a camera IMU
    FCP_MSP_RAW_GPS = 106, FCP_MSP_COMP_GPS = 107,
    FCP_MSP_ATTITUDE = 108,         // roll, pitch, heading: the AR gates' level and north
    FCP_MSP_ALTITUDE = 109,
    FCP_MSP_ANALOG = 110,           // RSSI
    FCP_MSP_BOXIDS = 119,           // which modes the mode flags are, bit by bit
    FCP_MSP_BATTERY_STATE = 130,    // cells, voltage, current, mAh drawn
};

// Requests go one per slot, spread evenly: no request waits for a burst of the others.
// Each is asked for as often as its row in fcpoll.c says, and a second has as many
// slots as the rows ask for: 60 with the camera's IMU (one every 16.7 ms); with the
// flight controller's, its rate plus 40 (90 at 50 a second, one every 11.1 ms).
#define FCPOLL_SLOTS_PER_SEC 50     // the camera IMU table's
#define FCPOLL_SLOTS_PER_SEC_AR 99  // the same while a ground races the AR gates, without the flight controller's IMU
#define FCPOLL_FC_IMU_HZ     50     // the flight controller's IMU, by default (--fc-imu-hz)
#define FCPOLL_FC_ACC_HZ     50     // with the camera's IMU, the flight controller's as well (--fc-acc-hz):
                                    // its accelerometer, Betaflight's filtered, for the AR gates

typedef struct { uint8_t cmd, per_sec; } fcpoll_row_t;
typedef struct { int credit[16]; fcpoll_row_t rows[16]; int n, slots; } fcpoll_t;

// fc_imu_hz: the IMU data comes from the flight controller (a unit with no IMU on its
// camera, the Lite+ and the P1): its IMU is asked for this many times a second (1-100).
// 0: the camera has one; the flight controller's is then asked for fc_acc_hz times a
// second as well (0-100; 0: not at all), but only for the AR gates.
// ar: a ground races the AR gates (KA_CMD_AR): attitude, height and GPS asked for often.
void    fcpoll_init(fcpoll_t *p, int fc_imu_hz, int fc_acc_hz, int ar);
uint8_t fcpoll_next(fcpoll_t *p);           // the MSP command for this slot
int     fcpoll_slots(const fcpoll_t *p);    // slots a second
int     fcpoll_slot_us(const fcpoll_t *p);  // the time between two
