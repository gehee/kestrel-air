#include "unit/fcpoll.h"

#include <string.h>

// Requests a second; a second has as many slots as a table asks for. (Stock polls only
// status, the two versions and analog.) With the camera's IMU the HUD moves with it and
// everything here changes slowly.
typedef fcpoll_row_t row_t;
static const row_t rows_cam_imu[] = {
    { FCP_MSP_STATUS,        14 },
    { FCP_MSP_BATTERY_STATE,  6 },
    { FCP_MSP_ALTITUDE,       6 },
    { FCP_MSP_RAW_GPS,        5 },
    { FCP_MSP_COMP_GPS,       5 },
    { FCP_MSP_ANALOG,         4 },
    { FCP_MSP_BOXIDS,         4 },
    { FCP_MSP_FC_VERSION,     3 },
    { FCP_MSP_FC_VARIANT,     3 },
};
// Without one, the flight controller's gyro moves the HUD and reads the freestyle tricks:
// asked often (this row's rate is fcpoll_init's), the rest at the rates they had when
// attitude was polled.
static const row_t rows_fc_imu[] = {
    { FCP_MSP_RAW_IMU,        0 },
    { FCP_MSP_STATUS,        10 },
    { FCP_MSP_BATTERY_STATE,  4 },
    { FCP_MSP_ALTITUDE,       4 },
    { FCP_MSP_RAW_GPS,        3 },
    { FCP_MSP_COMP_GPS,       3 },
    { FCP_MSP_ANALOG,         2 },
    { FCP_MSP_BOXIDS,         2 },
    { FCP_MSP_FC_VERSION,     1 },
    { FCP_MSP_FC_VARIANT,     1 },
};
// While a ground races the AR gates (KA_CMD_AR): they anchor the picture to the world.
// The flight controller's attitude is their level and north (the camera's gyro only says
// how it turned), its height their height, and a GPS fix is asked for twice as often as a
// 10 Hz receiver makes one, so that a new fix is never more than 50 ms old when it is
// asked for. With the flight controller's IMU at 50: 150 requests a second, a fifth of
// what 115200 baud carries.
static const row_t rows_cam_imu_ar[] = {
    { FCP_MSP_RAW_IMU,        0 },   // also the flight controller's: the rate is fcpoll_init's fc_acc_hz (0: not asked)
    { FCP_MSP_STATUS,        14 },
    { FCP_MSP_RAW_GPS,       20 },
    { FCP_MSP_ATTITUDE,      20 },
    { FCP_MSP_ALTITUDE,      20 },
    { FCP_MSP_BATTERY_STATE,  6 },
    { FCP_MSP_COMP_GPS,       5 },
    { FCP_MSP_ANALOG,         4 },
    { FCP_MSP_BOXIDS,         4 },
    { FCP_MSP_FC_VERSION,     3 },
    { FCP_MSP_FC_VARIANT,     3 },
};
static const row_t rows_fc_imu_ar[] = {
    { FCP_MSP_RAW_IMU,        0 },
    { FCP_MSP_STATUS,        10 },
    { FCP_MSP_RAW_GPS,        8 },
    { FCP_MSP_ATTITUDE,       5 },
    { FCP_MSP_BATTERY_STATE,  4 },
    { FCP_MSP_ALTITUDE,       4 },
    { FCP_MSP_COMP_GPS,       3 },
    { FCP_MSP_ANALOG,         2 },
    { FCP_MSP_BOXIDS,         2 },
    { FCP_MSP_FC_VERSION,     1 },
    { FCP_MSP_FC_VARIANT,     1 },
};
#define N(t) ((int)(sizeof(t) / sizeof(t[0])))

void fcpoll_init(fcpoll_t *p, int fc_imu_hz, int fc_acc_hz, int ar) {
    memset(p, 0, sizeof(*p));
    if (fc_imu_hz > 100) fc_imu_hz = 100;
    if (fc_acc_hz > 100) fc_acc_hz = 100;
    if (!ar) fc_acc_hz = 0;
    const row_t *rows;
    int n;
    if (fc_imu_hz > 0) { rows = ar ? rows_fc_imu_ar : rows_fc_imu; n = ar ? N(rows_fc_imu_ar) : N(rows_fc_imu); }
    else { rows = ar ? rows_cam_imu_ar : rows_cam_imu; n = ar ? N(rows_cam_imu_ar) : N(rows_cam_imu); }
    for (int i = 0; i < n; i++) {
        fcpoll_row_t r = rows[i];
        if (r.cmd == FCP_MSP_RAW_IMU) r.per_sec = (uint8_t)(fc_imu_hz > 0 ? fc_imu_hz : fc_acc_hz);
        if (!r.per_sec) continue;   // (the camera's table without the flight controller's IMU)
        p->rows[p->n++] = r;
        p->slots += r.per_sec;
    }
}

int fcpoll_slots(const fcpoll_t *p) { return p->slots; }
int fcpoll_slot_us(const fcpoll_t *p) { return 1000000 / p->slots; }

// Each slot every row earns its rate in credit; the one with the most is asked and
// pays a whole second's worth of slots. Rates that sum to the slots in a second keep
// every credit bounded, and a row asked n times a second is asked every 1/n.
uint8_t fcpoll_next(fcpoll_t *p) {
    int best = 0;
    for (int i = 0; i < p->n; i++) {
        p->credit[i] += p->rows[i].per_sec;
        if (p->credit[i] > p->credit[best]) best = i;
    }
    p->credit[best] -= p->slots;
    return p->rows[best].cmd;
}
