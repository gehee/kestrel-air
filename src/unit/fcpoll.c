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
#define N(t) ((int)(sizeof(t) / sizeof(t[0])))

void fcpoll_init(fcpoll_t *p, int fc_imu_hz) {
    memset(p, 0, sizeof(*p));
    if (fc_imu_hz > 100) fc_imu_hz = 100;
    const row_t *rows = fc_imu_hz > 0 ? rows_fc_imu : rows_cam_imu;
    p->n = fc_imu_hz > 0 ? N(rows_fc_imu) : N(rows_cam_imu);
    for (int i = 0; i < p->n; i++) {
        p->rows[i] = rows[i];
        if (rows[i].cmd == FCP_MSP_RAW_IMU) p->rows[i].per_sec = (uint8_t)fc_imu_hz;
        p->slots += p->rows[i].per_sec;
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
