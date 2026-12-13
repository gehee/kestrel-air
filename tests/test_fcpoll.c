#include <string.h>

#include "check.h"
#include "unit/fcpoll.h"

// Ten seconds of slots, counted: how often each command is asked, and its longest gap.
static int run(fcpoll_t *p, int count[256], int gap_max[256]) {
    int last[256];
    memset(last, -1, sizeof(last));
    memset(count, 0, 256 * sizeof(int));
    memset(gap_max, 0, 256 * sizeof(int));
    const int slots = 10 * fcpoll_slots(p);
    for (int slot = 0; slot < slots; slot++) {
        uint8_t c = fcpoll_next(p);
        count[c]++;
        if (last[c] >= 0 && slot - last[c] > gap_max[c]) gap_max[c] = slot - last[c];
        last[c] = slot;
    }
    return slots;
}

static void fc_imu_table(void) {
    fcpoll_t p;
    int count[256], gap_max[256];
    // Without a camera IMU, by default: the FC's 50 a second and 40 others - 90 requests
    // a second, one every 11.1 ms - and the IMU evenly (never more than 2 slots, 22 ms,
    // apart).
    fcpoll_init(&p, FCPOLL_FC_IMU_HZ, FCPOLL_FC_ACC_HZ, 0);
    CHECK(FCPOLL_FC_IMU_HZ == 50 && fcpoll_slots(&p) == 80 && fcpoll_slot_us(&p) == 12500);
    int slots = run(&p, count, gap_max);
    CHECK(count[FCP_MSP_RAW_IMU] == 500);
    CHECK(gap_max[FCP_MSP_RAW_IMU] <= 2);
    CHECK(count[FCP_MSP_STATUS] == 100 && count[FCP_MSP_BATTERY_STATE] == 40);
    CHECK(count[FCP_MSP_FC_VERSION] == 10 && count[FCP_MSP_FC_VARIANT] == 10);
    CHECK(gap_max[FCP_MSP_STATUS] <= 11);           // 10 a second: 122 ms at most
    CHECK(count[FCP_MSP_ATTITUDE] == 0 && count[FCP_MSP_RAW_GPS] == 30);
    int total = 0;
    for (int i = 0; i < 256; i++) total += count[i];
    CHECK(total == slots);
    // Racing the AR gates: attitude 5 a second and GPS 8 as well - 90 requests a second.
    fcpoll_init(&p, FCPOLL_FC_IMU_HZ, FCPOLL_FC_ACC_HZ, 1);
    CHECK(fcpoll_slots(&p) == 90 && fcpoll_slot_us(&p) == 11111);
    run(&p, count, gap_max);
    CHECK(count[FCP_MSP_RAW_IMU] == 500 && count[FCP_MSP_ATTITUDE] == 50 && count[FCP_MSP_RAW_GPS] == 80);
    // --fc-imu-hz 20: 60 requests a second, the IMU never more than 4 slots (67 ms) apart.
    fcpoll_init(&p, 20, 0, 0);
    CHECK(fcpoll_slots(&p) == 50 && fcpoll_slot_us(&p) == 20000);
    run(&p, count, gap_max);
    CHECK(count[FCP_MSP_RAW_IMU] == 200 && gap_max[FCP_MSP_RAW_IMU] <= 4);
    CHECK(count[FCP_MSP_STATUS] == 100);
    // Capped at 100 a second.
    fcpoll_init(&p, 250, 0, 0);
    CHECK(fcpoll_slots(&p) == 130);
}

// With the camera's IMU, the flight controller's as well (the AR gates' accelerometer):
// 50 a second on top of the 99 others, evenly (never more than 4 slots, 27 ms, apart).
static void cam_and_fc_acc(void) {
    fcpoll_t p;
    int count[256], gap_max[256];
    // Not racing: the flight controller's IMU is not asked for, whatever --fc-acc-hz says.
    fcpoll_init(&p, 0, FCPOLL_FC_ACC_HZ, 0);
    CHECK(fcpoll_slots(&p) == FCPOLL_SLOTS_PER_SEC);
    fcpoll_init(&p, 0, FCPOLL_FC_ACC_HZ, 1);
    CHECK(FCPOLL_FC_ACC_HZ == 50 && fcpoll_slots(&p) == FCPOLL_SLOTS_PER_SEC_AR + 50);
    run(&p, count, gap_max);
    CHECK(count[FCP_MSP_RAW_IMU] == 500 && gap_max[FCP_MSP_RAW_IMU] <= 4);
    CHECK(count[FCP_MSP_RAW_GPS] == 200 && count[FCP_MSP_ATTITUDE] == 200 && count[FCP_MSP_ALTITUDE] == 200);
    CHECK(count[FCP_MSP_STATUS] == 140 && gap_max[FCP_MSP_RAW_GPS] <= 9);   // 20 a second: 60 ms at most
    fcpoll_init(&p, 0, 250, 1);   // capped at 100
    CHECK(fcpoll_slots(&p) == FCPOLL_SLOTS_PER_SEC_AR + 100);
}

void test_fcpoll(void) {
    fc_imu_table();
    cam_and_fc_acc();
    fcpoll_t p;
    // Not racing: the rates stock-like grounds have always had.
    {
        int count[256], gap_max[256];
        fcpoll_init(&p, 0, 0, 0);
        CHECK(fcpoll_slots(&p) == FCPOLL_SLOTS_PER_SEC);
        run(&p, count, gap_max);
        CHECK(count[FCP_MSP_STATUS] == 140 && count[FCP_MSP_RAW_GPS] == 50 && count[FCP_MSP_ALTITUDE] == 60);
        CHECK(count[FCP_MSP_ATTITUDE] == 0 && count[FCP_MSP_RAW_IMU] == 0);
    }
    // Racing the AR gates.
    fcpoll_init(&p, 0, 0, 1);
    CHECK(fcpoll_slots(&p) == FCPOLL_SLOTS_PER_SEC_AR);
    int count[256] = { 0 }, last[256], gap_max[256] = { 0 };
    memset(last, -1, sizeof(last));
    // Ten seconds of slots.
    for (int slot = 0; slot < 10 * FCPOLL_SLOTS_PER_SEC_AR; slot++) {
        uint8_t c = fcpoll_next(&p);
        count[c]++;
        if (last[c] >= 0 && slot - last[c] > gap_max[c]) gap_max[c] = slot - last[c];
        last[c] = slot;
    }
    // Each as often as its row says, over ten seconds.
    CHECK(count[FCP_MSP_STATUS] == 140);
    CHECK(count[FCP_MSP_BATTERY_STATE] == 60 && count[FCP_MSP_ALTITUDE] == 200);
    CHECK(count[FCP_MSP_RAW_GPS] == 200 && count[FCP_MSP_COMP_GPS] == 50);
    CHECK(count[FCP_MSP_ANALOG] == 40 && count[FCP_MSP_BOXIDS] == 40);
    CHECK(count[FCP_MSP_FC_VERSION] == 30 && count[FCP_MSP_FC_VARIANT] == 30);
    CHECK(count[FCP_MSP_ATTITUDE] == 200);          // the AR gates' level and north
    CHECK(gap_max[FCP_MSP_RAW_GPS] <= 6);           // 20 a second: 61 ms at most
    CHECK(count[FCP_MSP_RAW_IMU] == 0);             // nor the FC's IMU: the camera has one
    // Spread: status (14 a second) is never more than 11 slots (111 ms) apart, battery (6
    // a second, every 167 ms on average) not more than 21 (212 ms).
    CHECK(gap_max[FCP_MSP_STATUS] <= 11);
    CHECK(gap_max[FCP_MSP_BATTERY_STATE] <= 21);
    // Nothing else is ever asked.
    int total = 0;
    for (int i = 0; i < 256; i++) total += count[i];
    CHECK(total == 10 * FCPOLL_SLOTS_PER_SEC_AR);
}
