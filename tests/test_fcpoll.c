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
    // Without a camera IMU, by default: the FC's 50 a second, the rest as they were - 80
    // requests a second, one every 12.5 ms - and the IMU evenly (never more than 2 slots,
    // 25 ms, apart).
    fcpoll_init(&p, FCPOLL_FC_IMU_HZ);
    CHECK(FCPOLL_FC_IMU_HZ == 50 && fcpoll_slots(&p) == 80 && fcpoll_slot_us(&p) == 12500);
    int slots = run(&p, count, gap_max);
    CHECK(count[FCP_MSP_RAW_IMU] == 500);
    CHECK(gap_max[FCP_MSP_RAW_IMU] <= 2);
    CHECK(count[FCP_MSP_STATUS] == 100 && count[FCP_MSP_BATTERY_STATE] == 40);
    CHECK(count[FCP_MSP_FC_VERSION] == 10 && count[FCP_MSP_FC_VARIANT] == 10);
    CHECK(gap_max[FCP_MSP_STATUS] <= 10);           // 10 a second: 125 ms at most
    CHECK(count[108] == 0);
    int total = 0;
    for (int i = 0; i < 256; i++) total += count[i];
    CHECK(total == slots);
    // --fc-imu-hz 20: as before, 50 requests a second, the IMU never more than 3 slots apart.
    fcpoll_init(&p, 20);
    CHECK(fcpoll_slots(&p) == 50 && fcpoll_slot_us(&p) == 20000);
    run(&p, count, gap_max);
    CHECK(count[FCP_MSP_RAW_IMU] == 200 && gap_max[FCP_MSP_RAW_IMU] <= 3);
    CHECK(count[FCP_MSP_STATUS] == 100);
    // Capped at 100 a second.
    fcpoll_init(&p, 250);
    CHECK(fcpoll_slots(&p) == 130);
}

void test_fcpoll(void) {
    fc_imu_table();
    fcpoll_t p;
    fcpoll_init(&p, 0);
    CHECK(fcpoll_slots(&p) == FCPOLL_SLOTS_PER_SEC);
    int count[256] = { 0 }, last[256], gap_max[256] = { 0 };
    memset(last, -1, sizeof(last));
    // Ten seconds of slots.
    for (int slot = 0; slot < 10 * FCPOLL_SLOTS_PER_SEC; slot++) {
        uint8_t c = fcpoll_next(&p);
        count[c]++;
        if (last[c] >= 0 && slot - last[c] > gap_max[c]) gap_max[c] = slot - last[c];
        last[c] = slot;
    }
    // Each as often as its row says, over ten seconds.
    CHECK(count[FCP_MSP_STATUS] == 140);
    CHECK(count[FCP_MSP_BATTERY_STATE] == 60 && count[FCP_MSP_ALTITUDE] == 60);
    CHECK(count[FCP_MSP_RAW_GPS] == 50 && count[FCP_MSP_COMP_GPS] == 50);
    CHECK(count[FCP_MSP_ANALOG] == 40 && count[FCP_MSP_BOXIDS] == 40);
    CHECK(count[FCP_MSP_FC_VERSION] == 30 && count[FCP_MSP_FC_VARIANT] == 30);
    CHECK(count[108] == 0);                         // attitude is not asked for
    CHECK(count[FCP_MSP_RAW_IMU] == 0);             // nor the FC's IMU: the camera has one
    // Spread: status (14 a second) is never more than 5 slots apart, battery (6, every 8.3 slots on average) not more than 12.
    CHECK(gap_max[FCP_MSP_STATUS] <= 5);
    CHECK(gap_max[FCP_MSP_BATTERY_STATE] <= 12);
    // Nothing else is ever asked.
    int total = 0;
    for (int i = 0; i < 256; i++) total += count[i];
    CHECK(total == 10 * FCPOLL_SLOTS_PER_SEC);
}
