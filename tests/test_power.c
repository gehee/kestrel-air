#include "check.h"
#include "radio/power_levels.h"
#include "radio/supply.h"

// The levels a ground may ask for (command 0x22): stock's, and ours.
void test_power(void) {
    // Stock's lists, as stock sends them.
    CHECK(power_level_of(25) && power_level_of(25)->dbm == 13 && !power_level_of(25)->automatic);
    CHECK(power_level_of(100) && power_level_of(100)->dbm == 19);
    CHECK(power_level_of(101) && power_level_of(101)->dbm == 19 && power_level_of(101)->automatic);
    CHECK(power_level_of(200) && power_level_of(200)->dbm == 22);
    CHECK(power_level_of(500) && power_level_of(500)->dbm == 26 && !power_level_of(500)->automatic);
    CHECK(power_level_of(501) && power_level_of(501)->dbm == 26 && power_level_of(501)->automatic);

    // 316 mW is 24 dBm, and its AUTO has the same top.
    CHECK(power_level_of(316) && power_level_of(316)->dbm == 24 && !power_level_of(316)->automatic);
    CHECK(power_level_of(317) && power_level_of(317)->dbm == 24 && power_level_of(317)->automatic);
    // 400 mW is 25 dBm, between 316 and 500.
    CHECK(power_level_of(400) && power_level_of(400)->dbm == 25 && !power_level_of(400)->automatic);
    CHECK(power_level_of(401) && power_level_of(401)->dbm == 25 && power_level_of(401)->automatic);

    // Every AUTO value is its level + 1, with the level's dBm.
    for (int i = 0; i < POWER_LEVELS_N; i++) {
        const struct power_level *l = &power_levels[i];
        if (!l->automatic) continue;
        const struct power_level *fixed = power_level_of(l->p - 1);
        CHECK(fixed && !fixed->automatic && fixed->dbm == l->dbm);
    }

    // Levels rise with the value, and nothing is above 500 mW (26 dBm: the
    // amplifier distorts past it).
    for (int i = 0; i < POWER_LEVELS_N; i++) CHECK(power_levels[i].dbm <= 26);
    CHECK(power_level_of(630) == 0 && power_level_of(790) == 0);   // the removed TEST levels
    CHECK(power_level_of(0) == 0 && power_level_of(24) == 0);

    // The GT Pro 4W: stock's own table, whole.
    static const int gt[][2] = { { 25, 11 }, { 100, 17 }, { 200, 20 }, { 500, 24 }, { 700, 25 }, { 1000, 27 },
        { 2000, 30 }, { 3000, 32 }, { 4000, 33 }, { 5000, 34 }, { 101, 17 }, { 501, 24 }, { 1001, 27 },
        { 2001, 30 }, { 4001, 33 }, { 5001, 34 } };
    for (unsigned i = 0; i < sizeof(gt) / sizeof(gt[0]); i++)
        CHECK(power_level_gt(gt[i][0]) && power_level_gt(gt[i][0])->dbm == gt[i][1]);
    for (int i = 0; i < POWER_LEVELS_GT_N; i++) {
        const struct power_level *l = &power_levels_gt[i], *f = power_level_gt(l->p - 1);
        CHECK(l->dbm >= 11 && l->dbm <= 34);
        CHECK(!l->automatic || (f && !f->automatic && f->dbm == l->dbm));
        CHECK(i == 0 || l->automatic != power_levels_gt[i - 1].automatic ||
              (l->p > power_levels_gt[i - 1].p && l->dbm > power_levels_gt[i - 1].dbm));
    }
    // Every level a ground may already ask an Ascent for is there.
    for (int i = 0; i < POWER_LEVELS_N; i++) CHECK(power_level_gt(power_levels[i].p));

    // Its supply: stock's scale, and the cut-off at the fourth low reading.
    CHECK(supply_mv_from_adc(-1) == -1 && supply_mv_from_adc(0) == 500 && supply_mv_from_adc(704) == 10500);
    static const int even[LSADC_READS] = { 253, 253, 253, 253, 253 }, one0[LSADC_READS] = { 0, 253, 254, 253, 252 };
    CHECK(lsadc_middle(even) == 253 && lsadc_middle(one0) == 252);     // one read of 0 no longer shows
    int low = 0;
    for (int i = 0; i < 3; i++) CHECK(!supply_cut_step(5000, 0, &low));
    CHECK(!supply_cut_step(12000, 0, &low));            // one good reading: from the start
    for (int i = 0; i < 3; i++) CHECK(!supply_cut_step(6000, 0, &low));
    CHECK(!supply_cut_step(-1, 0, &low));               // no reading: neither way
    CHECK(supply_cut_step(6000, 0, &low));
    CHECK(!supply_cut_step(6000, 0, &low));             // once
    low = 0;
    for (int i = 0; i < 20; i++) CHECK(!supply_cut_step(3000, 1, &low));   // never flying
}
