// Which air unit this is. The Lites and the Nexus X5 run the same stock firmware,
// which tells them apart in its board script (fpv_run_by_type.sh) by a voltage on LSADC
// channel 1: 0.75-1.05 V is board type 472, the Lite+, 1.5-1.8 V is 482, the
// Lite, 1.8-2.0 V is 4722, the Nexus X5 (stock 18.21.17's product name for
// it, "Ascent_Nexus_X5"; flag files can force a type). The script writes the
// result to /usrdata/fpv/fpv_board_type and hands it on, and air/start.sh
// passes it to kestrel-air as KA_BOARD_TYPE.
//
// Where the stock air app treats the Lite+ (its project number 7, the Lite's
// is 4) and the Nexus X5 (10) differently, and kestrel-air does the same:
//  - the project number in the camera settings sent to the ground
//    (ground/reports.c);
//  - four TX power offsets, two groups of two paths, instead of two, on both
//    (radio/radio.c);
//  - a front-end module (FEM) set to low power at start on both, and on the
//    Lite+ only switched to high power above 23 dBm (radio/power.c): stock
//    18.21.17's fpv_bb_set_local_power does that for project 7 alone;
//  - microphone audio to the ground on cmd 0x2b (audio/audio.c) on the Lite+;
//    the Lite has no microphone and ignores the command.
// The GT Pro 4W (board type 4861, stock's project 5, its own firmware 17.5.16)
// has a 4 W amplifier behind the radio chip, two antennas, its own power
// levels (radio/power_levels.h), no power offsets, its supply on the SoC's
// ADC and a PS5280 camera (camera/pipeline.c).
// Not done: the Nexus X5 also sends audio, which kestrel-air does not.
// The radio chip firmware and config (bb_demo_sky_cx472.img with
// bb_config_sky_cx472*.json on the Lite+, bb_config_sky_cx4722.json on the
// Nexus X5: both TX paths, STBC) are picked by air/start.sh.
#include "unit/model.h"

#include "app/settings.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// cam_imu: an IMU on the camera head (the Lite's ICM-40609-D, on SPI0 through the camera
// cable). The Lite+'s camera head has a microphone in its place and no IMU anywhere
// (checked on the board and on every SPI and I2C bus, 2026-10-07). The Nexus X5's is
// unknown; stock sends audio from it as from the Lite+, so it is taken as the Lite+'s:
// IMU data from the flight controller.
static const struct { int board_type, prj, cam_imu; const char *name; } models[] = {
    { 482, 4, 1, "Ascent Lite" },
    { 472, 7, 0, "Ascent Lite+" },
    { 4722, 10, 0, "Ascent Nexus X5" },
    { 4861, 5, 0, "Ascent GT Pro 4W" },
};
static int cur;

#ifdef KA_PLATFORM_AR9311
// The Draco air unit is told apart from the P1 Air by its device tree: both
// run the stock AR9311 radio image family, but the Draco's compatible is
// hglrc,draco-pro-air and its stock power config tops out at 28 dBm (the air
// unit's pwr_range is [25, 28]), so it gets its own name, bind-button and
// LED names.
static int draco_air;

static void draco_air_detect(void) {
    char buf[128];
    FILE *f = fopen("/proc/device-tree/compatible", "r");
    if (!f) return;
    size_t n = fread(buf, 1, sizeof buf - 1, f);
    buf[n] = 0;
    fclose(f);
    draco_air = strstr(buf, "hglrc,draco-pro-air") != NULL;
}
#endif

int model_init(const char *board_type_file) {
#ifdef KA_PLATFORM_AR9311
    (void)board_type_file;
    draco_air_detect();
    puts(draco_air ? "model: HGLRC Draco A2 Pro Air (AR9311)"
                   : "model: BETAFPV P1 Air (AR9311)");
    return 0;
#endif
    int bt = env_int("KA_BOARD_TYPE", 0);
    const char *from = "KA_BOARD_TYPE";
    if (!bt) {
        FILE *f = fopen(board_type_file, "r");
        if (f) {
            if (fscanf(f, "%d", &bt) != 1) bt = 0;
            fclose(f);
        }
        from = board_type_file;
    }
    if (!bt) {
        printf("model: no board type (KA_BOARD_TYPE, %s): taken as a Lite\n", board_type_file);
        cur = 0;
        return 0;
    }
    for (unsigned i = 0; i < sizeof(models) / sizeof(models[0]); i++)
        if (models[i].board_type == bt) {
            cur = (int)i;
            printf("model: %s (board type %d, from %s)\n", models[i].name, bt, from);
            return 0;
        }
    printf("model: board type %d (from %s) is not a Lite, Lite+, Nexus X5 or GT Pro 4W\n", bt, from);
    return -1;
}

#ifdef KA_PLATFORM_AR9311
// Zero denotes an unassigned stock protocol ID, not a HiSilicon board. The
// Draco says 7 (a Lite+) in its camera settings' TLV 0x11 anyway: a ground's
// TX power menu is keyed on this number, and 0 offers no rows at all (its
// refit bails before counting the levels). 7 with the info's pwr400=1 picks
// the ground's fullest list, which is exactly the one power_levels.h takes;
// a ground that knows the Draco's model= string overrides it with its own.
int model_radio_defaults(void) { return 0; }
int model_board_type(void) { return 0; }
int model_prj(void) { return draco_air ? 7 : 0; }
int model_lite_plus(void) { return 0; }
int model_two_paths(void) { return 0; }
int model_gt_pro(void) { return 0; }
int model_switches_path_b(void) { return 1; }
// Stock P1's radio config: pwr_range [5, 23], starting at 23 (200 mW); its
// calibration rows stop changing above 26. The Draco air's stock config
// ranges [25, 28], closeloop, so its top is 28.
int model_max_dbm(void) { return draco_air ? 28 : 23; }
int model_cam_imu(void) { return 0; }
const char *model_name(void) {
    return draco_air ? "HGLRC Draco A2 Pro Air" : "BETAFPV P1 Air";
}
const char *model_bind_input(void) {
    return draco_air ? "draco-air-bind" : "p1-air-bind";
}
const char *model_led_path(int red) {
    if (draco_air) {
        return red ? "/sys/class/leds/draco-air:status-0/brightness"
                   : "/sys/class/leds/draco-air:status-1/brightness";
    }
    return red ? "/sys/class/leds/p1-air:status-0/brightness"
               : "/sys/class/leds/p1-air:status-1/brightness";
}
#else
int model_radio_defaults(void) { return 1; }
int model_board_type(void) { return models[cur].board_type; }
int model_prj(void) { return models[cur].prj; }
int model_lite_plus(void) { return models[cur].board_type == 472; }
int model_two_paths(void) { return models[cur].board_type == 472 || models[cur].board_type == 4722; }
int model_gt_pro(void) { return models[cur].board_type == 4861; }
// The Nexus X5 has one antenna, and stock 18.21.17 never switches path B on
// it (its standby thread does so by the RF board's type alone, which the Nexus
// is not given): off, the unit may be left without its antenna.
int model_switches_path_b(void) { return models[cur].board_type != 4722; }
// The Lite has no high-power front end: 100 mW is its top, as stock offers.
// The Nexus X5 gets stock's 500 mW (26 dBm) from its two paths, its FEM low.
// The GT Pro's 34 is stock's 5000 mW.
int model_max_dbm(void) { return model_gt_pro() ? 34 : model_two_paths() ? 26 : 19; }
int model_cam_imu(void) { return models[cur].cam_imu; }
const char *model_name(void) { return models[cur].name; }

#endif
