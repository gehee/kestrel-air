// Which air unit this is: the Ascent Lite or the Ascent Lite+ (see model.c).
#pragma once

#define BOARD_TYPE_FILE "/usrdata/fpv/fpv_board_type"

int  model_init(const char *board_type_file);  // 0, or -1: a board kestrel-air does not run on
int  model_board_type(void);    // stock's board type: 482 (Lite) or 472 (Lite+)
int  model_prj(void);           // stock's project number for it: 4 or 7
int  model_lite_plus(void);     // the Lite+: four power offsets, a high-power FEM
int  model_max_dbm(void);       // the unit's top TX power: Lite 19, Lite+ 26, P1 Air 23, Draco Air 28
int  model_cam_imu(void);       // an IMU on the camera head: the Lite yes, the Lite+ no
const char *model_name(void);
const char *model_bind_input(void); // evdev name of the pair button, AR9311 boards only
const char *model_led_path(int red); // sysfs brightness path of the status LED, AR9311 boards only

int model_radio_defaults(void); // Legacy power-offset files and empty peer defaults
