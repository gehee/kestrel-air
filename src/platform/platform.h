// Board/SoC operations that must never cross hardware backends.
#pragma once
void platform_sensor_boot(void);
void platform_sensor_clock(int mhz); // HiSilicon only: 24 or 27
void platform_record_init(void);
void platform_format(int *w, int *h, int *fps);
int platform_fixed_format(void); // 1: platform_format gives one mode, whatever was asked
// The live view's requests it runs (SET_CHN_RES, as a goggle sends them), "WxH@fps"
// comma-separated, for its info's modes=: where it runs other than the stock
// four (720p and 1080p at 60 and 120) and the 864p ones its features say. NULL
// there: a goggle offers those.
const char *platform_modes(void);
int platform_sensor_fps(int fps);
const char *platform_fc_device(void);
int platform_cpu_temp_x100(void); // INT_MIN when unavailable
int platform_hw_ver_mv(void);    // -1 when unavailable
int platform_supply_mv(void);    // the board's own supply reading, -1 when it has none (radio_batt_mv)
void platform_radio_supply_off(void); // the radio board's supply off, where the board switches it (GT Pro 4W)
int platform_key_open(void);
int platform_key_read(int fd, char *value); // logical 0 pressed, 1 released
int platform_key_upgrade(void); // legacy long-hold upgrade action supported
void platform_led_set(int red, int on);

// Heat protection (app/thermal.h): the camera switched off - its drivers, and
// with them the sensor and its clocks - with nothing of it open (no encoder,
// the AE and AWB services paused). The next camera_pipeline_create brings it
// back. 0 from platform_camera_can_power_off where the board cannot.
int platform_camera_can_power_off(void);
int platform_camera_power_off(void); // 0 done

int platform_radio_board_controls(void); // Verified project GPIO/ADC commands
int platform_frameclock(void); // the radio clock off the radio's frame (radio/frameclock.c), whatever KA_LATINFO says
