// kestrel-air: the Caddx Ascent air unit's video application.
//
// It runs the unit as the stock air app does - camera, encoder, the AR8030
// radio and the ground's messages (src/*/) - with the radio reached through
// ar_libre's client library, with no radio daemon.
#include "video/video.h"
#include "camera/image.h"
#include "imu/imu.h"
#include "app/app.h"
#include "unit/fc.h"
#include "unit/model.h"
#include "app/thermal.h"
#include "platform/platform.h"

#include <limits.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>


static volatile sig_atomic_t keepRunning = 1;

static void usage(void) {
  printf(
    "\n\t\tkestrel-air %s\n"
    "\n"
    "  Usage:\n"
    "    kestrel-air [Arguments]\n"
    "\n"
    "    --tx-mode ar8030          - Accepted for older start scripts; the only mode\n"
    "    --bb-window N             - Above 1: each video packet's pieces written to the radio\n"
    "                                back to back, not each after the last one's reply\n"
    "                                (Default: 1, as stock)\n"
    "    --max-exposure-us US      - Cap the sensor exposure (Default: 0 = the tuning's)\n"
    "    --imu                     - IMU data for the ground, from where the board has it: the\n"
    "                                camera's IMU (Lite: ICM-40609-D on /dev/spidev0.0), its\n"
    "                                samples in the video as H.265 SEI messages; else the flight\n"
    "                                controller's (Lite+, P1: MSP_RAW_IMU)\n"
    "    --imu-dev PATH            - --imu on another spidev node\n"
    "    --fc-imu-hz N             - The flight controller's IMU, N times a second (1-100;\n"
    "                                Default: 50)\n"
    "    --bb-verbose              - Per-stage timing and radio events in the log\n"
    "    --thermal-wait C          - Only wait for the SoC to be below C (heat protection's\n"
    "                                radio stage, from the launcher), then exit 0; reboot at 110 C\n"
    "    --supply-mv               - Print the supply voltage, mV, and exit (GT Pro 4W; for the\n"
    "                                launcher: 6000 or less is no supply for its radio)\n"
    "    --help                    - This text\n"
    "\n"
    "  Picture size, frame rate and camera angle come from the unit's own\n"
    "  /factory/fpv_config.json, as with the stock app.\n"
    "\n", KA_VERSION);
}

// Heat protection's radio stage on a board whose launcher cannot read the SoC
// itself (app/thermal.h): the radio held off by the launcher meanwhile, no
// camera, no radio here - only the temperature, once a second.
static int thermal_wait(int resume_c) {
  int unread = 0, waited = 0;
  setvbuf(stdout, NULL, _IOLBF, 0);
  if (resume_c < 1 || resume_c * 100 >= THERMAL_REBOOT_X100) {
    fprintf(stderr, "kestrel-air: --thermal-wait %d: not a temperature to wait for\n", resume_c);
    return 2;
  }
  printf("kestrel-air: thermal wait: until the SoC is below %d C\n", resume_c);
  for (;;) {
    const int t = platform_cpu_temp_x100();
    switch (thermal_wait_step(t, resume_c, unread)) {
    case THERMAL_RESUME:
      if (t == INT_MIN) printf("kestrel-air: thermal wait: no reading for %d s: done\n", unread);
      else printf("kestrel-air: thermal wait: SoC at %d.%02d C after %d s: done\n", t / 100, t % 100, waited);
      return 0;
    case THERMAL_REBOOT:
      printf("kestrel-air: thermal wait: SoC at %d.%02d C: rebooting\n", t / 100, t % 100);
      if (system("reboot") != 0) { /* nothing more to do */ }
      sleep(10);
      break;
    case THERMAL_WAIT:
      break;
    }
    unread = t == INT_MIN ? unread + 1 : 0;
    sleep(1);
    waited++;
  }
}

static void on_signal(int sig) {
  (void)sig;
  keepRunning = 0;
}

int main(int argc, char *argv[]) {
  for (int i = 1; i < argc; i++) {
    const char *a = argv[i];
    const char *v = i + 1 < argc ? argv[i + 1] : NULL;
    int takes_value = !strcmp(a, "--tx-mode") ||
                      !strcmp(a, "--bb-window") || !strcmp(a, "--max-exposure-us") ||
                      !strcmp(a, "--imu-dev") || !strcmp(a, "--fc-imu-hz") ||
                      !strcmp(a, "--thermal-wait");

    if (takes_value && !v) {
      fprintf(stderr, "kestrel-air: %s needs a value\n", a);
      return 2;
    }
    if (!strcmp(a, "--tx-mode")) {
      if (strcmp(v, "ar8030")) {
        fprintf(stderr, "kestrel-air: --tx-mode %s: ar8030 is the only mode\n", v);
        return 2;
      }
    } else if (!strcmp(a, "--bb-window")) {
      int w = atoi(v);
      video_window = w < 1 ? 1 : w;
    } else if (!strcmp(a, "--max-exposure-us")) {
      image_max_exposure_us = (unsigned)atoi(v);
    } else if (!strcmp(a, "--imu")) {
      if (!imu_dev) imu_dev = "/dev/spidev0.0";
    } else if (!strcmp(a, "--imu-dev")) {
      imu_dev = v;
    } else if (!strcmp(a, "--fc-imu-hz")) {
      int hz = atoi(v);
      fc_imu_hz = hz < 1 ? 1 : hz > 100 ? 100 : hz;
    } else if (!strcmp(a, "--thermal-wait")) {
      return thermal_wait(atoi(v));
    } else if (!strcmp(a, "--supply-mv")) {
      if (model_init(BOARD_TYPE_FILE)) return 2;
      const int mv = platform_supply_mv();
      printf("supply_mv=%d\n", mv);
      return mv < 0;
    } else if (!strcmp(a, "--bb-verbose")) {
      video_verbose = 1;
    } else if (!strcmp(a, "--help") || !strcmp(a, "-h")) {
      usage();
      return 0;
    } else {
      fprintf(stderr, "kestrel-air: unknown argument %s\n", a);
      usage();
      return 2;
    }
    if (takes_value) i++;
  }

  signal(SIGINT, on_signal);
  signal(SIGTERM, on_signal);
  // A peer that goes away is an error to report, not a reason to die
  // mid-write.
  signal(SIGPIPE, SIG_IGN);
  setvbuf(stdout, NULL, _IOLBF, 0);

  return app_run(&keepRunning);
}
