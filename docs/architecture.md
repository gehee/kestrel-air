# kestrel-air: how it is put together

kestrel-air runs the Caddx Ascent Lite and Lite+ air units in place of the stock air app: the
camera, the H.265 encoder, the AR8030 radio (through ar_libre) and the
messages with the ground. What it does the stock way was reverse-engineered
from the stock app; what is ours is said where it is done.

## Modules

| Folder | What it does | Talks to |
|---|---|---|
| `protocol/kestrel_air.h` | The wire format the ground reads: the packet around each slice, header bytes, feature bits, our commands | video, ground; a ground takes this file as it is |
| `src/app/` | Start-up (`app_run`), the stock settings file (`config.c`), the `KA_*` environment settings (`settings.c`), the flags the threads share (`state.h`) | everything |
| `src/camera/` | The Hi3516CV610 pipeline: MIPI, VI, ISP with the sensor's driver (libsns_*.so), VPSS (`pipeline.c`); the image settings and the tuning bin (`image.c`); the camera's frames held on a grid the ground gives - its screen's refreshes, `KA_CMD_CAM_LOCK` (`camlock.c`, its arithmetic in `camlock_step.h`) | video (VPSS -> encoder), radio (the link is up) |
| `src/video/` | The encoder channel and its tuning (`encoder.c`), the packet around each slice and the sender (`video.c`), the local packet ring (`ring.c`), `--bb-verbose` timing (`stats.c`) | camera, radio, imu |
| `src/radio/` | ar_libre's client (`client.c`); bursts that send again what the radio refuses (`burst.c`); the radio set up and run as stock does: requests, events, timers, link state (`radio.c`), channels, pairing, bandwidth, transmit power and standby, the chip's ADC | video, ground, board |
| `src/ground/` | Messages with the ground on radio port 2: the frame (`frame.c`, no I/O), the ground's commands, the air's reports | radio, camera, video, app |
| `src/unit/` | The board: Lite, Lite+ or GT Pro 4W (`model.c`), pairing key, LEDs, debug commands (`board.c`); the flight controller over MSP (`fc.c`) | radio, ground |
| `src/audio/` | Lite+ microphone capture (kernel AI ioctls, as stock), software G.726LE 24 kbit/s encode; to a kestrel-gnd in the video, as SEI after each picture (`sei.c`, `KA_CMD_AUDIO`), to a stock ground as fmt 3 packets (cmd 0x2b); off until the ground asks, no-op on the Lite and AR9311 | ground, unit, video |
| `src/imu/` | The ICM-40609-D, sampled at 1 kHz, its samples carried as SEI after each picture | video |
| `src/common/` | Clocks, CRC-32C and CRC-8, a small JSON tree | everything |

Inside a module, what its files share is in its `internal.h`; other modules
use only the module's own header.

## Data flow

```
sensor -> VI -> ISP -> VPSS -> encoder --(slices)--> read thread --> ring --> send thread --> radio port 3 --> ground
                                    ^                     |                         |
                     rate, keyframes, pause         IMU SEI appended         MCS, backlog, link
                                    |                                               |
ground --> radio port 2 --> ground rx thread --> commands --> camera / video / radio settings
air reports <-- tick thread (version, settings, telemetry, channels) <-- radio, image, board
microphone (Lite+) --> audio capture/encode thread --> SEI after each picture, in the video (only on KA_CMD_AUDIO)
                                                   \-> fmt 3 packets --> ground port 2 (only on cmd 0x2b)
```

## Threads

| Thread | Where | Job |
|---|---|---|
| main | `app/app.c` | Start everything, wait for a signal, then stop the video and the camera; once a second, heat protection (`app/thermal.h`, below) |
| ISP | `camera/pipeline.c` | `ss_mpi_isp_run`: the ISP's own loop |
| image | `camera/image.c` | Every 100 ms: the tuning bin for the gain level, with hysteresis |
| camlock | `camera/camlock.c` | Started by the first `KA_CMD_CAM_LOCK`. Every 20 ms: the captures' place on the ground's grid into the sensor's frame rate, at most ten writes a second |
| read | `video/video.c` | Take each slice from the encoder, build its packet, put it in the ring; the encoder's life (create, recreate, stop) |
| send | `video/video.c` | Write the ring to radio port 3, one packet at a time, pacing on the radio's backlog |
| drop | `video/video.c` | Pause the encoder's input while its output or the send path is backed up |
| socket readers | `radio/client.c` | One per radio socket: incoming data to its callback |
| bus watchdog | `radio/client.c` | A wedged radio bus: exit with status 2, which the wrapper answers with a reboot |
| events | `radio/radio.c` | The radio's events, in order, as stock handles them |
| timer | `radio/radio.c` | Every 100 ms: the delayed link-down, retransmission pressure, bandwidth (`r_bw_tick`) |
| standby | `radio/power.c` | Transmit power: low power (and the sensor too) while not flying with the ground's standby mode on, the ground's level otherwise |
| ADC | `radio/adc.c` | Every 500 ms: battery voltage, SoC temperature |
| ground rx | `ground/ground.c` | Frames from the ground: acknowledge, then the command |
| tick | `ground/reports.c` | The periodic reports to the ground |
| apply | `ground/commands.c` | One per INIT_CFG that changes something: apply it off the rx thread |
| key, LED, debug | `unit/board.c` | The pairing key, the LED state machine (100 ms), debug commands on UDP 4486 |
| fc rx, fc poll, fc forward | `unit/fc.c` | MSP from the flight controller, polled on the schedule in `unit/fcpoll.c` (the sticks only while disarmed), forwarding responses to the ground |
| audio | `audio/audio.c` | Started by `KA_CMD_AUDIO` or cmd 0x2b on the Lite+: capture and encode, the blocks handed to the video thread for each picture's SEI, or sent as fmt 3 packets, until disabled |
| IMU | `imu/imu.c` | The IMU's FIFO at 1 kHz |

What several threads read and write is either in `app/state.h` (C11 atomics)
or behind a mutex in the module that owns it.

## Heat protection

For a craft that is not armed - crashed somewhere hard to reach, or left
powered on the bench - kestrel-air switches off what heats the unit, one stage
at a time, each back on 8 C below its threshold (`app/thermal.h`):

| SoC temperature | Not armed | Armed |
| --- | --- | --- |
| `sys_thermal_c` (95 C) | The radio's low-power level (`radio/power.c`) | TX power capped at `sys_thermal_cap_dbm` (20 dBm) |
| `sys_thermal_camera_c` (95 C) | The camera off: no video; the link, the ground's messages and the flight controller stay | - |
| `sys_thermal_radio_c` (100 C) | The radio off as well: kestrel-air exits, and the launcher holds the radio off until the SoC is cool | - |
| 110 C | Reboot (`radio/adc.c`) | Reboot |

A threshold of 0 turns that stage off. The ground learns that the camera is off
for heat from bit 3 (0x08) of byte 29 of the periodic report (`ground/reports.c`).

What a board switches off is its own, so another air unit joins by providing
it:

- The camera: the backend's `platform_camera_can_power_off` and
  `platform_camera_power_off` (`platform/platform.h`). The video thread has
  destroyed the encoder, and the AE and AWB services are paused, before it is
  called; the next `camera_pipeline_create` brings the camera back. The AR9311
  backend runs fpvOS's `ar9311-camera-unload` where the OS has it. The
  HiSilicon one (the Lite, the Lite+) takes its pipeline down in the process,
  as a new Video Mode does - its camera cannot start again in a new process
  without a reboot - so its VI, ISP, VPSS and encoder stop, not the sensor's
  supply. A backend that cannot returns 0, and the stage is skipped.
- The radio: the launcher. It sets `KA_THERMAL_HOLD` to a file; kestrel-air
  writes there the temperature, in C, below which it is to be started again,
  and exits with status 75 (`THERMAL_EXIT_RADIO`). The launcher then switches
  the radio off (for the AR8030: its reset held), keeps the 110 C reboot, and
  once the SoC is below that temperature switches the radio back on and starts
  kestrel-air again. Without `KA_THERMAL_HOLD` the stage is skipped. A
  launcher with no way of its own to read the SoC (the Lite's sensor is a
  register) waits with `kestrel-air --thermal-wait C`, which only reads it
  once a second, keeps the 110 C reboot and exits 0 below C (or after 120 s
  with no reading); and where the camera cannot start twice (the Lite), the
  launcher reboots then rather than start kestrel-air again.

## Tests

`make test` builds `tests/` with the host's compiler: the protocol header,
the ground frame, the checksums, JSON, the packet ring, the settings, heat
protection's decisions and the G.726 encoder's framing.
Everything that needs the SDK or the radio is checked on the unit.
