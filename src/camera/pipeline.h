#pragma once
#include <stdint.h>

// Camera backend selected by BACKEND at build time. Device wiring and module
// loading belong to the OS; only the HiSilicon backend links MPI libraries.

int  camera_pipeline_create(char sensor, short width, short height, char framerate, int slice_count);
void camera_pipeline_destroy(void);
void camera_system_deinit(void);
void camera_set_sensor_angle(int angle);      // before camera_pipeline_create
void camera_set_low_delay_lines(int lines);   // VPSS -> encoder, before camera_pipeline_create

// The image sensor found at the last camera_pipeline_create (the CV2004 before the first one).
const char *camera_sensor_name(void);         // "cv2004", "os02k10", "ps5280": also the tuning bins' names
int  camera_sensor_60fps(void);                // the PS5280: 50 and 60 fps, nothing faster (format60.h)
int  camera_sensor_type(void);                // the type the stock app reports to the ground
int  camera_sensor_angle_tuning(void);        // the tuning bins' names carry the orientation
// Ours: the sensor's output now (1920x1080, or 1536x864 at 120 fps), and
// whether the camera does 864p120 (its 1536x864 window at 120 fps).
void camera_capture_size(int *w, int *h);
int  camera_has_864p120(void);
int  camera_has_720p90(void);                 // ours: 720p at 90 fps (the P1's SC231AI rows), not 100
int  camera_has_720p100(void);                // ours: and at 100, on its faster clock (fpvOS 2026.12)
int  camera_has_scaled_720p(void);            // ours: 720p60 as the whole 1080p60 picture scaled down (fpvOS ar-cvisp output 3)
// Ours: the share of the sensor's width a mode's picture shows, percent
// (100: the whole width, scaled or not; less: a centred window or crop), as
// a goggle asks for the mode (720p100 at 120). 0 where not known.
int  camera_mode_fov(int w, int h, int fps);
int  camera_has_864p144(void);                // ours: and 864p144 (the OS02K10's 1536x864 window at 144 fps)
// Ours: 1080p120 - the OS02K10's 1856x1044 window at 120 fps, encoded as it is,
// where the encoder has its fast mode (video_has_fast_encode).
#define KA_1080P120_W 1856
#define KA_1080P120_H 1044
int  camera_has_1080p120(void);
// Ours: 1080p and 720p at 50 fps, the whole picture: every picture twice on a
// 100 Hz screen, held in step by the camera lock.
int  camera_has_50fps(void);
// Ours: the 4:3 modes the camera runs, the middle of its picture (aspect.h):
// "1408x1056@100,960x720@100". "" where it has none.
const char *camera_modes_4x3(void);
int  camera_sensor_probe(void);               // ours: find the sensor before the first pipeline
uint32_t camera_readout_us(void);             // ours: the sensor's readout of the picture's rows, us
// Ours, for the camera lock (camera/camlock.c): whether the running sensor's
// frame rate can be set at all, setting it (0: taken), and the most it may be
// asked for in the mode running now (0: not known - its mode's own rate then).
int   camera_rate_settable(void);
int   camera_set_frame_rate(float rate);
float camera_fastest_fps(void);
