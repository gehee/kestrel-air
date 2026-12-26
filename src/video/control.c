#include "video/internal.h"
#include "video/video.h"
#include "app/state.h"
#include <stdio.h>
#include <unistd.h>

static int send_cmd(int enable) {
    // No camera yet, so no read thread to take it (app.c starts the video with
    // the camera): a stop left here would be the first thing that thread sees.
    if (atomic_load(&shared.camera_failed)) return 0;
    if (cmd_req) {
        printf("video: send %s, warning: request busy\n", enable ? "start" : "stop");
        return -1;
    }
    cmd_enable = enable;
    cmd_req = 1;
    for (int i = 0; i < 100 && cmd_req; i++) usleep(20000);
    if (cmd_req) printf("video: send %s, fail\n", enable ? "start" : "stop");
    return 0;
}

int video_send_start(void) { return send_cmd(1); }
int video_send_stop(void) { return send_cmd(0); }

// f: the rate asked for, encoded at most at the sensor's. The two differ
// where a request is kept as the goggle names it: the P1's 720p100 is
// 1280x720@120 on the wire and 100 from its sensor - the pictures' header
// says 100, the rate the ground's screen follows.
void video_set_format(int w, int h, int f, int sensor_fps) {
    width = w;
    height = h;
    fps = f < sensor_fps ? f : sensor_fps;
    src_fps = sensor_fps;
}

