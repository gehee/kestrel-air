#include "ground/fov.h"
#include "camera/pipeline.h"
#include "camera/format60.h"
#include "check.h"
#include <stdio.h>
#include <string.h>

// The camera as each backend has it (camera_mode_fov): a P1 Air (AR9311, its
// 720p60 the whole picture scaled, 720p90/100 the centre 1280 columns) or an
// Ascent with an OS02K10 (864p windows).
static int ascent, has120, has144, has1080p120, has50;
int camera_has_864p120(void) { return has120; }
int camera_has_864p144(void) { return has144; }
int camera_has_1080p120(void) { return has1080p120; }
int camera_has_50fps(void) { return has50; }
int camera_mode_fov(int w, int h, int fps) {
    if (!ascent) return w == 1920 && h == 1080 ? 100 : w == 1280 && h == 720 ? (fps <= 60 ? 100 : 67) : 0;
    if (w == 1536 && h == 864) return ((fps >= 144 ? 1536 : 1856) * 100 + 960) / 1920;
    if (w == KA_1080P120_W && h == KA_1080P120_H) return 97;
    if (w * 3 == h * 4) return 73;
    return (w == 1920 && h == 1080) || (w == 1280 && h == 720) ? 100 : 0;
}

void test_fov(void) {
    char b[512];
    // The P1 Air: its list, each mode's share of the sensor's width.
    CHECK(fov_list(b, sizeof(b), "1920x1080@60,1280x720@60,1280x720@90,1280x720@120") > 0);
    CHECK(!strcmp(b, "1920x1080@60:100,1280x720@60:100,1280x720@90:67,1280x720@120:67"));
    // What is not a mode, or a mode the camera does not know, is left out.
    CHECK(fov_list(b, sizeof(b), "junk,,2560x1440@30,1920x1080@60") > 0 && !strcmp(b, "1920x1080@60:100"));
    CHECK(fov_list(b, sizeof(b), "") == 0 && !b[0]);
    CHECK(fov_list(b, sizeof(b), NULL) == 0 && !b[0]);
    // Too small a buffer: whole entries only.
    CHECK(fov_list(b, 20, "1920x1080@60,1280x720@90") == 16 && !strcmp(b, "1920x1080@60:100"));
    // An Ascent (no modes=): the stock four and its 864p ones.
    ascent = 1;
    CHECK(!strcmp(fov_default_modes(), "1280x720@60,1280x720@120,1920x1080@60,1920x1080@120"));
    has120 = has144 = 1;
    CHECK(fov_list(b, sizeof(b), fov_default_modes()) > 0);
    CHECK(!strcmp(b, "1280x720@60:100,1280x720@120:100,1920x1080@60:100,1920x1080@120:100,"
                     "1536x864@120:97,1536x864@144:80"));
    // The Lite+: 1080p120 too, and its 4:3 ones added after them
    // (ground/reports.c): the whole list fits the info's buffer.
    has1080p120 = 1;
    char all[448];
    snprintf(all, sizeof(all), "%s,1408x1056@100,1408x1056@120,1152x864@120,960x720@120", fov_default_modes());
    CHECK(fov_list(b, sizeof(b) - 5, all) > 0);
    CHECK(!strcmp(b, "1280x720@60:100,1280x720@120:100,1920x1080@60:100,1920x1080@120:100,"
                     "1536x864@120:97,1536x864@144:80,1856x1044@120:97,"
                     "1408x1056@100:73,1408x1056@120:73,1152x864@120:73,960x720@120:73"));
    // And 50 fps: the longest list there is, and it fits.
    has50 = 1;
    snprintf(all, sizeof(all), "%s,1408x1056@100,1408x1056@120,1152x864@120,960x720@120,"
             "1408x1056@60,960x720@60,1408x1056@50,960x720@50", fov_default_modes());
    CHECK(fov_list(b, sizeof(b) - 5, all) > 0);
    CHECK(!strcmp(b, "1280x720@60:100,1280x720@120:100,1920x1080@60:100,1920x1080@120:100,"
                     "1536x864@120:97,1536x864@144:80,1856x1044@120:97,"
                     "1280x720@50:100,1920x1080@50:100,"
                     "1408x1056@100:73,1408x1056@120:73,1152x864@120:73,960x720@120:73,"
                     "1408x1056@60:73,960x720@60:73,1408x1056@50:73,960x720@50:73"));
    // A CV2004 (Lite): no 1080p120.
    has144 = has1080p120 = 0;
    CHECK(!strcmp(fov_default_modes(), "1280x720@60,1280x720@120,1920x1080@60,1920x1080@120,"
                                       "1536x864@120,1280x720@50,1920x1080@50"));
    ascent = has120 = has50 = 0;

    // A 60 fps sensor (the GT Pro 4W): whatever is asked, a mode it has.
    static const int ask[][6] = { { 1920, 1080, 120, 1920, 1080, 60 }, { 1280, 720, 120, 1280, 720, 60 },
        { 1536, 864, 144, 1920, 1080, 60 }, { 2560, 1440, 30, 1920, 1080, 60 }, { 1920, 1080, 50, 1920, 1080, 50 },
        { 0, 0, 0, 1920, 1080, 60 } };
    for (unsigned i = 0; i < sizeof(ask) / sizeof(ask[0]); i++) {
        int w = ask[i][0], h = ask[i][1], f = ask[i][2];
        format60(&w, &h, &f);
        CHECK(w == ask[i][3] && h == ask[i][4] && f == ask[i][5]);
        CHECK(format60_fps(f) == f);
    }
}
