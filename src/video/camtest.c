// The camera test (KA_CAMTEST): the camera and the encoder with no radio, a few
// seconds of video to a file, then kestrel-air ends. The app runs it only when
// the radio did not start, and nothing of the video path to the radio runs.
#include "video/camtest.h"
#include "video/internal.h"
#include "app/settings.h"
#include "common/clock.h"

#include <fcntl.h>
#include <stdio.h>
#include <unistd.h>

#define KBPS     10000
#define SECONDS  5
#define SETTLE_S 2                    // exposure and white balance first
#define MAX_BYTES (12u << 20)         // the file is in RAM on some units

static uint8_t buf[0x80000];

int camtest_run(const char *path, const volatile int *keep_running) {
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) { perror("camera test: the file"); return 1; }
    for (int i = 0; i < SETTLE_S * 10 && *keep_running; i++) usleep(100000);
    if (venc_create(KBPS)) {
        fprintf(stderr, "camera test: the encoder did not start\n");
        close(fd);
        return 1;
    }
    venc_start();
    const uint64_t t0 = mono_us();
    uint64_t first = 0, last = 0;
    uint32_t bytes = 0;
    int pictures = 0, bad = 0;
    while (*keep_running && mono_us() - t0 < SECONDS * 1000000ull && bytes < MAX_BYTES) {
        vframe f = {0};
        int r = stream_get(buf, sizeof(buf), &f, 50);
        if (r < 0) { bad++; usleep(5000); }
        if (r < 1) continue;
        if (write(fd, buf, f.len) != (ssize_t)f.len) {
            perror("camera test: the file");
            bad++;
            break;
        }
        bytes += f.len;
        if (f.type != 3 && f.frame_end) {
            if (!pictures++) first = f.pts;
            last = f.pts;
        }
    }
    venc_stop_destroy();
    close(fd);
    const double s = pictures > 1 ? (double)(last - first) / 1e6 : 0;
    printf("camera test: %d pictures of %dx%d, %.2f fps, %u bytes, %d errors, in %s\n",
           pictures, width, height, s > 0 ? (pictures - 1) / s : 0, bytes, bad, path);
    return pictures < 2 || bad;
}
