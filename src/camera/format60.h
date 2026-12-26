// The live view's modes on a 60 fps sensor (the GT Pro 4W's PS5280: 1080p at
// 50 and 60, nothing faster): 1080p and 720p, the whole picture, at 50 or 60.
// Whatever else a goggle asks for becomes the nearest of those.
#ifndef FORMAT60_H
#define FORMAT60_H

#define FORMAT60_MODES "1920x1080@60,1280x720@60,1920x1080@50,1280x720@50"

static inline int format60_fps(int fps) { return fps == 50 ? 50 : 60; }

static inline void format60(int *w, int *h, int *fps) {
    if (!(*w == 1280 && *h == 720)) { *w = 1920; *h = 1080; }
    *fps = format60_fps(*fps);
}

#endif
