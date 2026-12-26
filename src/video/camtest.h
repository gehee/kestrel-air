// The camera test: a few seconds of video to a file, without a radio.
#pragma once

int camtest_run(const char *path, const volatile int *keep_running);   // 0: pictures came
