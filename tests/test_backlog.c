#include "video/backlog.h"
#include "check.h"

void test_backlog(void) {
    const uint8_t more = KA_SLICE_MORE, last = 1 | KA_SLICE_LAST;
    // No sooner than 50 ms after the last time.
    CHECK(!backlog_ask(1049, 1000, last, 0));
    CHECK(backlog_ask(1050, 1000, last, 0));
    // Only after a picture's last slice (or a slice with neither flag).
    CHECK(!backlog_ask(1050, 1000, more, 0));
    CHECK(!backlog_ask(5000, 1000, more, 0));
    CHECK(backlog_ask(1050, 1000, 0, 0));
    // Not with slices waiting, until 200 ms have gone by.
    CHECK(!backlog_ask(1050, 1000, last, 1));
    CHECK(!backlog_ask(1200, 1000, last, 3));
    CHECK(backlog_ask(1201, 1000, last, 3));
    // The clock wraps.
    CHECK(backlog_ask(40, 0xfffffff0u, last, 0));       // 56 ms on
    CHECK(!backlog_ask(20, 0xfffffff8u, last, 0));

    // A sixtieth of a second at the target rate: 19447 kbps is 41486 bytes.
    CHECK(backlog_limit(19447, 8, 100) == 41486);
    CHECK(backlog_limit(19447, 0, 100) == 41486 * 16 / 10);
    CHECK(backlog_limit(19447, 8, 60) == 41486 * 15 / 10);
    CHECK(backlog_limit(19447, 0, 60) == 41486 * 16 / 10);   // the lowest MCS first

    // The bytes just written are in the answer: taken off, never under zero.
    CHECK(backlog_before(30000, 12345) == 17655);
    CHECK(backlog_before(8000, 12345) == 0);
    CHECK(backlog_before(0, 0) == 0);
}
