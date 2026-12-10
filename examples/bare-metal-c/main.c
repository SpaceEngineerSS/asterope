/*
 * The star tracker in C firmware, without an operating system and without
 * an allocator.
 *
 * The program starts on the bare Cortex-M7 that QEMU models as the Arm
 * MPS2 board (AN500). It builds the tracker in a buffer set aside at link
 * time, reads the catalog and the index where the linker put them, solves
 * two frames, the first by a search and the second by tracking, and checks
 * each quaternion against the one the build machine computed for the same
 * frame, bit for bit. `node run.mjs` builds and runs it.
 *
 * Everything here goes through `asterope.h`; the library is the Rust
 * staticlib built with `--no-default-features --features
 * bare-metal,panic-halt`.
 */
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define ASTEROPE_BARE_METAL
#include "asterope.h"
#include "expected.h" /* written by run.mjs: FRAMES, FRAME_PERIOD, EXPECTED */

/* The tables and the frames, placed by tables.S. */
extern const uint8_t catalog_start[], catalog_end[];
extern const uint8_t index_start[], index_end[];
extern const uint16_t frame0[], frame1[];

#define WIDTH 1024
#define HEIGHT 1024

/* The tracker and the working memory of a frame: all it will ever use. */
#define ARENA_BYTES (1536u * 1024u)
static uint64_t arena[ARENA_BYTES / sizeof(uint64_t)];

void console(const char *text);
void console_number(uint32_t value);

int main(void) {
    AsteropeCamera camera;
    memset(&camera, 0, sizeof camera);
    camera.width = WIDTH;
    camera.height = HEIGHT;
    camera.fov_x_deg = 14.0;

    const size_t catalog_len = (size_t)(catalog_end - catalog_start);
    const size_t index_len = (size_t)(index_end - index_start);

    size_t needed = 0;
    AsteropeStatus status =
        asterope_tracker_size(&camera, catalog_start, catalog_len, index_start, index_len, &needed);
    if (status != ASTEROPE_STATUS_OK) {
        console("size: ");
        console(asterope_status_message(status));
        console("\n");
        return 1;
    }
    console("tracker memory: ");
    console_number((uint32_t)needed);
    console(" bytes, no allocator\n");

    AsteropeTracker *tracker = NULL;
    status = asterope_tracker_init(arena, sizeof arena, &camera, catalog_start, catalog_len,
                                   index_start, index_len, &tracker);
    if (status != ASTEROPE_STATUS_OK) {
        console("init: ");
        console(asterope_status_message(status));
        console("\n");
        return 1;
    }

    static const char *const EVENTS[] = {"acquired", "tracked", "coasting", "lost"};
    const uint16_t *const frames[FRAMES] = {frame0, frame1};
    int failures = 0;
    for (int i = 0; i < FRAMES; i++) {
        AsteropeFix fix;
        status = asterope_tracker_update(tracker, frames[i], (size_t)WIDTH * HEIGHT, FRAME_PERIOD, &fix);
        if (status != ASTEROPE_STATUS_OK) {
            console("update: ");
            console(asterope_status_message(status));
            console("\n");
            return 1;
        }
        /* The same bits, not nearly the same numbers. */
        uint64_t bits[4];
        memcpy(bits, fix.q, sizeof bits);
        int equal = fix.solved && memcmp(bits, EXPECTED[i], sizeof bits) == 0;
        failures += !equal;

        AsteropeMatch stars[4];
        size_t matched = asterope_tracker_matches(tracker, stars, 4);
        console("frame ");
        console_number((uint32_t)i);
        console(": ");
        console(EVENTS[fix.event]);
        console(", bits equal: ");
        console(equal ? "true" : "false");
        console(", stars matched: ");
        console_number((uint32_t)matched);
        console("\n");
    }

    status = asterope_tracker_scrub(tracker);
    console("tables: ");
    console(status == ASTEROPE_STATUS_OK ? "clean" : asterope_status_message(status));
    console("\n");
    return failures == 0 && status == ASTEROPE_STATUS_OK ? 0 : 1;
}
