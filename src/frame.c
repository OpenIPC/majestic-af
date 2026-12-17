// frame.h through the core's seams: sdk_wait_frame() for the frame clock and
// sdk_get_focus_zones() for the statistic of every frame (af_plugin_abi.h). Both
// are referenced weakly, so a core without them still loads this plugin, and
// frame_ready() is then false and autofocus keeps its stepped search.
//
// The statistic's noise thresholds are the ISP profile's to set: with them at
// zero every pixel adds its noise, and a fully defocused picture reads nearly
// as high as a sharp one. This plugin does not change them.

#include "frame.h"

#include <time.h>

#include "majestic/af_plugin_abi.h"

#pragma weak sdk_wait_frame
#pragma weak sdk_get_focus_zones

// How long a wait may take: a frame at 5 fps and some.
#define FRAME_WAIT_MS 250
// A longer gap than this between two waits had something else between them: any frame the
// wait above accepts is shorter.
#define FRAME_GAP_US (FRAME_WAIT_MS * 1000L + 30000L)

static long long last_us;
static long period_us;

static long long mono_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000LL + t.tv_nsec / 1000;
}

bool frame_wait(void) {
    if (!sdk_wait_frame || !sdk_wait_frame(FRAME_WAIT_MS)) {
        return false;
    }
    long long now = mono_us();
    if (last_us && now - last_us < FRAME_GAP_US) {
        period_us = (long)(now - last_us);
    }
    last_us = now;
    return true;
}

bool frame_ready(void) {
    // A period from a pass long ago may be another frame rate's.
    period_us = 0;
    last_us = 0;
    unsigned v = 0;
    return sdk_wait_frame && sdk_get_focus_zones && frame_wait() && frame_fv(&v) && v > 0;
}

long frame_period_us(void) { return period_us; }

bool frame_fv(unsigned *v) {
    *v = 0;
    // The core's largest grid, AF_ZONE_FIELDS values a zone; one caller, the
    // engine worker.
    static unsigned short z[512 * AF_ZONE_FIELDS];
    unsigned rows = 0, cols = 0;
    if (!sdk_get_focus_zones || !sdk_get_focus_zones(z, sizeof z / sizeof *z, &rows, &cols) ||
        !rows || !cols) {
        return false;
    }
    // The middle half of the grid each way, as sdk_get_focus_value() sums it:
    // the four filter banks of each zone.
    unsigned long long s = 0;
    for (unsigned r = rows / 4; r < rows - rows / 4; r++) {
        for (unsigned c = cols / 4; c < cols - cols / 4; c++) {
            const unsigned short *f = z + (r * cols + c) * AF_ZONE_FIELDS;
            s += (unsigned long long)f[0] + f[1] + f[2] + f[3];
        }
    }
    *v = s > 0xFFFFFFFFull ? 0xFFFFFFFFu : (unsigned)s;
    return true;
}
