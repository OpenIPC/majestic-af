// afsweep against a model lens: a counted stepper with gear slack and travel stops, and a focus
// statistic that shows the lens LAG frames late. One frame per wait_frame, no clock but that.

#include <greatest.h>
#include <string.h>

#include "afsweep.h"

#define TRAVEL 1290
#define SLACK 17
#define LAG_X100 205
#define PER_FRAME 12
#define HIST 8

typedef struct {
    long count;          // what the driver counts, 0..TRAVEL
    long lens;           // where the lens is: count - SLACK after a far move, count after a near one
    long hist[HIST];     // the lens at the last frames, newest first
    long peak;           // lens position of best focus
    double width;        // steps from the peak to half height
    unsigned top, floor;
    unsigned seed;
    long frames;
} Lens;

static void lens_init(Lens *l, long count, long peak, unsigned top, unsigned floor) {
    memset(l, 0, sizeof *l);
    l->count = count;
    l->lens = count;
    l->peak = peak;
    l->top = top;
    l->floor = floor;
    l->seed = 1;
    l->width = 20;
    for (int i = 0; i < HIST; i++) l->hist[i] = l->lens;
}

static int io_step(void *ctx, int dir, int n) {
    Lens *l = ctx;
    long to = l->count + (long)dir * n;
    if (to < 0) to = 0;
    if (to > TRAVEL) to = TRAVEL;
    int moved = (int)((to - l->count) * dir);
    l->count = to;
    if (l->lens < l->count - SLACK) l->lens = l->count - SLACK;
    if (l->lens > l->count) l->lens = l->count;
    return moved;
}

static bool io_wait_frame(void *ctx) {
    Lens *l = ctx;
    memmove(l->hist + 1, l->hist, sizeof l->hist[0] * (HIST - 1));
    l->hist[0] = l->lens;
    l->frames++;
    return true;
}

// A crest over the floor, with a few percent of noise.
static unsigned io_fv(void *ctx) {
    Lens *l = ctx;
    int k = LAG_X100 / 100, frac = LAG_X100 % 100;
    double at = l->hist[k] + (l->hist[k + 1] - l->hist[k]) * (frac / 100.0);
    double d = (at - l->peak) / l->width;
    double v = l->floor + (l->top - l->floor) / (1.0 + d * d);
    l->seed = l->seed * 1103515245u + 12345u;
    double noise = ((l->seed >> 16) % 61) / 1000.0 - 0.03;
    return (unsigned)(v * (1.0 + noise));
}

static long io_now(void *ctx) { return ((Lens *)ctx)->frames * 40; }

static AfSweepParams params(int first_dir) {
    return (AfSweepParams){.per_frame = PER_FRAME, .lag_x100 = LAG_X100, .slack = SLACK,
                           .slack_run = SLACK + 10, .first_dir = first_dir, .land_dir = 1,
                           .min_peak = 256, .budget_ms = 20000};
}

static const AfSweepIO IO = {.step = io_step, .wait_frame = io_wait_frame, .fv = io_fv, .now_ms = io_now};

// From either side and whichever way it sets off, the lens ends on the peak, arriving far.
TEST lands_on_the_peak_from_both_sides(void) {
    static const long starts[] = {200, 800, 950, 1290};
    for (unsigned i = 0; i < sizeof starts / sizeof *starts; i++) {
        for (int first = -1; first <= 1; first += 2) {
            Lens l;
            lens_init(&l, starts[i], 880, 1600, 15);
            AfSweepIO io = IO;
            io.ctx = &l;
            AfSweepParams p = params(first);
            ASSERT(afsweep_run(&io, &p));
            ASSERT_IN_RANGE(880, l.lens, 4);
            ASSERT_EQ(l.count - SLACK, l.lens);
            ASSERT(p.out_settled * 10 >= p.out_peak * 9);
        }
    }
    PASS();
}

// A statistic that is only noise finds nothing, says the travel was searched, and leaves the
// lens where it started.
TEST noise_finds_nothing_and_returns(void) {
    Lens l;
    lens_init(&l, 600, 880, 15, 15);
    AfSweepIO io = IO;
    io.ctx = &l;
    AfSweepParams p = params(1);
    ASSERT_FALSE(afsweep_run(&io, &p));
    ASSERT(p.out_swept);
    ASSERT_EQ(600, l.count);
    PASS();
}

// A floor well above the noise limit, as a busy scene has, does not hide the peak.
TEST finds_the_peak_over_a_high_floor(void) {
    Lens l;
    lens_init(&l, 300, 880, 3000, 900);
    AfSweepIO io = IO;
    io.ctx = &l;
    AfSweepParams p = params(1);
    ASSERT(afsweep_run(&io, &p));
    ASSERT_IN_RANGE(880, l.lens, 4);
    PASS();
}

// A crest narrower than a frame's travel, as at the tele end, is still landed on.
TEST lands_on_a_narrow_peak(void) {
    for (int first = -1; first <= 1; first += 2) {
        Lens l;
        lens_init(&l, first > 0 ? 60 : 320, 190, 8000, 10);
        l.width = 5;
        AfSweepIO io = IO;
        io.ctx = &l;
        AfSweepParams p = params(first);
        ASSERT(afsweep_run(&io, &p));
        ASSERT_IN_RANGE(190, l.lens, 2);
    }
    PASS();
}

SUITE(afsweep_suite) {
    RUN_TEST(lands_on_a_narrow_peak);
    RUN_TEST(lands_on_the_peak_from_both_sides);
    RUN_TEST(noise_finds_nothing_and_returns);
    RUN_TEST(finds_the_peak_over_a_high_floor);
}

GREATEST_MAIN_DEFS();

int main(int argc, char **argv) {
    GREATEST_MAIN_BEGIN();
    RUN_SUITE(afsweep_suite);
    GREATEST_MAIN_END();
}
