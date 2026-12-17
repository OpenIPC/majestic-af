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
    bool lobe;           // the statistic follows LOBE in place of the crest
    long unreadable;     // from this frame on the statistic cannot be read; 0: always can
} Lens;

// The statistic of a lens in a dark room at a sensor gain of 45, by steps from best focus:
// measured. The far side has a shelf at a third of the peak, with a dip 25 steps wide in front of the peak.
static const struct { int d; unsigned v; } LOBE[] = {
    {-170, 186}, {-110, 202}, {-100, 240}, {-90, 303}, {-80, 357}, {-70, 470}, {-60, 607},
    {-50, 762},  {-40, 1037}, {-30, 1485}, {-20, 2178}, {-10, 2838}, {0, 2900},  {10, 2400},
    {20, 1500},  {28, 900},   {38, 720},   {50, 1000},  {60, 1080},  {93, 1000}};

static double lobe_at(double d) {
    const int n = sizeof LOBE / sizeof *LOBE;
    if (d <= LOBE[0].d) return LOBE[0].v;
    for (int i = 1; i < n; i++)
        if (d <= LOBE[i].d)
            return LOBE[i - 1].v + (LOBE[i].v - (double)LOBE[i - 1].v) * (d - LOBE[i - 1].d) / (LOBE[i].d - LOBE[i - 1].d);
    return LOBE[n - 1].v;
}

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
static bool io_fv(void *ctx, unsigned *out) {
    Lens *l = ctx;
    if (l->unreadable && l->frames >= l->unreadable) {
        *out = 0;
        return false;
    }
    int k = LAG_X100 / 100, frac = LAG_X100 % 100;
    double at = l->hist[k] + (l->hist[k + 1] - l->hist[k]) * (frac / 100.0);
    double d = (at - l->peak) / l->width;
    double v = l->lobe ? lobe_at(at - l->peak) : l->floor + (l->top - l->floor) / (1.0 + d * d);
    l->seed = l->seed * 1103515245u + 12345u;
    double noise = ((l->seed >> 16) % 61) / 1000.0 - 0.03;
    *out = (unsigned)(v * (1.0 + noise));
    return true;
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

// A dip in front of the peak does not end the pass on the shelf before it, whatever the noise.
TEST passes_a_shelf_and_dip_before_the_peak(void) {
    for (unsigned seed = 1; seed <= 40; seed++) {
        Lens l;
        lens_init(&l, 267 + 75, 267, 0, 0);
        l.lobe = true;
        l.seed = seed;
        AfSweepIO io = IO;
        io.ctx = &l;
        AfSweepParams p = params(-1);
        p.per_frame = 10;
        ASSERT(afsweep_run(&io, &p));
        ASSERT_IN_RANGE(267, l.lens, 5);
    }
    PASS();
}

// Noise on a flat stretch far from the peak does not read as a fall that turns the sweep round.
TEST noise_far_from_the_peak_does_not_turn_the_sweep(void) {
    for (unsigned seed = 1; seed <= 40; seed++) {
        Lens l;
        lens_init(&l, 20, 600, 3000, 300);
        l.seed = seed;
        AfSweepIO io = IO;
        io.ctx = &l;
        AfSweepParams p = params(1);
        ASSERT(afsweep_run(&io, &p));
        ASSERT_IN_RANGE(600, l.lens, 4);
    }
    PASS();
}

// Best focus at a travel stop, or past it where the lens cannot go: the sweep
// rises to the stop and stays at the top there, so the stop is the peak --
// approached from either side, and from a pass that starts at the stop.
TEST lands_on_a_peak_at_either_stop(void) {
    static const struct { long start, peak, lens_lo, lens_hi; } at[] = {
        {800, 1310, TRAVEL - SLACK - 4, TRAVEL},    // past the far stop
        {TRAVEL, 1310, TRAVEL - SLACK - 4, TRAVEL}, // starting there
        {400, -30, 0, 4},                           // past the near stop
        {0, -30, 0, 4},                             // starting there
    };
    for (unsigned i = 0; i < sizeof at / sizeof *at; i++) {
        for (int first = -1; first <= 1; first += 2) {
            Lens l;
            lens_init(&l, at[i].start, at[i].peak, 1600, 15);
            l.width = 120;   // a wide crest: high at the stop
            AfSweepIO io = IO;
            io.ctx = &l;
            AfSweepParams p = params(first);
            ASSERTm("found", afsweep_run(&io, &p));
            ASSERT(l.lens >= at[i].lens_lo && l.lens <= at[i].lens_hi);
        }
    }
    PASS();
}

// A statistic that cannot be read ends the pass: neither a found peak nor a
// travel searched in vain, whichever part of the pass it stops in.
TEST an_unread_statistic_ends_the_pass(void) {
    // How many frames the pass takes when every one reads: the last are its settle.
    Lens whole;
    lens_init(&whole, 800, 880, 1600, 15);
    AfSweepIO wio = IO;
    wio.ctx = &whole;
    AfSweepParams wp = params(1);
    ASSERT(afsweep_run(&wio, &wp));
    const long from[] = {3, whole.frames / 2, whole.frames - 1};   // early, mid-sweep, in the settle
    for (unsigned i = 0; i < sizeof from / sizeof *from; i++) {
        Lens l;
        lens_init(&l, 800, 880, 1600, 15);
        l.unreadable = from[i];
        AfSweepIO io = IO;
        io.ctx = &l;
        AfSweepParams p = params(1);
        ASSERT_FALSE(afsweep_run(&io, &p));
        ASSERT_FALSE(p.out_found);
        ASSERT_FALSE(p.out_swept);
    }
    PASS();
}

SUITE(afsweep_suite) {
    RUN_TEST(passes_a_shelf_and_dip_before_the_peak);
    RUN_TEST(noise_far_from_the_peak_does_not_turn_the_sweep);
    RUN_TEST(lands_on_a_narrow_peak);
    RUN_TEST(lands_on_the_peak_from_both_sides);
    RUN_TEST(noise_finds_nothing_and_returns);
    RUN_TEST(finds_the_peak_over_a_high_floor);
    RUN_TEST(lands_on_a_peak_at_either_stop);
    RUN_TEST(an_unread_statistic_ends_the_pass);
}

GREATEST_MAIN_DEFS();

int main(int argc, char **argv) {
    GREATEST_MAIN_BEGIN();
    RUN_SUITE(afsweep_suite);
    GREATEST_MAIN_END();
}
