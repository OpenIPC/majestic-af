#pragma once
#include <stdbool.h>

// Autofocus for a stepper lens on an SoC with a frame clock: one sweep that reads the focus
// statistic every frame while the lens moves, and one landing move. No waits but the frame's.

typedef struct AfSweepIO {
    int (*step)(void *ctx, int dir, int n);   // start n microsteps (+1 far); returns those taken, 0 at a stop
    bool (*wait_frame)(void *ctx);
    bool (*fv)(void *ctx, unsigned *v);   // the frame's statistic; false: none could be read
    long (*now_ms)(void *ctx);
    void *ctx;
} AfSweepIO;

typedef struct AfSweepParams {
    int per_frame;            // microsteps moved in each frame of the sweep
    int lag_x100;             // frames between a lens position and the reading that shows it, x100
    int slack_run;            // the landing's run-up: longer than the gear's slack
    int slack;                // the gear's slack on a reversal, microsteps
    int land_dir;             // the way every landing arrives: +1, -1, or 0 for the sweep's own
    int first_dir;            // which way to try first: +1, -1, or 0 for far
    unsigned min_peak;        // a peak under this is noise
    long budget_ms;
    volatile int *cancel;
    void (*trace)(void *ctx, long pos, unsigned fv);
    void *trace_ctx;
    bool out_found;           // a peak was found and landed on
    bool out_swept;           // both ways were searched and neither has a peak
    unsigned out_peak;        // the highest reading of the sweep that found it
    unsigned out_settled;     // the reading with the lens at rest on the peak, over two frames
    long out_moved;           // net microsteps, + far
    int out_frames;
} AfSweepParams;

bool afsweep_run(const AfSweepIO *io, AfSweepParams *p);
