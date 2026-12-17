#include "afsweep.h"

#include <stdlib.h>

// Frames read after the landing. The last two are averaged for the result; the ones before
// them still show the lens moving.
#define SETTLE_FRAMES 4
// How far the lens goes on after a fall that may be a dip in front of the peak. In a dark room a
// shelf at a third of the peak ended in a dip 25 steps wide, measured.
#define DIP_STEPS 50
#define REC_MAX 1024

typedef struct {
    const AfSweepIO *io;
    AfSweepParams *p;
    long pos;        // relative to the start, + far
    long deadline;
    struct { long pos; unsigned fv; } rec[REC_MAX];
    int n;
} S;

static bool stop(S *s) {
    return (s->p->cancel && *s->p->cancel) || s->io->now_ms(s->io->ctx) >= s->deadline;
}

static int step(S *s, int dir, int n) {
    int moved = s->io->step(s->io->ctx, dir, n);
    if (moved < 0) moved = 0;
    s->pos += (long)dir * moved;
    return moved;
}

// Move n microsteps a frame at a time, without reading.
static void go(S *s, int dir, long n) {
    while (n > 0 && !stop(s)) {
        if (!s->io->wait_frame(s->io->ctx)) return;
        int want = n < s->p->per_frame ? (int)n : s->p->per_frame;
        int moved = step(s, dir, want);
        s->p->out_frames++;
        if (moved < want) return;
        n -= moved;
    }
}

// Sweep toward dir, reading every frame, until the reading has peaked and come down to 0.85 of
// the peak, or has risen to a travel stop and stayed there. Returns 1 with the peak position
// (x100, counted moving this way), 2 when the readings fell from the start (the start was the best
// of this way), 0 when this way leads nowhere -- the travel ended with no peak -- and -1 when the
// pass must end, a frame's statistic not read included. per is the microsteps moved each frame and limit how far to go at most (0: to
// the end of the travel). *narrow says the peak is too narrow for readings per apart to place.
static int sweep(S *s, int dir, int per_frame, long limit, long *peak_x100, unsigned *peak, bool *narrow) {
    const long from = s->pos;
    const int lag = (s->p->lag_x100 + 99) / 100;
    // A crossing at the landing speed is short and stops at the first fall.
    const int past = limit > 0 ? 0 : (DIP_STEPS + per_frame - 1) / per_frame;
    int imax = 0, ended = 0, fell = 0;
    unsigned low = 0;   // the lowest reading before the highest
    s->n = 0;
    for (;;) {
        unsigned v = 0;
        // A frame whose statistic could not be read says nothing, and a pass that goes on
        // without it would take its zero for a reading.
        if (stop(s) || !s->io->wait_frame(s->io->ctx) || !s->io->fv(s->io->ctx, &v)) return -1;
        s->p->out_frames++;
        if (s->p->trace) s->p->trace(s->p->trace_ctx, s->pos, v);
        s->rec[s->n].pos = s->pos;
        s->rec[s->n].fv = v;
        if (s->n == 0 || v > s->rec[imax].fv) {
            for (int i = imax; i < s->n; i++)
                if (i == 0 || s->rec[i].fv < low) low = s->rec[i].fv;
            imax = s->n;
            fell = 0;
        }
        s->n++;
        unsigned top = s->rec[imax].fv;
        // Readings under min_peak are noise and say nothing about the direction.
        bool real = top > 0 && top >= s->p->min_peak;
        // A fall from the start, or from a rise of under 1.3 times, may be a dip with the peak
        // behind it, so the lens goes on for DIP_STEPS before the fall counts. Noise on a flat
        // stretch reaches 5% between the highest and the lowest reading.
        bool rose = imax > lag && (unsigned long long)top * 10 > (unsigned long long)low * 13;
        if (!fell && real && s->n > lag + 3 &&
            (unsigned long long)v * 100 < (unsigned long long)top * (imax > lag ? 85 : 90))
            fell = s->n;
        if (fell && (rose || s->n - fell >= past)) {
            if (imax <= lag) return 2;   // the start was the best of it
            break;
        }
        if (ended && s->n - ended > lag + 1) {
            unsigned least = s->rec[0].fv;
            for (int i = 1; i < s->n; i++)
                if (s->rec[i].fv < least) least = s->rec[i].fv;
            const bool risen = (unsigned long long)top * 10 > (unsigned long long)least * 13;
            if (risen && imax > lag && imax < s->n - 2 && (unsigned long long)v * 10 < (unsigned long long)top * 9)
                break;
            // Still at the top with the lens standing at the stop: best focus is the stop, or past
            // it where the lens cannot go. The lens is there now, so no lag to take off.
            if (risen && real && (unsigned long long)v * 10 >= (unsigned long long)top * 9) {
                *peak_x100 = s->pos * 100;
                *peak = top;
                *narrow = false;
                return 1;
            }
            return 0;
        }
        if (s->n >= REC_MAX) return -1;
        if (!ended && ((limit > 0 && labs(s->pos - from) >= limit) || step(s, dir, per_frame) < per_frame))
            ended = s->n;
    }
    if (s->rec[imax].fv == 0 || s->rec[imax].fv < s->p->min_peak) return 0;
    if (stop(s)) return -1;
    long x = s->rec[imax].pos * 100;
    long per = per_frame;
    *narrow = false;
    if (imax > 0 && imax + 1 < s->n) {
        // vertex of the parabola through the peak reading and its neighbours
        long long a = s->rec[imax - 1].fv, b = s->rec[imax].fv, c = s->rec[imax + 1].fv;
        long long den = a - 2 * b + c;
        long span = labs(s->rec[imax + 1].pos - s->rec[imax - 1].pos);
        per = labs(s->rec[imax].pos - s->rec[imax - 1].pos);
        if (den < 0) x += (long)(dir * span * 25 * (a - c) / den);
        *narrow = a * 10 < b * 7 || c * 10 < b * 7;
    }
    *peak_x100 = x - (long)dir * s->p->lag_x100 * per;
    *peak = s->rec[imax].fv;
    return 1;
}

// End on target, arriving toward dir after a run of slack_run, so the gear's slack sits where
// it sat when the sweep counted the peak.
static void land(S *s, long target, int dir) {
    long back = (s->pos - (target - (long)dir * s->p->slack_run)) * dir;
    if (back > 0) go(s, -dir, back);
    long fwd = (target - s->pos) * dir;
    if (fwd > 0) go(s, dir, fwd);
}

bool afsweep_run(const AfSweepIO *io, AfSweepParams *p) {
    static S s;   // 16 KB of readings; one pass at a time, the engine worker's
    s.io = io;
    s.p = p;
    s.pos = 0;
    s.deadline = io->now_ms(io->ctx) + (p->budget_ms > 0 ? p->budget_ms : 20000);
    p->out_found = p->out_swept = false;
    p->out_peak = p->out_settled = 0;
    p->out_moved = 0;
    p->out_frames = 0;
    if (p->per_frame < 1) p->per_frame = 1;

    int dir = p->first_dir < 0 ? -1 : 1;
    long peak_x100 = 0;
    unsigned peak = 0;
    bool narrow = false;
    int r = sweep(&s, dir, p->per_frame, 0, &peak_x100, &peak, &narrow);
    // Set off toward a stop the lens already stands at: nothing moved.
    const bool stood = r == 0 && s.pos == 0;
    if (r == 0 || r == 2) {
        dir = -dir;
        // The next readings still show the lens on its way out.
        for (int i = 0; i < (p->lag_x100 + 99) / 100 && !stop(&s); i++) {
            if (!io->wait_frame(io->ctx)) break;
            p->out_frames++;
        }
        r = sweep(&s, dir, p->per_frame, 0, &peak_x100, &peak, &narrow);
        if (r == 2 && stood) {
            // Nothing past the stop, and only worse away from it: best focus is the stop the
            // pass started at.
            peak_x100 = 0;
            peak = s.rec[0].fv;
            narrow = false;
            dir = -dir;   // counted arriving at the stop, as the first sweep set off
            r = 1;
        }
        if (r == 2) r = 0;
        p->out_swept = r == 0;
    }
    if (r == 1) {
        long target = (peak_x100 + (peak_x100 >= 0 ? 50 : -50)) / 100;
        int ld = p->land_dir ? (p->land_dir < 0 ? -1 : 1) : dir;
        // The count of one place differs by the slack between the two ways of arriving at it.
        if (ld != dir) target += (long)ld * p->slack;
        int fine = p->per_frame / 3;
        if (narrow && fine >= 1) {
            // A peak narrower than a frame's travel: cross it again at a third of the speed,
            // the way the landing arrives. A crossing that finds nothing keeps the first answer.
            long reach = p->per_frame + p->per_frame / 2;
            land(&s, target - (long)ld * reach, ld);
            long x2 = 0;
            unsigned peak2 = 0;
            bool n2 = false;
            int r2 = sweep(&s, ld, fine, 2 * reach + (long)fine * 4, &x2, &peak2, &n2);
            if (r2 == 1) {
                target = (x2 + (x2 >= 0 ? 50 : -50)) / 100;
                if (peak2 > peak) peak = peak2;
            }
        }
        land(&s, target, ld);
        unsigned long sum = 0;
        int i = 0;
        for (; i < SETTLE_FRAMES && !stop(&s); i++) {
            unsigned v = 0;
            // A landing no reading confirms is not a found peak.
            if (!io->wait_frame(io->ctx) || !io->fv(io->ctx, &v)) break;
            p->out_frames++;
            if (i >= SETTLE_FRAMES - 2) sum += v;
        }
        p->out_found = i == SETTLE_FRAMES;
        p->out_peak = peak;
        p->out_settled = (unsigned)(sum / 2);
    } else if (!(p->cancel && *p->cancel)) {
        land(&s, 0, dir);   // nothing found: back to the start
    }
    p->out_moved = s.pos;
    return p->out_found;
}
