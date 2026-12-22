// af2 — autofocus for a lens board that tracks focus through a zoom by itself. See af2.h for
// the rationale. The board leaves focus close to the crest, so af2 searches a short window
// around wherever the lens is, direction-first: a smooth continuous sweep FAR that stops just
// past the crest and climbs back onto it (sweep_to_crest), then one NEAR if FV only fell, and
// further on the same way if a sweep ends still climbing. It never hill-climbs or hunts around
// the peak. Only when neither direction shows a crest does it widen once. No end stop, no
// position carried between passes, no zoom->focus curve.

#include <majestic/af2.h>

typedef struct {
    AfIO *io;
    AfParams *p;
    long deadline;
    unsigned peak_seen;
    int last_dir;   // last non-STOP drive direction, for backlash accounting
    int crest;      // a sweep recognised a real crest at some point in this pass
    int inside;     // the last sweep saw FV rise AND fall (or clamp at a stop) within its reach
    int fell_first; // the last sweep saw FV only fall from its first sample: the crest is behind
                    // it (or it started on the crest), and its return brought the lens back
    int rising_end; // the last sweep ran out of reach with FV still climbing: the crest is ahead
    unsigned start_v; // FV the last sweep started on
    unsigned base_v;  // nonzero: the sweep continues one that climbed from here; a rise counts from it
    unsigned crest_v; // the last sweep's top, capped at its higher neighbour (a lone spike filtered)
    unsigned floor_v; // the pass's floor when the creep began: what the crest's height is measured from
    unsigned seen_floor; // the lowest FV the pass's sweeps have reached; 0 = none finished yet
    unsigned jitter;  // spread of the stopped reads the pass began with; 0 = not measured
    unsigned med_spread; // spread (max - min) of the last fv_med's reads
    unsigned best_still; // the highest FV this pass has measured with the lens stopped (fv_med)
    int cut;        // the pass deadline cut a creep short of the crest
    long pos;       // dead-reckoned focus position, ms of FAR travel from where the pass began
} S;

static long now(S *s) { return s->io->now_ms(s->io->ctx); }
static void nap(S *s, long ms) { if (ms > 0) s->io->sleep_ms(s->io->ctx, ms); }
static void motor(S *s, int d) { s->io->drive(s->io->ctx, d); }
static int cancelled(S *s) { return s->p->cancel && *s->p->cancel; }

// Median of n reads spaced ~one sensor frame apart, measured STOPPED (no motion smear).
static unsigned fv_med(S *s) {
    int n = s->p->fv_samples > 0 ? s->p->fv_samples : 1;
    if (n > 9) n = 9;
    unsigned a[9];
    long frame = s->p->fv_frame_ms > 0 ? s->p->fv_frame_ms : 40;
    for (int i = 0; i < n; i++) {
        a[i] = s->io->fv(s->io->ctx);
        if (i < n - 1) nap(s, frame);
    }
    for (int i = 1; i < n; i++) {
        unsigned x = a[i]; int j = i - 1;
        while (j >= 0 && a[j] > x) { a[j + 1] = a[j]; j--; }
        a[j + 1] = x;
    }
    unsigned m = a[n / 2];
    s->med_spread = a[n - 1] - a[0];
    if (m > s->peak_seen) s->peak_seen = m;
    if (m > s->best_still) s->best_still = m;
    s->p->out_steps++;
    if (s->p->trace) s->p->trace(s->p->trace_ctx, s->pos, m);
    return m;
}

// Drive focus by a signed amount of MOTION (ms; + = FAR). Backlash is added when the
// direction reverses, so the caller names the real distance to travel and the lens gets it.
static void drive_focus(S *s, long signed_ms) {
    if (signed_ms == 0 || cancelled(s)) return;
    int dir = signed_ms > 0 ? AF2_FAR : AF2_NEAR;
    long mag = signed_ms > 0 ? signed_ms : -signed_ms;
    long extra = (dir != s->last_dir && s->last_dir != 0) ? s->p->backlash_ms : 0;
    // Never past the pass deadline (af2_run promises budget_ms): drive what fits, settle
    // included, and dead-reckon only what was driven.
    long run = mag + extra;
    long room = s->deadline - now(s) - s->p->settle_ms;
    if (room <= 0) return;
    if (run > room) run = room;
    motor(s, dir);
    // Nap the drive in short slices so a cancel (a fresh zoom) stops the motor within a slice
    // rather than after a multi-second move — it must release the UART well inside the zoom
    // caller's lock-retry window.
    long driven = 0;
    while (driven < run && !cancelled(s)) {
        long step = run - driven < 200 ? run - driven : 200;
        nap(s, step);
        driven += step;
    }
    motor(s, AF2_STOP);
    nap(s, s->p->settle_ms);
    s->last_dir = dir;
    long moved = driven - extra;                      // the slack is taken up first
    if (moved > 0) s->pos += dir * moved;             // dead-reckon the new position
}

// Is there a real peak here, or is this the statistic's own noise?
//
// It cannot be a fixed number of counts. The focus statistic has no absolute
// scale -- engine.c's own header puts the ceiling swing at ~20x between
// daylight and dusk on one view -- and the WIDE end compresses the whole range
// again, because the depth of field at 2.8 mm keeps a defocused image from ever
// going flat. `floor + 40` therefore reads a bright tele scene and a wide or dim
// one as different kinds of thing. Measured on an 85H50AI at the x1.0 stop: a
// crest of 31 over a floor of 9 was dismissed as noise, and because EVERYTHING
// below hangs off this one flag -- the crest break, the plateau break, and the
// return onto the crest -- the sweep then ran its whole budget away from the
// peak it had been standing on and stopped there, 8 s off, reporting `done`.
//
// So scale the bar with the floor the sweep actually found, and keep a small
// absolute guard underneath it so the integer quantisation at the very bottom
// (values of 2..9) cannot pass on its own. An eighth is wide enough for the
// shallow wide-angle crest measured on this lens (13018 over 10914 inside the
// sweep window).
//
// But the floor is not only the defocused scene. At night with the exposure capped
// short it is mostly sensor noise (OpenIPC/majestic-webui#783, the lab's 85H50AI at
// x4.4, isp.exposure 2 ms, ISO ~13000): FV ~9300 a second off focus and ~11100 on
// it, so an eighth of the floor asked for a rise the real crest barely had -- 1170
// over 9880 inside the window, under a bar of 1235 -- and every pass widened to the
// 4 s window. Yet the reading hardly jitters there: six stopped frames spread
// 30-40 counts (0.3-0.4 %), no more than by day (0.2-0.6 %). The pedestal is large
// and steady, so it is the jitter, not the floor, that a noise peak has to beat.
// Where the pass measured it (the stopped reads it began with), the bar comes down
// to AF2_JITTER_K times that spread, never under a sixteenth of the floor -- the bar
// every other "real rise" test in this file already uses. After a zoom the board
// may still be moving focus, nothing stopped was read, and the eighth stands.
//
// A floor can also wander by more than an eighth: on an SSC377D with a pelco-xm lens board
// (OpenIPC/majestic#373) the board goes on moving focus after a zoom-out and the floor drifts
// 64-78 at the x1.0 stop, against a crest of ~450. A sweep took a rise of 8 for the crest and
// reported `done` 6x below it. AfParams.min_rise_pct is the operator's own bar where that is
// so, and it replaces both of the above.
#define AF2_RISE_MIN 8
#define AF2_JITTER_K 4
// Samples on the move over which FV has held one level before the lens is taken to stand at an
// end stop, about 2 s of drive (sweep_to_crest).
#define AF2_HELD_SAMPLES 25
static int peak_is_real(const S *s, unsigned top, unsigned floorv) {
    if (top <= floorv) return 0;
    unsigned rise = top - floorv;
    unsigned bar = floorv >> 3;
    if (s->jitter) {
        unsigned long long j = (unsigned long long)s->jitter * AF2_JITTER_K;
        unsigned lo = floorv >> 4;
        unsigned nb = j > lo ? (j < bar ? (unsigned)j : bar) : lo;
        bar = nb;
    }
    if (s->p->min_rise_pct > 0) bar = (unsigned)((unsigned long long)floorv * (unsigned)s->p->min_rise_pct / 100);
    if (bar < AF2_RISE_MIN) bar = AF2_RISE_MIN;
    return rise >= bar;
}

// A level near the top: `raw` percent of it, and never less than `span` percent of the way up
// to it from the floor -- the lowest FV the pass has reached (S.seen_floor).
//
// A percentage of raw FV is only a percentage of sharpness when the floor is small next to the
// top. At night with the exposure capped short, it is not: the sensor's noise adds a pedestal to
// every reading. Measured on the lab's 85H50AI at x4.4, ISO ~13000 (isp.exposure 2 ms,
// OpenIPC/majestic-webui#783): ~9300 a second off focus, ~11100 on it. 95 % of that top is
// only 66 % of the way up from the pedestal, so the return stopped down the flank, the creep
// counted it as landed, and the pass reported `done` with the lens ~900 ms of drive off focus,
// 3 times out of 3, even from a start on the crest. By day the raw percentage is the stricter
// of the two (3200 under 4360 at 40 ms: 95 % of the top is 81 % of the span), so nothing
// changes there. The falls are the same flaw the other way: "fell 15 % from the top" is a level
// UNDER that pedestal (85 % of 10400 is 8840, the floor 9300), so a sweep that crossed the crest
// never saw it fall, ran its reach out and widened.
//
// The raw part rounds UP: `v >= crest_bar(top, ..., 93, ...)` is exactly the `v * 100 >= top * 93`
// it replaced, and `v < crest_fall(top, ..., 85, ...)` exactly `v * 100 < top * 85` -- on a crest
// of 31 over 9 one count is the difference between landed and not. The return's target and the
// creep's goal were always a truncated `top * 95 / 100`, and keep that (crest_aim).
static unsigned pct_of(unsigned top, int raw, int up) {
    unsigned long long x = (unsigned long long)top * (unsigned)raw;
    return (unsigned)((x + (up ? 99 : 0)) / 100);
}
static unsigned crest_level(unsigned top, unsigned floorv, int raw, int span, int up) {
    unsigned a = pct_of(top, raw, up);
    if (floorv >= top) return a;
    unsigned b = floorv + (unsigned)((unsigned long long)(top - floorv) * (unsigned)span / 100);
    return a > b ? a : b;
}
static unsigned crest_bar(unsigned top, unsigned floorv, int raw, int span) {
    return crest_level(top, floorv, raw, span, 1);
}
static unsigned crest_aim(unsigned top, unsigned floorv, int raw, int span) {
    return crest_level(top, floorv, raw, span, 0);
}
// A fall: `raw` percent of the top, as before -- unless that level is at or under the floor,
// where no reading can go (85 % of 10400 over 9300), and then `span` percent of the way up from
// the floor. Not the larger of the two, as near the top: only a floor FV has really been seen to
// sit at says where the bottom is, and a sweep still falling has not found it yet. So a sweep
// judges a fall during its run by the floor of the sweeps BEFORE it (a first sweep has none and
// keeps the raw 85 %), and judges it again at its end by its own (see sweep_to_crest). On the
// camera's 2 ms trace, the first sweep's floor (9880) is what lets the second see the crest it
// crosses fall; the running minimum, a moment old, would call the first dip off the crest a fall.
static unsigned crest_fall(unsigned top, unsigned floorv, int raw, int span) {
    unsigned a = pct_of(top, raw, 1);
    if (a > floorv || floorv >= top) return a;
    return floorv + (unsigned)((unsigned long long)(top - floorv) * (unsigned)span / 100);
}
// Each span is a little under what its raw percentage means on a day curve (the floor ~73 % of
// the top, the lab at 40 ms; 93 % and 96 % there are 73.7 % and 85.0 % of the span), so by day
// the raw level decides, and the span only once the floor is a larger share of the top.
#define AF2_SPAN_FELL 45   // beside 85 %: a sweep past the crest has clearly fallen
#define AF2_SPAN_CUT 63    // beside 90 %: a creep the deadline cut is still on the crest
#define AF2_SPAN_BACK 70   // beside 92 %: the return has crested and fallen
#define AF2_SPAN_LAND 70   // beside 93 %: the creep's "landed on it" check
#define AF2_SPAN_GOOD 80   // beside 95 %: the return's target and the creep's goal
#define AF2_SPAN_FLAT 80   // beside 96 %: flat at the top (a plateau, or still level at a sweep's end)

// The FV-guided return stops on a READING, and on the 85H50AI a reading is late: the board takes
// 60-180 ms to act on a command and the statistic shows the lens ~80 ms back, so the lens goes
// on 100-250 ms past wherever a reading said stop -- varying from one stop to the next. At the
// wide stop the crest is narrower than that (100 ms of drive off it costs 4 %, 270 ms a third),
// so the return landed on it or well down the far side, by luck (traced: 7 of 10 passes at the
// wide stop on the far side, at 68-89 %). So check the landing with the lens stopped, which no
// lag can fool, and if it is short of the crest, creep onto it in short pulses, each measured
// stopped. Which way: if FV settled BELOW the last reading the return stopped on, the lens went
// over the crest (it is behind); otherwise the crest is still ahead. A pulse moves the lens
// irregularly (0-200 ms of drive for 100 ms asked, measured), so the creep follows FV, not a count.
#define AF2_PULSE_MS 100       // near the crest: about 4 % of it at the wide stop
#define AF2_PULSE_FAR_MS 200   // well below it
// Returns the ms actually driven: cut short in 100 ms slices by a cancel (a fresh zoom or a hand on
// the pad must stop the motor promptly, as drive_focus does).
static long pulse(S *s, int c, long ms, long settle) {
    motor(s, c);
    long d = 0;
    while (d < ms && !cancelled(s)) {
        long st = ms - d < 100 ? ms - d : 100;
        nap(s, st);
        d += st;
    }
    motor(s, AF2_STOP);
    nap(s, settle);
    s->last_dir = c;
    s->pos += c * d;   // dead reckoning only; the creep follows FV
    return d;
}
// Returns FV where it leaves the lens, measured stopped. `crest` is the crest's FV as the sweep
// saw it with a lone bright frame filtered out (S.crest_v).
static unsigned creep_onto_crest(S *s, unsigned crest, unsigned r_stop, int ret_dir, int behind) {
    long settle = s->p->settle_ms > 250 ? s->p->settle_ms : 250;   // past the command + FV lag
    if (s->deadline - now(s) < settle + 400) { s->cut = 1; return fv_med(s); }
    nap(s, settle - s->p->settle_ms);
    unsigned v = fv_med(s);
    // Off the crest if under 93 % of it as the sweep read it -- on the move, where a frame's
    // exposure blurs a crest lower than it reads stopped -- or under 95 % of the best this pass
    // has measured stopped: the lens has stood higher already (traced at X3.0: a first return
    // landed at 3955 and the last at 3577).
    // Not where the board left focus after a zoom (the caller passes no in_start_fv then). The
    // board holds the lens between the focus motor's whole
    // steps, and its landing reads higher than any step (~3800 at X3.0, the best step ~3650) --
    // for a few seconds: left alone it settles ~8 % lower by itself (~3480), and the first focus
    // command drops it onto a step anyway (a 20 ms pulse: -17 %). A creep told to reach it
    // chased it for its whole budget, 15-20 s passes, and ended on the same step.
    unsigned still = (unsigned)((long)s->best_still * 95 / 100);
    if (v >= crest_bar(crest, s->floor_v, 93, AF2_SPAN_LAND) && v >= still) return v; // landed on it
    unsigned good = crest_aim(crest, s->floor_v, 95, AF2_SPAN_GOOD);
    if (good < still) good = still;
    // Carried over the crest (FV settled below the reading the return stopped on): it is behind.
    int c = (behind || (long)v * 100 < (long)r_stop * 97) ? -ret_dir : ret_dir;
    long budget_end = now(s) + 6000;                                // a correction, not a search
    int turned = 0;
    for (;;) {
        if (c != s->last_dir) {
            // A reversal: the gear slack in one blind drive (it moves nothing, or a little toward
            // the crest if the slack is shorter), not pulse by pulse at ~550 ms each -- where a
            // pulse can also move nothing: the board's command delay varies by more than a pulse.
            if (cancelled(s)) return v;
            if (s->deadline - now(s) < s->p->backlash_ms + settle + 400) { s->cut = 1; return v; }
            s->pos -= c * pulse(s, c, s->p->backlash_ms, settle);   // slack, not travel
            v = fv_med(s);
            if (v >= good || cancelled(s)) return v;                // the slack's tail took it there
        }
        unsigned best = v;
        int flat = 0, climbed = 0, fell = 0;
        long last = AF2_PULSE_MS;
        while (!cancelled(s) && now(s) < budget_end &&
               s->deadline - now(s) > AF2_PULSE_FAR_MS + settle + 400) {
            // Twice as long after two pulses that changed nothing: they may not have moved the lens.
            last = (long)v * 4 < (long)crest * 3 || flat >= 2 ? AF2_PULSE_FAR_MS : AF2_PULSE_MS;
            pulse(s, c, last, settle);
            v = fv_med(s);
            if (v >= good) return v;                                // on the crest
            // Climbing by more than the median's noise (~1 %): near the crest the steps shrink.
            if ((long)v * 100 > (long)best * 101) { best = v; climbed = 1; flat = 0; continue; }
            if ((long)v * 100 < (long)best * 97) { fell = 1; break; }
            if (++flat >= 4) return v;                              // no gradient to follow
        }
        if (!fell && !cancelled(s) && now(s) < budget_end) s->cut = 1;   // the deadline ended it
        if (!fell || cancelled(s)) return v;
        c = -c;
        if (climbed || turned) {
            // Climbed, then fell: the crest is one pulse behind (a pulse moves the lens
            // irregularly, and one can jump it). Step back that one pulse and stop -- whatever
            // the creep's own budget, which must not strand the lens a pulse past the crest.
            if (s->deadline - now(s) < s->p->backlash_ms + AF2_PULSE_MS + 2 * settle + 400) {
                s->cut = 1;
                return v;
            }
            s->pos -= c * pulse(s, c, s->p->backlash_ms, settle);           // the slack
            // and one short pulse back: the crest lies within the last pulse, so that is about
            // its middle after a long (200 ms) one, and back to the climb's best after a short one
            if (!cancelled(s)) pulse(s, c, AF2_PULSE_MS, settle);
            return fv_med(s);
        }
        if (now(s) >= budget_end) return v;
        turned = 1;                                                 // fell at once: the wrong way
    }
}

// Smooth single-direction approach to the peak — the whole point is NO hunting. Run the motor
// CONTINUOUSLY toward the crest: cover the bulk of the gap blind, then sample FV on the fly and
// stop the moment FV has clearly crested; finally ONE short move back onto the best FV seen. The
// lens travels one way, slips just past focus, and settles back once — it never oscillates
// around the peak the way a hill-climb does. FV, not the backlash-prone dead-reckoning, decides
// where the crest is, so the landing is immune to backlash and to an inexact start. `blind_ms`
// is motion to cover before sampling begins (smoother, and the flat floor carries no signal
// anyway). Returns the FV where it lands.
static unsigned sweep_to_crest(S *s, int dir, long blind_ms, long budget_ms) {
    long extra = (dir != s->last_dir && s->last_dir != 0) ? s->p->backlash_ms : 0;
    long start = s->pos;
    long frame = s->p->fv_frame_ms > 0 ? s->p->fv_frame_ms * 2 : 80;
    motor(s, dir);
    long t0 = now(s);
    // Blind prefix: the reversal backlash plus the bulk of the approach, in cancel-checkable
    // slices (a fresh zoom must still be able to stop the motor promptly).
    for (long left = blind_ms + extra; left > 0 && !cancelled(s) && now(s) < s->deadline; left -= 200) {
        long slice = left < 200 ? left : 200;
        long rest = s->deadline - now(s);
        nap(s, slice < rest ? slice : rest);
    }
    long st0 = now(s);
    unsigned floor = s->io->fv(s->io->ctx);          // FV where sampling begins (off-peak floor)
    s->start_v = floor;
    // A continuation goes on climbing a rise the previous sweep measured: its rise and its floor
    // count from where that sweep began, not from here, near the top of a broad crest.
    if (s->base_v && s->base_v < floor) floor = s->base_v;
    const unsigned start_v = floor;                  // and what a real rise is measured from
    unsigned top = s->start_v;
    unsigned prev = s->start_v, top_prev = 0, top_next = 0;
    long top_on = now(s) - t0;
    long on = top_on;
    int nsamp = 0, top_at = 0;   // samples taken on the move; which one the top is (0 = floor)
    int rose = 0, plateau = 0;
    unsigned level = floor;      // the level FV is holding, and for how many samples it has
    int held = 0, at_stop = 0;
    unsigned last = floor;
    s->inside = 0;
    s->fell_first = 0;
    s->rising_end = 0;
    int broke = 0;
    while (now(s) - st0 < budget_ms && now(s) < s->deadline && !cancelled(s)) {
        nap(s, frame);
        unsigned v = s->io->fv(s->io->ctx);
        on = now(s) - t0;
        nsamp++;
        last = v;
        unsigned pv = prev;
        prev = v;
        if (top_at == nsamp - 1) top_next = v;      // the sample after the top
        if (v > s->peak_seen) s->peak_seen = v;
        if (v < floor) floor = v;
        s->p->out_steps++;
        if ((v > level ? v - level : level - v) <= level >> 5) held++;
        else { level = v; held = 0; }
        if (s->p->trace) {
            long moved = on - extra; if (moved < 0) moved = 0;
            s->p->trace(s->p->trace_ctx, start + (long)dir * moved, v);
        }
        if (peak_is_real(s, top, floor)) {           // a real peak (not integer-floor noise) exists
            rose = 1;
            s->crest = 1;
        }
        if (v > top) { top = v; top_on = on; top_at = nsamp; plateau = 0; top_prev = pv; top_next = 0; }
        else if (rose && v < crest_fall(top, s->seen_floor, 85, AF2_SPAN_FELL)) {
            // Crested and clearly fell: the crest is behind us -- inside the window, unless FV
            // has only ever fallen from the first sample, which says the crest lies back past
            // the edge the sweep started from. Stop; the return below lands
            // back on it. (A crest right at the window edge the sweep starts from is this case
            // too — FV only ever falls, top stays the start value at top_on~0, we return to it.)
            // Counted in samples, not ms: a real clock stamps the first sample late (msleep
            // overshoots), which in ms would pass a crest on the starting edge as inside.
            // A crest the sweep climbed to: the top came after the first sample on the move AND
            // clears the sweep's starting value by a real margin. The gear slack at the start of
            // a sweep holds the lens still for up to half a second, and frame noise on that flat
            // start (about 1 %) otherwise reads as a "rise" to a later sample.
            unsigned bar = start_v >> 4;
            if (bar < AF2_RISE_MIN) bar = AF2_RISE_MIN;
            int rose_real = top_at > 1 && top >= start_v + bar;
            s->inside = rose_real;
            s->fell_first = !rose_real;
            broke = 1;
            break;
        } else if (rose && v >= crest_bar(top, s->seen_floor, 96, AF2_SPAN_FLAT)) {
            // FV flat at the top, not climbing: EITHER the sweep has run into an end stop (the
            // lens clamps there and FV goes flat forever)
            // OR this is just a flat SHOULDER on the way to a higher crest further along (a wide
            // scene has these). Only the clamp holds flat for a long time, so require a long run
            // before stopping — a brief shoulder is passed, and the sweep goes on to the real
            // crest. When it does stop, we are ON the crest: no overshoot to undo.
            if (++plateau >= 14) { top_on = on; s->inside = 1; broke = 1; break; }
        } else {
            plateau = 0;
            // Held flat for as long, but on a level between those two: the same end stop, with
            // the picture dimmer than when the top was read. AE drops the gain a step as the
            // crest brightens the picture, and every reading after it comes lower. Traced on an
            // SSC377D's pelco-xm lens at x1.0 (OpenIPC/majestic#373): top 1608, then 1460 for
            // 11 s. Those 11 s of drive moved nothing, so there is no travel to undo either: the
            // return went back as far, off the crest, and the pass reported `done` at 424.
            if (rose && held >= AF2_HELD_SAMPLES) {
                top_on = on; s->inside = 1; at_stop = 1; broke = 1;
                break;
            }
        }
    }
    // Out of reach while still climbing: FV ends at its top (within frame noise -- the top
    // itself can be a sample or two back) and the top clears the start by a real margin. The
    // crest lies further on, not behind.
    {
        unsigned bar = start_v >> 4;
        if (bar < AF2_RISE_MIN) bar = AF2_RISE_MIN;
        int rose_real = top_at > 1 && top >= start_v + bar;
        // The pass's floor now counts this sweep too: every level below measures from it.
        if (!s->seen_floor || floor < s->seen_floor) s->seen_floor = floor;
        unsigned flat = crest_bar(top, s->seen_floor, 96, AF2_SPAN_FLAT);
        s->rising_end = !broke && !cancelled(s) && rose_real && last >= flat;
        // Ran its reach out with FV only falling, never under the raw 85 %: over a pedestal that
        // level is under the floor (85 % of 11000 over 9300), and a first sweep has no earlier
        // floor to judge by. Its own floor is one now -- the whole sweep's, not a reading it was
        // passing through -- so judge the fall by it here, as the break would have.
        if (!broke && !cancelled(s) && !rose_real && peak_is_real(s, top, floor) &&
            last < crest_fall(top, floor, 85, AF2_SPAN_FELL))
            s->fell_first = 1;
        // Out of reach past a broad crest: FV climbed for real, then eased off without the 15 %
        // fall that breaks a sweep (the wide end's crest is that broad). The crest is behind,
        // inside what this sweep covered; the return below lands on it.
        if (!broke && !cancelled(s) && rose_real && s->crest && last < flat)
            s->inside = 1;
        // The crest's FV with a lone bright frame filtered out: the top, capped at the higher of
        // its neighbours (a real crest is broader than one frame).
        unsigned nb = top_prev > top_next ? top_prev : top_next;
        s->crest_v = nb && nb < top ? nb : top;
        if (at_stop) s->crest_v = last;   // the top was read in a brighter picture
    }
    motor(s, AF2_STOP);
    nap(s, s->p->settle_ms);
    s->last_dir = dir;
    long moved = on - extra; if (moved < 0) moved = 0;
    long crest_pos = start + (long)dir * (top_on - extra);   // where FV actually peaked
    s->pos = start + (long)dir * moved;              // dead-reckon where we stopped
    // Return onto the crest, FV-GUIDED so the reversal's backlash — which is not constant, and
    // at half a second and more on an 85H50AI is wider than the crest itself — cannot displace
    // the landing. A counted hop back either falls short (the slack swallows it) or overshoots; and stopping AFTER
    // FV falls always overshoots by the detection lag. So reverse and climb back UP the flank,
    // and stop the instant FV reaches the crest value again — on the rising side, one clean turn,
    // no counted distance and no overshoot. The reversal slack (FV flat at the stop value) sits
    // well below the crest, so it can't trip the stop early.
    long back = on - top_on;                         // motion travelled past the crest
    if (back > 0 && peak_is_real(s, top, floor)) {
        // 95%, not 98%. The threshold is a fraction of a peak measured on the
        // FORWARD sweep, and the same crest reads lower coming back: traced at
        // 96.7% on an 85H50AI, which slipped under a 98% bar and sent the lens
        // over the crest and down the far flank instead. Stopping on the RISING
        // flank a few percent short of the crest costs a sliver of sharpness;
        // missing the bar cost thirty percent of it.
        unsigned target = crest_aim(top, s->seen_floor, 95, AF2_SPAN_GOOD);
        motor(s, -dir);
        long rlimit = now(s) + back + 1000 + 1500;   // bound: overshoot + worst slack + margin
        // The absolute threshold cannot be the only way out of this loop, and
        // that was the whole fault: `target` is a fraction of the peak measured
        // on the FORWARD sweep, and the same crest reads a little lower coming
        // back — different backlash, different sampling phase, plain noise.
        // Traced on an 85H50AI: forward peak 12371 at pos 10930, the return
        // climbed to 11969 and stopped rising. 11969 is 96.7% of the peak and
        // the target was 98%, so the test never fired, the motor kept going,
        // and the lens sailed over the crest and down the far flank until the
        // time bound expired — finishing at 8623, thirty percent below the
        // sharpest point it had just measured. Every pass that "found the peak
        // and parked well below it" is this, on both paths.
        //
        // So watch for the crest on the way back too. Climbing then clearly
        // falling means it is behind us, and stopping there costs a sample or
        // two of overshoot — tens of milliseconds of drive —
        // instead of the whole far flank.
        // rtop is the highest reading since the lowest one: right after the stop, readings go
        // on falling while they catch up with the lens (the statistic lags it), and a "crest"
        // counted before that bottom would turn the return round before it began.
        unsigned rtop = 0, rmin = ~0u, rlast = 0;
        int back_rose = 0, returned = 0, behind = 0;
        while (now(s) < rlimit && now(s) < s->deadline && !cancelled(s)) {
            nap(s, frame / 2 > 0 ? frame / 2 : 40);
            unsigned v = s->io->fv(s->io->ctx);
            if (v > s->peak_seen) s->peak_seen = v;
            s->p->out_steps++;
            if (s->p->trace) s->p->trace(s->p->trace_ctx, crest_pos, v);
            rlast = v;
            if (v < rmin) { rmin = v; rtop = v; }
            else if (v > rtop) rtop = v;
            {   // a real rise from the return's own bottom, by the bar a sweep's rise must clear
                unsigned bar = rmin >> 4;
                if (bar < AF2_RISE_MIN) bar = AF2_RISE_MIN;
                if (rtop >= rmin + bar) back_rose = 1;
            }
            if (v >= target) { returned = 1; break; }   // climbed back onto the crest — stop here
            if (back_rose && v < crest_fall(rtop, s->seen_floor, 92, AF2_SPAN_BACK)) {
                returned = 1;                        // crested on the way back; it is behind us
                behind = 1;
                break;
            }
        }
        // The pass's deadline cut the return short: the lens is somewhere on the far flank, not
        // on the crest, so this sweep has not found it.
        if (!returned && now(s) >= s->deadline) s->inside = s->fell_first = 0;
        // The return rose and then fell: it crossed the crest itself, so the crest is bracketed
        // whichever way the sweep went, and the creep below lands on it. No second sweep and
        // return needed, and none to carry the lens off it again (traced at X3.0).
        if (behind && !cancelled(s)) { s->inside = 1; s->fell_first = 0; }
        motor(s, AF2_STOP);
        nap(s, s->p->settle_ms);
        s->last_dir = -dir;
        s->pos = crest_pos;
        // A return that ran to its limit without either exit went past the crest: it is behind.
        if (!cancelled(s) && (returned || now(s) < s->deadline)) {
            unsigned ref = s->crest_v ? s->crest_v : top;
            s->floor_v = s->seen_floor;
            s->cut = 0;
            unsigned v = creep_onto_crest(s, ref, rlast, -dir, behind || !returned);
            // The pass ran out of time before the creep could land: the crest was seen, but the
            // lens is not on it, and the pass must not report that it is.
            if (s->cut && !cancelled(s) && v < crest_fall(ref, s->seen_floor, 90, AF2_SPAN_CUT))
                s->inside = s->fell_first = 0;
            return v;
        }
    }
    // With no usable gradient there is no flank to climb, and the FV-guided return above would
    // stop on whichever noisy sample happened to reach 95 % of a top that means nothing. So the
    // sweep simply ends; af2_run() widens, or puts the lens back where the pass began.
    return fv_med(s);
}

unsigned af2_run(AfIO *io, AfParams *p) {
    if (p->backlash_ms <= 0) p->backlash_ms = AF2_BACKLASH_MS;
    if (p->settle_ms <= 0) p->settle_ms = 160;
    if (p->budget_ms <= 0) p->budget_ms = 30000;
    if (p->fv_samples <= 0) p->fv_samples = 5;
    if (p->fv_frame_ms <= 0) p->fv_frame_ms = 40;
    if (p->window_ms <= 0) p->window_ms = AF2_WINDOW_MS;
    if (p->wide_ms <= 0) p->wide_ms = AF2_WIDE_MS;

    S s = {.io = io, .p = p, .peak_seen = 0, .last_dir = 0, .crest = 0, .pos = 0};
    s.deadline = now(&s) + p->budget_ms;
    p->out_steps = 0;
    if (p->in_start_fv) {
        // Where the pass begins, as a stopped reading to end no worse than: the lower of the
        // caller's and a median of our own, so one glint in either cannot raise the bar.
        unsigned m = fv_med(&s);
        s.jitter = s.med_spread ? s.med_spread : 1;   // stopped and steady: measured
        s.best_still = m < p->in_start_fv ? m : p->in_start_fv;
    }
    p->out_window = 0;

    unsigned final = 0;
    int found = 0;   // a crest seen to rise AND fall, or the start seen to fall away on both sides

    // Direction first. The crest is usually within a fraction of a second of where the board left
    // focus, and more often on the FAR side of it (measured on the 85H50AI). So sweep FAR from
    // right here, with no back-off: a crest on that side is found in one sweep and one return. If
    // FV only falls from the first sample, the crest is behind (or here); the sweep's return has
    // already climbed back to the start, so sweep NEAR from there. FV falling away on BOTH sides
    // means the start was the crest, and the second return has landed on it. Each sweep reaches
    // the window, one backlash (the gear's slack state at the start of a pass is not known) and
    // the edge margin. Typically 1.5-2.5 s, against the ~5 s of a back-off and a full sweep.
    p->out_window = 1;
    long reach = p->window_ms + p->backlash_ms + AF2_EDGE_MS;
    long more = p->wide_ms + p->backlash_ms + AF2_EDGE_MS;   // the further reach, past the window
    int fell_far = 0;
    const int dirs[2] = {AF2_FAR, AF2_NEAR};
    for (int k = 0; k < 2 && !found && !cancelled(&s) && now(&s) < s.deadline; k++) {
        // The NEAR sweep starts wherever the FAR one left the lens: back past the start first.
        long back = k == 1 && s.pos > 0 ? s.pos : 0;
        s.crest = 0;
        final = sweep_to_crest(&s, dirs[k], 0, back + reach);
        if (s.crest && s.inside) {
            found = 1;
        } else if (s.rising_end && !cancelled(&s) && now(&s) < s.deadline) {
            // Still climbing where the window ended: the crest is ahead, a little past it (a
            // broad crest -- the wide end's -- or the board left focus further off). Go on the
            // same way rather than turn round; no reversal, so no backlash to pay.
            s.crest = 0;
            s.base_v = s.start_v;   // the rise so far counts: it climbed from there
            final = sweep_to_crest(&s, dirs[k], 0, more);
            s.base_v = 0;
            // FV only falls ahead: the climb had already reached the crest, and the return has
            // landed back on it.
            found = s.crest && (s.inside || s.fell_first);
        } else if (k == 0) {
            fell_far = s.fell_first;
        } else {
            found = s.crest && fell_far && s.fell_first;   // falls away on both sides: the start
        }
    }

    // Wide: neither direction showed a crest within the window -- FV still rising where a sweep
    // ended, or no gradient at all. Back off FAR to the wide window's edge, measured from where
    // the pass began, and sweep NEAR across all of it. Only if the whole sweep fits the budget:
    // drive_focus() sleeps the full distance it is handed, and a sweep cut short measures nothing.
    if (!found && !cancelled(&s) && p->wide_ms > p->window_ms) {
        // The dead reckoning can be off by one backlash (the slack's state when the pass began is
        // unknown), so overshoot the edge by that much and sweep that much further.
        long wreach = 2 * p->wide_ms + 2 * p->backlash_ms + AF2_EDGE_MS;
        long need = (p->wide_ms > s.pos ? p->wide_ms - s.pos : s.pos - p->wide_ms) + 2 * p->backlash_ms +
                    wreach + 3 * p->settle_ms + 1000;
        if (s.deadline - now(&s) >= need) {
            p->out_window = 2;
            drive_focus(&s, p->wide_ms + p->backlash_ms - s.pos);
            if (now(&s) < s.deadline) {
                s.crest = 0;
                final = sweep_to_crest(&s, AF2_NEAR, 0, wreach);
                found = s.crest && s.inside;
                // The wide sweep's ends are only edges of a search, not of the lens's travel, and
                // a crest just past one shows itself there: FV only FALLS from where the sweep
                // began (the crest is at or past the FAR edge, and the sweep's return has climbed
                // back up to it), or still RISES where it ran out of reach (the crest is past the
                // NEAR edge). Measured on an SSC377D with a pelco-xm lens board at the x1.0 stop:
                // the board left focus 4.5 s off, the return climbed from 43 to 412 at the FAR edge,
                // and the pass then reported no contrast and drove the lens back to the blur.
                // So follow the crest the way it lies, as the short window does, until a sweep
                // sees it fall away: from the return's landing FAR, or on NEAR past the edge.
                int dir = AF2_NEAR;
                unsigned seen = s.crest ? s.crest_v : 0;   // the crest this sweep saw, if any
                for (int n = 0; n < 4 && !found && !cancelled(&s) && now(&s) < s.deadline; n++) {
                    if (s.rising_end) {
                        s.base_v = s.start_v;   // the rise so far counts: it climbed from there
                    } else if (n == 0 && s.crest && s.fell_first) {
                        dir = AF2_FAR;          // behind the FAR edge, where the return now stands
                    } else {
                        break;
                    }
                    s.crest = 0;
                    final = sweep_to_crest(&s, dir, 0, more);
                    s.base_v = 0;
                    // FV only falls ahead: the lens is on the crest (it fell away behind it too),
                    // and the return has landed back on it.
                    found = s.crest && (s.inside || s.fell_first);
                    // FV neither rose nor fell going FAR from the crest the return climbed onto:
                    // the lens is held at the FAR end stop, on that crest. At the x1.0 stop of the
                    // SSC377D's pelco-xm lens the crest is a pulse or two short of it (traced:
                    // flat at 466 for 11 s, then `failed` and the lens driven back to the blur).
                    // Judged by the stopped reading the sweep ends on, against the crest seen.
                    if (!found && dir == AF2_FAR && !s.crest && !s.rising_end && seen &&
                        (long)final * 100 >= (long)seen * 90) {
                        found = 1;
                        s.crest_v = final;
                    }
                }
            }
        }
    }

    // No crest anywhere: the pass measured nothing, and the best guess at focus is the one the
    // board's own tracking made. Put the lens back there rather than leave it on whichever noisy
    // sample was highest. Bounded by the deadline like every other move.
    // (A rise that never fell inside a window is not a crest: its "top" is only the sweep's edge.)
    // The first sweep goes FAR from wherever the board left the gear's slack, which may take up
    // to one backlash of that sweep's drive without moving the lens, counted as travel. So the
    // start lies between s.pos and one backlash FAR of it: aim at the middle, half a backlash of
    // doubt either way rather than a whole one.
    if (!found && s.pos != 0 && !cancelled(&s) && now(&s) < s.deadline) {
        drive_focus(&s, -s.pos + p->backlash_ms / 2);  // bounded by the deadline itself
        final = fv_med(&s);
    }

    p->out_peak_fv = final;
    p->out_peak_seen = s.peak_seen;
    p->out_found_crest = found;
    p->out_crest_fv = found ? s.crest_v : 0;          // the sweep that found it was the last one
    p->out_landed_pos = s.pos;                        // relative to the start, for the log
    motor(&s, AF2_STOP);
    return final;
}
