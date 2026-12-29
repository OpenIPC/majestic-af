// Contrast autofocus: drive the focus motor while watching the ISP's
// per-frame focus statistic, stop on the peak. The statistic comes through
// sdk_get_focus_value() (vendor-neutral; HiSilicon gen4 implements it from
// the BE AF zone grid), the motor through a UART protocol chosen at runtime
// from ptz.actuator — the XiongMai near-Pelco variant or standard
// Pelco-D. The wire itself is proto.c; the port and its arbitration, motion.c.
//
// The search itself lives in af2.c (a continuous UART lens) or af3.c (a
// microstep lens). The 85H50AI's lens MCU tracks focus through a zoom by
// itself and leaves it close to the crest, so af2 searches a short window
// around wherever the lens is, after the MCU has finished (af2.h). The scene's
// achievable maximum is not known in advance (the ceiling swings ~20x between
// daylight FV ~4000 and dusk ~250 on the same view), so nothing here compares
// against an absolute target.
//
// Serialisation: there is nothing to serialise against any more. motion.c owns
// the port outright — this pass drives the motor through motion_engine_drive(),
// which stands aside the instant an operator touches the pad. The WebUI's
// btzoom/btzoom-xm scripts, and the /tmp/btzoom.lock they were arbitrated with,
// are gone; a lock could never have made a three-step movement (drive, wait,
// stop) atomic against a second writer anyway.

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

// The restoring magnification sink is referenced WEAKLY, and the pragma has to
// precede the ABI header so the attribute lands on the first declaration of the
// symbol in this file. It is the first seam added since the contract was
// frozen, and the core and the plugin are not always updated in one step: a
// strong reference would make RTLD_NOW refuse this .so against a core that
// predates it, so a camera whose lens worked would lose the motor driver
// outright in exchange for an accurate age_ms. Weak keeps that trade the right
// way up — where the core is older the pointer is null and af_zoom_restore()
// falls back to sdk_set_zoom_mag(), which is exactly today's behaviour.
#pragma weak sdk_set_zoom_mag_restored
#pragma weak sdk_get_focus_zones

#include <majestic/af.h>
#include <majestic/af2.h>
#include <majestic/af3.h>
#include <majestic/af_algorithm.h>
#include <majestic/af_blind_seek.h>
#include <majestic/af_plugin_abi.h>   // HAL seams imported from the core: sdk_get_focus_value,
                                       // sdk_set_zoom_mag, config_get_*
#include <majestic/log.h>

#include "afsweep.h"
#include "frame.h"
#include "motion.h"
#include "proto.h"
#include "settings.h"

// Timing budget of a pass. Guarded so the offline model harness (tests) can
// compress a full pass into milliseconds without patching the source; the
// values below are the production ones and are unchanged when nothing overrides
// them.
#ifndef AF_TOTAL_BUDGET_MS
// A hard cap, not a target. af3's full-travel sweep on a step lens takes tens of seconds; af2's
// search around the board's own focus takes ~5 s, ~15 s when it has to widen.
#define AF_TOTAL_BUDGET_MS 90000
#endif
// The smallest reading an af3 crest may peak at (Af3Params.min_peak).
#ifndef AF3_MIN_PEAK
#define AF3_MIN_PEAK 64
#endif
#ifndef AF_SAMPLE_MS
#define AF_SAMPLE_MS 60
#endif
#ifndef AF_SETTLE_MS
#define AF_SETTLE_MS 160
#endif
// af3 (step lens) timing: one sensor frame, and how many frames to let the lens settle after a
// move before the focus statistic can be trusted (the ~300 ms post-move transient is gone by ~7
// frames at 25 fps; 5 balances that against pass time). Overridable so a host test can shrink them.
#ifndef AF_FRAME_MS
#define AF_FRAME_MS 40
#endif
#ifndef AF_SETTLE_FRAMES
#define AF_SETTLE_FRAMES 5
#endif
// af2's short search window and the lens's reversal slack; 0 takes af2's measured defaults (af2.h).
// Guarded like the timings above so the host test can run a whole pass in milliseconds.
#ifndef AF_WINDOW_MS
#define AF_WINDOW_MS 0
#endif
#ifndef AF_BACKLASH_MS
#define AF_BACKLASH_MS 0
#endif


static pthread_mutex_t af_mu = PTHREAD_MUTEX_INITIALIZER;
static bool af_running_flag = false;
// The worker has finished its pass and is only watching for the lens MCU's late focus move
// (af_watch_late_move): the status endpoint reports the pass's result, not "running".
static volatile bool af_watching = false;
static bool af_settle_first = false;
// Preemption: a fresh zoom while a pass runs sets af_cancel (the pass abandons its now-stale
// moves and drops the UART lock so the zoom can proceed) and requests one more pass, settled,
// for the new magnification. All three are written under af_mu; af_cancel is read lock-free by
// the running pass through the af2 cancel hook.
static volatile int af_cancel = 0;
static bool af_restart_pending = false;
static bool af_restart_settle = false;
static char af_result[96] = "idle";

// Plugin lifecycle: the worker (transient, one per pass) and the magnification
// reader (persistent) are JOINABLE, and af_engine_stop() joins both before the
// core dlclose()s this .so — a detached thread outliving the unmap would fault.
// af_shutdown refuses new work during teardown; af_reader_stop ends the reader's
// poll loop. All reset by af_engine_start() on (re)load.
static pthread_t af_worker;
static bool af_worker_valid = false;
static pthread_t af_reader;
static bool af_reader_valid = false;
static volatile int af_reader_stop = 0;
static volatile int af_shutdown = 0;

// The focus position the last pass landed at, and the magnification it was measured at. Only a
// step lens (af3) has one — its microstep count from the near stop; af2 keeps none. Touched only
// by the single running pass, so no lock. < 0 = unknown. af_last_mag also tells a pass whether
// the zoom has moved since the last one.
static long af_focus_pos = -1;
static int af_focus_dir = 0;   // the side the lens arrived at af_focus_pos from (+1 FAR, -1 NEAR)
// A focus position saved in an EARLIER boot (af_zoom_restore), with the magnification it
// was taken at: not believed as such, but a backend that homes focus at every open can
// still go back to it (af_engine_start, Actuator.homes_focus). -1 = none.
static long af_prev_fpos = -1;
static float af_prev_fmag = -1.0f;
static int af_prev_fdir = 0;   // the side af_prev_fpos was arrived at from (+1 FAR, -1 NEAR)
static char af_prev_boot[48] = "";   // the boot it was saved in: written back unchanged
static float af_last_mag = -1.0f;
// Last step-lens (af3) pass's peak focus value, so a warm re-AF can tell "still in focus, hold" from
// "defocused, search" without moving the lens off a razor-thin crest. 0 = no trusted focus yet.
static unsigned af3_last_peak = 0;
// The same for a sweep, in frame_fv's scale.
static unsigned sweep_last_fv = 0;

// The after-zoom booking lives HERE, under af_mu, rather than beside the
// motion state it is timed from. It has to: motion.c would have to drop its
// own lock before calling in, and a manual focus arriving in that gap could
// clear a booking that had already been handed over and was about to run --
// which is exactly the pass this change exists to stop from running. Owning
// the flag and the decision to act on it in one critical section leaves no
// such gap. 0 = nothing booked.
static long af_book_at = 0;
// Bumped by every manual focus. A booking is taken at one value and refused if
// it has moved since: the watchdog reads it, decides, and calls in without
// holding its own lock, and that gap is long enough for an operator to set
// focus by hand between the two.
static unsigned af_focus_seq = 0;

bool af_available(void) {
    return config_get_boolean("ptz", "enabled");
}

static char af_status_copy[128] = "idle";

static void af_set_result(const char *s) {
    pthread_mutex_lock(&af_mu);
    snprintf(af_result, sizeof(af_result), "%s", s);
    pthread_mutex_unlock(&af_mu);
}

static void af_set_progress(const char *step, unsigned fv, unsigned peak) {
    pthread_mutex_lock(&af_mu);
    snprintf(af_result, sizeof(af_result), "running step=%s fv=%u peak=%u",
             step && *step ? step : "search", fv, peak);
    pthread_mutex_unlock(&af_mu);
}

const char *af_status(void) {
    if (af_running_flag && !af_watching) {
        pthread_mutex_lock(&af_mu);
        if (strncmp(af_result, "running ", 8) == 0) {
            snprintf(af_status_copy, sizeof(af_status_copy), "%s", af_result);
            pthread_mutex_unlock(&af_mu);
            return af_status_copy;
        }
        pthread_mutex_unlock(&af_mu);
        return "running";
    }
    // A shut port is not idleness. Focus and zoom share one descriptor, so while
    // it is closed there is no autofocus at all -- and this endpoint was the last
    // place that said otherwise: `idle` is what it answered on a camera that
    // could not move its lens, with only the word `closed` inside the /ptz
    // capability line to contradict it. Reported with the string a pass that
    // hits the same condition already uses, so every reader that words one
    // words the other.
    if (af_available() && !motion_is_open()) {
        return "failed: focus port is not open";
    }
    pthread_mutex_lock(&af_mu);
    snprintf(af_status_copy, sizeof(af_status_copy), "%s", af_result);
    pthread_mutex_unlock(&af_mu);
    return af_status_copy;
}

static long now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000L + ts.tv_nsec / 1000000L;
}

static void msleep(long ms) { usleep(ms * 1000); }


// --- zoom magnification reader ----------------------------------------------
// The XiongMai lens MCU reports its absolute zoom magnification upstream on the
// focus UART's RX line as ASCII "X<ratio> " (e.g. "X3.2 "), but only while the
// zoom motor is moving. This thread reads that stream on the descriptor motion.c
// owns and caches the latest value for the OSD `%@` token. The value persists
// between zooms (the lens stays where it was); -1 until the first report after
// boot.

static pthread_mutex_t af_zoom_mu = PTHREAD_MUTEX_INITIALIZER;
static float af_zoom_value = -1.0f;
static long af_zoom_ts = 0;   // now_ms() of the last magnification update (0 = never)

float af_zoom_mag(void) {
    pthread_mutex_lock(&af_zoom_mu);
    float v = af_zoom_value;
    pthread_mutex_unlock(&af_zoom_mu);
    return v;
}

// Milliseconds since the magnification last changed, or a large number if never seen. The
// MCU only reports while zoom moves, so a fresh value means a zoom just happened; a stale
// value is still the correct current zoom (the lens has not moved).
long af_zoom_age(void) {
    pthread_mutex_lock(&af_zoom_mu);
    long ts = af_zoom_ts;
    pthread_mutex_unlock(&af_zoom_mu);
    return ts ? now_ms() - ts : 1 << 30;
}

// Where the zoom position is kept across a restart.
//
// The lens reports its magnification perfectly well -- it is what the OSD's
// "x2.7" shows -- but only WHILE the zoom motor is turning, so the value is
// learned on movement and never polled. Holding it in memory alone therefore
// throws away a fact about the hardware that did not change: restart majestic
// and the camera no longer knows where its own lens is, until somebody happens
// to zoom.
//
// That is not a cosmetic loss: the OSD and /zoom show it, and a pass compares
// against it to tell whether the zoom has moved since the last focus.
// Overridable so the host test can point it at a temp file, the way the AF_*_MS
// timing constants are overridable for the offline model.
#ifndef AF_ZOOM_STATE
#define AF_ZOOM_STATE "/etc/majestic-af.zoom"
#endif
// Written only once the lens has been still this long, so a zoom that sweeps
// through a dozen reported ratios costs one write and not a dozen. /etc is the
// jffs2 overlay on these boards, and an operator zooms a handful of times a day.
#define AF_ZOOM_SETTLE_MS 3000

// Waking the lens MCU is not a one-shot.
//
// After a cold power-up the MCU accepts NO Pelco command until it has seen the
// vendor wake blob -- measured on an 85H50AI, twelve zoom pulses moved nothing
// and reported nothing, and the same twelve moved the lens two pulses after the
// blob. It is not receptive to the blob immediately either: one sent when the
// plugin loads, ~12 s into the boot, is ignored, and the MCU first answers
// between 45 and 60 s of uptime. So the blob is re-sent until the lens speaks.
//
// "The lens has spoken" is af_zoom_ts: the MCU reports its magnification while
// the zoom motor turns, and nothing else stamps that this run. Bounded, because
// a protocol whose MCU never reports at all (pelco-d) would otherwise re-send
// for ever; the cap covers the measured window several times over.
#ifndef AF_WAKE_RETRY_MS
#define AF_WAKE_RETRY_MS 2000
#endif
#define AF_WAKE_TRIES 60

static long af_wake_next = 0;
static int af_wake_left = 0;
static bool af_wake_said = false;
static bool af_lens_spoke = false;   // a framed report arrived (af_zoom_mu)
static bool af_lens_answered = false; // the Anjoy board's 0x51 arrived (af_zoom_mu)

// From the lens board's first byte to the focus pass: it takes commands about
// half a second later, and at boot auto-exposure is still settling.
#ifndef AF_WAKE_FOCUS_MS
#define AF_WAKE_FOCUS_MS 5000
#endif

static void af_wake_retry(void) {
    if (af_wake_left <= 0) {
        return;
    }
    pthread_mutex_lock(&af_zoom_mu);
    bool spoke = af_zoom_ts || af_lens_spoke;
    bool answered = af_lens_answered;
    pthread_mutex_unlock(&af_zoom_mu);
    if (answered && motion_own_focus()) {
        spoke = true;   // the statistics stream keeps it unlocked
    }
    if (spoke) {
        af_wake_left = 0;   // the lens has answered; it is awake
        return;
    }
    long t = now_ms();
    if (t < af_wake_next) {
        return;
    }
    af_wake_next = t + AF_WAKE_RETRY_MS;
    if (!af_wake_said) {
        af_wake_said = true;
        log_i("autofocus: waking the lens MCU");
    }
    if (--af_wake_left == 0) {
        // Not necessarily broken: a protocol whose MCU only ever listens, or an
        // operator who has not touched the zoom, looks exactly like this.
        log_w("autofocus: the lens has not reported after %d wake attempts",
              AF_WAKE_TRIES);
    }
    motion_wake_blob();
}

static float af_zoom_saved = -1.0f;   // last value actually written out
static float af_zoom_failed = -1.0f;  // value whose write failed, so it is not retried
static long af_zoom_dirty_at = 0;     // when the live value last moved (0 = clean)

// The focus position is kept for the same reason the magnification is: a lens
// with no focus-position sensor knows it only by dead reckoning, and a restart
// throws that away. (Only a step lens has one to keep; af2 carries none.)
//
// Published here by the worker at the end of a pass, so the reader thread can
// write it out without reaching into the pass's own lockless bookkeeping.
static pthread_mutex_t af_fpos_mu = PTHREAD_MUTEX_INITIALIZER;
static long af_fpos_pub = -1;         // position to persist (< 0 = nothing to say)
static float af_fmag_pub = -1.0f;     // the magnification it was measured at
static int af_fdir_pub = 0;           // the side the lens arrived at it from (+1 FAR, -1 NEAR)
static bool af_fpos_dirty = false;

// A position is only meaningful with the magnification it was taken at: zooming
// mechanically displaces the focus element, so a carried position is trusted
// only for a same-zoom re-AF (see af_last_mag).
static void af_focus_publish(long pos, float mag, int dir) {
    pthread_mutex_lock(&af_fpos_mu);
    if (pos != af_fpos_pub || mag != af_fmag_pub || dir != af_fdir_pub) {
        af_fpos_pub = pos;
        af_fmag_pub = mag;
        af_fdir_pub = dir;
        af_fpos_dirty = true;
    }
    pthread_mutex_unlock(&af_fpos_mu);
}

// The position we held is no longer true of the lens. Unlike the publish above
// this ALWAYS marks the record stale, because the in-memory pair is often
// already (-1, -1) -- a boot that withheld the saved position leaves it that way
// -- while the FILE still holds a real one, eligible for a later restore within
// the same boot. Nothing else would ever rewrite it.
static void af_focus_invalidate(void) {
    pthread_mutex_lock(&af_fpos_mu);
    af_prev_fpos = -1;   // the hand move, or the failed pass, makes it a lie too
    af_fpos_pub = -1;
    af_fmag_pub = -1.0f;
    af_fdir_pub = 0;
    af_fpos_dirty = true;
    pthread_mutex_unlock(&af_fpos_mu);
}

// Does the saved focus position belong to THIS boot?
//
// It has to, because the lens MCU exercises both motors at power-up, before
// Linux userspace exists. Measured on an 85H50AI they come back to where they
// were -- which is why the saved MAGNIFICATION is trusted unconditionally (a
// zoom parked mid-range at 2.6 read 2.6 again after a power cycle). The focus
// half of that measurement rests on a contrast statistic that a night scene
// renders nearly blind, so it is the weaker claim, and a wrong seed sends the
// search off from a fiction.
//
// Uptime cannot answer this. The plugin is loaded whenever ptz.enabled
// turns on or the pipeline is rebuilt, which is routinely long after boot, so a
// camera that power-cycled and had its lens enabled an hour later would look
// exactly like a restart. The kernel's per-boot UUID does answer it: it is
// regenerated on every boot and survives any number of majestic restarts within
// one. Unreadable, absent, or written by a build that did not record it -> the
// position is not trusted.
#ifndef AF_BOOTID_PATH
#define AF_BOOTID_PATH "/proc/sys/kernel/random/boot_id"
#endif
#define AF_BOOTID_MAX 48

static void af_boot_id(char *out, size_t n) {
    out[0] = 0;
    FILE *f = fopen(AF_BOOTID_PATH, "r");
    if (!f) {
        return;
    }
    if (!fgets(out, (int)n, f)) {
        out[0] = 0;
    }
    fclose(f);
    for (size_t i = strlen(out); i > 0 && (out[i - 1] == '\n' || out[i - 1] == '\r');) {
        out[--i] = 0;
    }
}

// `force` skips the settle wait: teardown has to take whatever is dirty now,
// because there is no later.
// The kernel's boot id is a UUID (8-4-4-4-12 hex). Anything else in the file -- the "-" a
// build writes when it could not read one, or a damaged line -- identifies no boot at all.
static bool af_boot_id_valid(const char *s) {
    if (strlen(s) != 36) {
        return false;
    }
    for (int i = 0; i < 36; i++) {
        bool dash = i == 8 || i == 13 || i == 18 || i == 23;
        char c = s[i];
        if (dash ? c != '-' : !((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') ||
                               (c >= 'A' && c <= 'F'))) {
            return false;
        }
    }
    return true;
}

static void af_zoom_persist(bool force) {
    pthread_mutex_lock(&af_zoom_mu);
    float v = af_zoom_value;
    long dirty = af_zoom_dirty_at;
    pthread_mutex_unlock(&af_zoom_mu);

    pthread_mutex_lock(&af_fpos_mu);
    long fpos = af_fpos_pub;
    float fmag = af_fmag_pub;
    int fdir = af_fdir_pub;
    bool fdirty = af_fpos_dirty;
    // A previous boot's position still waiting for a lens that homes (af_adopt_prev_focus)
    // is written back exactly as it was, boot and all: a zoom write in the meantime must not
    // replace it with "unknown", or the next boot has nothing to restore.
    char keep_boot[48] = "";
    if (fpos < 0 && af_prev_fpos >= 0) {
        fpos = af_prev_fpos;
        fmag = af_prev_fmag;
        fdir = af_prev_fdir;
        snprintf(keep_boot, sizeof keep_boot, "%s", af_prev_boot);
    }
    pthread_mutex_unlock(&af_fpos_mu);

    // Either half can be what makes the file stale. The zoom half keeps its
    // settle wait (a sweep reports a dozen ratios and must cost one write); the
    // focus half is published once per pass and needs none.
    bool zoom_new = dirty && v > 0.0f && v != af_zoom_saved && v != af_zoom_failed;
    if (!zoom_new && !fdirty) {
        return;
    }
    if (zoom_new && !force && now_ms() - dirty < AF_ZOOM_SETTLE_MS) {
        return;   // still moving; wait for the lens to come to rest
    }
    if (v <= 0.0f) {
        return;   // no magnification yet, and a position without one says nothing
    }
    // A write that failed is not a write that happened. Marking it saved would
    // leave the file holding an older position and nothing ever correcting it,
    // which is worse than having no file at all: the next start would restore a
    // magnification the lens has since left. The failed value is remembered
    // instead, so a read-only rootfs is not retried once a second forever while
    // a NEW reading still gets its chance.
    FILE *f = fopen(AF_ZOOM_STATE, "w");
    if (!f) {
        af_zoom_failed = v;
        log_w("autofocus: cannot write %s; zoom position will not survive a restart",
              AF_ZOOM_STATE);
        return;
    }
    // Line 1 is the magnification, alone, exactly as it always was: a plugin
    // that predates the second line reads it with the same fscanf("%f") and
    // ignores the rest, so a downgrade loses the focus position and nothing else.
    // Line 2 carries the boot the position was measured in, so a later run can
    // tell a restart from a power cycle, and then the side the lens arrived at it
    // from -- a fourth word a build that predates it reads past.
    char boot[AF_BOOTID_MAX];
    if (keep_boot[0]) {
        snprintf(boot, sizeof boot, "%s", keep_boot);
    } else {
        af_boot_id(boot, sizeof boot);
    }
    bool ok = fprintf(f, "%.2f\n%ld %.2f %s %d\n", (double)v, fpos, (double)fmag,
                      boot[0] ? boot : "-", fdir < 0 ? -1 : fdir > 0 ? 1 : 0) > 0;
    if (fclose(f) != 0) {
        ok = false;   // buffered content can fail at the flush, not at the write
    }
    if (!ok) {
        af_zoom_failed = v;
        log_w("autofocus: failed to save the zoom position to %s", AF_ZOOM_STATE);
        return;
    }
    af_zoom_saved = v;
    af_zoom_failed = -1.0f;
    pthread_mutex_lock(&af_zoom_mu);
    if (af_zoom_dirty_at == dirty) {
        af_zoom_dirty_at = 0;   // a report that landed mid-write stays dirty
    }
    pthread_mutex_unlock(&af_zoom_mu);
    pthread_mutex_lock(&af_fpos_mu);
    if (af_fpos_pub == fpos && af_fmag_pub == fmag && af_fdir_pub == fdir) {
        af_fpos_dirty = false;   // a pass that landed mid-write stays dirty
    }
    pthread_mutex_unlock(&af_fpos_mu);
}

// Seed both caches from the last run. Not a measurement, so it deliberately
// does NOT stamp af_zoom_ts: the age stays "never seen this run", which is the
// truth, and /zoom goes on reporting a large age until the lens reports again.
static void af_zoom_restore(void) {
    FILE *f = fopen(AF_ZOOM_STATE, "r");
    if (!f) {
        return;
    }
    float v = 0.0f;
    long fpos = -1;
    float fmag = -1.0f;
    char saved_boot[AF_BOOTID_MAX] = "";
    int fdir = 0;   // a file from before the side was kept says nothing: 0
    int got = fscanf(f, "%f", &v);
    int got_focus = fscanf(f, "%ld %f %47s %d", &fpos, &fmag, saved_boot, &fdir);
    if (got_focus == 4) got_focus = 3;
    else fdir = 0;
    if (fdir < -1 || fdir > 1) fdir = 0;
    fclose(f);
    if (got != 1 || !(v > 0.5f && v < 40.0f)) {
        return;   // the same range the reader trusts; a corrupt file is no value
    }
    // The focus position, if this run may believe it, paired with the
    // magnification it was measured at -- a position without one is not usable.
    char boot[AF_BOOTID_MAX];
    af_boot_id(boot, sizeof boot);
    bool focus_ok = got_focus == 3 && fpos >= 0 && fpos <= 42000 && fmag >= 1.0f &&
                    fmag < 40.0f;
    pthread_mutex_lock(&af_fpos_mu);
    af_prev_fpos = -1;
    af_prev_fmag = -1.0f;
    af_prev_fdir = 0;
    if (focus_ok && boot[0] && af_boot_id_valid(saved_boot) && strcmp(boot, saved_boot)) {
        // Another boot's -- one that really recorded which ("-" or anything else that is not
        // the kernel's boot UUID says nothing): kept aside for a lens that homes
        // (af_adopt_prev_focus decides, once the backend is open and can say so).
        af_prev_fpos = fpos;
        af_prev_fmag = fmag;
        af_prev_fdir = fdir;
        snprintf(af_prev_boot, sizeof af_prev_boot, "%s", saved_boot);
    }
    pthread_mutex_unlock(&af_fpos_mu);
    if (focus_ok && boot[0] && !strcmp(boot, saved_boot)) {
        af_focus_pos = fpos;
        af_focus_dir = fdir;
        af_last_mag = fmag;
        af_focus_publish(fpos, fmag, fdir);
        pthread_mutex_lock(&af_fpos_mu);
        af_fpos_dirty = false;   // restored, not new: nothing to write back
        pthread_mutex_unlock(&af_fpos_mu);
        log_i("autofocus: focus position restored at %ld (x%.1f)",
              fpos, (double)fmag);
    }
    pthread_mutex_lock(&af_zoom_mu);
    af_zoom_value = v;
    pthread_mutex_unlock(&af_zoom_mu);
    af_zoom_saved = v;
    // Restored, not measured: the core must take the value without stamping it
    // as a fresh report, or /zoom would claim the lens had just spoken. Older
    // cores do not export that seam (the reference is weak, see the pragma at
    // the top), and there the value still lands — only its age is overstated.
    if (sdk_set_zoom_mag_restored) {
        sdk_set_zoom_mag_restored(v);
    } else {
        sdk_set_zoom_mag(v);
    }
    log_i("autofocus: zoom position restored as x%.1f", (double)v);
}

static void af_zoom_set(float v) {
    pthread_mutex_lock(&af_zoom_mu);
    af_zoom_value = v;
    af_zoom_ts = now_ms();
    af_zoom_dirty_at = af_zoom_ts;
    pthread_mutex_unlock(&af_zoom_mu);
    // Push to the CORE's cache too (sdk_set_zoom_mag is the imported seam), so the
    // OSD "%@" token and /zoom (GET) — which read from the core — reflect the
    // magnification this plugin's reader parsed. The local cache above is what
    // this plugin's own passes read through af_zoom_mag().
    sdk_set_zoom_mag(v);
}

// A backend that commands the zoom motor itself (act_ms41908) has no UART report
// to parse, so it derives magnification from its dead-reckoned zoom position and
// pushes it here — the same sink af_zoom_thread feeds. Stamping it as a fresh
// report is correct: the zoom just moved. (motion_fd() is -1 for such a backend,
// so af_zoom_thread and af_wake_retry never run and cannot contend with this.)
void af_zoom_report(float mag) {
    af_zoom_set(mag);
}

// The same backend's own thread, between reports: write a settled value out,
// which af_zoom_thread does on its poll timeout for the UART lens. Without it a
// zoom stays dirty until an orderly shutdown, and a power cut restores the
// position before it. Cheap when there is nothing new.
void af_zoom_flush(void) {
    af_zoom_persist(false);
}

// The Anjoy board answers the frame that unlocks it with a lone 0x51, then
// searches focus. Fed real statistics it settles by itself (own_focus); fed none
// it hunts until it is given a focus command, so then contact books a pass.
// Unfed, only a whole report ends the wake retries: the board has been seen to
// answer 0x51 and still ignore the next move. Awake, it reports only while the
// zoom turns.
static void af_framed_byte(PtzReport *r, bool *contact, unsigned char c) {
    if (c == 0x51 && !*contact) {
        *contact = true;
        pthread_mutex_lock(&af_zoom_mu);
        af_lens_answered = true;
        pthread_mutex_unlock(&af_zoom_mu);
        if (motion_own_focus()) {
            log_i("autofocus: the lens board answered");
        } else {
            log_i("autofocus: the lens board answered; focusing in %d ms", AF_WAKE_FOCUS_MS);
            af_book_after_zoom(now_ms() + AF_WAKE_FOCUS_MS, af_focus_gen());
        }
    }
    if (ptz_report_feed(r, c)) {
        pthread_mutex_lock(&af_zoom_mu);
        af_lens_spoke = true;
        pthread_mutex_unlock(&af_zoom_mu);
        float mag;
        if (ptz_report_zoom(r, &mag)) {
            af_zoom_set(mag);
        }
    }
}

static void *af_zoom_thread(void *arg) {
    (void)arg;
    // The port belongs to motion.c, which opened it O_RDWR and set the line up
    // once. Reading from the same descriptor the writer uses is what keeps a
    // second tcsetattr from reconfiguring the line behind it mid-move.
    int fd = motion_fd();
    if (fd < 0) {
        return NULL;
    }

    // Accumulate an "X<ratio>" token: reset on 'X', append printable bytes, and parse when a
    // space/NUL/newline closes it. A malformed run just resets. Each wake DRAINS the port so
    // the latest report always wins even if several arrived during one fast zoom.
    unsigned char buf[256], acc[16];
    int accn = 0;
    const bool framed = ptz_proto_framed_reports(ptz_proto(config_get_string("ptz", "actuator")));
    PtzReport report = {.n = 0};
    bool contact = false;
    // poll's 1 s timeout doubles as the teardown check interval: af_engine_stop()
    // sets af_reader_stop and joins, so the reader exits within ~1 s of a reload.
    while (!af_reader_stop) {
        struct pollfd p = {.fd = fd, .events = POLLIN};
        const short dead = POLLHUP | POLLERR | POLLNVAL;
        if (poll(&p, 1, 1000) <= 0 || !(p.revents & (POLLIN | dead))) {
            // The 1 s timeout is also when a settled value gets written out.
            // Here rather than in af_zoom_set() so the file write stays off the
            // parsing path, and off this thread's hot loop while a zoom is
            // actually reporting.
            af_zoom_persist(false);
            af_wake_retry();
            continue;
        }
        int n;
        while ((n = read(fd, buf, sizeof(buf))) > 0) {   // drain everything available
        for (int i = 0; i < n; i++) {
            unsigned char c = buf[i];
            if (framed) {
                af_framed_byte(&report, &contact, c);
            } else if (c == 'X') {
                acc[0] = 'X';
                accn = 1;
            } else if (accn > 0) {
                if (c == ' ' || c == '\0' || c == '\r' || c == '\n') {
                    acc[accn] = 0;
                    float v = atof((char *)acc + 1);
                    if (v > 0.5f && v < 40.0f) {
                        af_zoom_set(v);
                    }
                    accn = 0;
                } else if (((c >= '0' && c <= '9') || c == '.') && accn < (int)sizeof(acc) - 1) {
                    acc[accn++] = c;
                } else {
                    accn = 0; // not a magnification token
                }
            }
        }
        }
        // A hung-up tty (a getty restarting on the same port) polls readable
        // and reads 0 for good: without this the thread spun on it at full
        // CPU, hearing nothing. The port is opened again under the same
        // descriptor; until that works, wait as a quiet line does.
        if (n == 0 || (n < 0 && errno != EAGAIN && errno != EINTR) || (p.revents & dead)) {
            // Paced either way: a port hung up again at once must not turn
            // this into a loop of reopens and warnings.
            accn = 0;
            if (motion_port_revive()) {
                msleep(200);
            } else {
                msleep(1000);
                af_zoom_persist(false);
                af_wake_retry();
            }
        }
    }
    return NULL;   // the descriptor is motion.c's; it closes it
}

// Bring the motor up: open the port (motion.c) and start the magnification
// reader on it. Called from the plugin's constructor at load and again after a
// reload, so it resets the teardown flags. The reader is JOINABLE —
// af_engine_stop() joins it before the core dlclose()s this .so.
bool af_alive(void) {
    return !af_shutdown;
}

// Spawn the magnification reader, once. Guarded by af_mu because motion_ready()
// can reach it from an HTTP thread on a late open while the constructor path is
// doing the same thing, and af_reader_valid is what teardown reads to decide
// whether there is anything to join.
void af_reader_ensure(void) {
    pthread_mutex_lock(&af_mu);
    if (af_reader_valid || af_shutdown || motion_fd() < 0) {
        pthread_mutex_unlock(&af_mu);
        return;
    }
    af_reader_stop = 0;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 0x10000);
    if (pthread_create(&af_reader, &attr, af_zoom_thread, NULL)) {
        log_e("autofocus: cannot start zoom reader");
    } else {
        af_reader_valid = true;
    }
    pthread_attr_destroy(&attr);
    pthread_mutex_unlock(&af_mu);
}

// A focus position from an earlier boot (OpenIPC/majestic-af#36), offered to the backend and
// believed only when it says it took it AND it homes focus at every open -- a stepper that has
// just found its near stop again, not the 85H50AI's MCU, which moves its motors at power-up
// (see af_boot_id). A backend that is not open yet keeps the seed for its open, so this is
// asked again at the start of every pass until it can say; the candidate stays pending (and
// is written back unchanged by af_zoom_persist) until then, or until a manual focus move or a
// failed pass makes it meaningless (af_focus_invalidate).
static void af_adopt_prev_focus(void) {
    pthread_mutex_lock(&af_fpos_mu);
    long pos = af_prev_fpos;
    float mag = af_prev_fmag;
    int dir = af_prev_fdir;
    pthread_mutex_unlock(&af_fpos_mu);
    if (pos < 0 || af_focus_pos >= 0) {
        return;
    }
    if (!motion_seed_focus(pos, dir) || !motion_focus_rehomes()) {
        return;   // not open, not homing, or out of this lens's range: stays pending
    }
    pthread_mutex_lock(&af_fpos_mu);
    bool still = af_prev_fpos == pos;   // not invalidated in the meantime
    af_prev_fpos = -1;
    pthread_mutex_unlock(&af_fpos_mu);
    if (!still) {
        return;
    }
    af_focus_pos = pos;
    af_focus_dir = dir;
    af_last_mag = mag;
    af_focus_publish(pos, mag, dir);
    pthread_mutex_lock(&af_fpos_mu);
    af_fpos_dirty = false;   // the file already holds it
    pthread_mutex_unlock(&af_fpos_mu);
    log_i("autofocus: focus position restored at %ld (x%.1f) from the previous boot; "
          "the lens homes", pos, (double)mag);
}

void af_engine_start(void) {
    if (!af_available()) {
        return;   // no focus motor declared: nothing to own and nothing to read
    }
    af_reader_stop = 0;
    af_shutdown = 0;
    motion_reset();   // a previous teardown latched the port shut
    af_wake_left = AF_WAKE_TRIES;
    af_wake_next = 0;
    af_wake_said = false;
    pthread_mutex_lock(&af_zoom_mu);
    af_lens_spoke = false;
    af_lens_answered = false;
    pthread_mutex_unlock(&af_zoom_mu);
    // Before anything can ask: put back what the last run measured. The lens
    // has not moved since, so this is current rather than stale.
    af_zoom_restore();
    // motion_ready(), not motion_start(): it sends the wake blob and starts the
    // reader on success, and -- the point -- a failure here is no longer the
    // verdict for the whole run. Every verb asks again.
    motion_ready();
    // Hand the restored magnification to a dead-reckoning backend so it re-anchors
    // its zoom origin (the stepper held position with no power) and reports from
    // the first move, instead of leaving /zoom on the stale restored value until
    // the operator drives fully wide. A no-op for the UART MCU, which is absolute.
    // Harmless if the port has not opened yet: the backend remembers the seed and
    // applies it on open.
    float restored = af_zoom_mag();
    if (restored >= 1.0f) {
        motion_seed_zoom(restored);
    }
    // And the focus position, where this boot has one: a backend that homes its
    // focus at open takes the lens back there (OpenIPC/firmware#2385: after every
    // restart the dome came up on the near stop, blurred, until a pass ran).
    if (af_focus_pos >= 0) {
        motion_seed_focus(af_focus_pos, af_focus_dir);
    } else {
        af_adopt_prev_focus();
    }
}

// Revive the engine if a prior af_engine_stop() tore it down but this .so was
// never actually unmapped. The core keeps a second, RTLD_GLOBAL handle on this
// library to resolve the HAL seams, so when a pipeline rebuild reloads the
// plugin the dlclose() does not unmap it and the follow-up dlopen() returns the
// SAME mapping WITHOUT re-running the constructor -- af_engine_start() (which the
// constructor calls) never re-runs, motion_reset() never clears the teardown
// latch, and the motor stays shut with /ptz answering "unavailable" until a full
// restart. Symptom on the MS41908M board: change any ptz or pipeline
// setting in the WebUI and the PTZ pad goes dead.
//
// So bring it back here, driven by the first af_plugin_call after the reload --
// the pad polls /autofocus/status at mount, and every verb comes through too.
// Idempotent while the engine is up (the common case, a cheap flag read), and
// the claim under af_mu keeps two racing HTTP threads from both reviving it.
void af_engine_ensure(void) {
    pthread_mutex_lock(&af_mu);
    bool revive = af_shutdown;
    if (revive) {
        af_shutdown = 0;   // claim it; a racing caller now sees the engine as up
    }
    pthread_mutex_unlock(&af_mu);
    if (revive) {
        af_engine_start();
    }
}

// --- the pass ---------------------------------------------------------------

static bool fv_sample(unsigned *fv) {
    unsigned v, sum = 0, n = 0;
    for (int i = 0; i < 2; i++) {
        if (sdk_get_focus_value(&v)) {
            sum += v;
            n++;
        }
        msleep(AF_SAMPLE_MS / 2);
    }
    if (!n) {
        return false;
    }
    *fv = sum / n;
    return true;
}

// The focus search itself lives in af2.c. af.c owns the actuator, the focus statistic,
// the lock and the thread; it hands af2 those four operations through an AfIO.
static void af_io_drive(void *ctx, int dir) {
    (void)ctx;
    if (!motion_engine_drive(dir)) {
        // The wire belongs to an operator, or the write failed. Either way this
        // move did not happen, and af2 must not go on sampling and
        // dead-reckoning as though it had -- the rest of the pass would be
        // fiction, and the lens would start obeying it again the moment the
        // operator let go. Abandon it; a zoom still dirty books another.
        af_preempt_always();
    }
}
static unsigned af_io_fv(void *ctx) {
    // A single raw read: af2 medians several of these per sweep point (fv_samples),
    // which rejects transient bright frames far better than averaging two here would.
    (void)ctx;
    unsigned v;
    return sdk_get_focus_value(&v) ? v : 0;
}
// afsweep's hooks: the frame clock, the per-frame statistic and one timed burst. A burst turns
// for ptz.lensSweepTurn of the frame, as the sweep's lag was measured with, at
// ptz.lensSweepStepHz, the rate the focus motor keeps count at (Reolink E340: 75 %, 400).
static long af_sweep_rot_us;
static bool af_io_wait_frame(void *ctx) { (void)ctx; return frame_wait(); }
static bool af_io_frame_fv(void *ctx, unsigned *v) { (void)ctx; return frame_fv(v); }
static int af_io_step_timed(void *ctx, int dir, int n) {
    (void)ctx;
    int moved = motion_focus_step_timed(dir, n, af_sweep_rot_us);
    if (moved < 0) {
        af_preempt_always();
        return 0;
    }
    return moved;
}
static long af_io_now(void *ctx) {
    (void)ctx;
    return now_ms();
}
static void af_io_sleep(void *ctx, long ms) {
    (void)ctx;
    msleep(ms);
}
static long af_io_pulse_ms(void *ctx, int dir, long ms) {
    (void)ctx;
    long moved = motion_engine_pulse(dir, ms);
    if (moved < 0 && dir != 0 && ms > 0) {
        af_preempt_always();
    }
    return moved;
}

/*
 * Compute floor-normalized contrast for one ISP AF filter bank (`field`: 1 = h2,
 * 3 = v2): attenuates highlight-clipped glare zones, subtracts the bank's
 * bottom-half background noise pedestal (`floor50`), and scales excess in
 * `top25` relative to `floor50 + 64`. Keeps a noisy pedestal in one bank (e.g.
 * high-gain night vertical noise) from drowning out sharp edge contrast in the
 * other bank.
 */
static unsigned zone_bank_contrast(const unsigned short *zones, unsigned rows,
                                     unsigned cols, unsigned r_start, unsigned field) {
    unsigned long scores[512];
    unsigned count = 0;
    for (unsigned r = r_start; r < rows && count < 512; r++) {
        for (unsigned c = 0; c < cols && count < 512; c++) {
            const unsigned short *z = &zones[(r * cols + c) * AF_ZONE_FIELDS];
            unsigned long val = (unsigned long)z[field];
            unsigned hlcnt = z[5];
            if (hlcnt > 0) {
                val /= (1U + hlcnt / 4U);
            }
            scores[count++] = val;
        }
    }
    if (count == 0) {
        return 0;
    }
    for (unsigned i = 1; i < count; i++) {
        unsigned long v = scores[i];
        unsigned j = i;
        while (j > 0 && scores[j - 1] > v) {
            scores[j] = scores[j - 1];
            j--;
        }
        scores[j] = v;
    }
    unsigned floor_n = count / 2U;
    if (floor_n == 0) floor_n = 1U;
    unsigned long long fsum = 0;
    for (unsigned i = 0; i < floor_n; i++) {
        fsum += scores[i];
    }
    unsigned long long floor50 = fsum / floor_n;

    unsigned top_start = (count * 3U) / 4U;
    if (top_start >= count) top_start = count - 1U;
    unsigned long long tsum = 0;
    for (unsigned i = top_start; i < count; i++) {
        tsum += scores[i];
    }
    unsigned long long top25 = tsum / (count - top_start);
    if (top25 <= floor50) {
        return 0;
    }
    unsigned long long norm = (1000ULL * (top25 - floor50)) / (floor50 + 64ULL);
    if (norm > 0x7FFFFFFFULL) norm = 0x7FFFFFFFULL;
    return (unsigned)norm;
}

/*
 * In-process zone-grid sharpness scorer using sdk_get_focus_zones() (weak).
 * Scores floor-normalized edge contrast across h2 and v2 so high-gain dark
 * pedestals cannot mask or invert the sharp peak. Returns 0 if absent/failed.
 */
static unsigned af_io_sharpness(void *ctx) {
    (void)ctx;
    if (!sdk_get_focus_zones) {
        return 0;
    }
    unsigned short zones[512 * AF_ZONE_FIELDS];
    unsigned rows = 0, cols = 0;
    if (!sdk_get_focus_zones(zones, 512 * AF_ZONE_FIELDS, &rows, &cols) ||
        rows == 0 || cols == 0) {
        return 0;
    }
    unsigned r_start = (rows >= 8) ? 1 : 0;   /* skip top OSD strip */
    unsigned nh2 = zone_bank_contrast(zones, rows, cols, r_start, 1);
    unsigned nv2 = zone_bank_contrast(zones, rows, cols, r_start, 3);
    unsigned hi = nh2 > nv2 ? nh2 : nv2;
    unsigned lo = nh2 > nv2 ? nv2 : nh2;
    unsigned long long combined = 2ULL * hi + lo;
    if (combined == 0) {
        return 1U;
    }
    if (combined > 0x7FFFFFFFULL) combined = 0x7FFFFFFFULL;
    return (unsigned)combined;
}

static void af_io_progress(void *ctx, const char *phase, unsigned fv, unsigned peak) {
    (void)ctx;
    af_set_progress(phase, fv, peak);
}

static const char *ci_find_header(const char *hay, const char *end, const char *needle) {
    size_t nlen = strlen(needle);
    for (const char *p = hay; p + nlen <= end; p++) {
        if (p == hay || p[-1] == '\n') {
            size_t i = 0;
            while (i < nlen) {
                unsigned char a = (unsigned char)p[i];
                unsigned char b = (unsigned char)needle[i];
                if (a >= 'A' && a <= 'Z') a += 'a' - 'A';
                if (b >= 'A' && b <= 'Z') b += 'a' - 'A';
                if (a != b) break;
                i++;
            }
            if (i == nlen) return p + nlen;
        }
    }
    return NULL;
}

/*
 * Optional candidate gallery snapshot helper (enabled only when ptz.afSnapshots
 * is true; reads system.webPort instead of assuming port 80). Returns saved
 * byte count, or 0 on error/cancellation.
 */
static unsigned af_io_save_snapshot(void *ctx, int cand_id) {
    (void)ctx;
    if (cand_id < 0 || cand_id >= 6) return 0;

    int port = config_get_int("system", "webPort");
    if (port <= 0 || port > 65535) port = 80;

    char path[64], tmp_path[64];
    snprintf(path, sizeof path, "/tmp/peak_%d.jpg", cand_id);
    snprintf(tmp_path, sizeof tmp_path, "/tmp/peak_%d.jpg.tmp", cand_id);

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return 0;
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) fcntl(fd, F_SETFL, flags | O_NONBLOCK);

    struct sockaddr_in sin;
    memset(&sin, 0, sizeof sin);
    sin.sin_family = AF_INET;
    sin.sin_port = htons((uint16_t)port);
    sin.sin_addr.s_addr = inet_addr("127.0.0.1");

    int rc = connect(fd, (struct sockaddr *)&sin, sizeof sin);
    if (rc < 0 && errno != EINPROGRESS) {
        close(fd);
        return 0;
    }
    if (rc < 0) {
        long dl = now_ms() + 2000;
        while (!af_cancel && now_ms() < dl) {
            struct pollfd pfd = {.fd = fd, .events = POLLOUT};
            int pr = poll(&pfd, 1, 50);
            if (pr > 0) {
                int so_err = 0;
                socklen_t slen = sizeof so_err;
                if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_err, &slen) == 0 && so_err == 0) {
                    rc = 0;
                }
                break;
            }
            if (pr < 0 && errno != EINTR) break;
        }
        if (rc != 0) {
            close(fd);
            return 0;
        }
    }

    char req[128];
    int rlen = snprintf(req, sizeof req,
                        "GET /image.jpg HTTP/1.1\r\nHost: 127.0.0.1:%d\r\nConnection: close\r\n\r\n",
                        port);
    size_t sent = 0;
    long wdl = now_ms() + 2000;
    while (sent < (size_t)rlen && !af_cancel && now_ms() < wdl) {
        struct pollfd pfd = {.fd = fd, .events = POLLOUT};
        int pr = poll(&pfd, 1, 50);
        if (pr < 0 && errno != EINTR) break;
        if (pr > 0) {
            ssize_t wn = write(fd, req + sent, (size_t)rlen - sent);
            if (wn <= 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue;
                break;
            }
            sent += (size_t)wn;
        }
    }
    if (sent < (size_t)rlen) {
        close(fd);
        return 0;
    }

    FILE *fp = NULL;
    char hdr[2048];
    size_t hdr_len = 0;
    char buf[4096];
    int header_done = 0, status_ok = 0, aborted = 0;
    unsigned total_bytes = 0, content_len = 0;
    long rdl = now_ms() + 2000;

    for (;;) {
        if (af_cancel || now_ms() >= rdl) { aborted = 1; break; }
        struct pollfd pfd = {.fd = fd, .events = POLLIN};
        int pr = poll(&pfd, 1, 50);
        if (pr < 0) { if (errno == EINTR) continue; aborted = 1; break; }
        if (pr == 0) continue;

        ssize_t n = read(fd, buf, sizeof buf);
        if (n < 0) { if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue; aborted = 1; break; }
        if (n == 0) break;

        if (!header_done) {
            size_t copy = (size_t)n;
            if (hdr_len + copy >= sizeof hdr) copy = sizeof hdr - 1 - hdr_len;
            memcpy(hdr + hdr_len, buf, copy);
            hdr_len += copy;
            hdr[hdr_len] = '\0';

            char *hdr_end = strstr(hdr, "\r\n\r\n");
            if (!hdr_end) {
                if (hdr_len >= sizeof hdr - 1) { aborted = 1; break; }
                continue;
            }
            header_done = 1;
            char *line_end = strstr(hdr, "\r\n");
            if (line_end) {
                *line_end = '\0';
                if (strstr(hdr, " 200 ") != NULL ||
                    (strlen(hdr) >= 4 && strcmp(hdr + strlen(hdr) - 4, " 200") == 0)) {
                    status_ok = 1;
                } else {
                    log_w("autofocus: candidate %d snapshot failed on 127.0.0.1:%d (%s)",
                          cand_id, port, hdr);
                }
                *line_end = '\r';
            }
            if (!status_ok) { aborted = 1; break; }
            const char *cl = ci_find_header(hdr, hdr_end, "content-length:");
            if (cl) content_len = (unsigned)strtoul(cl, NULL, 10);

            fp = fopen(tmp_path, "wb");
            if (!fp) { aborted = 1; break; }
            size_t hdr_bytes_total = (size_t)(hdr_end + 4 - hdr);
            size_t hdr_bytes_before = hdr_len - copy;
            if (hdr_bytes_total > hdr_bytes_before) {
                size_t used = hdr_bytes_total - hdr_bytes_before;
                if ((size_t)n > used) {
                    size_t blen = (size_t)n - used;
                    if (fwrite(buf + used, 1, blen, fp) != blen) { aborted = 1; break; }
                    total_bytes += (unsigned)blen;
                }
            }
        } else {
            if (fwrite(buf, 1, (size_t)n, fp) != (size_t)n) { aborted = 1; break; }
            total_bytes += (unsigned)n;
        }
    }

    if (fp && fclose(fp) != 0) aborted = 1;
    close(fd);
    if (aborted || !header_done || !status_ok || total_bytes == 0 ||
        (content_len > 0 && total_bytes != content_len)) {
        unlink(tmp_path);
        return 0;
    }
    chmod(tmp_path, 0644);
    if (rename(tmp_path, path) != 0) {
        unlink(tmp_path);
        return 0;
    }
    return total_bytes;
}
// af3's step hook (microstep lens). Returns microsteps advanced; a refusal (a human took the
// wire) abandons the pass, exactly as af_io_drive does for af2 — af3 dead-reckons from what it
// commanded, so a silently dropped move would make the rest of the pass fiction.
static int af_io_step(void *ctx, int dir, int n) {
    (void)ctx;
    int moved = motion_focus_step(dir, n);
    if (moved < 0) {
        af_preempt_always();
        return 0;
    }
    return moved;
}

// Wait until the operator has stopped driving. motion.c knows this in-process
// now; it used to be inferred by watching a lock directory appear and vanish.
// A held button re-arms its deadline continuously, so the quiet window elapses
// only once the finger is off — the after-zoom pass therefore runs exactly
// once, after the zooming is over. Bounded, so a stuck caller cannot park a
// worker here for ever.
static void af_wait_settled(void) {
    long deadline = now_ms() + 8000;
    while (now_ms() < deadline && !af_cancel) {
        if (motion_idle_ms() >= 700) {
            return;
        }
        msleep(50);
    }
}

// Trajectory trace sink (see the AfParams.trace hook): one "pos,fv" line per measurement.
static void af_trace(void *ctx, long pos, unsigned fv) {
    FILE *f = ctx;
    if (f) fprintf(f, "%ld,%u\n", pos, fv);
}

// After a pass that followed a zoom: the lens MCU may still make one last focus move of its own
// (Actuator.zoom_late_ms), back onto its own curve, undoing the pass. Watch the picture until
// that window closes, and for a few reads in any case (the pass itself may have run past the
// window, and the move may have come during it); if the focus statistic falls clearly below the
// crest and stays there, the move came -- run one more pass. The reference is what the pass
// landed on, but never less than 90 % of the crest it saw: a move that came mid-pass leaves the
// landing itself low. Cheap: a statistic read every ~200 ms. A fresh zoom or a hand on the pad
// ends the watch (af_cancel), as it would end a pass. Returns 1 if it ran a second pass, with its
// outcome in *p and the FV that set it off in *trigger.
static int af_watch_late_move(AfIO *io, AfParams *p, unsigned landed, unsigned *trigger) {
    if (landed == 0) {
        return 0;
    }
    unsigned ref = landed;
    unsigned crest = (unsigned)((unsigned long long)p->out_crest_fv * 90 / 100);
    if (ref < crest) {
        ref = crest;
    }
    af_watching = true;
    int low = 0, reads = 0, redone = 0;
    while (!af_cancel && (motion_zoom_late_ms() > 0 || reads < 3)) {
        unsigned v;
        if (!fv_sample(&v)) {
            break;
        }
        reads++;
        low = (unsigned long long)v * 100 < (unsigned long long)ref * 80 ? low + 1 : 0;
        if (low >= 3) {
            log_i("autofocus: the lens moved focus after the pass (fv %u, landed %u, crest %u); "
                  "refocusing", v, landed, p->out_crest_fv);
            *trigger = v;
            af_watching = false;
            af2_run(io, p);
            redone = 1;
            break;
        }
        msleep(150);
    }
    af_watching = false;
    return redone;
}

// Publish an af2 pass's outcome. Returns 1 if it found focus.
static int af2_publish(const AfParams *p, unsigned final, unsigned before, float mag, bool late) {
    char line[112];
    if (af_cancel) {
        // A fresh zoom preempted this pass mid-drive: it was searching around the focus the
        // old zoom left. Drop it cleanly; the caller will run another after the new zoom.
        af_set_result("preempted");
        return 0;
    }
    unsigned peak = p->out_peak_seen;
    if (peak == 0) {
        af_set_result("failed: lens does not respond");
        return 0;
    }
    // No crest: nothing rose AND fell inside either window, so af2 has put the lens
    // back where the board's own tracking left it. That is a guess, not a
    // measurement, and calling it `done` would put a number on a pass that found
    // nothing -- `done fv=25 peak=27` was an 85H50AI at x1.0 reporting exactly this,
    // and a bright blank wall can hold the statistic well above any absolute floor.
    // The crest test is relative to the floor it found, so a dim scene that HAS a
    // crest still reports its result.
    if (!p->out_found_crest) {
        snprintf(line, sizeof(line), "failed: no contrast to focus on (peak=%u mag=%.1f)",
                 peak, (double)mag);
        af_set_result(line);
        log_i("autofocus: %s", line);
        return 0;
    }
    af_last_mag = mag;                // remember the zoom, to detect a change next pass
    snprintf(line, sizeof(line), "done fv=%u peak=%u start=%u mag=%.1f moved=%ld steps=%d window=%d%s",
             final, peak, before, (double)mag, p->out_landed_pos, p->out_steps, p->out_window,
             late ? " late=1" : "");
    af_set_result(line);
    log_i("autofocus: %s", line);
    return 1;
}

// One autofocus pass: wait for any in-flight manual move to settle, run the engine,
// land. Cancellable at any move via af_cancel — a fresh zoom or a pad press preempts
// it, and every frame it writes goes through motion_engine_drive(), which refuses
// while a human holds the wire. So a cancelled pass cannot fight the operator even
// in the moments before it notices.
static void af_run_one_pass(bool settle) {
    char line[96];

    if (settle) {
        af_wait_settled();
    }
    // Every pass, booked or started by hand, waits until the lens MCU has usually finished
    // moving focus after the last zoom (zoom_settle_ms): it goes on doing so for a few seconds
    // after the stop, to a point on its own curve, and would undo a pass that ran first. Its
    // rare later move (the 85H50AI: up to ~10 s, zoom_late_ms) is caught after the pass by
    // af_watch_late_move. A zoom arriving meanwhile cancels this pass (af_cancel) and books
    // its own.
    for (long w; (w = motion_zoom_settle_ms()) > 0 && !af_cancel;) {
        msleep(w < 100 ? w : 100);
    }
    if (af_cancel) {
        return;                       // preempted before we even took the port
    }

    if (!motion_ready()) {
        af_set_result("failed: focus port is not open");
        return;
    }
    // af_trigger()'s rule, for the passes nobody asked for (after day/night, zoom, pan/tilt):
    // a pan/tilt head has no focus to move. Return rather than goto out: the stop there would
    // end the calibration of a head (ms32006) that has just started, and a head that did
    // not finish it refuses every move until it is calibrated again.
    if (!motion_can_focus()) {
        return;
    }

    unsigned before = 0;
    // A lens the sweep can run on reads its start without fv_sample's sleeps.
    bool clocked = motion_focus_timed_max() > 0 && motion_focus_sweep_lag() > 0 && frame_ready();
    if (clocked ? !sdk_get_focus_value(&before) : !fv_sample(&before)) {
        af_set_result("failed: no focus statistic");
        goto out;
    }

    AfIO io = {.drive = af_io_drive,
               .fv = af_io_fv,
               .now_ms = af_io_now,
               .sleep_ms = af_io_sleep,
               .ctx = NULL};   // the actuator is motion.c's, not a handle we carry
    // Optional per-pass FV(position) trace for offline diagnosis: enabled by touching
    // /tmp/af_trace.on, written to /tmp/af_trace.csv. Off (and zero cost) otherwise.
    FILE *trf = access("/tmp/af_trace.on", F_OK) == 0 ? fopen("/tmp/af_trace.csv", "w") : NULL;
    if (trf) fprintf(trf, "pos,fv\n");
    float mag_now = af_zoom_mag();
    float dmag = mag_now - af_last_mag;
    if (dmag < 0) dmag = -dmag;
    bool zoomed = af_last_mag >= 1.0f && dmag > 0.05f;

    // A microstep lens (the MS41908M) runs the vendor bracket-and-return search (af3) instead of
    // af2's timed sweep: step, let the lens SETTLE, read the statistic stopped, record the best and
    // drive back to it, bounded so it converges and falls silent rather than hunting. Home once for
    // an absolute reference (a no-op after the first pass); the search is FV-guided, so it tolerates
    // the dead reckoning drifting when a zoom displaces focus. Separate from the af2 path below,
    // which stays exactly as-is for the continuous (UART) lens it was tuned on.
    long f_steps = 0, f_backlash = 0;
    if (motion_focus_stepper(&f_steps, &f_backlash)) {
        af_adopt_prev_focus();   // a lens that opened late may only now be able to take it
        // Warm iff a prior pass already homed the axis AND no zoom has displaced focus since: only
        // then may the lens already be on the crest. A cold pass (not yet homed) or a post-zoom pass
        // must sweep, never short-circuit on the "already focused?" test.
        int warm = motion_focus_pos() >= 0 && !zoomed;
        if (!motion_focus_home()) {                // absolute reference; rams once, then a no-op
            // Homing failed (the SPI lens is not answering). Without an anchor a later stationary
            // reading could still pass the checks and publish a guessed, unanchored position.
            af_focus_pos = -1;
            af3_last_peak = sweep_last_fv = 0;
            af_focus_invalidate();
            af_set_result("failed: lens does not respond");
            if (trf) fclose(trf);
            goto out;
        }
        // With a frame clock and a timed step, one sweep read every frame.
        long step_budget_ms = AF_TOTAL_BUDGET_MS;
        int per_frame = motion_focus_timed_max();
        if (clocked && per_frame > 0) {
            // 4 in sdk_get_focus_value's scale: with the ISP profile's noise threshold above
            // the whole picture the statistic reads 0 to 2 at every focus position. frame_fv is
            // the zone grid, which reads 256 times sdk_get_focus_value over the same window on
            // the Novatek cores that have a frame clock, as GET /api/v1/isp/af-zones.json shows.
            const unsigned min_peak = 4 << 8;
            unsigned start_fv = 0;
            frame_fv(&start_fv);
            // Two frames give the frame period, and a reading to hold on.
            unsigned long sum = 0;
            int n = 0;
            for (unsigned v = 0; n < 2 && !af_cancel && frame_wait() && frame_fv(&v); n++) sum += v;
            long period = n == 2 ? frame_period_us() : 0;
            af_sweep_rot_us = period * setting_int(&SET_LENS_SWEEP_TURN) / 100;
            long fit = (af_sweep_rot_us * setting_int(&SET_LENS_SWEEP_STEP_HZ) + 500000) / 1000000;
            if (fit < per_frame) per_frame = (int)fit;
            // Still as sharp as the last pass left it: hold, as af3 does.
            if (warm && sweep_last_fv >= min_peak) {
                if (n == 2 && sum / 2 >= sweep_last_fv - sweep_last_fv / 10) {
                    if (trf) fclose(trf);
                    snprintf(line, sizeof(line),
                             "done fv=%lu peak=%u start=%u mag=%.1f pos=%d sweep held",
                             sum / 2, sweep_last_fv, start_fv, (double)mag_now, motion_focus_pos());
                    af_set_result(line);
                    log_i("autofocus: %s", line);
                    goto out;
                }
            }
            AfSweepIO ios = {.step = af_io_step_timed, .wait_frame = af_io_wait_frame,
                             .fv = af_io_frame_fv, .now_ms = af_io_now, .ctx = NULL};
            // Toward where the zoom's tracking table has focus, when the lens has one.
            int expected = motion_focus_expected();
            AfSweepParams ps = {.per_frame = per_frame,
                                .lag_x100 = motion_focus_sweep_lag(),
                                .first_dir = expected >= 0 && motion_focus_pos() > expected ? -1 : 1,
                                .min_peak = min_peak,
                                .slack = (int)f_backlash,
                                .slack_run = (int)f_backlash + 10,
                                // every pass ends arriving the same way, so a position means
                                // the same place from one pass to the next
                                .land_dir = 1,
                                .budget_ms = AF_TOTAL_BUDGET_MS,
                                .cancel = &af_cancel,
                                .trace = trf ? af_trace : NULL,
                                .trace_ctx = trf};
            long t_sweep = now_ms();
            // Under 3 steps a frame the frame rate is too high for this motor, or not known.
            if (per_frame >= 3) {
                afsweep_run(&ios, &ps);
                // A timed burst is started and not waited for: the sweep's next frame is what
                // waits it out. One that ended on a step -- out of time, preempted -- leaves the
                // last burst turning, and a stepped move or an operator's started now would cut
                // it short and lose its steps from the count. A frame outlasts any burst.
                frame_wait();
            }
            if (af_cancel) {
                if (trf) fclose(trf);
                af_focus_pos = -1;
                af_focus_invalidate();
                af_set_result("preempted");
                goto out;
            }
            if (ps.out_found) {
                if (trf) fclose(trf);
                unsigned now_fv = 0;
                sdk_get_focus_value(&now_fv);
                af_focus_pos = motion_focus_pos();
                af_focus_dir = motion_focus_last_dir();
                af3_last_peak = now_fv;
                sweep_last_fv = ps.out_settled;
                af_last_mag = mag_now;
                af_focus_publish(af_focus_pos, af_last_mag, af_focus_dir);
                // All three in frame_fv's scale: sdk_get_focus_value keeps 8 fewer bits, and in
                // low light its peak is a few counts.
                snprintf(line, sizeof(line),
                         "done fv=%u peak=%u start=%u mag=%.1f pos=%ld sweep frames=%d ms=%ld",
                         ps.out_settled, ps.out_peak, start_fv, (double)mag_now, af_focus_pos,
                         ps.out_frames, now_ms() - t_sweep);
                af_set_result(line);
                log_i("autofocus: %s", line);
                goto out;
            }
            if (ps.out_swept) {
                // The whole travel read no peak, and the stepped search reads the same statistic.
                if (trf) fclose(trf);
                af_focus_pos = -1;
                af3_last_peak = sweep_last_fv = 0;
                af_focus_invalidate();
                snprintf(line, sizeof(line),
                         "failed: no focus peak; focus left where it was (mag=%.1f frames=%d)",
                         (double)mag_now, ps.out_frames);
                af_set_result(line);
                log_i("autofocus: %s", line);
                goto out;
            }
            // What the sweep spent is out of the pass's budget, not on top of it: with none left
            // the pass ends here. Never 0 to af3, which takes that for its own default.
            step_budget_ms -= now_ms() - t_sweep;
            if (step_budget_ms < 1000) {
                if (trf) fclose(trf);
                af_focus_pos = -1;
                af3_last_peak = sweep_last_fv = 0;
                af_focus_invalidate();
                snprintf(line, sizeof(line), "failed: out of time (mag=%.1f frames=%d)",
                         (double)mag_now, ps.out_frames);
                af_set_result(line);
                log_i("autofocus: %s", line);
                goto out;
            }
            log_i("autofocus: the sweep did not finish (%d frames); stepping instead", ps.out_frames);
        }
        Af3IO io3 = {.step = af_io_step, .fv = af_io_fv, .now_ms = af_io_now,
                     .sleep_ms = af_io_sleep, .ctx = NULL};
        Af3Params p3 = {.focus_steps = f_steps,
                        .backlash_steps = f_backlash,
                        .frame_ms = AF_FRAME_MS,
                        .settle_frames = AF_SETTLE_FRAMES,
                        .fv_samples = 5,
                        .budget_ms = step_budget_ms,
                        .cancel = &af_cancel,
                        .in_pos = motion_focus_pos(),
                        .in_dir = motion_focus_last_dir(),
                        .warm = warm,
                        // Hold if a warm re-AF finds the image within a sixteenth of the last pass's
                        // peak: that close, it is on the crest. Half (the old bar) held a lens 8
                        // microsteps off a crest ~25 wide -- 91% of the peak, visibly soft -- on the
                        // #2385 dome, so a press of Autofocus there changed nothing. Frame noise is
                        // ~1%, well inside the margin.
                        .hold_fv = warm ? af3_last_peak - af3_last_peak / 16 : 0,
                        // No crest below this: the step lens's statistic (the HiSilicon ISP V1
                        // top-zone mean, the only one af3 runs on) read 70+ for every real scene
                        // the #2385 dome and its lab twin were pointed at, defocused included, and
                        // 5..26 only for a picture with nothing in it (Af3Params.min_peak).
                        .min_peak = AF3_MIN_PEAK,
                        .trace = trf ? af_trace : NULL,
                        .trace_ctx = trf};
        unsigned final3 = af3_run(&io3, &p3);
        if (trf) fclose(trf);
        if (af_cancel) {
            af_focus_pos = -1;
            af_focus_invalidate();
            af_set_result("preempted");
            goto out;
        }
        unsigned peak3 = p3.out_peak_seen;
        if (peak3 == 0) {
            af_focus_pos = -1;
            af3_last_peak = sweep_last_fv = 0;
            af_focus_invalidate();
            af_set_result("failed: lens does not respond");
            goto out;
        }
        // af3's crest flag is authoritative: it sets it only when FV rose to a real peak and fell
        // again. No crest means no focus was found -- a flat scene whose statistic merely sits above
        // a fixed floor must NOT be published as focused on the strength of that absolute value.
        if (!p3.out_found_crest) {
            af_focus_pos = -1;
            af3_last_peak = sweep_last_fv = 0;
            af_focus_invalidate();
            // af3 has still parked the lens on the sharpest point it measured, which on a
            // low-contrast scene at long focal length (the 20x dome at x20, #2385) is visibly the
            // better picture: say so, rather than leave "failed" to read as "did nothing".
            // Only if it did park: out of time, it stopped wherever the search had got to.
            // A pass that measured nothing sharper than its start went back there: the focus is
            // as it was, which is what the message must say (not "the sharpest point seen").
            snprintf(line, sizeof(line),
                     p3.out_returned
                         ? "failed: no clear focus peak; focus left where it was (peak=%u mag=%.1f)"
                     : p3.out_landed
                         ? "failed: no clear focus peak; parked on the sharpest point seen "
                           "(peak=%u mag=%.1f)"
                         : "failed: no clear focus peak in the time allowed (peak=%u mag=%.1f)",
                     peak3, (double)mag_now);
            af_set_result(line);
            log_i("autofocus: %s", line);
            goto out;
        }
        af_focus_pos = p3.out_pos;               // microsteps (this lens always uses af3)
        // and the side the landing arrived from: a restore after a reboot comes back the same
        // way, or it lands a gear slack off (7 microsteps, visibly soft at wide on the #2385 dome)
        af_focus_dir = motion_focus_last_dir();
        af3_last_peak = peak3;                    // the sharpness a warm re-AF holds against
        af_last_mag = mag_now;
        af_focus_publish(af_focus_pos, af_last_mag, af_focus_dir);
        snprintf(line, sizeof(line),
                 "done fv=%u peak=%u start=%u mag=%.1f pos=%ld steps=%d rev=%d",
                 final3, peak3, before, (double)mag_now, p3.out_pos, p3.out_steps, p3.out_reversals);
        af_set_result(line);
        log_i("autofocus: %s", line);
        goto out;
    }

    // A continuous (pelco) lens: select blind_seek if configured via ptz.afAlgorithm,
    // otherwise run origin/master's af2 search.
    long backlash_ms = AF_BACKLASH_MS;
    motion_actuator_backlash(&backlash_ms);

    const char *alg_cfg = setting_string(&SET_AF_ALGORITHM);
    if (af_algorithm_parse(alg_cfg) == AF_ALGORITHM_BLIND_SEEK) {
        bool fast = setting_bool(&SET_AF_FAST);
        bool snapshots = setting_bool(&SET_AF_SNAPSHOTS);
        if (snapshots) {
            for (int c = 0; c < 6; c++) {
                char ppath[64];
                snprintf(ppath, sizeof ppath, "/tmp/peak_%d.jpg", c);
                unlink(ppath);
            }
        }
        bool use_zones = (sdk_get_focus_zones != NULL && af_io_sharpness(NULL) > 0);
        unsigned init_fv = use_zones ? af_io_sharpness(NULL) : before;
        af_set_progress("sweep", init_fv, init_fv);
        AfBlindSeekIO bio = {
            .base = io,
            .pulse_ms = motion_can_pulse_focus() ? af_io_pulse_ms : NULL,
            .sharpness = use_zones ? af_io_sharpness : NULL,
            .save_snapshot = snapshots ? af_io_save_snapshot : NULL,
            .progress = af_io_progress,
        };
        if (use_zones) {
            bio.base.fv = af_io_sharpness;
        }
        AfBlindSeekParams bp = {
            .micro_ms = 40,
            .nudge_ms = 70,
            .recovery_ms = backlash_ms > 0 ? backlash_ms : 240,
            .settle_ms = AF_SETTLE_MS,
            .budget_ms = AF_TOTAL_BUDGET_MS,
            .fv_samples = 5,
            .fv_frame_ms = 40,
            .direction_ms = 5000,
            .sweep_ms = 12000,
            .live_sample_ms = 40,
            .min_improve_percent = 3,
            .drop_percent = 12,
            .fast_mode = fast,
            .metric_name = use_zones ? "zones" : "fv",
            .manifest_path = "/tmp/af_peaks.json",
            .trace = trf ? af_trace : NULL,
            .trace_ctx = trf,
            .cancel = &af_cancel,
        };
        unsigned final_bs = af_blind_seek_run(&bio, &bp);
        if (trf) fclose(trf);
        af_focus_pos = -1;
        af_focus_invalidate();
        if (af_cancel) {
            af_set_result("cancelled");
        } else if (bp.out_peak_seen == 0) {
            af_set_result("failed: no contrast peak");
        } else if (!bp.out_converged && !bp.out_peak_fv) {
            snprintf(line, sizeof line, "incomplete fv=%u peak=%u start=%u mag=%.1f",
                     final_bs, bp.out_peak_seen, before, (double)mag_now);
            af_set_result(line);
        } else {
            af_last_mag = mag_now;
            snprintf(line, sizeof line, "done fv=%u peak=%u start=%u mag=%.1f pos=%ld",
                     final_bs, bp.out_peak_seen, before, (double)mag_now, bp.out_focus_pos);
            af_set_result(line);
        }
        log_i("autofocus: %s", af_result);
        goto out;
    }

    AfParams p = {.backlash_ms = backlash_ms,
                  .settle_ms = AF_SETTLE_MS,
                  .budget_ms = AF_TOTAL_BUDGET_MS,
                  // Median several frames per measurement so a rain glint or a passing
                  // light can't be mistaken for sharpness in a dynamic night scene.
                  .fv_samples = 5,
                  .fv_frame_ms = 40,
                  .window_ms = AF_WINDOW_MS,
                  .wide_ms = setting_int(&SET_FOCUS_SEARCH_MS),
                  .min_rise_pct = setting_int(&SET_FOCUS_MIN_RISE),
                  .trace = trf ? af_trace : NULL,
                  .trace_ctx = trf,
                  .cancel = &af_cancel};
    // Whether this pass follows a zoom whose board may still move focus on its own.
    bool watch = motion_zoom_late_ms() > 0;
    // A start to end no worse than, but only where a focus command left the lens (on a whole
    // step): after a zoom it is where the board left it, between steps and out of reach.
    p.in_start_fv = watch ? 0 : before;
    unsigned final = af2_run(&io, &p);
    if (trf) fclose(trf);
    p.trace = NULL;            // the late-move pass below must not write to the closed file
    p.trace_ctx = NULL;
    // af2 carries no position (af2.h), and af2_run has already driven the motor,
    // so any position still held -- in memory AND in the state file -- describes a
    // place the lens has left. Drop it whichever way the pass ends.
    af_focus_pos = -1;
    af_focus_invalidate();   // and the copy that would outlive this process
    if (!af2_publish(&p, final, before, mag_now, false)) {
        goto out;
    }
    unsigned trigger = 0;
    if (watch && af_watch_late_move(&io, &p, final, &trigger)) {
        af2_publish(&p, p.out_peak_fv, trigger, mag_now, true);
    }

out:
    motion_engine_drive(0);
}

static void *af_thread(void *arg) {
    (void)arg;
    bool settle = af_settle_first;
    for (;;) {
        // af_cancel is NOT cleared here. Whoever asked for this pass cleared it
        // in the same critical section that set af_running_flag, so every
        // preemption raised after that point belongs to this pass and must
        // survive to be seen. Clearing it at the top of the loop opened a
        // window between the spawn and the first iteration in which a pad
        // press was silently discarded -- and the pass it should have stopped
        // then went on to undo the operator's focus, which is the whole defect.
        af_run_one_pass(settle);

        pthread_mutex_lock(&af_mu);
        if (af_shutdown || !af_restart_pending) {
            af_running_flag = false;
            pthread_mutex_unlock(&af_mu);
            return NULL;
        }
        // A freshly requested pass starts uncancelled; this is the only other
        // place a pass is asked for, so it is the only other place that clears.
        af_restart_pending = false;
        af_cancel = 0;
        settle = af_restart_settle;
        pthread_mutex_unlock(&af_mu);
    }
}

// Spawn the worker. Caller holds no lock and has already set af_running_flag under af_mu.
static bool af_spawn(void) {
    // A prior worker runs exactly one convergence and returns; af_spawn is only
    // reached when no worker is running, so the last one has exited — join it
    // before starting the next so joinable workers never accumulate.
    // af_engine_stop() joins the live one at teardown, before dlclose.
    //
    // Under af_mu throughout, including across the pthread_create: af_worker
    // and af_worker_valid are what teardown reads to decide whether there is
    // anything to join, and setting them after the thread exists but outside
    // the lock leaves a moment where a live worker looks like no worker. A
    // teardown arriving mid-create now waits here rather than walking past it.
    pthread_mutex_lock(&af_mu);
    if (af_worker_valid) {
        pthread_mutex_unlock(&af_mu);
        pthread_join(af_worker, NULL);   // the old one has exited; never blocks long
        pthread_mutex_lock(&af_mu);
        af_worker_valid = false;
    }
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 0x10000);
    bool ok = pthread_create(&af_worker, &attr, af_thread, NULL) == 0;
    pthread_attr_destroy(&attr);
    af_worker_valid = ok;
    if (!ok) {
        af_running_flag = false;
    }
    pthread_mutex_unlock(&af_mu);
    return ok;
}

int af_trigger(bool settle) {
    if (!af_available()) {
        return AF_TRIGGER_UNAVAILABLE;
    }
    // Answer the request the camera can actually perform. Without the port there
    // is no focus motor, and accepting the trigger only spawned a worker that
    // reached the same conclusion a moment later and left `started` standing as
    // the reply -- so the page was told a pass had begun on a camera with no
    // lens. motion_ready() also gives a port that failed to open at load its
    // chance here, which is often the press that fixes the camera.
    if (!motion_ready()) {
        return AF_TRIGGER_UNAVAILABLE;
    }
    // A pan/tilt head (gpiostep) is a motor with no focus to move: a pass would
    // only drive verbs it refuses, and report a search that never happened.
    if (!motion_can_focus()) {
        return AF_TRIGGER_UNAVAILABLE;
    }
    pthread_mutex_lock(&af_mu);
    if (af_shutdown) {   // tearing down: refuse new work so the joined worker stays joined
        pthread_mutex_unlock(&af_mu);
        return AF_TRIGGER_UNAVAILABLE;
    }
    if (af_running_flag) {
        // A pass is already running for the previous position — a fresh trigger arrived.
        // Preempt it: cancel the current pass (it is chasing a now-stale magnification)
        // and ask it to run once more, settled, for the new one. Rapid triggers just keep
        // re-arming this, so the focus runs once after they stop.
        af_cancel = 1;
        af_restart_pending = true;
        af_restart_settle = settle;
        pthread_mutex_unlock(&af_mu);
        return 2;
    }
    af_cancel = 0;
    af_restart_pending = false;
    af_running_flag = true;
    af_settle_first = settle;
    if (af_algorithm_parse(setting_string(&SET_AF_ALGORITHM)) == AF_ALGORITHM_BLIND_SEEK) {
        snprintf(af_result, sizeof af_result, "running step=queued fv=0 peak=0");
    }
    pthread_mutex_unlock(&af_mu);
    return af_spawn() ? 0 : -1;
}

int af_cancel_pass(void) {
    if (!af_available()) {
        return -1;
    }
    pthread_mutex_lock(&af_mu);
    if (af_shutdown) {
        pthread_mutex_unlock(&af_mu);
        return -1;
    }
    bool active = af_running_flag;
    af_cancel = 1;
    af_restart_pending = false;
    af_book_at = 0;
    if (active) snprintf(af_result, sizeof af_result, "cancelling");
    pthread_mutex_unlock(&af_mu);
    if (active) {
        motion_engine_drive(0);
    }
    return active ? 0 : 1;
}

int af_zoom_pulse(int dir) {
    return af_ptz_move(dir > 0 ? PTZ_TELE : PTZ_WIDE, 0) ? 0 : -1;
}

// Every manual verb lands here. The move itself is motion.c's; what belongs to
// the engine is the consequence — a pass in flight is chasing a position the
// operator is currently changing, so it is cancelled, and motion.c books the
// follow-up focus once a zoom settles.
bool af_ptz_move(enum PtzVerb v, int ms) { return af_ptz_move_at(v, ms, 0); }

bool af_ptz_step(enum PtzVerb v, int steps, int pct) {
    if (!af_available() || af_shutdown) {
        return false;
    }
    return motion_step(v, steps, pct);
}

enum MotionTurn af_ptz_turn(double right, double up, int pct) {
    if (!af_available() || af_shutdown) {
        return MOTION_TURN_REFUSED;
    }
    return motion_turn(right, up, pct);
}

bool af_ptz_position(double *pan, double *tilt, bool *pan_known, bool *tilt_known) {
    if (!af_available() || af_shutdown) {
        *pan_known = *tilt_known = false;
        return false;
    }
    return motion_position(pan, tilt, pan_known, tilt_known);
}

bool af_ptz_preset(enum PtzPresetOp op, int n) {
    if (!af_available() || af_shutdown) {
        return false;
    }
    return motion_preset(op, n);
}

enum MotionCalibrate af_ptz_calibrate(void) {
    if (!af_available() || af_shutdown) {
        return MOTION_CALIBRATE_UNAVAILABLE;
    }
    return motion_calibrate();
}

bool af_ptz_move_at(enum PtzVerb v, int ms, int pct) {
    if (!af_available() || af_shutdown) {
        return false;
    }
    if (v == PTZ_STOP) {
        return motion_halt();
    }
    return motion_move_at(v, ms, pct);
}

// Cancel a running pass and ask for nothing in its place. Called by motion.c
// before a manual move takes the wire.
void af_preempt(void) {
    pthread_mutex_lock(&af_mu);
    if (af_running_flag) {
        af_cancel = 1;
    }
    // The restart an earlier trigger queued goes with it. Leaving it armed let
    // the worker clear the cancel at its restart point and start driving while
    // the operator still held the wire. A zoom that needs a follow-up focus
    // books one through af_book_after_zoom() once the pad goes quiet; it does
    // not need this queue.
    af_restart_pending = false;
    pthread_mutex_unlock(&af_mu);
}

// Cancel whatever is running, whether or not the flag says so. Used by the
// actuator hook when a move it was asked for did not reach the wire.
void af_preempt_always(void) {
    pthread_mutex_lock(&af_mu);
    af_cancel = 1;
    af_restart_pending = false;
    pthread_mutex_unlock(&af_mu);
}

// The operator moved focus by hand. Three things stop being true: the
// dead-reckoned position (they moved the element by an amount nothing
// counted), any restart a preempted pass had queued, and any booking an
// earlier zoom left behind. The cancel is raised here too, so this is enough
// on its own -- a caller does not have to remember to preempt as well.
void af_note_manual_focus(void) {
    // The operator moved the element by an amount nothing counted, so the saved
    // position is now a lie about the hardware -- and unlike the in-memory copy
    // it would outlive the process and seed the next run's first pass.
    af_focus_invalidate();
    pthread_mutex_lock(&af_mu);
    af_focus_seq++;
    af_focus_pos = -1;
    // The hand move left the image at an unknown sharpness, so the last pass's peak can no longer
    // vouch that we are focused: drop it, or a step-lens re-AF could take the no-motion warm-hold
    // path and republish "focused" without actually searching.
    af3_last_peak = sweep_last_fv = 0;
    af_restart_pending = false;
    af_book_at = 0;
    if (af_running_flag) {
        af_cancel = 1;
    }
    pthread_mutex_unlock(&af_mu);
}

unsigned af_focus_gen(void) {
    pthread_mutex_lock(&af_mu);
    unsigned g = af_focus_seq;
    pthread_mutex_unlock(&af_mu);
    return g;
}

// Does the operator want the camera refocusing on its own?
//
// ptz.focusMode, in the vocabulary every other IP camera uses minus the
// value we do not have:
//
//   semi    (default) refocus after a zoom or a day/night switch, and at no other time
//   manual  never refocus unasked; the /autofocus trigger still works
//
// There is no continuous AUTO, here or in config: this search is one-shot and
// moves the lens through the crest and back, so a mode that followed a scene
// would pump focus visibly every time it looked.
//
// Read per booking rather than cached at load, so saving the key takes effect
// on the next zoom instead of at the next restart -- config_get_string reads
// the tree the core has already reloaded. An unset or unrecognised value is
// `semi`, which is what every camera did before this key existed: a value this
// build does not know must not silently stop the camera focusing.
static const char *af_trigger_setting(void) {
    const char *m = config_get_string("ptz", "focusMode");
    if (m && !strcmp(m, "manual")) {
        return "manual";
    }
    return setting_string(&SET_AF_TRIGGER);
}

static bool af_refocus_after_zoom(void) {
    const char *t = af_trigger_setting();
    return strcmp(t, "manual") != 0 && strcmp(t, "pan_tilt_only") != 0;
}

static bool af_refocus_after_pt(void) {
    const char *t = af_trigger_setting();
    return !strcmp(t, "ptz") || !strcmp(t, "pan_tilt_only");
}

// A zoom has finished moving: run a focus pass at `at_ms` unless the operator
// touches focus first. Re-booking simply pushes the moment out.
void af_book_after_zoom(long at_ms, unsigned gen) {
    if (!af_refocus_after_zoom()) {
        return;
    }
    pthread_mutex_lock(&af_mu);
    if (gen == af_focus_seq) {
        af_book_at = at_ms;
    }
    // else: the operator set focus by hand after this booking was decided.
    // Their focus stands; arming it here would restore exactly the pass
    // af_note_manual_focus() had just cancelled.
    pthread_mutex_unlock(&af_mu);
}

// Pan/tilt has finished moving: run a focus pass at `at_ms` when configured,
// unless the operator touched focus first (stale generation).
void af_book_after_pt(long at_ms, unsigned gen) {
    if (!af_refocus_after_pt()) {
        return;
    }
    pthread_mutex_lock(&af_mu);
    if (gen == af_focus_seq) {
        af_book_at = at_ms;
    }
    // else: the operator set focus by hand after this booking was decided.
    // Their focus stands; arming it here would restore exactly the pass
    // af_note_manual_focus() had just cancelled.
    pthread_mutex_unlock(&af_mu);
}

// A day/night switch changes what the lens sees: the IR-cut filter swings in or out, which
// moves focus (infrared focuses further back than visible light), and the light itself changes.
// The owner of the #2385 dome measured it at x20 -- sharp by day, soft at night until a pass
// ran. So a switch books a pass, as a zoom does, once auto-exposure has caught up with the new
// light (the first frames after a switch are dark or blown and read no focus at all). And it
// forgets the last peak: measured in the other light, it says nothing about this one, and a
// warm pass that compared against it would hold a soft lens as "still sharp".
#define AF_DAYNIGHT_MS 6000

const char *af_book_daynight(void) {
    if (!af_refocus_after_zoom()) {
        return "manual";
    }
    pthread_mutex_lock(&af_mu);
    af_book_at = now_ms() + AF_DAYNIGHT_MS;
    af3_last_peak = sweep_last_fv = 0;
    pthread_mutex_unlock(&af_mu);
    log_i("autofocus: day/night switched; refocusing in %d s", AF_DAYNIGHT_MS / 1000);
    return "booked";
}

// Called on every watchdog tick. Returns true when it started the booked pass.
// The check, the clear and the decision to run all happen in one critical
// section, so a manual focus either lands before it (and the booking is gone)
// or after it (and af_cancel stops the pass at its first check) -- there is no
// moment where a booking is in flight and no longer revocable.
bool af_book_tick(long now) {
    bool start = false;
    pthread_mutex_lock(&af_mu);
    if (af_book_at && now >= af_book_at) {
        af_book_at = 0;
        if (!af_shutdown && !af_running_flag) {
            af_cancel = 0;
            af_restart_pending = false;
            af_running_flag = true;
            af_settle_first = false;
            start = true;
        }
        // A pass already running is the follow-up focus this booking wanted.
    }
    pthread_mutex_unlock(&af_mu);
    if (start && !af_spawn()) {
        return false;
    }
    return start;
}

// Teardown for the plugin's af_plugin_exit(): stop accepting work, cancel any
// pass in flight, and JOIN both threads so no code in this .so is still executing
// when the core dlclose()s it (a detached thread outliving the unmap would fault).
// Idempotent — safe when nothing was started.
void af_engine_stop(void) {
    pthread_mutex_lock(&af_mu);
    af_shutdown = 1;
    af_cancel = 1;   // a running pass abandons its moves, drops the UART lock, and returns
    pthread_mutex_unlock(&af_mu);

    // The watchdog goes FIRST. It can start an autofocus pass (af_book_tick),
    // so joining the worker before it is stopped leaves a window in which it
    // spawns one into a shutdown that has already decided there was nothing to
    // join — and that thread then outlives the dlclose.
    motion_stop_watchdog();

    if (af_worker_valid) {
        pthread_join(af_worker, NULL);
        af_worker_valid = false;
    }
    af_reader_stop = 1;
    if (af_reader_valid) {
        pthread_join(af_reader, NULL);
        af_reader_valid = false;
    }
    // Last, because the reader polls this descriptor and the watchdog writes to
    // it: all three are joined by now, so nothing is left to touch a closed fd.
    // close() also joins any thread the backend reports magnification from.
    motion_close();
    // Every thread that writes this file (the reader, a backend's own through
    // af_zoom_flush) has now been joined, so this is the one moment a flush
    // cannot race one and no report can land after it. Forced, because a zoom
    // that reported inside the settle window is still dirty -- without this, a
    // restart within three seconds of a zoom restores the position the lens was
    // at BEFORE it.
    af_zoom_persist(true);
}
