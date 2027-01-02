// act_gpiostep — pan/tilt heads whose two 4-wire steppers hang straight off GPIO.
//
// The Goke GK7205V510 PTZ cameras (the Zenointel SD-2N-4G, an NC-IPTC2XXX_DL_4G
// board) have no motor MCU and no lens driver for the head: the SoC energises the
// coils itself. OpenIPC/firmware's gpiostep.ko does that from kernel context and
// exposes one ioctl, "move the pan coil by N steps and the tilt coil by M"; this
// backend turns motion.c's continuous verbs into those moves.
//
// The shape is act_ms41908's. emit() only records a direction and never blocks; a
// stepping thread issues short moves (gs_run_chunk(), at most ~100 ms) while a
// direction is held, so a stop lands within one chunk. The head carries left,
// right, up, down and the four diagonals (the two axes stepped in turn: the
// module runs one coil per ioctl) and nothing else: no zoom, no focus, no ICR. That is why
// gs_has() is the whole capability list, and why /autofocus answers "unavailable"
// on such a camera (engine.c asks motion_can_focus()).
//
// What the head looks like is the board's to say, in majestic.yaml: the travel of
// each axis, which raw direction is left and which is up, and the step rate. With
// a travel known, the position is dead-reckoned from a homing seek into both
// gearbox stops, done once per boot, and every move is clamped short of the stops.
// A majestic restart within the same boot keeps the position (GS_POS_PATH lives on
// tmpfs) instead of sweeping the head again.
//
// Where the position is known the head has presets: a preset stores the counted
// position on flash (GS_PRESET_PATH) and a go-to drives both axes back to it. Preset 1
// is home, where the seek at boot ends; until it is stored, home is the middle.

#include "act_gpiostep.h"
#include "actuator.h"
#include "motion.h"

#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <majestic/log.h>

// The module's ABI (OpenIPC/firmware general/package/gpiostep-openipc/src/gpiostep.h),
// restated: that header is the kernel side's, and this plugin builds without a
// kernel tree.
struct gpiostep_move {
    int pan;        // pan steps (sign = direction)
    int tilt;       // tilt steps (sign = direction)
    int delay_us;   // per-microstep delay
};
#define GPIOSTEP_MOVE _IOW('g', 1, struct gpiostep_move)
#define GS_DEV "/dev/motorDev"

// Where the dead-reckoned position survives a majestic restart. tmpfs, so it dies
// with the boot -- exactly when the position stops being true -- and the next boot
// homes again.
#ifndef GS_POS_PATH   // a test keeps its own
#define GS_POS_PATH "/tmp/gpiostep.pos"
#endif

// The stored positions, one "number pan tilt" a line, in raw steps.
#ifndef GS_PRESET_PATH   // a test keeps its own
#define GS_PRESET_PATH "/etc/gpiostep.presets"
#endif

static pthread_mutex_t s_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t s_cv = PTHREAD_COND_INITIALIZER;
static pthread_t s_thread;
static bool s_thread_valid = false;
static int s_run = 0;
static int s_fd = -1;
static GsConfig s_cfg;
// What the last verb armed, per axis: a diagonal arms both, and the stepping
// thread turns them in turn (gs_next_axis()).
static int s_dir[GS_AXES];    // raw direction, 0 = that axis is still
static int s_speed[GS_AXES];  // each axis's speed, 1..63, or 0 for the configured rate
static int s_left[GS_AXES] = {-1, -1};   // steps still to go on a counted move; -1 = until stopped
static int s_last = GS_TILT;  // the axis that stepped last, so a diagonal starts with pan
// Per axis, bumped by every command that arms it, so a chunk counts only
// against its own command -- and a move armed on the other axis meanwhile
// does not make it uncounted.
static unsigned s_gen[GS_AXES];
static int s_pos[GS_AXES];
// Per axis, all under s_mu. An axis with a travel is "homed" once its s_pos is
// a physical position; one whose seek did not finish is "lost", and is refused
// moves rather than driven without the limits the board asked for, until the
// next open homes it again -- a majestic restart, or the plugin's reload when the
// core rebuilds its pipeline (which is what cuts a seek short at boot).
static bool s_homed[GS_AXES];
static bool s_lost[GS_AXES];
static bool s_homing = false;       // the seek is running: directional verbs are refused
// From the open until the step thread has restored the position or decided to
// home: a move armed in between would be thrown away by the seek, so none is.
static bool s_starting = false;
static bool s_dirty = false;        // s_pos moved since it was last saved
static bool s_pos_saved = false;    // GS_POS_PATH describes s_pos now
static bool s_limit_said[GS_AXES][2];
// The stored positions, -1 on an axis the preset does not cover and on both for one
// not set. The step thread writes the file, when it finds s_presets_dirty.
static int s_preset[GS_PRESETS + 1][GS_AXES];
static bool s_presets_dirty = false;
// A go-to asked for and not yet armed, and where it takes each axis (-1: nowhere).
// The step thread arms it between chunks, when s_pos is current. s_going from then
// until the next command takes the head.
static bool s_goto = false;
static int s_goto_to[GS_AXES];
static bool s_going = false;

static void load_config(void) {
    gs_config_read(&s_cfg);
    if (!s_cfg.travel[GS_PAN] && !s_cfg.travel[GS_TILT]) {
        log_w("gpiostep: no ptz.headPanTravel or ptz.headTiltTravel, so no travel limits "
              "and no homing");
    }
}

static bool limited(int axis) { return s_cfg.travel[axis] > 0; }

static bool restore_pos(void) {
    FILE *f = fopen(GS_POS_PATH, "r");
    if (!f) {
        return false;
    }
    char line[64];
    bool read = fgets(line, sizeof line, f) != NULL;
    fclose(f);
    if (!read) {
        return false;
    }
    int pos[GS_AXES];
    bool known[GS_AXES];
    gs_parse_pos(&s_cfg, line, pos, known);
    for (int a = 0; a < GS_AXES; a++) {
        if (limited(a) && !known[a]) {
            return false;   // half a position is not one: home both
        }
    }
    for (int a = 0; a < GS_AXES; a++) {
        if (known[a]) {
            s_pos[a] = pos[a];
            s_homed[a] = true;
        }
    }
    s_pos_saved = true;
    return true;
}

static void save_pos(void) {
    FILE *f = fopen(GS_POS_PATH, "w");
    if (f) {
        fprintf(f, "%d %d\n", s_pos[GS_PAN], s_pos[GS_TILT]);
        fclose(f);
        s_pos_saved = true;
    }
}

// The saved position goes the moment the head starts to move, and comes back
// when it stops: a majestic killed mid-move then leaves no file, and the next
// one homes, rather than trusting a position the head has since left.
static void forget_saved_pos(void) {
    if (s_pos_saved) {
        unlink(GS_POS_PATH);
        s_pos_saved = false;
    }
}

static void load_presets(void) {
    memset(s_preset, 0xff, sizeof s_preset);
    FILE *f = fopen(GS_PRESET_PATH, "r");
    if (!f) {
        return;
    }
    char line[64];
    while (fgets(line, sizeof line, f)) {
        int n, pos[GS_AXES];
        bool known[GS_AXES];
        if (gs_parse_preset(&s_cfg, line, &n, pos, known)) {
            for (int a = 0; a < GS_AXES; a++) {
                s_preset[n][a] = known[a] ? pos[a] : -1;
            }
        }
    }
    fclose(f);
}

// Written beside the file and renamed over it, so a camera switched off meanwhile
// keeps the old presets rather than half of the new ones.
static void save_presets(const int (*set)[GS_AXES]) {
    static const char tmp[] = GS_PRESET_PATH ".new";
    FILE *f = fopen(tmp, "w");
    if (!f) {
        log_e("gpiostep: cannot write %s: %s", tmp, strerror(errno));
        return;
    }
    bool ok = true;
    for (int n = 1; n <= GS_PRESETS; n++) {
        if (set[n][GS_PAN] >= 0 || set[n][GS_TILT] >= 0) {
            ok = fprintf(f, "%d %d %d\n", n, set[n][GS_PAN], set[n][GS_TILT]) > 0 && ok;
        }
    }
    ok = fflush(f) == 0 && fsync(fileno(f)) == 0 && ok;
    ok = fclose(f) == 0 && ok;
    if (!ok || rename(tmp, GS_PRESET_PATH) != 0) {
        log_e("gpiostep: cannot write %s: %s", GS_PRESET_PATH, strerror(errno));
        unlink(tmp);
    }
}

// Write the preset file from a copy, with s_mu released: a flash write takes long
// enough to hold up every ptz command. Called and returns with s_mu held, on the
// step thread.
static void flush_presets_locked(void) {
    static int copy[GS_PRESETS + 1][GS_AXES];
    memcpy(copy, s_preset, sizeof copy);
    s_presets_dirty = false;
    pthread_mutex_unlock(&s_mu);
    save_presets((const int (*)[GS_AXES])copy);
    pthread_mutex_lock(&s_mu);
}

// Where preset n puts `axis`, or -1 where it does not. Home, while it is not stored,
// is the middle of the travel.
static int preset_target(int n, int axis) {
    int p = s_preset[n][axis];
    return p < 0 && n == GS_HOME_PRESET && limited(axis) ? s_cfg.travel[axis] / 2 : p;
}

// Arm the go-to to s_goto_to from the position as counted now. Under s_mu, on
// the step thread, between chunks.
static void goto_locked(void) {
    s_goto = false;
    s_going = true;
    for (int a = 0; a < GS_AXES; a++) {
        int d = s_goto_to[a] >= 0 ? s_goto_to[a] - s_pos[a] : 0;
        s_dir[a] = d > 0 ? 1 : d < 0 ? -1 : 0;
        s_left[a] = d ? (d > 0 ? d : -d) : -1;
        s_speed[a] = 0;
        s_gen[a]++;
    }
}

// One move on the coils. Blocks for as long as the module steps; called only from
// the stepping thread, with s_mu released.
static bool coil_move(int axis, int steps, int delay_us) {
    struct gpiostep_move m = {
        .pan = axis == GS_PAN ? steps : 0,
        .tilt = axis == GS_TILT ? steps : 0,
        .delay_us = delay_us,
    };
    if (ioctl(s_fd, GPIOSTEP_MOVE, &m) < 0) {
        log_e("gpiostep: move: %s", strerror(errno));
        return false;
    }
    return true;
}


static bool seek_wanted(void) {
    pthread_mutex_lock(&s_mu);
    bool r = s_run != 0;
    pthread_mutex_unlock(&s_mu);
    return r;
}

// `steps` on one axis in gs_home_chunk() pieces, giving up if the plugin is being
// unloaded. Returns false when it was interrupted.
static bool home_move(int axis, int steps) {
    int dir = steps < 0 ? -1 : 1;
    int delay = gs_home_delay(&s_cfg, axis);
    int chunk = gs_home_chunk(delay);
    for (int left = steps * dir; left > 0; left -= chunk) {
        if (!seek_wanted()) {
            return false;
        }
        int n = left < chunk ? left : chunk;
        if (!coil_move(axis, dir * n, delay)) {
            return false;
        }
    }
    return true;
}

// Drive each axis with a travel into its stop at 0, then to home: preset 1, or the
// middle of its travel. The overshoot past the travel makes sure the head reaches the stop
// wherever it was left; the steppers slip against it without harm, the way the
// vendor firmware's own self-check does at boot. An axis with no travel is left
// alone: there is nothing to home it against. Called without s_mu; marks each
// axis homed as it gets there, and every axis it did not finish lost.
static void home(void) {
    log_i("gpiostep: homing pan %d / tilt %d steps", s_cfg.travel[GS_PAN],
          s_cfg.travel[GS_TILT]);
    bool ok = true;
    for (int a = 0; a < GS_AXES && ok; a++) {
        int t = s_cfg.travel[a];
        if (limited(a)) {
            ok = home_move(a, -(t + t / 8 + 8));
        }
    }
    for (int a = 0; a < GS_AXES && ok; a++) {
        if (!limited(a)) {
            continue;
        }
        int to = preset_target(GS_HOME_PRESET, a);   // no preset changes during the seek
        ok = home_move(a, to);
        if (ok) {
            pthread_mutex_lock(&s_mu);
            s_pos[a] = to;
            s_homed[a] = true;
            s_lost[a] = false;
            pthread_mutex_unlock(&s_mu);
        }
    }
    pthread_mutex_lock(&s_mu);
    for (int a = 0; a < GS_AXES; a++) {
        if (limited(a) && !s_homed[a]) {
            s_lost[a] = true;
            log_w("gpiostep: %s did not finish homing; it stays still until "
                  "majestic reloads the plugin or restarts, and homes it again",
                  a == GS_PAN ? "pan" : "tilt");
        }
    }
    if (ok) {
        save_pos();
        log_i("gpiostep: homed, at %d/%d", s_pos[GS_PAN], s_pos[GS_TILT]);
    }
    pthread_mutex_unlock(&s_mu);
}

// Whether the core was last told the coils are turning (sdk_ptz_motion). Only
// the step thread writes it, under s_mu; gs_preset reads it there. Reported from here rather than from the
// verbs: this is the one place that knows when the coils really start and
// stop, whatever stopped them (a stop, the deadline, a soft limit, a failed
// ioctl), and a seek at boot moves the picture as much as a pan does.
static bool s_told_moving = false;
// The axis that has moved while s_told_moving, -1 once both have (a diagonal):
// what the stop is reported on, the same as the start where only one moved.
static int s_told_axis = GS_PAN;

static void *step_thread(void *arg) {
    (void)arg;
    pthread_mutex_lock(&s_mu);
    if (limited(GS_PAN) || limited(GS_TILT)) {
        if (restore_pos()) {
            log_i("gpiostep: position %d/%d kept from this boot", s_pos[GS_PAN],
                  s_pos[GS_TILT]);
        } else if (s_cfg.home) {
            unlink(GS_POS_PATH);   // whatever it said, the seek replaces it
            s_homing = true;
            pthread_mutex_unlock(&s_mu);
            ptz_motion_report(1, -1, -1);
            home();
            ptz_motion_report(0, -1, -1);
            pthread_mutex_lock(&s_mu);
            s_homing = false;
            s_dir[GS_PAN] = s_dir[GS_TILT] = 0;   // gs_emit refused directions during the seek
        }
    }
    s_starting = false;
    while (s_run) {
        if (s_goto) {
            goto_locked();
        }
        int axis = gs_next_axis(s_dir, s_last);
        if (axis < 0) {
            if (s_told_moving) {
                // The coils have stopped. Said outside s_mu, then the loop
                // looks again: a new verb may have arrived meanwhile.
                s_told_moving = false;
                int ax = s_told_axis;
                pthread_mutex_unlock(&s_mu);
                ptz_motion_report(0, ax, -1);
                pthread_mutex_lock(&s_mu);
                continue;
            }
            if (s_dirty) {
                save_pos();
                s_dirty = false;
            }
            if (s_presets_dirty) {
                flush_presets_locked();
                continue;   // a command may have come during the write
            }
            pthread_cond_wait(&s_cv, &s_mu);
            continue;
        }
        int dir = s_dir[axis];
        int delay = gs_speed_delay(&s_cfg, axis, s_speed[axis]);
        int travel = s_homed[axis] ? s_cfg.travel[axis] : 0;
        unsigned gen = s_gen[axis];
        int chunk = gs_run_chunk(delay);
        if (s_dir[!axis]) {
            chunk = 1;   // a diagonal: one step each in turn, so it runs straight, not in stairs
        }
        if (s_left[axis] >= 0 && chunk > s_left[axis]) {
            chunk = s_left[axis];   // a counted move ends exactly on its count
        }
        int n = gs_clamp_step(s_pos[axis], dir, chunk, travel);
        if (n == 0) {
            bool *said = &s_limit_said[axis][dir > 0];
            if (!*said) {
                log_i("gpiostep: %s at its limit", axis == GS_PAN ? "pan" : "tilt");
                *said = true;
            }
            s_dir[axis] = 0;   // a diagonal goes on along the other axis
            continue;
        }
        s_last = axis;
        s_limit_said[axis][dir < 0] = false;
        forget_saved_pos();
        bool begin = !s_told_moving;
        s_told_moving = true;
        if (begin) {
            s_told_axis = s_dir[!axis] ? -1 : axis;   // a diagonal starts on both
        } else if (s_told_axis != axis) {
            s_told_axis = -1;
        }
        int told = s_told_axis;
        pthread_mutex_unlock(&s_mu);
        if (begin) {
            ptz_motion_report(1, told, -1);   // just before the first coils turn
        }
        bool ok = coil_move(axis, dir * n, delay);
        pthread_mutex_lock(&s_mu);
        if (!ok) {
            s_dir[GS_PAN] = s_dir[GS_TILT] = 0;
            continue;
        }
        if (s_homed[axis]) {
            s_pos[axis] += dir * n;
            s_dirty = true;
        }
        if (s_left[axis] > 0 && gen == s_gen[axis]) {
            s_left[axis] -= n;
            if (s_left[axis] <= 0) {
                s_dir[axis] = 0;   // counted out: this axis stops here
            }
        }
    }
    if (s_dirty) {
        save_pos();
    }
    if (s_presets_dirty) {
        flush_presets_locked();
    }
    bool was_moving = s_told_moving;
    s_told_moving = false;
    int ax = s_told_axis;
    pthread_mutex_unlock(&s_mu);
    if (was_moving) {
        ptz_motion_report(0, ax, -1);   // shut down mid-move: the coils stop with the thread
    }
    return NULL;
}

static bool gs_open(void) {
    pthread_mutex_lock(&s_mu);
    if (s_fd >= 0) {
        pthread_mutex_unlock(&s_mu);
        return true;
    }
    int fd = open(GS_DEV, O_RDWR);
    if (fd < 0) {
        pthread_mutex_unlock(&s_mu);
        return false;   // motion.c owns the rate-limited retry logging
    }
    s_fd = fd;
    load_config();
    load_presets();
    s_presets_dirty = false;
    s_goto = false;
    s_going = false;
    // Where the head is is re-learned on every open -- from the saved position
    // or a seek, against the travel just loaded. One kept from before a reopen
    // was measured against the old travel, and would set soft limits, and
    // report a position, the new one never vouched for.
    // The same goes for a lost axis: the plugin stays loaded across a reload,
    // so a seek cut short by the last close must not outlive this open's own.
    s_homed[GS_PAN] = s_homed[GS_TILT] = false;
    s_lost[GS_PAN] = s_lost[GS_TILT] = false;
    s_dir[GS_PAN] = s_dir[GS_TILT] = 0;
    s_run = 1;
    s_starting = true;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 0x10000);
    int rc = pthread_create(&s_thread, &attr, step_thread, NULL);
    pthread_attr_destroy(&attr);
    if (rc) {
        log_e("gpiostep: cannot start the stepping thread: %s", strerror(rc));
        s_run = 0;
        s_starting = false;
        close(s_fd);
        s_fd = -1;
        pthread_mutex_unlock(&s_mu);
        return false;
    }
    s_thread_valid = true;
    pthread_mutex_unlock(&s_mu);
    return true;
}

static void gs_close(void) {
    pthread_mutex_lock(&s_mu);
    s_dir[GS_PAN] = s_dir[GS_TILT] = 0;
    s_run = 0;
    pthread_cond_signal(&s_cv);
    bool join = s_thread_valid;
    pthread_t t = s_thread;
    s_thread_valid = false;
    pthread_mutex_unlock(&s_mu);
    if (join) {
        pthread_join(t, NULL);   // the thread finishes its last chunk, then saves
    }
    pthread_mutex_lock(&s_mu);
    if (s_fd >= 0) {
        close(s_fd);
        s_fd = -1;
    }
    pthread_mutex_unlock(&s_mu);
}

// Arm a direction (emit, steps < 0: until stopped) or a counted move, `steps`
// on each axis the verb turns. Under s_mu; false when the verb has nowhere to
// go (see gs_emit) -- a diagonal included, when either of its axes is lost.
//
// A counted move leaves a counted move on the OTHER axis running: a point
// tapped on the picture is a pan count and a tilt count, sent one after the
// other, and the head takes both at once -- a diagonal of its own. Anything
// else on that axis (a direction held until stopped) it stops, as before.
static bool gs_arm_locked(enum PtzVerb v, int speed, int steps) {
    int dir[GS_AXES];
    if (!gs_verb_dirs(&s_cfg, v, dir) || s_starting || s_homing) {
        return false;
    }
    for (int a = 0; a < GS_AXES; a++) {
        if (dir[a] && s_lost[a]) {
            return false;
        }
    }
    s_goto = false;
    if (s_going) {   // the go-to's other axis stops too: its count was the preset's
        s_dir[GS_PAN] = s_dir[GS_TILT] = 0;
        s_going = false;
    }
    bool armed[GS_AXES];
    gs_arm_axes(dir, steps, speed, s_dir, s_left, s_speed, armed);
    for (int a = 0; a < GS_AXES; a++) {
        if (armed[a]) {
            s_gen[a]++;
        }
    }
    return true;
}

static bool gs_move_steps(enum PtzVerb v, int steps, int speed) {
    pthread_mutex_lock(&s_mu);
    bool ok = steps > 0 && gs_arm_locked(v, speed, steps);
    if (ok) {
        pthread_cond_signal(&s_cv);
    }
    pthread_mutex_unlock(&s_mu);
    return ok;
}

// A count ends by itself: at its last step, at a soft limit, or when the module
// refuses a move.
static int gs_steps_left(void) {
    pthread_mutex_lock(&s_mu);
    int n = 0;
    for (int a = 0; a < GS_AXES; a++) {
        n += s_dir[a] && s_left[a] > 0 ? s_left[a] : 0;
    }
    pthread_mutex_unlock(&s_mu);
    return n;
}

// How long one step of `v` takes: a diagonal's step is one on each axis, run
// one after the other.
static long gs_step_ms(enum PtzVerb v, int speed) {
    pthread_mutex_lock(&s_mu);
    int dir[GS_AXES];
    long us = 0;
    if (gs_verb_dirs(&s_cfg, v, dir)) {
        for (int a = 0; a < GS_AXES; a++) {
            if (dir[a]) {
                us += 8L * gs_speed_delay(&s_cfg, a, speed);
            }
        }
    }
    pthread_mutex_unlock(&s_mu);
    return (us + 999) / 1000;
}

static bool gs_emit(enum PtzVerb v, int speed) {
    pthread_mutex_lock(&s_mu);
    if (v == PTZ_STOP) {
        // Homing runs to its end: the WebUI sends a stop on every button release,
        // even for a move refused because the head was homing, and a seek given up
        // leaves an axis with no position, refusing every move until a restart.
        s_dir[GS_PAN] = s_dir[GS_TILT] = 0;
        s_goto = false;
    } else {
        // Refused rather than accepted and dropped: while the head seeks its
        // stops a direction has nowhere to go, and an axis whose seek did not
        // finish has no position to keep it off them. Either way the caller
        // hears that nothing moved.
        if (!gs_arm_locked(v, speed, -1)) {
            pthread_mutex_unlock(&s_mu);
            return false;
        }
    }
    pthread_cond_signal(&s_cv);   // wake the stepping thread; never blocks
    pthread_mutex_unlock(&s_mu);
    return true;
}

static bool gs_frame_steps(int *w, int *h) {
    pthread_mutex_lock(&s_mu);
    *w = s_cfg.frame_steps[GS_PAN];
    *h = s_cfg.frame_steps[GS_TILT];
    pthread_mutex_unlock(&s_mu);
    return *w > 0 && *h > 0;
}

// Each axis's travel from the settings, 0 where it is not known (Actuator.travel).
static void gs_travel(int *pan, int *tilt) {
    pthread_mutex_lock(&s_mu);
    *pan = s_cfg.travel[GS_PAN];
    *tilt = s_cfg.travel[GS_TILT];
    pthread_mutex_unlock(&s_mu);
}

// Known on an axis that has a travel and has been homed (or kept its position
// from earlier this boot), and never mid-seek: until the seek ends, the count
// it would be measured by is not one. While the head turns it is the count at
// the end of the last chunk, which is at most GS_CHUNK_MAX steps and
// GS_RUN_CHUNK_US old: the step thread adds a chunk once its ioctl returns.
static bool gs_position(double *pan, double *tilt, bool *pan_known, bool *tilt_known) {
    pthread_mutex_lock(&s_mu);
    *pan_known = !s_homing && limited(GS_PAN) && s_homed[GS_PAN];
    *tilt_known = !s_homing && limited(GS_TILT) && s_homed[GS_TILT];
    if (*pan_known) {
        *pan = gs_norm_pos(&s_cfg, GS_PAN, s_pos[GS_PAN]);
    }
    if (*tilt_known) {
        *tilt = gs_norm_pos(&s_cfg, GS_TILT, s_pos[GS_TILT]);
    }
    pthread_mutex_unlock(&s_mu);
    return *pan_known || *tilt_known;
}

// Offered where there is a position to store, or a seek on its way to finding one.
static bool gs_has_presets(void) {
    pthread_mutex_lock(&s_mu);
    bool h = false;
    for (int a = 0; a < GS_AXES; a++) {
        h = h || (s_fd >= 0 && limited(a) &&
                  (s_homed[a] || (s_cfg.home && (s_starting || s_homing))));
    }
    pthread_mutex_unlock(&s_mu);
    return h;
}

// The seek at boot, so a page can hold its controls back until it ends.
static bool gs_calibrating(void) {
    pthread_mutex_lock(&s_mu);
    bool r = s_homing;
    pthread_mutex_unlock(&s_mu);
    return r;
}

// Refused while the head seeks its stops, a clear included: the seek ends at preset 1.
// A set is refused while the head turns, when the count is a chunk behind.
static bool gs_preset(enum PtzPresetOp op, int n) {
    if (n < 1 || n > GS_PRESETS) {
        return false;
    }
    pthread_mutex_lock(&s_mu);
    bool ok = false;
    if (s_fd < 0 || s_starting || s_homing) {
        // no position yet
    } else if (op == PTZ_PRESET_CLEAR) {
        s_preset[n][GS_PAN] = s_preset[n][GS_TILT] = -1;
        s_presets_dirty = ok = true;
    } else if (op == PTZ_PRESET_SET) {
        bool still = !s_told_moving && !s_goto && !s_dir[GS_PAN] && !s_dir[GS_TILT];
        ok = still && (s_homed[GS_PAN] || s_homed[GS_TILT]);
        if (ok) {
            for (int a = 0; a < GS_AXES; a++) {
                s_preset[n][a] = s_homed[a] ? s_pos[a] : -1;
            }
            s_presets_dirty = true;
            log_i("gpiostep: preset %d is %d/%d", n, s_preset[n][GS_PAN], s_preset[n][GS_TILT]);
        }
    } else if (op == PTZ_PRESET_GO) {
        for (int a = 0; a < GS_AXES; a++) {
            s_goto_to[a] = s_homed[a] ? preset_target(n, a) : -1;
            ok = ok || s_goto_to[a] >= 0;
        }
        s_goto = ok;
    }
    if (ok) {
        pthread_cond_signal(&s_cv);
    }
    pthread_mutex_unlock(&s_mu);
    return ok;
}

static bool gs_has(enum PtzVerb v) {
    return v == PTZ_STOP || ptz_verb_is_pantilt(v);   // the diagonals included
}

static const char *gs_proto_name(void) { return "gpiostep"; }
static bool gs_wake_noop(void) { return true; }   // nothing to wake
static int gs_fd_none(void) { return -1; }        // no UART: the zoom reader stays off

const Actuator act_gpiostep = {
    .name = "gpiostep",
    .reports_motion = true,
    .honours_speed = true,
    .proto_name = gs_proto_name,
    .open = gs_open,
    .close = gs_close,
    .emit = gs_emit,
    .move_steps = gs_move_steps,
    .steps_left = gs_steps_left,
    .frame_steps = gs_frame_steps,
    .travel = gs_travel,
    .position = gs_position,
    .preset = gs_preset,
    .has_presets = gs_has_presets,
    .calibrating = gs_calibrating,
    .step_ms = gs_step_ms,
    .has = gs_has,
    .wake_blob = gs_wake_noop,
    .wake = gs_wake_noop,
    .fd = gs_fd_none,
    .derives_mag = false,   // no zoom, so no magnification from anywhere
};
