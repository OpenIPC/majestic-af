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

#include "act_gpiostep.h"
#include "actuator.h"
#include "motion.h"

#include <errno.h>
#include <fcntl.h>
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
#define GS_POS_PATH "/tmp/gpiostep.pos"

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
static bool s_home_cancel = false;  // a stop arrived during the seek
static bool s_dirty = false;        // s_pos moved since it was last saved
static bool s_pos_saved = false;    // GS_POS_PATH describes s_pos now
static bool s_limit_said[GS_AXES][2];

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
    bool r = s_run != 0 && !s_home_cancel;
    pthread_mutex_unlock(&s_mu);
    return r;
}

// `steps` on one axis in gs_home_chunk() pieces, giving up if the plugin is being
// unloaded or an operator sent a stop. Returns false when it was interrupted.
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

// Drive each axis with a travel into its stop at 0, then to the middle of its
// travel. The overshoot past the travel makes sure the head reaches the stop
// wherever it was left; the steppers slip against it without harm, the way the
// vendor firmware's own self-check does at boot. An axis with no travel is left
// alone: there is nothing to home it against. Called without s_mu; marks each
// axis homed as it is centred, and every axis it did not finish lost.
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
        ok = home_move(a, s_cfg.travel[a] / 2);
        if (ok) {
            pthread_mutex_lock(&s_mu);
            s_pos[a] = s_cfg.travel[a] / 2;
            s_homed[a] = true;
            s_lost[a] = false;
            pthread_mutex_unlock(&s_mu);
        }
    }
    pthread_mutex_lock(&s_mu);
    for (int a = 0; a < GS_AXES; a++) {
        if (limited(a) && !s_homed[a]) {
            s_lost[a] = true;
            log_w("gpiostep: %s did not finish homing%s; it stays still until "
                  "majestic reloads the plugin or restarts, and homes it again",
                  a == GS_PAN ? "pan" : "tilt", s_home_cancel ? " (stopped)" : "");
        }
    }
    if (ok) {
        save_pos();
        log_i("gpiostep: homed, centred at %d/%d", s_pos[GS_PAN], s_pos[GS_TILT]);
    }
    pthread_mutex_unlock(&s_mu);
}

// Whether the core was last told the coils are turning (sdk_ptz_motion). Only
// the step thread reads or writes it. Reported from here rather than from the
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
            s_home_cancel = false;
            pthread_mutex_unlock(&s_mu);
            ptz_motion_report(1, -1, -1);
            home();
            ptz_motion_report(0, -1, -1);
            pthread_mutex_lock(&s_mu);
            s_homing = false;
            s_dir[GS_PAN] = s_dir[GS_TILT] = 0;   // gs_emit refused directions during the seek; a stop is spent
        }
    }
    s_starting = false;
    while (s_run) {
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
        s_dir[GS_PAN] = s_dir[GS_TILT] = 0;
        if (s_homing) {
            s_home_cancel = true;   // a stop stops the seek too
        }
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
    .frame_steps = gs_frame_steps,
    .travel = gs_travel,
    .position = gs_position,
    .step_ms = gs_step_ms,
    .has = gs_has,
    .wake_blob = gs_wake_noop,
    .wake = gs_wake_noop,
    .fd = gs_fd_none,
    .derives_mag = false,   // no zoom, so no magnification from anywhere
};
