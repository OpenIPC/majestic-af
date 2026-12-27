// act_ms32006: a pan/tilt head and an IR-cut filter on one I2C stepper driver.
//
// The MS32006 (a TMI8150-family part) drives two steppers and a filter coil
// from eleven registers. Each motor has an indexer: it is given a step period,
// a count and a direction, a GO bit starts it, and the bit clears itself when
// the count is done. The chip has no limit inputs and reports no position, and
// nothing is known that ends a count early. It takes its step timing from a
// 15 MHz clock the SoC must provide. Without that clock it still answers on
// the bus and keeps what is written to it, and runs nothing.
//
// The shape is act_gpiostep's. emit() records a direction and never blocks. A
// stepping thread turns a held direction into a chain of short counted
// segments (ms6_plan(), about MS6_SEGMENT_MS each), so a stop lands at the end
// of the segment in progress. A segment counts toward the position only once
// the chip has been seen running it. One the chip accepted and did not run is
// the sign of the missing clock: the move ends there, the head is reported
// still, and every verb is refused until a new start-up finds the chip alive.
//
// An axis whose move has ended has its motor outputs switched off (release()),
// as the vendor firmware does at the end of every move. An axis left armed
// holds current through its motor while it stands, and the tilt motor of the
// head this was written against got hot from it. The outputs stay on between
// the segments of one move.
//
// The filter coil is two bits of the register that holds the GO bits. The
// thread sets one of them for MS6_ICR_PULSE_MS between two segments and then
// clears both, and every GO write puts back the coil bits it read, so the
// pulse and the moves cannot disturb each other.
//
// What the head looks like is the board's to say, in majestic.yaml. With a
// travel known, the position is taken from the file the last run saved or
// counted from a calibration seek into the stops, and every move is then clamped
// short of them. The seek runs at open only where the board asks for it
// (ptz.headCalibrate) and only on an axis the saved file did not vouch for, and at
// any time an operator asks for one. Without a travel the axis moves
// unclamped and reports no position.

#include "act_ms32006.h"
#include "actuator.h"
#include "motion.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#include <majestic/log.h>

// Points the unit test can hold the stepping thread or close() at, to land a
// request inside a window the model's clock cannot reach: the position file
// written at the end of a calibration, and close() waiting for the thread.
// ms6_test_waiting says whether the stepping thread is waiting for work with
// none given it since, which the model's standing clock alone cannot tell on
// a loaded machine: a thread not scheduled for a while looks the same.
#ifdef MS6_TEST_HOOKS
void ms6_test_saved(void);
void ms6_test_joining(void);
void ms6_test_waiting(bool waiting);
#else
static inline void ms6_test_saved(void) {}
static inline void ms6_test_joining(void) {}
static inline void ms6_test_waiting(bool waiting) { (void)waiting; }
#endif

// ---- the I2C device ---------------------------------------------------------

static int r_fd = -1;

// No kernel driver binds to the chip, and I2C_SLAVE_FORCE takes the address
// whether one does or not.
static bool real_open(const char *device, int address) {
    int fd = open(device, O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }
    if (ioctl(fd, I2C_SLAVE_FORCE, address) < 0) {
        close(fd);
        return false;
    }
    r_fd = fd;
    return true;
}

static void real_close(void) {
    if (r_fd >= 0) {
        close(r_fd);
        r_fd = -1;
    }
}

// One register per transfer, as an I2C block of one byte: the framing the
// vendor firmware uses.
static int real_xfer(unsigned char rw, unsigned char reg, union i2c_smbus_data *d) {
    struct i2c_smbus_ioctl_data a = {
        .read_write = rw,
        .command = reg,
        .size = I2C_SMBUS_I2C_BLOCK_DATA,
        .data = d,
    };
    return ioctl(r_fd, I2C_SMBUS, &a);
}

static int real_read(unsigned char reg) {
    union i2c_smbus_data d;
    memset(&d, 0, sizeof d);
    d.block[0] = 1;
    if (real_xfer(I2C_SMBUS_READ, reg, &d) < 0 || d.block[0] != 1) {
        return -1;
    }
    return d.block[1];
}

static bool real_write(unsigned char reg, unsigned char val) {
    union i2c_smbus_data d;
    memset(&d, 0, sizeof d);
    d.block[0] = 1;
    d.block[1] = val;
    return real_xfer(I2C_SMBUS_WRITE, reg, &d) >= 0;
}

static long long real_now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000LL + ts.tv_nsec / 1000000;
}

static void real_sleep_ms(long ms) {
    struct timespec ts = {ms / 1000, (ms % 1000) * 1000000L};
    while (nanosleep(&ts, &ts) < 0 && errno == EINTR) {
    }
}

static const Ms6Io real_io = {
    .open = real_open,
    .close = real_close,
    .read = real_read,
    .write = real_write,
    .now_ms = real_now_ms,
    .sleep_ms = real_sleep_ms,
};

static const Ms6Io *io = &real_io;

void ms32006_set_io(const Ms6Io *test_io) { io = test_io ? test_io : &real_io; }

// ---- state ------------------------------------------------------------------

// A chip found dormant or silent is asked again no sooner than this, at open
// and while open. The start-up it takes resets the chip and holds the caller
// (motion.c's lock, at open) for MS6_RESET_MS, and every status request of the
// WebUI retries the open.
#define MS6_PROBE_MS 10000
// How often the end of a segment is looked for once its time is up.
#define MS6_POLL_MS 2
// How often a still head waiting out calibrate_after_idle_ms looks for work.
#define MS6_POLL_IDLE_MS 100

static pthread_mutex_t s_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t s_cv = PTHREAD_COND_INITIALIZER;
static pthread_t s_thread;

// Give the stepping thread work. Under s_mu.
static void wake_locked(void) {
    ms6_test_waiting(false);
    pthread_cond_signal(&s_cv);
}
static bool s_thread_valid = false;
static int s_run = 0;
static bool s_open = false;
static Ms6Config s_cfg;
// What the last verbs armed, per axis. The head runs one axis at a time: a
// count armed on the second axis waits for the first to finish.
static int s_dir[MS6_AXES];     // -1 left or down, +1 right or up, 0 still
static int s_speed[MS6_AXES];   // 1..63, or 0 for the board's rate
static int s_left[MS6_AXES] = {-1, -1};   // steps to go on a counted move; -1 = until stopped
static int s_done[MS6_AXES];    // steps into the move, which is where the ramp is
static unsigned s_gen[MS6_AXES];
static int s_cur = MS6_PAN;     // the axis whose move is in progress
static int s_pos[MS6_AXES];
// Per axis, under s_mu. "known": s_pos is a physical position. "lost": a seek
// did not finish, so the axis is refused moves until a calibration that does.
static bool s_known[MS6_AXES];
static bool s_lost[MS6_AXES];
static bool s_calibrating = false;
static bool s_starting = false;
static bool s_calibrate_cancel = false;
// The seek in progress is one a stop does not end: a recalibration, or one an
// operator asked for. Only the one at start-up can be stopped.
static bool s_calibrate_held = false;
// An operator asked for a calibration and the stepping thread has not begun it.
static bool s_calibrate_asked = false;
// The seek in progress covers every axis with a travel and ends at home, as
// an operator's does. One the head began by itself is extended to this when
// an operator asks during it.
static bool s_calibrate_full = false;
static bool s_presets_dirty = false;    // the preset file is behind s_preset
static bool s_dirty = false;
static bool s_pos_saved = false;
static bool s_limit_said[MS6_AXES][2];
static unsigned char s_coil = 0;   // the coil bit a day or night verb asked for
static enum Ms6Health s_health = MS6_HEALTHY;
static bool s_probe_wanted = false;
static long long s_probe_at;
// The last open found no chip that runs, when, and what was wrong: for the
// back-off, and so the reason is logged once and not on every retry.
// The stored positions, in steps; -1 on an axis the preset does not cover,
// and on both for a preset not set.
static int s_preset[MS6_PRESETS + 1][MS6_AXES];
// A go-to asked for and not yet armed, and whether a segment is on the chip.
// The go-to is armed by the stepping thread between segments, when the count
// of the position is current.
static int s_goto = 0;
static bool s_in_segment = false;
// Steps each axis has turned since it was last calibrated, and when the
// head last moved, for calibrate_after_steps.
static long s_travelled[MS6_AXES];
static long long s_moved_at;
static bool s_refused = false;
static long long s_refused_at;
static enum Ms6Health s_refused_why;

static const char *axis_name(int axis) { return axis == MS6_PAN ? "pan" : "tilt"; }

static void load_config(void) {
    ms6_config_read(&s_cfg);
    if (!s_cfg.travel[MS6_PAN] && !s_cfg.travel[MS6_TILT]) {
        log_w("ms32006: no ptz.headPanTravel or ptz.headTiltTravel, so no travel limits, no "
              "position and no calibration");
    }
}

static bool limited(int axis) { return s_cfg.travel[axis] > 0; }

static bool restore_pos(void) {
    FILE *f = fopen(s_cfg.pos_file, "r");
    if (!f) {
        return false;
    }
    char line[64];
    bool read = fgets(line, sizeof line, f) != NULL;
    fclose(f);
    if (!read) {
        return false;
    }
    int pos[MS6_AXES];
    bool known[MS6_AXES];
    if (!ms6_parse_pos(&s_cfg, line, pos, known)) {
        return false;
    }
    for (int a = 0; a < MS6_AXES; a++) {
        if (known[a]) {
            s_pos[a] = pos[a];
            s_known[a] = true;
        }
    }
    s_pos_saved = true;
    return true;
}

// An axis with no known position is written as -1, which no travel contains.
// Written to a file beside it and renamed over it, so a power cut or a kill
// leaves the old content or the new, never a torn line that still parses (a
// position cut to "3680 6" would be taken as valid).
static bool write_atomic(const char *path, const char *text) {
    char tmp[PATH_MAX];
    if (snprintf(tmp, sizeof tmp, "%s.new", path) >= (int)sizeof tmp) {
        log_e("ms32006: %s: path too long", path);
        return false;
    }
    FILE *f = fopen(tmp, "w");
    if (!f) {
        log_e("ms32006: cannot write %s: %s", tmp, strerror(errno));
        return false;
    }
    bool ok = fputs(text, f) >= 0 && fflush(f) == 0 && fsync(fileno(f)) == 0;
    ok = fclose(f) == 0 && ok;
    if (!ok || rename(tmp, path) != 0) {
        log_e("ms32006: cannot write %s: %s", path, strerror(errno));
        unlink(tmp);
        return false;
    }
    return true;
}

static void save_pos(void) {
    if (!s_known[MS6_PAN] && !s_known[MS6_TILT]) {
        return;
    }
    char text[32];
    snprintf(text, sizeof text, "%d %d\n", s_known[MS6_PAN] ? s_pos[MS6_PAN] : -1,
             s_known[MS6_TILT] ? s_pos[MS6_TILT] : -1);
    if (write_atomic(s_cfg.pos_file, text)) {
        s_pos_saved = true;
    }
}

// The saved position goes when the head starts to move and comes back when
// it stops, so a majestic killed mid-move leaves no file to trust. It comes
// back whatever the move did: the axis that did not move is still known, and
// so is one whose segment the chip never ran.
static void forget_saved_pos(void) {
    if (s_pos_saved) {
        unlink(s_cfg.pos_file);
        s_pos_saved = false;
        s_dirty = true;
    }
}

static void load_presets(void) {
    memset(s_preset, 0xff, sizeof s_preset);
    FILE *f = fopen(s_cfg.preset_file, "r");
    if (!f) {
        return;
    }
    char line[64];
    while (fgets(line, sizeof line, f)) {
        int n, pos[MS6_AXES];
        bool known[MS6_AXES];
        if (ms6_parse_preset(&s_cfg, line, &n, pos, known)) {
            for (int a = 0; a < MS6_AXES; a++) {
                s_preset[n][a] = known[a] ? pos[a] : -1;
            }
        }
    }
    fclose(f);
}

// The preset file is written by the stepping thread with s_mu released, from
// a copy taken under it: a flash write and its fsync can take long enough to
// hold up every ptz command and the motor if done under the lock.
static void save_presets(const int (*set)[MS6_AXES]) {
    static char text[MS6_PRESETS * 24 + 1];
    size_t used = 0;
    text[0] = 0;
    for (int n = 1; n <= MS6_PRESETS; n++) {
        if (set[n][MS6_PAN] >= 0 || set[n][MS6_TILT] >= 0) {
            used += (size_t)snprintf(text + used, sizeof text - used, "%d %d %d\n", n,
                                     set[n][MS6_PAN], set[n][MS6_TILT]);
        }
    }
    write_atomic(s_cfg.preset_file, text);
}

// ---- the chip ---------------------------------------------------------------
//
// Everything below this line that touches the bus runs on the stepping
// thread with s_mu released, or in open() and close() while there is no
// thread.

static bool set_rate(int axis, int hz) {
    unsigned char lo, hi;
    ms6_period_bytes(hz, 0, &lo, &hi);
    if (!io->write(MS6_REG_PERIOD_LO(axis), lo)) {
        return false;
    }
    int old = io->read(MS6_REG_PERIOD_HI(axis));
    if (old < 0) {
        return false;
    }
    ms6_period_bytes(hz, (unsigned char)old, &lo, &hi);
    return io->write(MS6_REG_PERIOD_HI(axis), hi);
}

// The start-up the vendor firmware issues once: a reset, the run bit, each
// motor's rate with the top bit of its period-high register, the run bit again.
static bool chip_init(void) {
    int v;
    if (!io->write(MS6_REG_MODE, MS6_MODE_RESET) || !io->write(MS6_REG_MODE, MS6_MODE_ON)) {
        return false;
    }
    io->sleep_ms(MS6_RESET_MS);
    if ((v = io->read(MS6_REG_MODE)) < 0 || !io->write(MS6_REG_MODE, (unsigned char)(v | MS6_MODE_RUN))) {
        return false;
    }
    for (int a = 0; a < MS6_AXES; a++) {
        if (!set_rate(a, s_cfg.speed[a])) {
            return false;
        }
        if ((v = io->read(MS6_REG_PERIOD_HI(a))) < 0 ||
            !io->write(MS6_REG_PERIOD_HI(a), (unsigned char)(v | MS6_PERIOD_INIT))) {
            return false;
        }
    }
    return (v = io->read(MS6_REG_MODE)) >= 0 &&
           io->write(MS6_REG_MODE, (unsigned char)(v | MS6_MODE_RUN));
}

// Both coil bits clear, confirmed by reading them back. Retried, because a
// coil bit left set carries current until something clears it.
static bool coil_rest(void) {
    for (int i = 0; i < 20; i++) {
        int ctrl = io->read(MS6_REG_CTRL);
        if (ctrl >= 0 && !(ctrl & MS6_ICR_BITS)) {
            return true;
        }
        if (ctrl < 0 || !io->write(MS6_REG_CTRL, ms6_ctrl_coil((unsigned char)ctrl, 0))) {
            io->sleep_ms(10);
        }
    }
    log_e("ms32006: the filter coil bits could not be confirmed clear; the coil may be "
          "carrying current");
    return false;
}

// Whether the indexer of `axis` is busy: 1, 0, or -1 when it cannot be read.
static int busy(int axis) {
    int ctrl = io->read(MS6_REG_CTRL);
    int st = io->read(MS6_REG_STATUS(axis));
    if (ctrl < 0 || st < 0) {
        return -1;
    }
    return (ctrl & MS6_GO(axis)) || ms6_status_running(st);
}

// busy(), once the indexer has had MS6_STUCK_MS to finish a count.
static int idle_wait(int axis) {
    int b = busy(axis);
    for (long long t0 = io->now_ms(); b == 1 && io->now_ms() - t0 <= MS6_STUCK_MS;
         b = busy(axis)) {
        io->sleep_ms(MS6_POLL_MS);
    }
    return b;
}

// Whether the last arm write of each axis may have left its outputs on.
// Touched by the stepping thread, and by open() and close() while there is
// none.
static bool s_armed[MS6_AXES];

// Switch the motor outputs of `axis` off: the count and the arm register
// cleared, then the axis's GO bit added to the control register as read, coil
// bits kept. On the camera this left the arm and control registers at 0 and
// the head still. The count has to go too: the indexer runs a count with the
// outputs off as well (datasheet, 2.7), so a count left in the register moves
// its phase on while the motor stands, and the next move starts up to a few
// steps off. A count cut short by a failed read may still be running, and the
// control write carries the other axis's GO bit as read, so nothing is written
// until both indexers read idle. False when they do not, and when a transfer
// failed.
static bool release(int axis) {
    unsigned char rarm = MS6_REG_ARM(axis);
    s_armed[axis] = false;
    if (idle_wait(MS6_PAN) != 0 || idle_wait(MS6_TILT) != 0) {
        return false;
    }
    int ctrl;
    if (!io->write(MS6_REG_COUNT_LO(axis), 0) || !io->write(rarm, 0) ||
        (ctrl = io->read(MS6_REG_CTRL)) < 0 ||
        !io->write(MS6_REG_CTRL, ms6_ctrl_go((unsigned char)ctrl, axis))) {
        return false;
    }
    int back = io->read(rarm);
    if (back < 0) {
        return false;
    }
    if (back != 0) {
        log_e("ms32006: the %s arm register reads 0x%02x after it was cleared; the motor may be "
              "carrying current",
              axis_name(axis), back);
    }
    return true;
}

// The start-up, both motors' outputs off, then the status registers, then the
// coil at rest. The outputs are switched off whatever the last run or the
// vendor firmware left them as. A chip that answers on the bus is taken as
// usable: on the camera both status registers read 0x00 at idle with
// the clock and without it, so only a move can show the clock missing (a
// segment the chip takes and does not run).
static enum Ms6Health chip_start(void) {
    if (!chip_init()) {
        return MS6_SILENT;
    }
    // A failure on one output still leaves the others to be switched off.
    bool pan_off = release(MS6_PAN);
    bool tilt_off = release(MS6_TILT);
    enum Ms6Health h =
        ms6_probe(io->read(MS6_REG_STATUS(MS6_PAN)), io->read(MS6_REG_STATUS(MS6_TILT)));
    int ctrl = io->read(MS6_REG_CTRL);
    if (ctrl < 0) {
        return MS6_SILENT;
    }
    if (ctrl & MS6_ICR_BITS) {
        log_w("ms32006: a filter coil bit was found set (control register 0x%02x); cleared", ctrl);
        if (!coil_rest()) {
            return MS6_SILENT;
        }
    }
    return pan_off && tilt_off ? h : MS6_SILENT;
}

// One filter pulse. Only the coil bits change: a GO bit read here is written
// back as it was.
static bool coil_pulse(unsigned char coil) {
    int ctrl = io->read(MS6_REG_CTRL);
    if (ctrl < 0) {
        return false;
    }
    bool set = io->write(MS6_REG_CTRL, ms6_ctrl_coil((unsigned char)ctrl, coil));
    if (set) {
        io->sleep_ms(MS6_ICR_PULSE_MS);
    }
    return coil_rest() && set;
}

// The vendor firmware writes the mode register and then the GO bit before
// every start.
static bool fire(int axis) {
    int mode = io->read(MS6_REG_MODE);
    if (mode < 0 || !io->write(MS6_REG_MODE, (unsigned char)(mode | MS6_MODE_ON | MS6_MODE_RUN))) {
        return false;
    }
    int ctrl = io->read(MS6_REG_CTRL);
    return ctrl >= 0 && io->write(MS6_REG_CTRL, ms6_ctrl_go((unsigned char)ctrl, axis));
}

enum Ran {
    RAN_OK,      // the chip was seen running the count, and seen done
    RAN_NOT,     // the chip took the writes and did not run: no reference clock
    RAN_SILENT,  // a transfer failed
    RAN_STUCK,   // still running long after the count should be done
};

// Whether the core was last told the head is turning (sdk_ptz_motion), and
// on which axis: -1 once both have moved, and for the calibration seek. Only the
// step thread touches these. A start is reported from where the chip is first
// seen running, never from the verb: a chip that takes a move and does not
// run it has moved nothing, and nothing is reported.
static bool s_told_moving = false;
static int s_told_axis = MS6_PAN;
// When the calibration seek in progress will be over at the latest, or 0 when
// none is: a seek is one move to the core, with an end it can count on.
static long long s_seek_end_ms = 0;

static void tell_moving(int axis) {
    if (!s_told_moving) {
        s_told_moving = true;
        s_told_axis = axis;
        long upper = -1;
        if (s_seek_end_ms) {
            long long left = s_seek_end_ms - io->now_ms();
            upper = left > 0 ? (long)left : 1;
        }
        ptz_motion_report(1, axis, upper);
    } else if (s_told_axis != axis) {
        s_told_axis = -1;
    }
}

static void tell_still(void) {
    if (s_told_moving) {
        s_told_moving = false;
        ptz_motion_report(0, s_told_axis, -1);
    }
}

// One counted segment, in the order the vendor firmware issues a move: a
// zero-count arm and GO, then the rate, the count, the arm and GO again. A
// GO written while the indexer is stepping is one of the things seen before
// the chip latched up, so nothing is written unless it reads idle. The move
// is reported to the core on `tell` (an axis, or -1) once it is seen running.
static enum Ran run_segment(int axis, int dir_bit, Ms6Segment s, int tell) {
    unsigned char rcount = MS6_REG_COUNT_LO(axis), rarm = MS6_REG_ARM(axis);
    int b = idle_wait(axis);
    if (b == 1) {
        return RAN_STUCK;
    }
    int before = io->read(MS6_REG_COUNTER(axis));
    if (b < 0 || before < 0) {
        return RAN_SILENT;
    }

    s_armed[axis] = true;
    if (!io->write(rcount, 0) || !io->write(rarm, ms6_arm_byte(dir_bit, 0)) || !fire(axis) ||
        !set_rate(axis, s.hz) || !io->write(rcount, ms6_count_lo(s.count)) ||
        !io->write(rarm, ms6_arm_byte(dir_bit, s.count)) || !fire(axis)) {
        return RAN_SILENT;
    }

    // A chip with no clock reads its GO bit back clear at once, so the first
    // look decides whether it runs. After that the count is left to finish,
    // with four times its length and a second before it is called stuck. A
    // calibration's bound (ms6_segment_max_us) allows each segment all of
    // this, so the core is never told a seek is over while it still runs.
    long long t0 = io->now_ms();
    long long eta = t0 + ms6_run_us(s.count, s.hz) / 1000;
    long long deadline = t0 + MS6_STUCK_TIMES * (eta - t0) + MS6_STUCK_MS;
    bool ran = false;
    for (;;) {
        b = busy(axis);
        if (b < 0) {
            return RAN_SILENT;
        }
        if (!b) {
            break;
        }
        ran = true;
        tell_moving(tell);
        long long now = io->now_ms();
        if (now >= deadline) {
            return RAN_STUCK;
        }
        io->sleep_ms(eta - now > MS6_POLL_MS ? (long)(eta - now) : MS6_POLL_MS);
    }
    if (!ran) {
        // Never seen busy. The step counter still tells a count that ended
        // before the first look from one that never began: it ends on the low
        // byte of the count, where a chip that did not run leaves it alone.
        int after = io->read(MS6_REG_COUNTER(axis));
        if (after < 0) {
            return RAN_SILENT;
        }
        ran = after != before && after == ms6_count_lo(s.count);
        if (ran) {
            tell_moving(tell);
        }
    }
    return ran ? RAN_OK : RAN_NOT;
}

// Every move asked for ends. One left queued when the chip stops answering
// would start by itself after the reprobe a later verb sets off. Under s_mu.
static void end_moves_locked(void) {
    s_dir[MS6_PAN] = s_dir[MS6_TILT] = 0;
    s_left[MS6_PAN] = s_left[MS6_TILT] = -1;
}

// A segment did not run as asked: every move ends, and the chip is not
// driven again until it is known to run. Under s_mu.
static void fault_locked(int axis, enum Ran r) {
    end_moves_locked();
    s_coil = 0;
    switch (r) {
    case RAN_NOT:
        // Nothing moved, so the position stands.
        s_health = MS6_DORMANT;
        break;
    case RAN_SILENT:
        s_health = MS6_SILENT;
        s_known[axis] = false;
        break;
    default:
        s_health = MS6_STUCK;
        s_known[axis] = false;
        break;
    }
    log_e("ms32006: a %s move did not run as asked: the chip %s%s. %s", axis_name(axis),
          ms6_health_text(s_health),
          s_health == MS6_DORMANT ? ". The SoC provides that clock (pin function and gate)" : "",
          s_health == MS6_STUCK ? "It is left alone until majestic restarts"
                                : "Every move is refused until it runs again");
    s_probe_at = io->now_ms();
}

static bool seek_wanted(void) {
    pthread_mutex_lock(&s_mu);
    bool r = s_run != 0 && !s_calibrate_cancel && s_health == MS6_HEALTHY;
    pthread_mutex_unlock(&s_mu);
    return r;
}

// `steps` on one axis, unclamped, giving up if the plugin is being unloaded,
// an operator sent a stop, or the chip did not run a segment. Without s_mu.
static bool seek(int axis, int dir, int steps, int hz) {
    for (int done = 0; done < steps;) {
        if (!seek_wanted()) {
            return false;
        }
        Ms6Segment s = ms6_plan(&s_cfg, axis, hz, done, steps - done);
        enum Ran r = run_segment(axis, ms6_dir_bit(&s_cfg, axis, dir), s, -1);
        if (r != RAN_OK) {
            pthread_mutex_lock(&s_mu);
            fault_locked(axis, r);
            pthread_mutex_unlock(&s_mu);
            return false;
        }
        done += s.count;
    }
    return true;
}

// Where preset n puts `axis`, or -1 where it does not. Home, while it is not
// stored, is the middle of the travel.
static int preset_target(int n, int axis) {
    int p = s_preset[n][axis];
    if (p < 0 && n == MS6_HOME_PRESET && limited(axis)) {
        bool stored = s_preset[n][MS6_PAN] >= 0 || s_preset[n][MS6_TILT] >= 0;
        p = stored ? -1 : s_cfg.travel[axis] / 2;
    }
    return p;
}

// The calibration in progress, under s_mu: the axes it covers, where each
// goes once it has met its stop (-1: home), and how far each has got. An
// operator's request extends one the head began by itself (ms6_calibrate), so
// these change while it runs.
static bool s_cal_which[MS6_AXES];
static int s_cal_back[MS6_AXES];
static bool s_cal_zeroed[MS6_AXES];   // has met its stop, and is counted from it
static bool s_cal_placed[MS6_AXES];   // has reached where it goes
static int s_cal_at[MS6_AXES];        // where it is, once zeroed
static bool s_cal_done = false;       // nothing is left to do: too late to extend
static bool s_cal_failed = false;     // with s_cal_done: it stopped short

// The longest the calibration of the axes in `which` can take, in ms. One
// that can still be extended is allowed a whole calibration of every axis
// more, which covers anything an extension adds: an axis not yet covered is
// sought and placed, and one already placed goes on to home, a move no longer
// than its travel. Under s_mu.
static long calibration_bound_locked(const bool which[MS6_AXES], bool extensible) {
    long bound = 0;
    for (int a = 0; a < MS6_AXES; a++) {
        bound += which[a] ? ms6_calibrate_ms(&s_cfg, a) : 0;
        bound += extensible && limited(a) ? ms6_calibrate_ms(&s_cfg, a) : 0;
    }
    return bound;
}

// Where `axis` goes once it has met its stop. Under s_mu.
static int cal_target_locked(int axis) {
    int to = s_cal_back[axis] >= 0 ? s_cal_back[axis] : preset_target(MS6_HOME_PRESET, axis);
    return to >= 0 ? to : s_cfg.travel[axis] / 2;
}

// Drive each axis of s_cal_which into its stop at 0 (left, and down: tilt
// seeks the bottom stop, the way gravity helps it), then to s_cal_back where
// it is given and to home (preset_target) otherwise. The axes meet their stops
// first, pan before tilt, and then go where they go, so an axis added on the
// way is taken in turn. The seek is one bounded run of the travel and an
// eighth more at the calibration rate, so the stop is met once and not ground
// into. Called without s_mu; marks each axis known as it arrives, and every
// axis it did not finish lost.
static void calibrate(void) {
    bool ok = true;
    for (;;) {
        pthread_mutex_lock(&s_mu);
        int a = -1, to = -1;
        for (int x = 0; x < MS6_AXES && a < 0; x++) {
            a = s_cal_which[x] && !s_cal_zeroed[x] ? x : -1;
        }
        for (int x = 0; x < MS6_AXES && a < 0; x++) {
            if (s_cal_which[x] && !s_cal_placed[x]) {
                a = x;
                to = cal_target_locked(x);
            }
        }
        s_cal_done = a < 0;
        int from = a >= 0 ? s_cal_at[a] : 0;
        pthread_mutex_unlock(&s_mu);
        if (a < 0) {
            break;
        }
        if (to < 0) {
            ok = seek(a, -1, ms6_seek_steps(&s_cfg, a), ms6_calibrate_hz(&s_cfg, a));
            if (!ok) {
                break;
            }
            pthread_mutex_lock(&s_mu);
            s_cal_zeroed[a] = true;
            s_cal_at[a] = 0;
            pthread_mutex_unlock(&s_mu);
            continue;
        }
        int d = to - from;
        ok = d == 0 || seek(a, d > 0 ? 1 : -1, d > 0 ? d : -d, s_cfg.speed[a]);
        if (!ok) {
            break;
        }
        pthread_mutex_lock(&s_mu);
        s_cal_at[a] = to;
        // An extension during the move may have sent the axis on to home.
        s_cal_placed[a] = cal_target_locked(a) == to;
        s_pos[a] = to;
        s_known[a] = true;
        s_lost[a] = false;
        s_travelled[a] = 0;
        pthread_mutex_unlock(&s_mu);
    }
    s_seek_end_ms = 0;
    pthread_mutex_lock(&s_mu);
    s_cal_done = true;
    s_cal_failed = !ok;
    for (int a = 0; a < MS6_AXES; a++) {
        if (s_cal_which[a] && !s_known[a]) {
            s_lost[a] = true;
            log_w("ms32006: %s did not finish calibrating%s; it stays still until it is "
                  "calibrated again",
                  axis_name(a), s_calibrate_cancel ? " (stopped)" : "");
        }
    }
    save_pos();   // an axis kept from the last run stays known whatever the seek did
    if (ok) {
        log_i("ms32006: calibrated, at %d/%d", s_pos[MS6_PAN], s_pos[MS6_TILT]);
    }
    pthread_mutex_unlock(&s_mu);
    ms6_test_saved();
}

static bool arm_locked(enum PtzVerb v, int speed, int steps);

// Arm the go-to to preset s_goto from the position as counted now. Under
// s_mu, on the stepping thread, with no segment on the chip.
static void goto_locked(void) {
    static const enum PtzVerb toward[MS6_AXES][2] = {{PTZ_LEFT, PTZ_RIGHT}, {PTZ_DOWN, PTZ_UP}};
    int n = s_goto;
    s_goto = 0;
    for (int a = 0; a < MS6_AXES; a++) {
        int to = preset_target(n, a);
        if (to >= 0 && s_known[a] && !s_lost[a] && to != s_pos[a]) {
            int d = to - s_pos[a];
            arm_locked(toward[a][d > 0], 0, d > 0 ? d : -d);
        }
    }
}

// Which axes are due a calibration by calibrate_after_steps. True when the
// head has stood still long enough for it to start now; otherwise *wait_ms
// is how much longer, or 0 when no axis is due. Under s_mu.
static bool calibration_due_locked(bool due[MS6_AXES], long *wait_ms) {
    *wait_ms = 0;
    bool any = false;
    for (int a = 0; a < MS6_AXES; a++) {
        due[a] = s_cfg.calibrate_after_steps > 0 && limited(a) && s_known[a] && !s_lost[a] &&
                 s_travelled[a] >= s_cfg.calibrate_after_steps;
        any = any || due[a];
    }
    if (!any) {
        return false;
    }
    long long still = io->now_ms() - s_moved_at;
    if (still >= s_cfg.calibrate_after_idle_ms) {
        return true;
    }
    *wait_ms = (long)(s_cfg.calibrate_after_idle_ms - still);
    return false;
}

// calibrate() the axes in `which`, with their positions withdrawn until the
// seek gives them back. `back` as s_cal_back, or NULL for home on every axis.
// `held`: a stop does not end it. `full`: an operator asked for it, so it
// covers every axis already and ends at home. Called with s_mu held, on the
// stepping thread, between segments; returns with it held.
static void calibrate_locked(const bool which[MS6_AXES], const int back[MS6_AXES], bool held,
                             bool full) {
    log_i("ms32006: calibrating%s%s", which[MS6_PAN] ? " pan" : "", which[MS6_TILT] ? " tilt" : "");
    for (int a = 0; a < MS6_AXES; a++) {
        if (which[a]) {
            s_known[a] = false;
        }
        s_cal_which[a] = which[a];
        s_cal_back[a] = back ? back[a] : -1;
        s_cal_zeroed[a] = s_cal_placed[a] = false;
        s_cal_at[a] = 0;
    }
    s_cal_done = s_cal_failed = false;
    forget_saved_pos();   // the seek moves the head; the file comes back after it
    s_calibrating = true;
    s_calibrate_held = held;
    s_calibrate_full = full;
    s_calibrate_cancel = false;
    s_calibrate_asked = false;
    s_seek_end_ms = io->now_ms() + calibration_bound_locked(which, !full);
    pthread_mutex_unlock(&s_mu);
    // A move the seek replaced has stopped by now, so the seek starts a move
    // of its own at the core, the one its bound belongs to.
    tell_still();
    calibrate();
    tell_still();
    pthread_mutex_lock(&s_mu);
    s_calibrating = false;
    s_calibrate_held = false;
    s_calibrate_full = false;
    s_moved_at = io->now_ms();
}

// Calibrate the axes that are due and put the head back where it stood.
// Called with s_mu held, on the stepping thread, with the head still; returns
// with it held.
static void recalibrate_locked(const bool due[MS6_AXES]) {
    int back[MS6_AXES];
    for (int a = 0; a < MS6_AXES; a++) {
        back[a] = due[a] ? s_pos[a] : -1;
        if (due[a]) {
            log_i("ms32006: %s has turned %ld steps since its last calibration", axis_name(a),
                  s_travelled[a]);
        }
    }
    calibrate_locked(due, back, true, false);
}

// The calibration an operator asked for: every axis with a travel, lost ones
// included, which is how an axis whose seek failed gets its position back
// without a restart. It ends at home. Under s_mu, as calibrate_locked().
static void operator_calibrate_locked(void) {
    if (s_health != MS6_HEALTHY) {
        // The chip failed between the request and now; the fault is logged.
        s_calibrate_asked = false;
        return;
    }
    bool which[MS6_AXES];
    for (int a = 0; a < MS6_AXES; a++) {
        which[a] = limited(a);
    }
    log_i("ms32006: calibration asked for");
    calibrate_locked(which, NULL, true, true);
}

// Write the preset file from a copy, with s_mu released. Called and returns
// with s_mu held, on the stepping thread.
static void flush_presets_locked(void) {
    static int copy[MS6_PRESETS + 1][MS6_AXES];
    memcpy(copy, s_preset, sizeof copy);
    s_presets_dirty = false;
    pthread_mutex_unlock(&s_mu);
    save_presets((const int (*)[MS6_AXES])copy);
    pthread_mutex_lock(&s_mu);
}

static void *step_thread(void *arg) {
    (void)arg;
    pthread_mutex_lock(&s_mu);
    if (s_cfg.restore && restore_pos()) {
        log_i("ms32006: position %d/%d kept from the last run (-1: not known)",
              s_known[MS6_PAN] ? s_pos[MS6_PAN] : -1, s_known[MS6_TILT] ? s_pos[MS6_TILT] : -1);
    }
    bool which[MS6_AXES];
    bool any = false;
    for (int a = 0; a < MS6_AXES; a++) {
        which[a] = s_cfg.calibrate && limited(a) && !s_known[a];
        any = any || which[a];
    }
    if (s_calibrate_asked) {
        operator_calibrate_locked();   // covers every axis the start-up would
    } else if (any) {
        calibrate_locked(which, NULL, false, false);
    }
    s_starting = false;
    while (s_run) {
        if (s_probe_wanted) {
            // A verb was refused because the chip does not run. Start it up
            // again and look, so a clock that came back is noticed.
            s_probe_wanted = false;
            bool due = (s_health == MS6_DORMANT || s_health == MS6_SILENT) &&
                       io->now_ms() - s_probe_at >= MS6_PROBE_MS;
            if (due) {
                pthread_mutex_unlock(&s_mu);
                enum Ms6Health h = chip_start();
                pthread_mutex_lock(&s_mu);
                s_probe_at = io->now_ms();
                if (h == MS6_HEALTHY) {
                    // The start-up cannot see the clock (chip_start), so
                    // the chip is driven again and its next move tells.
                    s_health = h;
                    log_i("ms32006: the chip answers again; the next move shows whether it runs");
                }
            }
            continue;
        }
        // An axis that still holds a direction is between two segments of
        // its move and keeps its outputs on. A stuck chip may still be
        // stepping, and nothing is written to it.
        int idle = -1;
        for (int a = 0; a < MS6_AXES && idle < 0; a++) {
            idle = s_armed[a] && !s_dir[a] ? a : -1;
        }
        if (idle >= 0 && s_health != MS6_STUCK) {
            bool healthy = s_health == MS6_HEALTHY;
            pthread_mutex_unlock(&s_mu);
            bool ok = release(idle);
            pthread_mutex_lock(&s_mu);
            if (!ok && healthy && s_health == MS6_HEALTHY) {
                end_moves_locked();
                s_health = MS6_SILENT;
                s_probe_at = io->now_ms();
                log_e("ms32006: the chip stopped answering while the %s motor was switched off",
                      axis_name(idle));
            }
            continue;
        }
        if (s_coil && s_health == MS6_HEALTHY) {
            unsigned char coil = s_coil;
            s_coil = 0;
            pthread_mutex_unlock(&s_mu);
            bool ok = coil_pulse(coil);
            pthread_mutex_lock(&s_mu);
            if (!ok) {
                end_moves_locked();
                s_health = MS6_SILENT;
                s_probe_at = io->now_ms();
                log_e("ms32006: the chip stopped answering during a filter pulse");
            }
            continue;
        }
        if (s_presets_dirty) {
            flush_presets_locked();
            continue;
        }
        if (s_calibrate_asked) {
            operator_calibrate_locked();
            continue;
        }
        if (s_goto) {
            goto_locked();
            continue;
        }
        if (!s_dir[s_cur] && s_dir[!s_cur]) {
            s_cur = !s_cur;
        }
        int axis = s_cur;
        int dir = s_dir[axis];
        if (!dir || s_health != MS6_HEALTHY) {
            if (s_told_moving) {
                // The head has stopped. Said outside s_mu, then the loop
                // looks again: a new verb may have arrived meanwhile.
                pthread_mutex_unlock(&s_mu);
                tell_still();
                pthread_mutex_lock(&s_mu);
                continue;
            }
            if (s_dirty) {
                save_pos();
                s_dirty = false;
            }
            bool due[MS6_AXES];
            long wait_ms = 0;
            if (s_health == MS6_HEALTHY && calibration_due_locked(due, &wait_ms)) {
                recalibrate_locked(due);
                continue;
            }
            if (wait_ms > 0) {
                // A calibration is due once the head has stood still long
                // enough. Look again shortly, so a verb that arrives meanwhile
                // is taken within this sleep.
                pthread_mutex_unlock(&s_mu);
                io->sleep_ms(wait_ms < MS6_POLL_IDLE_MS ? wait_ms : MS6_POLL_IDLE_MS);
                pthread_mutex_lock(&s_mu);
                continue;
            }
            ms6_test_waiting(true);
            pthread_cond_wait(&s_cv, &s_mu);
            ms6_test_waiting(false);
            continue;
        }
        int left = s_left[axis];
        if (s_known[axis]) {
            // A move toward a known stop is a count of the room that is left,
            // so the ramp brings the head down before the limit.
            int travel = s_cfg.travel[axis];
            left = ms6_clamp(s_pos[axis], dir, left > 0 ? left : travel, travel);
            if (left == 0) {
                bool *said = &s_limit_said[axis][dir > 0];
                if (!*said) {
                    log_i("ms32006: %s at its limit", axis_name(axis));
                    *said = true;
                }
                s_dir[axis] = 0;
                s_left[axis] = -1;
                continue;
            }
        }
        Ms6Segment seg = ms6_plan(&s_cfg, axis, ms6_speed_hz(&s_cfg, axis, s_speed[axis]),
                                  s_done[axis], left);
        unsigned gen = s_gen[axis];
        s_limit_said[axis][dir < 0] = false;
        forget_saved_pos();
        s_in_segment = true;
        pthread_mutex_unlock(&s_mu);
        enum Ran r = run_segment(axis, ms6_dir_bit(&s_cfg, axis, dir), seg, axis);
        pthread_mutex_lock(&s_mu);
        s_in_segment = false;
        if (r != RAN_OK) {
            fault_locked(axis, r);
            continue;
        }
        if (s_known[axis]) {
            s_pos[axis] += dir * seg.count;
            s_dirty = true;
        }
        s_travelled[axis] += seg.count;
        s_moved_at = io->now_ms();
        if (s_dir[axis] == dir) {
            s_done[axis] += seg.count;   // the same move, further up its ramp
        }
        if (s_left[axis] > 0 && gen == s_gen[axis]) {
            s_left[axis] -= seg.count;
            if (s_left[axis] <= 0) {
                s_dir[axis] = 0;   // counted out: this axis stops here
                s_left[axis] = -1;
            }
        }
    }
    if (s_dirty) {
        save_pos();
        s_dirty = false;
    }
    if (s_presets_dirty) {
        flush_presets_locked();
    }
    pthread_mutex_unlock(&s_mu);
    tell_still();   // shut down mid-move: the head stops with the thread
    return NULL;
}

// ---- the actuator -----------------------------------------------------------

// The open found no chip that runs. Said once per reason, then quiet until
// it changes: motion.c retries the open on every request.
static void refuse(enum Ms6Health why) {
    if (!s_refused || s_refused_why != why) {
        log_e("ms32006: the chip at %s 0x%02x %s", s_cfg.device, s_cfg.address,
              ms6_health_text(why));
    }
    s_refused = true;
    s_refused_why = why;
    s_refused_at = io->now_ms();
}

static bool ms6_open(void) {
    pthread_mutex_lock(&s_mu);
    if (s_open) {
        pthread_mutex_unlock(&s_mu);
        return true;
    }
    if (s_refused && io->now_ms() - s_refused_at < MS6_PROBE_MS) {
        pthread_mutex_unlock(&s_mu);
        return false;
    }
    load_config();
    load_presets();
    if (!io->open(s_cfg.device, s_cfg.address)) {
        refuse(MS6_SILENT);
        pthread_mutex_unlock(&s_mu);
        return false;
    }
    enum Ms6Health h = chip_start();
    if (h != MS6_HEALTHY) {
        io->close();
        refuse(h);
        pthread_mutex_unlock(&s_mu);
        return false;
    }
    if (s_refused) {
        log_i("ms32006: the chip at %s 0x%02x answers now", s_cfg.device, s_cfg.address);
        s_refused = false;
    }
    // Where the head is is learned again on every open, from the saved
    // position or a seek, against the travel just loaded.
    for (int a = 0; a < MS6_AXES; a++) {
        s_known[a] = s_lost[a] = false;
        s_dir[a] = s_done[a] = 0;
        s_left[a] = -1;
    }
    memset(s_limit_said, 0, sizeof s_limit_said);
    s_coil = 0;
    s_goto = 0;
    s_in_segment = false;
    s_presets_dirty = false;
    s_calibrate_held = false;
    s_calibrate_asked = false;
    s_calibrate_full = false;
    s_travelled[MS6_PAN] = s_travelled[MS6_TILT] = 0;
    s_moved_at = io->now_ms();
    s_health = MS6_HEALTHY;
    s_probe_wanted = false;
    s_dirty = s_pos_saved = false;
    s_run = 1;
    s_starting = true;
    ms6_test_waiting(false);
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 0x10000);
    int rc = pthread_create(&s_thread, &attr, step_thread, NULL);
    pthread_attr_destroy(&attr);
    if (rc) {
        log_e("ms32006: cannot start the stepping thread: %s", strerror(rc));
        s_run = 0;
        s_starting = false;
        io->close();
        pthread_mutex_unlock(&s_mu);
        return false;
    }
    s_thread_valid = true;
    s_open = true;
    pthread_mutex_unlock(&s_mu);
    return true;
}

static void ms6_close(void) {
    pthread_mutex_lock(&s_mu);
    s_dir[MS6_PAN] = s_dir[MS6_TILT] = 0;
    s_run = 0;
    wake_locked();
    bool join = s_thread_valid;
    pthread_t t = s_thread;
    s_thread_valid = false;
    pthread_mutex_unlock(&s_mu);
    if (join) {
        ms6_test_joining();
        pthread_join(t, NULL);   // the thread finishes its segment or its pulse, then saves
        ms6_test_waiting(true);   // no thread, so nothing to wait for
    }
    pthread_mutex_lock(&s_mu);
    if (s_open) {
        coil_rest();   // whatever happened, the coil is not left carrying current
        if (s_health != MS6_STUCK) {
            release(MS6_PAN);
            release(MS6_TILT);
        }
        io->close();
        s_open = false;
    }
    pthread_mutex_unlock(&s_mu);
}

// A calibration asked for counts as running from the request on, so nothing
// else is armed in the moment before the stepping thread takes it. Under s_mu.
static bool calibrating_locked(void) { return s_calibrating || s_calibrate_asked; }

// Whether a verb other than stop can be taken at all right now. A chip that
// does not run is asked again in the background, so the refusal ends once
// its clock is back. Under s_mu.
static bool usable_locked(void) {
    if (!s_open || s_starting || calibrating_locked()) {
        return false;
    }
    if (s_health != MS6_HEALTHY) {
        s_probe_wanted = true;
        wake_locked();
        return false;
    }
    return true;
}

// Arm a direction (steps < 0: until stopped) or a counted move. A counted
// move leaves a count still running on the other axis alone, and the two run
// one after the other; anything else replaces what both axes were doing.
// Under s_mu; false when the verb has nowhere to go.
static bool arm_locked(enum PtzVerb v, int speed, int steps) {
    int axis, dir;
    if (!ms6_verb_axis(v, &axis, &dir) || !usable_locked() || s_lost[axis]) {
        return false;
    }
    int other = !axis;
    if (!(steps > 0 && s_dir[other] && s_left[other] > 0)) {
        s_dir[other] = 0;
        s_left[other] = -1;
    }
    if (s_dir[axis] != dir) {
        s_done[axis] = 0;   // from rest, or turned round: the ramp starts over
    }
    s_dir[axis] = dir;
    s_left[axis] = steps > 0 ? steps : -1;
    s_speed[axis] = speed;
    s_gen[axis]++;
    return true;
}

static bool ms6_emit(enum PtzVerb v, int speed) {
    pthread_mutex_lock(&s_mu);
    bool ok = true;
    if (v == PTZ_STOP) {
        s_goto = 0;
        s_dir[MS6_PAN] = s_dir[MS6_TILT] = 0;
        s_left[MS6_PAN] = s_left[MS6_TILT] = -1;
        // A stop ends a calibration the board asked for at start, as it
        // always has. One the head began by itself after enough travel, or
        // one an operator asked for, runs to its end: the WebUI sends a stop
        // on every button release, even for a move the head refused because
        // it was calibrating, and an abandoned seek leaves the axis with no
        // position.
        if (s_calibrating && !s_calibrate_held) {
            s_calibrate_cancel = true;
        }
    } else if (v == PTZ_DAY || v == PTZ_NIGHT) {
        // The pulse runs between two segments and the move in progress goes
        // on after it. Night mode sends this verb in the middle of a move
        // that motion.c goes on tracking, and an operator's day or night ends
        // the move through motion.c, which stops it at that verb's deadline.
        // The pulse runs to its end: a stop does not cut it short, which
        // could leave the filter halfway. Night mode sends the verb once per
        // switch, so during start-up or a calibration it is kept and pulsed
        // when the seek is over.
        ok = s_open && (s_starting || calibrating_locked() || usable_locked());
        if (ok) {
            s_coil = v == PTZ_DAY ? MS6_ICR_DAY : MS6_ICR_NIGHT;
        }
    } else {
        ok = arm_locked(v, speed, -1);
        s_goto = ok ? 0 : s_goto;   // a move replaces a go-to not yet armed
    }
    wake_locked();   // wake the stepping thread; never blocks
    pthread_mutex_unlock(&s_mu);
    return ok;
}

static bool ms6_move_steps(enum PtzVerb v, int steps, int speed) {
    pthread_mutex_lock(&s_mu);
    bool ok = steps > 0 && arm_locked(v, speed, steps);
    if (ok) {
        s_goto = 0;
        wake_locked();
    }
    pthread_mutex_unlock(&s_mu);
    return ok;
}

static long ms6_step_time(enum PtzVerb v, int speed) {
    int axis, dir;
    pthread_mutex_lock(&s_mu);
    long ms = ms6_verb_axis(v, &axis, &dir) ? ms6_step_ms(&s_cfg, axis, speed) : 0;
    pthread_mutex_unlock(&s_mu);
    return ms;
}

// Each axis's travel from the settings, 0 where it is not known (Actuator.travel).
static void ms6_travel(int *pan, int *tilt) {
    pthread_mutex_lock(&s_mu);
    *pan = s_cfg.travel[MS6_PAN];
    *tilt = s_cfg.travel[MS6_TILT];
    pthread_mutex_unlock(&s_mu);
}

// Known on an axis that has a travel and a position counted from a seek or
// kept from the last run, and never mid-seek. While the head turns it is the
// count at the end of the last segment, at most MS6_SEGMENT_MS old.
static bool ms6_position(double *pan, double *tilt, bool *pan_known, bool *tilt_known) {
    pthread_mutex_lock(&s_mu);
    *pan_known = s_open && !calibrating_locked() && limited(MS6_PAN) && s_known[MS6_PAN];
    *tilt_known = s_open && !calibrating_locked() && limited(MS6_TILT) && s_known[MS6_TILT];
    if (*pan_known) {
        *pan = ms6_norm_pos(&s_cfg, MS6_PAN, s_pos[MS6_PAN]);
    }
    if (*tilt_known) {
        *tilt = ms6_norm_pos(&s_cfg, MS6_TILT, s_pos[MS6_TILT]);
    }
    pthread_mutex_unlock(&s_mu);
    return *pan_known || *tilt_known;
}

// A preset holds the position of each axis that has one counted. A go-to
// stops the head and drives each such axis back to it as one counted move,
// pan and then tilt (goto_locked). An axis with no position now, or none in
// the preset, stays where it is. A preset is set only with no segment on the
// chip, so the position it takes is where the head is.
static bool ms6_preset(enum PtzPresetOp op, int n) {
    if (n < 1 || n > MS6_PRESETS) {
        return false;
    }
    pthread_mutex_lock(&s_mu);
    bool ok = false;
    bool any = false;
    int *p = s_preset[n];
    // A clear waits for a calibration as well: home is preset 1, and the seek
    // reads where it ends from it.
    if (op == PTZ_PRESET_CLEAR && s_open && !calibrating_locked()) {
        p[MS6_PAN] = p[MS6_TILT] = -1;
        s_presets_dirty = true;
        wake_locked();
        ok = true;
    } else if (op == PTZ_PRESET_SET && usable_locked()) {
        int at[MS6_AXES];
        for (int a = 0; a < MS6_AXES; a++) {
            bool here = limited(a) && s_known[a] && !s_in_segment;
            at[a] = here ? s_pos[a] : -1;
            any = any || here;
        }
        ok = any;
        if (ok) {   // a set that finds no position leaves the old preset alone
            p[MS6_PAN] = at[MS6_PAN];
            p[MS6_TILT] = at[MS6_TILT];
            s_presets_dirty = true;
            wake_locked();
            log_i("ms32006: preset %d is %d/%d", n, p[MS6_PAN], p[MS6_TILT]);
        }
    } else if (op == PTZ_PRESET_GO && usable_locked()) {
        for (int a = 0; a < MS6_AXES; a++) {
            any = any || (preset_target(n, a) >= 0 && s_known[a] && !s_lost[a]);
        }
        ok = any;
        if (ok) {
            s_dir[MS6_PAN] = s_dir[MS6_TILT] = 0;
            s_left[MS6_PAN] = s_left[MS6_TILT] = -1;
            s_goto = n;
            wake_locked();
        }
    }
    pthread_mutex_unlock(&s_mu);
    return ok;
}

static bool ms6_has_presets(void) {
    pthread_mutex_lock(&s_mu);
    bool h = s_open && (limited(MS6_PAN) || limited(MS6_TILT));
    pthread_mutex_unlock(&s_mu);
    return h;
}

static bool ms6_has(enum PtzVerb v) {
    int axis, dir;
    return v == PTZ_STOP || v == PTZ_DAY || v == PTZ_NIGHT || ms6_verb_axis(v, &axis, &dir);
}

static bool ms6_admits(enum PtzVerb v) {
    int axis, dir;
    if (v == PTZ_STOP) {
        return true;
    }
    pthread_mutex_lock(&s_mu);
    // Day and night are kept through start-up and calibration (ms6_emit), so
    // they are admitted then as well.
    bool held = (v == PTZ_DAY || v == PTZ_NIGHT) && s_open && (s_starting || calibrating_locked());
    bool ok = held || (usable_locked() && !(ms6_verb_axis(v, &axis, &dir) && s_lost[axis]));
    pthread_mutex_unlock(&s_mu);
    return ok;
}

// The board's `calibrate` key does not enter into it: that key says whether
// the head may be driven into its stops unprompted, at open. An operator who
// asks has prompted it. The settings are read on every open attempt, so this
// still answers while the chip is not working, and the request is then
// refused as unavailable.
static bool ms6_can_calibrate(void) {
    pthread_mutex_lock(&s_mu);
    bool r = limited(MS6_PAN) || limited(MS6_TILT);
    pthread_mutex_unlock(&s_mu);
    return r;
}

// An operator asked during a seek the head began by itself, which covers only
// some axes, or goes back to where the head stood. It now covers every axis
// with a travel and ends at home, and a stop no longer ends it. An axis it has
// already taken to its stop is not taken there again. calibrate() picks the
// changes up between segments, and the bound it was reported with already
// allows for them (calibration_bound_locked). Under s_mu.
static void extend_calibration_locked(void) {
    for (int a = 0; a < MS6_AXES; a++) {
        if (!limited(a)) {
            continue;
        }
        if (!s_cal_which[a]) {
            s_cal_which[a] = true;
            s_cal_zeroed[a] = s_cal_placed[a] = false;
            s_known[a] = false;
        }
        if (s_cal_back[a] >= 0) {
            s_cal_back[a] = -1;
            s_cal_placed[a] = false;
        }
    }
    s_calibrate_held = true;
    s_calibrate_full = true;
    log_i("ms32006: calibration asked for during one in progress; it now covers every axis and "
          "ends at home");
}

// Taken by the stepping thread between segments (operator_calibrate_locked),
// after the move in progress, which ends here.
static bool ms6_calibrate(void) {
    pthread_mutex_lock(&s_mu);
    bool ok = false;
    if (!s_open || !(limited(MS6_PAN) || limited(MS6_TILT))) {
        ok = false;
    } else if (s_calibrating) {
        // No second seek beside the one running. One a stop ends, or that
        // has ended short, is followed by the one asked for. One that has
        // done all its steps has calibrated every axis it was going to and is
        // only writing the position down, which can take a while on flash;
        // the request gets its answer and nothing more. Otherwise the running
        // one becomes the operator's.
        if (s_cal_done ? s_cal_failed : s_calibrate_cancel) {
            s_calibrate_asked = true;
        } else if (!s_cal_done && !s_calibrate_full) {
            extend_calibration_locked();
        }
        ok = true;
    } else if (s_calibrate_asked) {
        ok = true;
    } else if (s_health != MS6_HEALTHY) {
        s_probe_wanted = true;   // as usable_locked(): asked again in the background
    } else {
        s_calibrate_asked = true;
        s_goto = 0;
        s_dir[MS6_PAN] = s_dir[MS6_TILT] = 0;
        s_left[MS6_PAN] = s_left[MS6_TILT] = -1;
        ok = true;
    }
    wake_locked();
    pthread_mutex_unlock(&s_mu);
    return ok;
}

static bool ms6_calibrating(void) {
    pthread_mutex_lock(&s_mu);
    bool r = s_open && calibrating_locked();
    pthread_mutex_unlock(&s_mu);
    return r;
}

static const char *ms6_proto_name(void) { return "ms32006"; }
static bool ms6_wake_noop(void) { return true; }   // nothing to wake
static int ms6_fd_none(void) { return -1; }        // no UART, so no zoom reader

const Actuator act_ms32006 = {
    .name = "ms32006",
    .reports_motion = true,
    .ircut_follows_night = true,   // the filter coil is on this chip
    .honours_speed = true,
    .proto_name = ms6_proto_name,
    .open = ms6_open,
    .close = ms6_close,
    .emit = ms6_emit,
    .move_steps = ms6_move_steps,
    .travel = ms6_travel,
    .step_ms = ms6_step_time,
    // No frame_steps. The one measurement there is (steps to centre a point,
    // at the wide end of a zoom lens) is a cubic in the offset, about 10 %
    // off a straight line at the edge of the frame, and it holds at one
    // magnification only. A zoom on this head's camera is a separate lens
    // whose magnification this backend never learns, so a fixed figure would
    // send a client's centring moves wide whenever the lens is zoomed in.
    .position = ms6_position,
    .preset = ms6_preset,
    .has_presets = ms6_has_presets,
    .can_calibrate = ms6_can_calibrate,
    .calibrate = ms6_calibrate,
    .calibrating = ms6_calibrating,
    .has = ms6_has,
    .admits = ms6_admits,
    .wake_blob = ms6_wake_noop,
    .wake = ms6_wake_noop,
    .fd = ms6_fd_none,
    .derives_mag = false,   // no zoom, so no magnification from anywhere
};
