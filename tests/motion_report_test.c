// motion.c's report of motion to the core (sdk_ptz_motion), for a backend that
// cannot see its motor and leaves the report to the verbs.
//
// Links the real src/motion.c against a fake actuator and stubs for the
// engine and the core's seams, and records every sdk_ptz_motion call. The
// watchdog thread runs for real, so a move that ends on its deadline ends the
// way it does on a camera.

#include <greatest.h>

#include <limits.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "actuator.h"
#include "fov.h"
#include "motion.h"
#include <majestic/af.h>
#include <majestic/af_plugin_abi.h>
#include <majestic/log.h>

// ---- what sdk_ptz_motion was told ---------------------------------------

static pthread_mutex_t rep_mu = PTHREAD_MUTEX_INITIALIZER;
static struct { int moving, axis; long upper_ms; } rep[16];
static int rep_n;

void sdk_ptz_motion(int moving, int axis, long upper_ms) {
    pthread_mutex_lock(&rep_mu);
    if (rep_n < 16) {
        rep[rep_n].moving = moving;
        rep[rep_n].axis = axis;
        rep[rep_n].upper_ms = upper_ms;
        rep_n++;
    }
    pthread_mutex_unlock(&rep_mu);
}

static int reports(void) {
    pthread_mutex_lock(&rep_mu);
    int n = rep_n;
    pthread_mutex_unlock(&rep_mu);
    return n;
}

// ---- a fake motor --------------------------------------------------------

// What reached each motor, in order: 'L' the lens (fake), 'H' the head; a
// close is logged as PTZ_VERB_COUNT.
static struct { char who; int v; } ev[64];
static int ev_n;
static pthread_mutex_t ev_mu = PTHREAD_MUTEX_INITIALIZER;   // the watchdog notes its stops
static void note(char who, int v) {
    pthread_mutex_lock(&ev_mu);
    if (ev_n < 64) {
        ev[ev_n].who = who;
        ev[ev_n].v = v;
        ev_n++;
    }
    pthread_mutex_unlock(&ev_mu);
}
#define CLOSED PTZ_VERB_COUNT

static bool fake_open(void) { return true; }
static void fake_close(void) { note('L', CLOSED); }
static int last_speed = -1;
static bool fake_emit(enum PtzVerb v, int speed) {
    note('L', v);
    last_speed = speed;
    return true;
}
// Whether the lens carries day and night (a lens MCU with an ICR does; an
// MS41908M lens does not).
static bool lens_daynight = true;
static bool fake_zooms = true;   /* a lens with tele and wide */
static bool fake_has(enum PtzVerb v) {
    if (!fake_zooms && (v == PTZ_TELE || v == PTZ_WIDE)) return false;
    return lens_daynight || (v != PTZ_DAY && v != PTZ_NIGHT);
}
static int last_steps = -1;
static bool fake_move_steps(enum PtzVerb v, int steps, int speed) {
    (void)v;
    last_steps = steps;
    last_speed = speed;
    return true;
}

static int step_ms_speed = -1;
static long fake_step_ms(enum PtzVerb v, int speed) {
    (void)v;
    step_ms_speed = speed;
    return 800;   // the slowest a gpiostep head can be configured: 8 x 100 ms
}

static Actuator fake = {
    .name = "fake",
    .open = fake_open,
    .close = fake_close,
    .emit = fake_emit,
    .has = fake_has,
};

const Actuator *actuator_select(const char *name) { (void)name; return &fake; }

// ---- a pan/tilt head beside it (ptz.head) --------------------------------

static bool use_head = false;
static bool head_opens = true;
static bool head_open(void) { return head_opens; }
static void head_close(void) { note('H', CLOSED); }
static int head_speed = -1;
static bool head_stop_fails = false;
static bool head_refuses_daynight = false;   /* a chip that will not pulse for now */
static bool head_emit(enum PtzVerb v, int speed) {
    if (v == PTZ_STOP && head_stop_fails) {
        return false;
    }
    if ((v == PTZ_DAY || v == PTZ_NIGHT) && head_refuses_daynight) {
        return false;
    }
    note('H', v);
    head_speed = speed;
    return true;
}
static bool head_ircut = false;   /* the head's chip also drives the IR-cut coil */
static bool head_has(enum PtzVerb v) {
    if (head_ircut && (v == PTZ_DAY || v == PTZ_NIGHT)) {
        return true;
    }
    return v == PTZ_STOP || ptz_verb_is_pantilt(v);
}
static const char *head_proto(void) { return "pelco-d"; }
static bool head_line(char *port, size_t n, int *baud, int *addr) {
    snprintf(port, n, "/dev/ttyAMA1");
    *baud = 9600;
    *addr = 1;
    return true;
}

static int head_presets = 1;   /* the head stores positions (a Pelco-D base) */
static bool head_preset(enum PtzPresetOp op, int n) { note('P', (int)op * 1000 + n); return true; }
static bool head_has_presets(void) { return head_presets != 0; }

// A head that calibrates (an ms32006), when the test puts these in its vtable.
static Actuator head;
static bool head_can_cal = true, head_cal_ok = true, head_cal_running = false;
static bool head_can_calibrate(void) { return head_can_cal; }
static bool head_calibrate(void) {
    note('C', 0);
    if (head_cal_ok) {
        head_cal_running = true;
    }
    return head_cal_ok;
}
static bool head_calibrating(void) { return head_cal_running; }
static void head_calibrates(bool on) {
    head.can_calibrate = on ? head_can_calibrate : NULL;
    head.calibrate = on ? head_calibrate : NULL;
    head.calibrating = on ? head_calibrating : NULL;
    head_can_cal = head_cal_ok = true;
    head_cal_running = false;
}

static Actuator head = {
    .name = "pelco",
    .honours_speed = true,
    .proto_name = head_proto,
    .open = head_open,
    .close = head_close,
    .emit = head_emit,
    .has = head_has,
    .line = head_line,
    .preset = head_preset,
    .has_presets = head_has_presets,
};

bool actuator_head_own_port(const char *head_port, const char *port) {
    (void)head_port;
    (void)port;
    return true;
}

const Actuator *actuator_select_head(const char *name, const Actuator *lens,
                                     bool own_port, const char **why) {
    (void)name;
    (void)lens;
    (void)own_port;
    if (why) {
        *why = NULL;
    }
    return use_head ? &head : NULL;
}

// ---- the engine and the core, stubbed ------------------------------------

static float t_mag = 0.0f;   /* the lens's magnification; 0: none known */
float af_zoom_mag(void) { return t_mag; }
void af_reader_ensure(void) {}
static int preempts = 0, manual_focuses = 0;
void af_preempt(void) { preempts++; }
void af_note_manual_focus(void) { manual_focuses++; }
unsigned af_focus_gen(void) { return 0; }
static volatile int bookings = 0;   /* after-zoom passes booked */
void af_book_after_zoom(long at_ms, unsigned gen) { (void)at_ms; (void)gen; bookings++; }
static volatile int pt_bookings = 0;   /* after-pan passes booked */
void af_book_after_pt(long at_ms, unsigned gen) { (void)at_ms; (void)gen; pt_bookings++; }
static volatile int book_ticks = 0;   /* watchdog ticks that offered a booked pass a start */
bool af_book_tick(long now) { (void)now; book_ticks++; return false; }
bool af_alive(void) { return false; }
static const char *port_name = "fake";
/* The travel in degrees and the field of view; NULL: not in majestic.yaml. */
static const char *cfg_pan_deg, *cfg_tilt_deg, *cfg_fov_h, *cfg_fov_v, *cfg_projection;
const char *config_get_string(const char *path, const char *param) {
    (void)path;
    if (param && !strcmp(param, "headPanDegrees")) return cfg_pan_deg;
    if (param && !strcmp(param, "headTiltDegrees")) return cfg_tilt_deg;
    if (param && !strcmp(param, "lensFovH")) return cfg_fov_h;
    if (param && !strcmp(param, "lensFovV")) return cfg_fov_v;
    if (param && !strcmp(param, "lensProjection")) return cfg_projection;
    return param && !strcmp(param, "port") ? port_name : "fake";
}
static int cfg_preset_max = 32, cfg_preset_ms = 300;
static int cfg_zoom_out_settle_ms = 0;   /* ptz.zoomOutSettleMs: unset */   /* a short travel, for the tests */
int config_get_int(const char *path, const char *param) {
    (void)path;
    if (param && !strcmp(param, "presetMax")) return cfg_preset_max;
    if (param && !strcmp(param, "zoomOutSettleMs")) return cfg_zoom_out_settle_ms;
    if (param && !strcmp(param, "presetMs")) return cfg_preset_ms < 500 ? 500 : cfg_preset_ms;
    return param && !strcmp(param, "address") ? INT_MIN : 0;
}
static bool cfg_pan_invert = false, cfg_tilt_invert = false;
bool config_get_boolean(const char *path, const char *param) {
    (void)path;
    if (param && !strcmp(param, "panInvert")) return cfg_pan_invert;
    if (param && !strcmp(param, "tiltInvert")) return cfg_tilt_invert;
    return false;
}
void log_log(enum LogType level, const char *file, int line, const char *func, const char *fmt, ...) {
    (void)level; (void)file; (void)line; (void)func; (void)fmt;
}

static void sleep_ms(long ms) {
    struct timespec ts = {ms / 1000, (ms % 1000) * 1000000L};
    nanosleep(&ts, NULL);
}

static void start(bool reports_motion) {
    fake.reports_motion = reports_motion;
    fake.honours_speed = false;
    last_speed = -1;
    ev_n = 0;
    pthread_mutex_lock(&rep_mu);
    rep_n = 0;
    pthread_mutex_unlock(&rep_mu);
    motion_reset();
    motion_start();
}

static void stop(void) {
    motion_stop_watchdog();
    motion_close();
}

TEST a_move_is_reported_once_and_its_deadline_ends_it(void) {
    start(false);
    ASSERT(motion_move(PTZ_LEFT, 200));
    ASSERT(motion_move(PTZ_LEFT, 200));   // the pad's repeat: still one move
    ASSERT_EQ(1, reports());
    ASSERT_EQ(1, rep[0].moving);
    ASSERT_EQ(0, rep[0].axis);
    ASSERT(rep[0].upper_ms > 0 && rep[0].upper_ms <= 200);
    sleep_ms(400);   // past the deadline: the watchdog ends it
    ASSERT_EQ(2, reports());
    ASSERT_EQ(0, rep[1].moving);
    stop();
    PASS();
}

TEST a_stop_ends_it_and_a_new_axis_is_one_move(void) {
    start(false);
    ASSERT(motion_move(PTZ_UP, 1000));
    ASSERT_EQ(1, rep[0].axis);
    ASSERT(motion_move(PTZ_RIGHT, 1000));   // tilt into pan without a stop
    ASSERT_EQ(1, reports());
    ASSERT(motion_halt());
    ASSERT_EQ(2, reports());
    ASSERT_EQ(0, rep[1].moving);
    stop();
    PASS();
}

// A focus nudge changes the whole picture, as a turn does: it is reported, on
// the focus axis, so the core can hold motion detection back for it -- the
// pass after a zoom raised a motion alarm of its own (OpenIPC/majestic#347).
TEST a_focus_nudge_is_reported_on_the_focus_axis(void) {
    start(false);
    ASSERT(motion_move(PTZ_NEAR, 1000));
    ASSERT_EQ(1, reports());
    ASSERT_EQ(1, rep[0].moving);
    ASSERT_EQ(PTZ_AXIS_FOCUS, rep[0].axis);
    ASSERT(motion_halt());
    ASSERT_EQ(2, reports());
    ASSERT_EQ(0, rep[1].moving);
    stop();
    PASS();
}

// A move the actuator would refuse this moment (the MS41908M homing, or moving away
// from its home stop with no origin) is refused before it touches autofocus: a
// refused request must not cancel a running pass or forget the saved focus.
static bool refuse_far(enum PtzVerb v) { return v != PTZ_FAR; }
TEST a_move_the_motor_refuses_leaves_autofocus_alone(void) {
    start(false);
    fake.admits = refuse_far;
    preempts = manual_focuses = 0;
    bool far = motion_move(PTZ_FAR, 1000);
    int f_after_far = manual_focuses, p_after_far = preempts, r_after_far = reports();
    bool near = motion_move(PTZ_NEAR, 1000);
    int f_after_near = manual_focuses;
    fake.admits = NULL;
    motion_halt();
    stop();   // before the verdict, so a failure here leaves the next test a clean start
    ASSERT_FALSE(far);
    ASSERT_EQ(0, f_after_far);
    ASSERT_EQ(0, p_after_far);
    ASSERT_EQ(0, r_after_far);
    ASSERT(near);
    ASSERT_EQ(1, f_after_near);
    PASS();
}

// The autofocus pass drives the wire itself, past the verbs: its drive is told
// on the focus axis too, once at the start and once at the stop.
TEST an_autofocus_drive_is_reported_on_the_focus_axis(void) {
    start(false);
    ASSERT(motion_engine_drive(-1));
    ASSERT(motion_engine_drive(-1));   // the pass's next step: still one drive
    ASSERT_EQ(1, reports());
    ASSERT_EQ(1, rep[0].moving);
    ASSERT_EQ(PTZ_AXIS_FOCUS, rep[0].axis);
    ASSERT(motion_engine_drive(0));
    ASSERT_EQ(2, reports());
    ASSERT_EQ(0, rep[1].moving);
    ASSERT_EQ(PTZ_AXIS_FOCUS, rep[1].axis);
    stop();
    PASS();
}

// A lens MCU that goes on pulling focus after a zoom stop (zoom_settle_ms) is
// still changing the picture: the stop is followed by focus moving, until the
// settle runs out. Measured on an 85H50AI, the picture went on changing for
// about three seconds after the zoom stop was reported.
TEST a_lens_settling_after_a_zoom_is_focus_moving(void) {
    start(false);
    fake.zoom_settle_ms = 300;
    ASSERT(motion_move(PTZ_TELE, 100));
    sleep_ms(200);   // the deadline stops the zoom
    ASSERT_EQ(3, reports());
    ASSERT_EQ(2, rep[0].axis);
    ASSERT_EQ(0, rep[1].moving);
    ASSERT_EQ(1, rep[2].moving);
    ASSERT_EQ(PTZ_AXIS_FOCUS, rep[2].axis);
    sleep_ms(400);   // past the settle
    ASSERT_EQ(4, reports());
    ASSERT_EQ(0, rep[3].moving);
    ASSERT_EQ(PTZ_AXIS_FOCUS, rep[3].axis);
    fake.zoom_settle_ms = 0;
    stop();
    PASS();
}

// After a zoom-OUT a lens board can go on moving focus for longer (ptz.zoomOutSettleMs): the
// settle the after-zoom pass waits out is that one, and a zoom-in keeps the actuator's. Unset,
// a zoom-out waits the actuator's own, as before.
TEST a_zoom_out_settles_for_its_own_time(void) {
    start(false);
    fake.zoom_settle_ms = 300;
    ASSERT(motion_move(PTZ_WIDE, 100));
    sleep_ms(200);   // the deadline stops the zoom
    long w = motion_zoom_settle_ms();
    ASSERTm("unset: a zoom-out waits zoom_settle_ms", w > 0 && w <= 300);
    sleep_ms(400);
    cfg_zoom_out_settle_ms = 900;
    ASSERT(motion_move(PTZ_WIDE, 100));
    sleep_ms(200);
    w = motion_zoom_settle_ms();
    ASSERTm("a zoom-out must wait out ptz.zoomOutSettleMs", w > 500 && w <= 900);
    sleep_ms(1000);
    ASSERT_EQ(0, motion_zoom_settle_ms());
    ASSERT(motion_move(PTZ_TELE, 100));
    sleep_ms(200);
    w = motion_zoom_settle_ms();
    ASSERTm("a zoom-in keeps zoom_settle_ms", w > 0 && w <= 300);
    sleep_ms(400);
    cfg_zoom_out_settle_ms = 0;
    fake.zoom_settle_ms = 0;
    stop();
    PASS();
}

// A lens that focuses itself after a zoom (own_focus, a VISCA camera block) gets
// no after-zoom pass booked: two autofocus loops would fight over the lens.
TEST a_lens_with_its_own_focus_books_no_pass(void) {
    start(false);
    bookings = 0;
    ASSERT(motion_move(PTZ_TELE, 100));
    sleep_ms(400);   // the deadline stops the zoom, the watchdog books
    ASSERT(bookings > 0);
    stop();
    start(false);
    fake.own_focus = true;
    bookings = 0;
    ASSERT(motion_move(PTZ_TELE, 100));
    sleep_ms(400);
    ASSERT_EQ(0, bookings);
    fake.own_focus = false;
    stop();
    PASS();
}

// A lens that focuses itself only while it is fed statistics (anjoy) gets the
// after-pan pass whenever the feed is down, and none while it runs.
static bool fed = false;
static bool fake_fed(void) { return fed; }

TEST a_pan_books_a_pass_unless_the_lens_focuses_itself_now(void) {
    fake.own_focus = true;
    fake.own_focus_now = fake_fed;
    fed = false;
    start(false);
    pt_bookings = 0;
    ASSERT(motion_move(PTZ_LEFT, 100));
    sleep_ms(400);
    ASSERTm("a pan booked no pass while the stream was down", pt_bookings > 0);
    stop();
    fed = true;
    start(false);
    pt_bookings = 0;
    ASSERT(motion_move(PTZ_LEFT, 100));
    sleep_ms(400);
    ASSERT_EQ(0, pt_bookings);
    stop();
    fake.own_focus = false;
    fake.own_focus_now = NULL;
    PASS();
}

// An operator taking the lens in the middle of a pass ends the pass: its
// trailing stop is refused while their command holds the wire, and nothing may
// go on reporting focus moving once they let go.
TEST a_takeover_mid_pass_leaves_no_focus_report_behind(void) {
    start(false);
    ASSERT(motion_engine_drive(-1));
    ASSERT(motion_move(PTZ_LEFT, 1000));   // the operator pans
    ASSERT_FALSE(motion_engine_drive(0));  // the pass's stop is refused
    ASSERT(motion_halt());
    const int n = reports();
    ASSERT_EQ(0, rep[n - 1].moving);
    sleep_ms(200);   // watchdog ticks
    ASSERT_EQ(n, reports());
    stop();
    PASS();
}

// Closing the port in the middle of a drive ends it at the core as well.
TEST a_drive_cut_short_by_closing_is_ended(void) {
    start(false);
    ASSERT(motion_engine_drive(1));
    stop();
    ASSERT_EQ(2, reports());
    ASSERT_EQ(0, rep[1].moving);
    ASSERT_EQ(PTZ_AXIS_FOCUS, rep[1].axis);
    PASS();
}

// A diagonal turns both axes: it is a move, said on axis -1 (no one axis names
// it), and swinging from it onto one axis is still the same move.
TEST a_diagonal_is_a_move_on_both_axes(void) {
    start(false);
    ASSERT(motion_move(PTZ_UPLEFT, 1000));
    ASSERT_EQ(1, reports());
    ASSERT_EQ(1, rep[0].moving);
    ASSERT_EQ(-1, rep[0].axis);
    ASSERT(motion_move(PTZ_LEFT, 1000));
    ASSERT_EQ(1, reports());
    ASSERT(motion_halt());
    ASSERT_EQ(2, reports());
    ASSERT_EQ(0, rep[1].moving);
    stop();
    PASS();
}

TEST a_backend_that_reports_itself_is_left_to_it(void) {
    start(true);
    ASSERT(motion_move(PTZ_LEFT, 200));
    ASSERT(motion_halt());
    ASSERT_EQ(0, reports());
    stop();
    PASS();
}

// A speed reaches an actuator that keeps it, as 1..63, and only that one; the
// capability line offers speeds only then, so a core never asks a motor that
// would ignore it.
TEST a_speed_reaches_only_a_motor_that_keeps_it(void) {
    char caps[192];
    start(true);
    ASSERT(motion_move_at(PTZ_LEFT, 500, 50));
    ASSERT_EQ(0, last_speed);
    ASSERT_EQ(NULL, strstr(motion_describe(caps, sizeof caps), "speeds="));
    fake.honours_speed = true;
    ASSERT(strstr(motion_describe(caps, sizeof caps), " speeds=1-100"));
    ASSERT(motion_move_at(PTZ_LEFT, 500, 50));
    ASSERT_EQ(32, last_speed);
    ASSERT(motion_move_at(PTZ_LEFT, 500, 100));
    ASSERT_EQ(63, last_speed);
    ASSERT(motion_move_at(PTZ_LEFT, 500, 1));
    ASSERT_EQ(1, last_speed);              // 1% is still a move
    ASSERT(motion_move(PTZ_LEFT, 500));
    ASSERT_EQ(0, last_speed);              // none asked for: the configured rate
    ASSERT(motion_halt());
    stop();
    PASS();
}

// The serial lenses' line carries the port path the operator typed, and a
// long one must not push " speeds=" off the end of the plugin's buffer: the
// core reads the token to decide whether a speed may go out at all.
TEST a_long_port_path_keeps_the_speed_offer(void) {
    static char longport[201];
    memset(longport, 'p', 200);
    longport[0] = '/';
    port_name = longport;
    char caps[PTZ_CAPS_MAX];
    start(true);
    fake.name = "pelco";
    fake.honours_speed = true;
    motion_describe(caps, sizeof caps);
    ASSERT(strstr(caps, " speeds=1-100"));
    ASSERT(strstr(caps, " verbs="));
    fake.name = "fake";
    port_name = "fake";
    stop();
    PASS();
}

// The serial line is reported as it was opened, not as the config now says
// it should be: the config is read only at open, so after a save the two
// differ until the port is opened again, and an operator correcting a baud
// reads this line to learn whether the lens is being spoken to at it.
static bool fake_line(char *port, size_t n, int *baud, int *addr) {
    snprintf(port, n, "/dev/ttyOPENED");
    *baud = 9600;
    *addr = 7;
    return true;
}

TEST the_line_is_reported_as_opened_not_as_configured(void) {
    char caps[PTZ_CAPS_MAX];
    start(true);
    fake.name = "pelco";
    motion_describe(caps, sizeof caps);   // no line(): the config's
    // no baud configured (0 here, -1 or INT_MIN from a core): the 115200 the
    // next open would set, not the raw value
    ASSERT(strstr(caps, " port=fake speed=115200 addr=1 "));
    fake.line = fake_line;
    motion_describe(caps, sizeof caps);
    ASSERT(strstr(caps, " port=/dev/ttyOPENED speed=9600 addr=7 "));
    ASSERT(strstr(caps, " state=ready "));
    fake.line = NULL;
    fake.name = "fake";
    stop();
    PASS();
}

// A counted move reaches only an actuator that can count, with its speed; the
// capability line offers steps= only then; zoom/focus are not counted.
TEST a_step_move_reaches_only_a_motor_that_counts(void) {
    char caps[PTZ_CAPS_MAX];
    start(true);
    fake.honours_speed = true;
    ASSERT_FALSE(motion_step(PTZ_LEFT, 20, 50));   // no move_steps op
    ASSERT_EQ(NULL, strstr(motion_describe(caps, sizeof caps), " steps="));
    fake.move_steps = fake_move_steps;
    ASSERT(strstr(motion_describe(caps, sizeof caps), " steps=1"));
    ASSERT(motion_step(PTZ_LEFT, 20, 50));
    ASSERT_EQ(20, last_steps);
    ASSERT_EQ(32, last_speed);
    ASSERT_FALSE(motion_step(PTZ_TELE, 20, 50));   // nothing to count on a zoom
    ASSERT_FALSE(motion_step(PTZ_LEFT, 0, 50));
    ASSERT(motion_halt());
    fake.move_steps = NULL;
    stop();
    PASS();
}

// A counted move's safety deadline covers what the actuator says its steps
// take, not a fixed bound a slow head would overrun, and without step_ms the
// fixed bound stands.
TEST a_step_deadline_follows_the_actuators_step_time(void) {
    start(false);
    fake.honours_speed = true;
    fake.move_steps = fake_move_steps;
    ASSERT(motion_step(PTZ_LEFT, 2, 50));
    ASSERT_EQ(1, reports());
    ASSERT_EQ(2 * 100 + 1000, rep[0].upper_ms);
    ASSERT(motion_halt());
    fake.step_ms = fake_step_ms;
    ASSERT(motion_step(PTZ_RIGHT, 2, 50));
    ASSERT_EQ(32, step_ms_speed);
    ASSERT_EQ(3, reports());
    ASSERT_EQ(2 * 800 * 3 / 2 + 1000, rep[2].upper_ms);
    ASSERT(motion_halt());
    fake.move_steps = NULL;
    fake.step_ms = NULL;
    stop();
    PASS();
}

// A tilt asked for at 24 ms a step that the kernel's 10 ms tick makes 80 ms
// (OpenIPC/openxiongmai#175): the deadline passes while the motor still counts, and
// must not stop it. The move ends with the last step, or once the motor stands still.
static atomic_int left;
static int fake_steps_left(void) { return atomic_load(&left); }
static int events(void) {
    pthread_mutex_lock(&ev_mu);
    int n = ev_n;
    pthread_mutex_unlock(&ev_mu);
    return n;
}
// The watchdog's stop, sent after event `from`, within `ms`.
static bool stop_within(int from, int ms) {
    for (int t = 0;; t += 5) {
        pthread_mutex_lock(&ev_mu);
        bool r = false;
        for (int i = from; i < ev_n; i++) {
            r = r || ev[i].v == PTZ_STOP;
        }
        pthread_mutex_unlock(&ev_mu);
        if (r || t >= ms) {
            return r;
        }
        sleep_ms(5);
    }
}
TEST a_count_slower_than_said_is_not_cut_short(void) {
    start(false);
    fake.move_steps = fake_move_steps;
    fake.steps_left = fake_steps_left;
    atomic_store(&left, 1000);
    int from = events();
    bool sent = motion_step(PTZ_UP, 1, 0);   // 1 x 100 + 1000 ms
    bool cut = false;
    for (int i = 0; i < 20 && !cut; i++) {   // 2 s, a step at a time
        cut = stop_within(from, 100);
        atomic_fetch_sub(&left, 1);
    }
    atomic_store(&left, 0);
    bool ended = stop_within(from, 5000);
    atomic_store(&left, 5);                  // a held direction is not a count
    from = events();
    bool held = motion_move_at(PTZ_UP, 100, 0);
    bool released = stop_within(from, 5000);
    fake.move_steps = NULL;
    fake.steps_left = NULL;
    stop();
    ASSERT(sent && held);
    ASSERT_FALSEm("stopped short of its count", cut);
    ASSERTm("held past its count", ended);
    ASSERTm("a held move outlived its deadline", released);
    PASS();
}

TEST a_count_that_stands_still_is_given_up(void) {
    start(false);
    fake.move_steps = fake_move_steps;
    fake.steps_left = fake_steps_left;
    atomic_store(&left, 7);
    int from = events();
    bool sent = motion_step(PTZ_UP, 1, 0);
    bool ended = stop_within(from, 8000);
    fake.move_steps = NULL;
    fake.steps_left = NULL;
    stop();
    ASSERT(sent);
    ASSERTm("a motor that does not move holds the lens", ended);
    PASS();
}

// A pan count sent while a tilt count runs joins it (the actuator runs both):
// the safety net stays the tilt's, not the short pan's, which would stop the
// tilt short of its target.
TEST a_count_on_the_other_axis_keeps_the_longer_deadline(void) {
    start(false);
    fake.move_steps = fake_move_steps;
    ASSERT(motion_step(PTZ_UP, 30, 0));      // 30 x 100 + 1000 ms
    ASSERT(motion_step(PTZ_RIGHT, 1, 0));    // 1 x 100 + 1000 ms
    ASSERT_EQ(1, reports());
    sleep_ms(1500);                          // past the pan's own deadline
    ASSERT_EQ(1, reports());                 // still moving: not stopped
    ASSERT(motion_halt());
    ASSERT_EQ(2, reports());
    fake.move_steps = NULL;
    stop();
    PASS();
}

// Two long counts together take about as long as both added up -- the head
// takes turns between the axes -- so the net covers the sum, not the longer.
TEST two_counts_together_get_the_time_of_both(void) {
    start(false);
    fake.move_steps = fake_move_steps;
    ASSERT(motion_step(PTZ_UP, 30, 0));      // 30 x 100 + 1000 ms
    ASSERT(motion_step(PTZ_RIGHT, 30, 0));   // and 30 x 100 more
    sleep_ms(4500);                          // past either one's own deadline
    ASSERT_EQ(1, reports());                 // still moving
    ASSERT(motion_halt());
    fake.move_steps = NULL;
    stop();
    PASS();
}

// Axes that turn at the same time need only the longer one's.
TEST counts_that_run_together_get_the_longer_deadline(void) {
    start(false);
    fake.move_steps = fake_move_steps;
    fake.axes_together = true;
    ASSERT(motion_step(PTZ_UP, 15, 0));      // 15 x 100 + 1000 ms
    ASSERT(motion_step(PTZ_RIGHT, 10, 0));   // 10 x 100 + 1000 ms
    sleep_ms(2250);
    ASSERT_EQ(1, reports());                 // still moving
    sleep_ms(750);
    ASSERT_EQ(2, reports());
    fake.axes_together = false;
    fake.move_steps = NULL;
    stop();
    PASS();
}

// A count on the same axis replaces the one there: its deadline is its own,
// not the longer one it replaced.
TEST a_count_replacing_one_on_its_axis_has_its_own_deadline(void) {
    start(false);
    fake.move_steps = fake_move_steps;
    ASSERT(motion_step(PTZ_RIGHT, 30, 0));   // 4000 ms
    ASSERT(motion_step(PTZ_LEFT, 1, 0));     // 1100 ms, replacing it
    sleep_ms(1600);
    ASSERT_EQ(2, reports());                 // stopped on the short one's deadline
    ASSERT_EQ(0, rep[1].moving);
    fake.move_steps = NULL;
    stop();
    PASS();
}

static bool fake_frame(int *w, int *h) { *w = 134; *h = 62; return true; }
static bool no_frame(int *w, int *h) { *w = *h = 0; return false; }
static bool pos_tilt_known = true;
static bool fake_position(double *pan, double *tilt, bool *pk, bool *tk) {
    *pan = 0.25;
    *tilt = -0.5;
    *pk = true;
    *tk = pos_tilt_known;
    return true;
}

// frame= is offered only by a motor that counts its steps and knows how many
// make a frame.
TEST the_frame_is_offered_only_where_it_is_known(void) {
    char caps[PTZ_CAPS_MAX];
    start(true);
    fake.move_steps = NULL;   // whatever a failed test before left
    fake.frame_steps = fake_frame;
    ASSERT_EQ(NULL, strstr(motion_describe(caps, sizeof caps), " frame="));   // no move_steps
    fake.move_steps = fake_move_steps;
    ASSERT(strstr(motion_describe(caps, sizeof caps), " steps=1 frame=134x62"));
    fake.frame_steps = no_frame;
    ASSERT_EQ(NULL, strstr(motion_describe(caps, sizeof caps), " frame="));
    fake.frame_steps = NULL;
    ASSERT_EQ(NULL, strstr(motion_describe(caps, sizeof caps), " frame="));
    fake.move_steps = NULL;
    stop();
    PASS();
}

static int turn_steps[2];   // what each axis was asked for, right and up positive
static enum PtzVerb turn_refuse = PTZ_STOP;
static bool turn_move_steps(enum PtzVerb v, int steps, int speed) {
    int pan, tilt;
    last_speed = speed;
    if (v == turn_refuse || !ptz_verb_dirs(v, &pan, &tilt)) {
        return false;
    }
    turn_steps[pan ? 0 : 1] = steps * (pan ? pan : tilt);
    return true;
}
static enum PtzVerb turn_not_now = PTZ_STOP;   /* the verb admits refuses */
static bool turn_admits(enum PtzVerb v) { return v == PTZ_STOP || v != turn_not_now; }
static bool turn_pan_known, turn_tilt_known;
static bool turn_position(double *pan, double *tilt, bool *pan_known, bool *tilt_known) {
    *pan = *tilt = 0;
    *pan_known = turn_pan_known;
    *tilt_known = turn_tilt_known;
    return turn_pan_known || turn_tilt_known;
}
static bool wide_frame(int *w, int *h) { *w = 2014; *h = 1460; return true; }

// A turn is worked out here, so one longer than a ptzstep count goes whole. An
// axis with less than a step to go is not sent, and a pan whose tilt did not
// reach the motor is stopped.
TEST a_turn_goes_by_its_share_of_the_frame(void) {
    char caps[PTZ_CAPS_MAX];
    start(false);
    fake.honours_speed = true;
    fake.move_steps = turn_move_steps;
    fake.frame_steps = no_frame;
    ASSERT_EQ(MOTION_TURN_REFUSED, motion_turn(0.5, 0, 0));   // no frame known
    ASSERT_EQ(NULL, strstr(motion_describe(caps, sizeof caps), " turn="));
    fake.frame_steps = wide_frame;
    ASSERT(strstr(motion_describe(caps, sizeof caps), " frame=2014x1460 turn=1"));
    ASSERT_EQ(MOTION_TURN_MOVING, motion_turn(0.5, -0.25, 50));
    ASSERT_EQ(1007, turn_steps[0]);
    ASSERT_EQ(-365, turn_steps[1]);
    ASSERT_EQ(32, last_speed);
    ASSERT_EQ(MOTION_TURN_MOVING, motion_turn(-1, 0.0001, 0));
    ASSERT_EQ(-2014, turn_steps[0]);
    ASSERT_EQ(-365, turn_steps[1]);   // not asked again
    ASSERT_EQ(MOTION_TURN_THERE, motion_turn(0.0001, -0.0001, 0));
    ASSERT_EQ(MOTION_TURN_REFUSED, motion_turn(11, 0, 0));
    ASSERT(motion_halt());
    int before = reports();
    turn_refuse = PTZ_UP;
    ASSERT_EQ(MOTION_TURN_REFUSED, motion_turn(0.5, 0.5, 0));
    ASSERT_EQ(before + 2, reports());   // the pan began, and was stopped
    ASSERT_EQ(0, rep[before + 1].moving);
    turn_refuse = PTZ_STOP;
    fake.frame_steps = NULL;
    fake.move_steps = NULL;
    stop();
    PASS();
}

// A turn one axis cannot make now is refused before anything moves: the zoom
// under way goes on, and no focus pass is cancelled. On an inverted axis it is
// the head's own direction that is asked.
TEST a_refused_turn_does_nothing(void) {
    start(false);
    fake.move_steps = turn_move_steps;
    fake.frame_steps = wide_frame;
    fake.admits = turn_admits;
    bool zooming = motion_move(PTZ_TELE, 1000);
    turn_steps[0] = turn_steps[1] = 0;
    int before = reports(), sent = ev_n, passes = preempts;
    turn_not_now = PTZ_UP;
    enum MotionTurn up = motion_turn(0.5, 0.5, 0);
    turn_not_now = PTZ_RIGHT;
    enum MotionTurn right = motion_turn(0.5, 0.5, 0);
    bool still = reports() == before && ev_n == sent && preempts == passes &&
                 !turn_steps[0] && !turn_steps[1] && motion_manual_active();
    motion_halt();
    stop();
    cfg_tilt_invert = true;
    start(false);
    turn_not_now = PTZ_UP;
    enum MotionTurn inverted_up = motion_turn(0, 0.5, 0);
    turn_not_now = PTZ_DOWN;
    enum MotionTurn inverted_down = motion_turn(0, 0.5, 0);
    motion_halt();
    stop();
    cfg_tilt_invert = false;
    turn_not_now = PTZ_STOP;
    fake.admits = NULL;
    fake.frame_steps = NULL;
    fake.move_steps = NULL;
    ASSERT(zooming);
    ASSERT_EQ(MOTION_TURN_REFUSED, up);
    ASSERT_EQ(MOTION_TURN_REFUSED, right);
    ASSERT(still);
    ASSERT_EQ(MOTION_TURN_MOVING, inverted_up);
    ASSERT_EQ(MOTION_TURN_REFUSED, inverted_down);
    PASS();
}

// An axis that does not know where it is has no limit to stop at, so it turns
// by one frame at the most. The other axis is not held to that.
TEST a_long_turn_needs_a_known_position(void) {
    start(false);
    fake.move_steps = turn_move_steps;
    fake.frame_steps = wide_frame;
    fake.position = turn_position;
    turn_pan_known = turn_tilt_known = false;
    enum MotionTurn one = motion_turn(1, -1, 0);
    motion_halt();
    turn_steps[0] = turn_steps[1] = 0;
    enum MotionTurn two = motion_turn(2, 0, 0);
    turn_pan_known = true;
    enum MotionTurn tilt_two = motion_turn(2, 2, 0);
    int none = turn_steps[0] | turn_steps[1];
    enum MotionTurn pan_two = motion_turn(-2, 0.5, 0);
    int far = turn_steps[0];
    motion_halt();
    stop();
    turn_pan_known = false;
    fake.position = NULL;
    fake.frame_steps = NULL;
    fake.move_steps = NULL;
    ASSERT_EQ(MOTION_TURN_MOVING, one);
    ASSERT_EQ(MOTION_TURN_REFUSED, two);
    ASSERT_EQ(MOTION_TURN_REFUSED, tilt_two);
    ASSERT_EQ(0, none);
    ASSERT_EQ(MOTION_TURN_MOVING, pan_two);
    ASSERT_EQ(-4028, far);
    PASS();
}

static void fake_travel(int *pan, int *tilt) {
    *pan = 7200;
    *tilt = 1240;
}

// Where the board measured no frame, it is worked out from the head's travel in
// steps and degrees and the lens's field of view at the zoom it is at now, so it
// narrows as the lens zooms in. Both axes or none.
TEST the_frame_follows_the_zoom(void) {
    char caps[PTZ_CAPS_MAX], want[48];
    start(true);
    fake.move_steps = fake_move_steps;
    fake.frame_steps = NULL;
    fake.travel = fake_travel;
    ASSERT_EQ(NULL, strstr(motion_describe(caps, sizeof caps), " frame="));   // nothing known
    cfg_pan_deg = "360";
    cfg_tilt_deg = "90";
    cfg_fov_h = "100";
    ASSERT_EQ(NULL, strstr(motion_describe(caps, sizeof caps), " frame="));   // no lensFovV
    cfg_fov_v = "60";
    t_mag = -1.0f;   // a zoom lens that has not said where it is may be at any zoom
    ASSERT_EQ(NULL, strstr(motion_describe(caps, sizeof caps), " frame="));
    t_mag = 1.0f;
    ASSERT(strstr(motion_describe(caps, sizeof caps), " steps=1 frame=2000x827"));
    t_mag = 2.0f;
    snprintf(want, sizeof want, " frame=%dx%d",
             fov_steps(7200, 360, fov_at(100, 2, FOV_RECTILINEAR)),
             fov_steps(1240, 90, fov_at(60, 2, FOV_RECTILINEAR)));
    ASSERT(strstr(motion_describe(caps, sizeof caps), want));
    ASSERT(strstr(want, " frame=1232x444"));
    cfg_projection = "equidistant";
    ASSERT(strstr(motion_describe(caps, sizeof caps), " frame=1000x413"));
    cfg_projection = NULL;
    fake_zooms = false;   // a lens that does not zoom is at its widest, said or not
    t_mag = -1.0f;
    ASSERT(strstr(motion_describe(caps, sizeof caps), " frame=2000x827"));
    fake_zooms = true;
    t_mag = 1.0f;
    cfg_fov_h = "110";   // 2200 steps: half of it is more than one ptzstep, and still a frame
    ASSERT(strstr(motion_describe(caps, sizeof caps), " frame=2200x827 turn=1"));
    fake.frame_steps = fake_frame;   // what the board measured comes first
    ASSERT(strstr(motion_describe(caps, sizeof caps), " frame=134x62"));
    fake.frame_steps = NULL;
    fake.travel = NULL;
    fake.move_steps = NULL;
    cfg_pan_deg = cfg_tilt_deg = cfg_fov_h = cfg_fov_v = NULL;
    t_mag = 0.0f;
    stop();
    PASS();
}

// position= is offered only by a motor that can say where it is, and what it
// says is in the verbs' directions: an inverted axis reads the other way.
TEST the_position_is_offered_where_the_motor_can_say(void) {
    char caps[PTZ_CAPS_MAX];
    start(true);
    fake.position = NULL;
    ASSERT_EQ(NULL, strstr(motion_describe(caps, sizeof caps), " position="));
    double pan = 9, tilt = 9;
    bool pk = true, tk = true;
    ASSERT_FALSE(motion_position(&pan, &tilt, &pk, &tk));
    ASSERT(!pk && !tk);

    fake.position = fake_position;
    ASSERT(strstr(motion_describe(caps, sizeof caps), " position=1"));
    ASSERT(motion_position(&pan, &tilt, &pk, &tk));
    ASSERT(pk && tk);
    ASSERT_IN_RANGE(0.25, pan, 1e-9);
    ASSERT_IN_RANGE(-0.5, tilt, 1e-9);
    pos_tilt_known = false;
    ASSERT(motion_position(&pan, &tilt, &pk, &tk));
    ASSERT(pk && !tk);
    pos_tilt_known = true;
    stop();

    cfg_pan_invert = true;   // read at start
    start(true);
    ASSERT(motion_position(&pan, &tilt, &pk, &tk));
    ASSERT_IN_RANGE(-0.25, pan, 1e-9);
    ASSERT_IN_RANGE(-0.5, tilt, 1e-9);   // tilt not inverted
    stop();
    cfg_pan_invert = false;
    fake.position = NULL;
    PASS();
}

// ---- a lens and a head together -------------------------------------------

static void start_with_head(bool lens_reports) {
    use_head = true;
    head_opens = true;
    start(lens_reports);
}

static void stop_with_head(void) {
    head_calibrates(false);
    head_stop_fails = false;
    lens_daynight = true;
    head_ircut = false;
    head.ircut_follows_night = false;
    stop();
    use_head = false;
    head_opens = true;
}

static bool event(int i, char who, int v) {
    pthread_mutex_lock(&ev_mu);
    bool is = i < ev_n && ev[i].who == who && ev[i].v == v;
    pthread_mutex_unlock(&ev_mu);
    return is;
}

// Pan and tilt go to the head, zoom and focus to the lens; nothing of the
// lens's reaches the head, and the other way round.
TEST pan_goes_to_the_head_and_zoom_to_the_lens(void) {
    start_with_head(false);
    ASSERT(motion_move(PTZ_LEFT, 1000));
    ASSERT(event(0, 'H', PTZ_LEFT));
    ASSERT(motion_move(PTZ_UPRIGHT, 1000));
    ASSERT(event(1, 'H', PTZ_UPRIGHT));
    ASSERT(motion_halt());
    ASSERT(motion_move(PTZ_NEAR, 1000));
    ASSERT(motion_halt());
    for (int i = 0; i < ev_n; i++) {
        if (ev[i].who == 'H') {
            ASSERT(ev[i].v == PTZ_STOP || ptz_verb_is_pantilt((enum PtzVerb)ev[i].v));
        }
    }
    int near = -1;
    for (int i = 0; i < ev_n; i++) {
        if (ev[i].v == PTZ_NEAR) {
            near = i;
        }
    }
    ASSERT(near >= 0 && ev[near].who == 'L');
    stop_with_head();
    PASS();
}

// One verb on the wire at a time, across both motors: a pan arriving during a
// zoom stops the lens first, and a zoom during a pan stops the head first.
TEST the_other_motor_is_stopped_before_this_one_starts(void) {
    start_with_head(false);
    ASSERT(motion_move(PTZ_TELE, 1000));
    ASSERT(event(0, 'L', PTZ_TELE));
    ASSERT(motion_move(PTZ_LEFT, 1000));
    ASSERT(event(1, 'L', PTZ_STOP));
    ASSERT(event(2, 'H', PTZ_LEFT));
    ASSERT(motion_move(PTZ_WIDE, 1000));
    ASSERT(event(3, 'H', PTZ_STOP));
    ASSERT(event(4, 'L', PTZ_WIDE));
    stop_with_head();
    PASS();
}

// A stop stops both, and so does closing; the head is released before the
// lens, which goes last as it always has.
TEST a_stop_reaches_both_and_the_head_closes_first(void) {
    start_with_head(false);
    ASSERT(motion_move(PTZ_LEFT, 1000));
    ev_n = 0;
    ASSERT(motion_halt());
    ASSERT(event(0, 'L', PTZ_STOP));
    ASSERT(event(1, 'H', PTZ_STOP));
    ev_n = 0;
    stop_with_head();
    int h = -1, l = -1;
    for (int i = 0; i < ev_n; i++) {
        if (ev[i].v == CLOSED) {
            if (ev[i].who == 'H') h = i;
            if (ev[i].who == 'L') l = i;
        }
    }
    ASSERT(h >= 0 && l > h);
    PASS();
}

// The autofocus pass drives the lens alone: not even its trailing stop goes to
// the head.
TEST the_focus_pass_never_touches_the_head(void) {
    start_with_head(false);
    ASSERT(motion_engine_drive(-1));
    ASSERT(motion_engine_drive(0));
    ASSERT_EQ(2, ev_n);
    ASSERT(event(0, 'L', PTZ_NEAR));
    ASSERT(event(1, 'L', PTZ_STOP));
    stop_with_head();
    PASS();
}

// The speed is the head's to keep: it reaches the head's pan at 1..63 even
// though the lens keeps none.
TEST the_heads_speed_is_its_own(void) {
    start_with_head(false);
    ASSERT(motion_move_at(PTZ_LEFT, 500, 50));
    ASSERT_EQ(32, head_speed);
    ASSERT(motion_move_at(PTZ_TELE, 500, 50));
    ASSERT_EQ(0, last_speed);   // the lens does not keep one
    stop_with_head();
    PASS();
}

// One capability line: every verb either motor carries, the head's serial
// line and speeds, and the head named at the end, after every token a core
// already reads.
TEST the_capability_line_describes_both(void) {
    char caps[PTZ_CAPS_MAX];
    start_with_head(true);
    fake.name = "ms41908";
    motion_describe(caps, sizeof caps);
    ASSERT(strstr(caps, "actuator=ms41908 "));
    ASSERT(strstr(caps, " port=/dev/ttyAMA1 speed=9600 addr=1 "));
    ASSERT(strstr(caps, " state=ready "));
    ASSERT(strstr(caps, "left"));
    ASSERT(strstr(caps, "tele"));
    ASSERT(strstr(caps, " speeds=1-100"));
    size_t len = strlen(caps);
    const char *tail = " head=pelco-d headstate=ready";
    ASSERT(len > strlen(tail) && !strcmp(caps + len - strlen(tail), tail));
    fake.name = "fake";
    stop_with_head();
    PASS();
}

// The lens reports its own motor (an MS41908M) and the head is reported from
// its verbs (a Pelco-D base): the pan is reported, the zoom is not, and the
// pan's stop is told before the zoom starts, never after.
TEST each_motor_is_reported_the_way_it_can_be(void) {
    start_with_head(true);
    ASSERT(motion_move(PTZ_LEFT, 1000));
    ASSERT_EQ(1, reports());
    ASSERT_EQ(1, rep[0].moving);
    ASSERT_EQ(0, rep[0].axis);
    ASSERT(motion_move(PTZ_TELE, 1000));
    ASSERT_EQ(2, reports());
    ASSERT_EQ(0, rep[1].moving);
    ASSERT_EQ(0, rep[1].axis);   // the pan's axis, not the zoom's
    ASSERT(motion_halt());
    ASSERT_EQ(2, reports());     // the lens tells its own stop
    stop_with_head();
    PASS();
}

// A head that will not open leaves the lens working and says it is closed;
// the next pan tries it again and, once it opens, drives it.
TEST a_head_that_will_not_open_leaves_the_lens_working(void) {
    char caps[PTZ_CAPS_MAX];
    use_head = true;
    head_opens = false;
    start(false);
    ASSERT_FALSE(motion_move(PTZ_LEFT, 500));
    ASSERT(motion_move(PTZ_TELE, 500));
    motion_describe(caps, sizeof caps);
    ASSERT(strstr(caps, " headstate=closed"));
    ASSERT_EQ(NULL, strstr(caps, "left"));
    ASSERT(motion_halt());
    head_opens = true;
    ASSERT(motion_move(PTZ_LEFT, 500));
    motion_describe(caps, sizeof caps);
    ASSERT(strstr(caps, " headstate=ready"));
    ASSERT(strstr(caps, "left"));
    stop_with_head();
    PASS();
}

// A base whose stop does not reach the wire is not left turning untracked: the
// zoom that would replace its pan is refused, and the pan stays the watchdog's,
// whose deadline goes on asking it to stop.
TEST a_head_that_misses_its_stop_keeps_its_move(void) {
    start_with_head(false);
    ASSERT(motion_move(PTZ_LEFT, 300));
    head_stop_fails = true;
    ASSERT_FALSE(motion_move(PTZ_TELE, 500));
    ASSERT(motion_manual_active());   // the pan is still the move on the wire
    for (int i = 0; i < ev_n; i++) {
        ASSERT(ev[i].v != PTZ_TELE);   // the lens was never sent the zoom
    }
    head_stop_fails = false;
    sleep_ms(500);                     // its deadline stops it, now that it can
    ASSERT_FALSE(motion_manual_active());
    stop_with_head();
    PASS();
}

// A head mounted the other way round: ptz.panInvert and ptz.tiltInvert turn
// each pan/tilt verb before it reaches the motor, diagonals included, and leave
// zoom alone. Off, the verb goes out as asked.
TEST an_inverted_head_turns_the_other_way(void) {
    cfg_pan_invert = true;
    cfg_tilt_invert = true;
    start_with_head(false);
    ASSERT(motion_move(PTZ_LEFT, 500));
    ASSERT(event(0, 'H', PTZ_RIGHT));
    ASSERT(motion_move(PTZ_UPLEFT, 500));
    ASSERT(event(1, 'H', PTZ_DOWNRIGHT));
    ASSERT(motion_move(PTZ_TELE, 500));
    ASSERT(event(3, 'L', PTZ_TELE));      // after the head's stop
    stop_with_head();
    cfg_pan_invert = false;
    start_with_head(false);
    ASSERT(motion_move(PTZ_LEFT, 500));
    ASSERT(event(0, 'H', PTZ_LEFT));      // pan as asked
    ASSERT(motion_move(PTZ_UP, 500));
    ASSERT(event(1, 'H', PTZ_DOWN));      // tilt still inverted
    stop_with_head();
    cfg_tilt_invert = false;
    PASS();
}

// ---- stored positions (presets) --------------------------------------------

static int preset_event(int op, int n) { return op * 1000 + n; }

// A go-to reaches the head, stops a zoom the lens is running first, and is the
// wire's move: reported moving, manual-active, and ended at its travel time WITHOUT
// a stop -- a stop there would halt the base short of the preset.
TEST a_go_to_is_the_heads_move_and_ends_without_a_stop(void) {
    start_with_head(false);
    ASSERT(motion_move(PTZ_TELE, 1000));
    ASSERT(motion_preset(PTZ_PRESET_GO, 2));
    ASSERT(event(1, 'L', PTZ_STOP));                       // the zoom stopped first
    ASSERT(event(2, 'P', preset_event(PTZ_PRESET_GO, 2)));
    ASSERT(motion_manual_active());
    int before = ev_n;
    sleep_ms(800);                                         // past presetMs (500 here)
    ASSERT_FALSE(motion_manual_active());
    for (int i = before; i < ev_n; i++) {
        ASSERT(ev[i].v != PTZ_STOP);                       // nothing stopped the head
    }
    stop_with_head();
    PASS();
}

// An operator's stop, or any manual move, ends a go-to the ordinary way.
TEST a_go_to_yields_to_the_operator(void) {
    start_with_head(false);
    ASSERT(motion_preset(PTZ_PRESET_GO, 3));
    ASSERT(motion_halt());
    ASSERT(event(1, 'L', PTZ_STOP) || event(1, 'H', PTZ_STOP));
    int stops = 0;
    for (int i = 0; i < ev_n; i++) stops += ev[i].who == 'H' && ev[i].v == PTZ_STOP;
    ASSERT(stops >= 1);                                    // the head was told to stop
    ASSERT(motion_preset(PTZ_PRESET_GO, 3));
    ASSERT(motion_move(PTZ_LEFT, 300));                    // a pan replaces the go-to
    ASSERT(event(ev_n - 1, 'H', PTZ_LEFT));
    sleep_ms(500);
    ASSERT_FALSE(motion_manual_active());                  // and ends as a pan does
    ASSERT(event(ev_n - 1, 'H', PTZ_STOP) || event(ev_n - 2, 'H', PTZ_STOP));
    stop_with_head();
    PASS();
}

// Set and clear store and forget, and move nothing: the wire stays idle.
TEST set_and_clear_move_nothing(void) {
    start_with_head(false);
    ASSERT(motion_preset(PTZ_PRESET_SET, 5));
    ASSERT(motion_preset(PTZ_PRESET_CLEAR, 5));
    ASSERT_EQ(2, ev_n);
    ASSERT(event(0, 'P', preset_event(PTZ_PRESET_SET, 5)));
    ASSERT(event(1, 'P', preset_event(PTZ_PRESET_CLEAR, 5)));
    ASSERT_FALSE(motion_manual_active());
    stop_with_head();
    PASS();
}

// Only 1..presetMax, and only where the pan/tilt motor has presets; the capability
// line says so, and says nothing where there are none.
TEST presets_are_offered_only_where_they_exist(void) {
    char caps[PTZ_CAPS_MAX];
    start_with_head(false);
    ASSERT(strstr(motion_describe(caps, sizeof caps), " presets=1-32"));
    ASSERT_FALSE(motion_preset(PTZ_PRESET_GO, 0));
    ASSERT_FALSE(motion_preset(PTZ_PRESET_GO, 33));
    cfg_preset_max = 0;
    ASSERT_EQ(NULL, strstr(motion_describe(caps, sizeof caps), "presets="));
    ASSERT_FALSE(motion_preset(PTZ_PRESET_GO, 1));
    cfg_preset_max = 32;
    head_presets = 0;
    ASSERT_EQ(NULL, strstr(motion_describe(caps, sizeof caps), "presets="));
    ASSERT_FALSE(motion_preset(PTZ_PRESET_SET, 1));
    head_presets = 1;
    stop_with_head();
    start(false);                                          // no head: the fake lens has none
    ASSERT_EQ(NULL, strstr(motion_describe(caps, sizeof caps), "presets="));
    ASSERT_FALSE(motion_preset(PTZ_PRESET_GO, 1));
    stop();
    PASS();
}

// A focus pass driving the lens is stopped before the head moves -- a go-to or a
// pan alike: its own trailing stop is refused while the head holds the wire, so
// nothing else would stop the focus motor.
TEST the_head_moving_stops_a_focus_drive_first(void) {
    start_with_head(false);
    ASSERT(motion_engine_drive(-1));
    ASSERT(event(0, 'L', PTZ_NEAR));
    ASSERT(motion_preset(PTZ_PRESET_GO, 2));
    ASSERT(event(1, 'L', PTZ_STOP));
    ASSERT(event(2, 'P', preset_event(PTZ_PRESET_GO, 2)));
    stop_with_head();
    start_with_head(false);
    ASSERT(motion_engine_drive(+1));
    ASSERT(motion_move(PTZ_LEFT, 300));
    ASSERT(event(1, 'L', PTZ_STOP));
    ASSERT(event(2, 'H', PTZ_LEFT));
    stop_with_head();
    PASS();
}

// A booked pass waits while a move holds the wire -- it could not drive focus
// until the move ends -- and is offered its start again once the wire is quiet.
TEST a_booked_pass_waits_out_a_go_to(void) {
    start_with_head(false);
    ASSERT(motion_preset(PTZ_PRESET_GO, 2));
    sleep_ms(60);
    int during = book_ticks;
    sleep_ms(200);
    ASSERT_EQ(during, book_ticks);        // held while the head travels
    sleep_ms(500);                        // past presetMs (500 here)
    ASSERT(book_ticks > during);          // offered again once it is quiet
    stop_with_head();
    PASS();
}

// Without a head the line carries no head token: a one-motor camera's line is
// exactly what it was.
TEST no_head_no_head_token(void) {
    char caps[PTZ_CAPS_MAX];
    start(false);
    ASSERT_EQ(NULL, strstr(motion_describe(caps, sizeof caps), "head"));
    stop();
    PASS();
}

// A serial lens (VISCA) and a head on its own port (ptz.headPort): port= is
// the lens's, and the head's port closes the line after its other tokens.
TEST a_head_on_its_own_port_is_reported_after_the_lens_line(void) {
    char caps[PTZ_CAPS_MAX];
    fake.line = fake_line;
    start_with_head(false);
    motion_describe(caps, sizeof caps);
    ASSERT(strstr(caps, " port=/dev/ttyOPENED speed=9600 addr=7 "));
    const char *h = strstr(caps, " head=pelco-d headstate=ready headport=/dev/ttyAMA1 headaddr=1");
    ASSERT(h != NULL);
    ASSERT_EQ(caps + strlen(caps), h + strlen(h));   // last
    stop_with_head();
    fake.line = NULL;
    PASS();
}

// A head on its own port that has not opened still says where it will be
// dialled, as port= does for a closed lens.
TEST a_closed_head_on_its_own_port_says_where(void) {
    char caps[PTZ_CAPS_MAX];
    fake.line = fake_line;
    use_head = true;
    head_opens = false;
    start(false);
    motion_describe(caps, sizeof caps);
    ASSERT(strstr(caps, " headstate=closed headport=fake headaddr=1"));
    stop_with_head();
    fake.line = NULL;
    PASS();
}

// The head alone on a tty is the line's port=; it is not said twice.
TEST a_head_on_the_port_is_not_said_twice(void) {
    char caps[PTZ_CAPS_MAX];
    start_with_head(false);
    motion_describe(caps, sizeof caps);
    ASSERT(strstr(caps, " port=/dev/ttyAMA1 "));
    ASSERT_EQ(NULL, strstr(caps, "headport="));
    stop_with_head();
    PASS();
}

static void *pulse_worker(void *arg) {
    long *out = (long *)arg;
    *out = motion_engine_pulse(1, 300);
    return NULL;
}

TEST an_engine_pulse_reports_focus_motion_and_ends(void) {
    start(false);
    ASSERT(motion_can_pulse_focus());
    ASSERT_EQ(60, motion_engine_pulse(-1, 60));
    ASSERT_EQ(2, reports());
    ASSERT_EQ(1, rep[0].moving);
    ASSERT_EQ(PTZ_AXIS_FOCUS, rep[0].axis);
    ASSERT_EQ(0, rep[1].moving);
    ASSERT_EQ(PTZ_AXIS_FOCUS, rep[1].axis);
    stop();
    PASS();
}

TEST a_manual_move_preempts_an_in_flight_pulse(void) {
    start(false);
    long pulse_res = 0;
    pthread_t th;
    ASSERT_EQ(0, pthread_create(&th, NULL, pulse_worker, &pulse_res));
    sleep_ms(40);
    ASSERT(motion_move(PTZ_LEFT, 100));
    pthread_join(th, NULL);
    ASSERT(pulse_res < 0);
    ASSERT(motion_halt());
    const int n = reports();
    ASSERT(n >= 2);
    ASSERT_EQ(0, rep[n - 1].moving);
    stop();
    PASS();
}

// ---- the IR-cut filter following night mode -------------------------------

// A lens whose day/night verbs are aux commands to its own MCU -- every lens
// backend there is -- is not sent them at a night-mode switch: only a motor
// that declares its filter follows night mode is.
TEST night_mode_leaves_a_lens_that_does_not_declare_it_alone(void) {
    start(false);   /* the fake lens carries every verb, day and night too */
    ASSERT_FALSE(motion_follow_night(true));
    ASSERT_FALSE(motion_follow_night(false));
    ASSERT_EQ(0, ev_n);
    stop();
    PASS();
}

TEST night_mode_pulses_the_filter_where_the_lens_declares_it(void) {
    start(false);
    fake.ircut_follows_night = true;
    ASSERT(motion_follow_night(true));
    ASSERT(motion_follow_night(false));
    ASSERT_EQ(2, ev_n);
    ASSERT(event(0, 'L', PTZ_NIGHT));
    ASSERT(event(1, 'L', PTZ_DAY));
    fake.ircut_follows_night = false;
    stop();
    PASS();
}

// An operator's switch of such a filter during a timed zoom: the zoom keeps its deadline.
TEST a_one_shot_filter_leaves_a_zoom_its_deadline(void) {
    start(false);
    fake.ircut_follows_night = fake.ircut_one_shot = true;
    ASSERT(motion_move(PTZ_TELE, 300));
    ASSERT(motion_move(PTZ_NIGHT, 5000));
    ASSERT_EQ(2, ev_n);
    ASSERT(event(0, 'L', PTZ_TELE));
    ASSERT(event(1, 'L', PTZ_NIGHT));
    for (int i = 0; i < 1500 && !event(2, 'L', PTZ_STOP); i++) usleep(1000);
    ASSERT(event(2, 'L', PTZ_STOP));
    fake.ircut_follows_night = fake.ircut_one_shot = false;
    stop();
    PASS();
}

// The E340's filter coil is on the pan/tilt head's chip: the pulse goes to
// the head, the lens gets nothing, and a pan in progress is not stopped.
TEST night_mode_pulses_the_heads_filter_and_stops_nothing(void) {
    start_with_head(false);
    head_ircut = true;
    head.ircut_follows_night = true;
    ASSERT(motion_move(PTZ_LEFT, 1000));
    ASSERT(event(0, 'H', PTZ_LEFT));
    ASSERT(motion_follow_night(true));
    ASSERT_EQ(2, ev_n);
    ASSERT(event(1, 'H', PTZ_NIGHT));
    ASSERT(motion_halt());
    ASSERT(motion_follow_night(false));
    ASSERT(event(ev_n - 1, 'H', PTZ_DAY));
    for (int i = 0; i < ev_n; i++) {
        ASSERT(ev[i].who != 'L' || (ev[i].v != PTZ_DAY && ev[i].v != PTZ_NIGHT));
    }
    stop_with_head();
    PASS();
}

// The capability line says when night mode moves the filter, so a page can
// tell a filter on a motor chip from one with no pins at all.
TEST the_line_says_when_night_mode_moves_the_filter(void) {
    char caps[PTZ_CAPS_MAX];
    start(false);
    ASSERT_EQ(NULL, strstr(motion_describe(caps, sizeof caps), "ircut="));
    fake.ircut_follows_night = true;
    ASSERT(strstr(motion_describe(caps, sizeof caps), " ircut=night"));
    fake.ircut_follows_night = false;
    stop();

    start_with_head(false);
    head_ircut = true;
    head.ircut_follows_night = true;
    motion_describe(caps, sizeof caps);
    const char *ir = strstr(caps, " ircut=night");
    ASSERT(ir);
    ASSERT(ir < strstr(caps, " head="));   /* before the head's tokens */
    stop_with_head();
    PASS();
}

// A head that declares the flag but has not opened takes no pulse -- until it
// opens: then it is sent the mode it missed, since its filter is latching and
// would otherwise stay where it was until the next switch (#484).
TEST night_mode_skips_a_head_that_is_not_open(void) {
    use_head = true;
    head_opens = false;
    head_ircut = true;
    head.ircut_follows_night = true;
    start(false);
    ASSERT_FALSE(motion_follow_night(true));
    ASSERT_EQ(0, ev_n);
    head_opens = true;
    ASSERT(motion_ready());   // the head is tried again, and opens
    ASSERT(event(0, 'H', PTZ_NIGHT));
    int n = ev_n;
    ASSERT(motion_ready());   // sent once, not at every retry
    ASSERT_EQ(n, ev_n);
    stop_with_head();
    PASS();
}

// A head that declares it carries day/night for the operator too: the
// filter has one owner, whichever way it is asked to move.
TEST an_operators_day_goes_to_a_head_that_owns_the_filter(void) {
    start_with_head(false);
    head_ircut = true;
    head.ircut_follows_night = true;
    ASSERT(motion_move(PTZ_DAY, 200));
    ASSERT(event(0, 'H', PTZ_DAY));
    stop_with_head();

    /* Without the declaration, day/night are the lens's ICR as before. */
    start_with_head(false);
    head_ircut = true;
    ASSERT(motion_move(PTZ_NIGHT, 200));
    ASSERT(event(0, 'L', PTZ_NIGHT));
    stop_with_head();
    PASS();
}

// Whether the capability line's verbs= list names `verb`.
static bool offers(const char *caps, const char *verb) {
    const char *v = strstr(caps, " verbs=");
    if (!v) return false;
    v += 7;
    size_t n = strlen(verb), len = strcspn(v, " ");
    for (const char *p = v; p < v + len;) {
        size_t w = strcspn(p, ", ");
        if (w == n && !strncmp(p, verb, n)) return true;
        p += w + 1;
    }
    return false;
}

// A lens with no day or night of its own beside a head that owns the filter:
// the line offers both, an operator's verbs and night mode's switch reach the
// head, and zoom stays with the lens.
TEST a_lens_without_day_and_night_leaves_them_to_the_head(void) {
    char caps[PTZ_CAPS_MAX];
    lens_daynight = false;
    start_with_head(true);
    head_ircut = true;
    head.ircut_follows_night = true;
    motion_describe(caps, sizeof caps);
    ASSERT(offers(caps, "day"));
    ASSERT(offers(caps, "night"));
    ASSERT(offers(caps, "tele"));
    ASSERT(motion_move(PTZ_NIGHT, 200));
    ASSERT(event(0, 'H', PTZ_NIGHT));
    ASSERT(motion_follow_night(false));
    ASSERT(event(ev_n - 1, 'H', PTZ_DAY));
    ASSERT(motion_move(PTZ_TELE, 200));
    ASSERT(event(ev_n - 1, 'L', PTZ_TELE));
    stop_with_head();

    /* The same head without the declaration: nothing carries them. */
    lens_daynight = false;
    start_with_head(true);
    head_ircut = true;
    motion_describe(caps, sizeof caps);
    ASSERT_FALSE(offers(caps, "day"));
    ASSERT_FALSE(motion_move(PTZ_NIGHT, 200));
    stop_with_head();
    PASS();
}

// A calibration is offered where the pan/tilt motor can be asked for one, and
// said to run while it does, both before the head's own tokens.
TEST calibration_is_offered_before_the_heads_tokens(void) {
    char caps[PTZ_CAPS_MAX];
    start_with_head(false);
    ASSERT_EQ(NULL, strstr(motion_describe(caps, sizeof caps), "calibrat"));
    head_calibrates(true);
    ASSERT(strstr(motion_describe(caps, sizeof caps),
                  " presets=1-32 calibrate=1 head=pelco-d headstate=ready"));
    head_cal_running = true;
    ASSERT(strstr(motion_describe(caps, sizeof caps),
                  " presets=1-32 calibrate=1 calibrating=1 head=pelco-d headstate=ready"));
    head_can_cal = false;
    head_cal_running = false;
    ASSERT_EQ(NULL, strstr(motion_describe(caps, sizeof caps), "calibrat"));
    stop_with_head();
    PASS();
}

// The request reaches the head that carries pan and tilt, after the other
// motor's move is stopped and a focus pass is preempted. Nothing holds the
// wire for it: the head refuses other verbs itself while it seeks.
TEST a_calibration_goes_to_the_head(void) {
    start_with_head(false);
    ASSERT_EQ(MOTION_CALIBRATE_NONE, motion_calibrate());   // the head has none
    ASSERT_EQ(0, ev_n);
    head_calibrates(true);
    ASSERT(motion_move(PTZ_TELE, 1000));
    int before = preempts;
    ASSERT_EQ(MOTION_CALIBRATE_RUNNING, motion_calibrate());
    ASSERT(preempts > before);
    ASSERT(event(1, 'L', PTZ_STOP));   // the zoom stopped first
    ASSERT(event(2, 'C', 0));
    ASSERT_FALSE(motion_manual_active());
    head_cal_ok = false;   // the head's chip is not working
    ASSERT_EQ(MOTION_CALIBRATE_UNAVAILABLE, motion_calibrate());
    head_can_cal = false;
    ASSERT_EQ(MOTION_CALIBRATE_NONE, motion_calibrate());
    stop_with_head();

    use_head = true;   // a head that will not open, but could calibrate
    head_opens = false;
    start(false);
    head_calibrates(true);
    ASSERT_EQ(MOTION_CALIBRATE_UNAVAILABLE, motion_calibrate());
    for (int i = 0; i < ev_n; i++) {
        ASSERT(ev[i].who != 'C');
    }
    stop_with_head();

    start(false);   // no head, and a lens that cannot calibrate
    ASSERT_EQ(MOTION_CALIBRATE_NONE, motion_calibrate());
    stop();
    PASS();
}

// A night-mode switch never opens a port: with the motor shut (ptz.enabled
// off leaves it so), nothing is pulsed and nothing is opened.
TEST night_mode_opens_nothing(void) {
    ev_n = 0;
    fake.ircut_follows_night = true;
    ASSERT_FALSE(motion_is_open());
    ASSERT_FALSE(motion_follow_night(true));
    ASSERT_FALSE(motion_is_open());
    ASSERT_EQ(0, ev_n);
    // ...but the mode is kept, and the lens is sent it when it opens.
    start(false);
    ASSERT(event(0, 'L', PTZ_NIGHT));
    stop();
    fake.ircut_follows_night = false;
    PASS();
}

// A head that is open but refuses the pulse for now (a chip not answering) is
// sent the mode again on a later motion_ready(), at most every
// MOTION_NIGHT_RETRY_MS, until it takes it; then never again.
TEST a_refused_pulse_is_tried_again(void) {
    start_with_head(false);
    head_ircut = true;
    head.ircut_follows_night = true;
    head_refuses_daynight = true;
    ASSERT_FALSE(motion_follow_night(true));
    ASSERT_EQ(0, ev_n);
    head_refuses_daynight = false;
    ASSERT(motion_ready());   // too soon: not tried yet
    ASSERT_EQ(0, ev_n);
    sleep_ms(80);
    ASSERT(motion_ready());
    ASSERT(event(0, 'H', PTZ_NIGHT));
    int n = ev_n;
    sleep_ms(80);
    ASSERT(motion_ready());   // taken: nothing owed
    ASSERT_EQ(n, ev_n);
    stop_with_head();
    PASS();
}

SUITE(motion_report_suite) {
    RUN_TEST(a_move_is_reported_once_and_its_deadline_ends_it);
    RUN_TEST(a_stop_ends_it_and_a_new_axis_is_one_move);
    RUN_TEST(a_focus_nudge_is_reported_on_the_focus_axis);
    RUN_TEST(a_move_the_motor_refuses_leaves_autofocus_alone);
    RUN_TEST(an_autofocus_drive_is_reported_on_the_focus_axis);
    RUN_TEST(an_engine_pulse_reports_focus_motion_and_ends);
    RUN_TEST(a_manual_move_preempts_an_in_flight_pulse);
    RUN_TEST(a_drive_cut_short_by_closing_is_ended);
    RUN_TEST(a_takeover_mid_pass_leaves_no_focus_report_behind);
    RUN_TEST(a_lens_settling_after_a_zoom_is_focus_moving);
    RUN_TEST(a_zoom_out_settles_for_its_own_time);
    RUN_TEST(a_lens_with_its_own_focus_books_no_pass);
    RUN_TEST(a_pan_books_a_pass_unless_the_lens_focuses_itself_now);
    RUN_TEST(a_diagonal_is_a_move_on_both_axes);
    RUN_TEST(a_backend_that_reports_itself_is_left_to_it);
    RUN_TEST(a_speed_reaches_only_a_motor_that_keeps_it);
    RUN_TEST(a_long_port_path_keeps_the_speed_offer);
    RUN_TEST(the_line_is_reported_as_opened_not_as_configured);
    RUN_TEST(a_step_move_reaches_only_a_motor_that_counts);
    RUN_TEST(a_count_on_the_other_axis_keeps_the_longer_deadline);
    RUN_TEST(two_counts_together_get_the_time_of_both);
    RUN_TEST(counts_that_run_together_get_the_longer_deadline);
    RUN_TEST(a_count_replacing_one_on_its_axis_has_its_own_deadline);
    RUN_TEST(the_frame_is_offered_only_where_it_is_known);
    RUN_TEST(a_turn_goes_by_its_share_of_the_frame);
    RUN_TEST(a_refused_turn_does_nothing);
    RUN_TEST(a_long_turn_needs_a_known_position);
    RUN_TEST(the_frame_follows_the_zoom);
    RUN_TEST(the_position_is_offered_where_the_motor_can_say);
    RUN_TEST(a_step_deadline_follows_the_actuators_step_time);
    RUN_TEST(a_count_slower_than_said_is_not_cut_short);
    RUN_TEST(a_count_that_stands_still_is_given_up);
    RUN_TEST(no_head_no_head_token);
    RUN_TEST(a_head_on_its_own_port_is_reported_after_the_lens_line);
    RUN_TEST(a_head_on_the_port_is_not_said_twice);
    RUN_TEST(a_closed_head_on_its_own_port_says_where);
    RUN_TEST(pan_goes_to_the_head_and_zoom_to_the_lens);
    RUN_TEST(the_other_motor_is_stopped_before_this_one_starts);
    RUN_TEST(a_stop_reaches_both_and_the_head_closes_first);
    RUN_TEST(the_focus_pass_never_touches_the_head);
    RUN_TEST(the_heads_speed_is_its_own);
    RUN_TEST(the_capability_line_describes_both);
    RUN_TEST(each_motor_is_reported_the_way_it_can_be);
    RUN_TEST(a_head_that_will_not_open_leaves_the_lens_working);
    RUN_TEST(a_head_that_misses_its_stop_keeps_its_move);
    RUN_TEST(an_inverted_head_turns_the_other_way);
    RUN_TEST(a_go_to_is_the_heads_move_and_ends_without_a_stop);
    RUN_TEST(a_go_to_yields_to_the_operator);
    RUN_TEST(set_and_clear_move_nothing);
    RUN_TEST(presets_are_offered_only_where_they_exist);
    RUN_TEST(the_head_moving_stops_a_focus_drive_first);
    RUN_TEST(a_booked_pass_waits_out_a_go_to);
    RUN_TEST(night_mode_leaves_a_lens_that_does_not_declare_it_alone);
    RUN_TEST(night_mode_pulses_the_filter_where_the_lens_declares_it);
    RUN_TEST(night_mode_pulses_the_heads_filter_and_stops_nothing);
    RUN_TEST(the_line_says_when_night_mode_moves_the_filter);
    RUN_TEST(night_mode_skips_a_head_that_is_not_open);
    RUN_TEST(an_operators_day_goes_to_a_head_that_owns_the_filter);
    RUN_TEST(a_lens_without_day_and_night_leaves_them_to_the_head);
    RUN_TEST(night_mode_opens_nothing);
    RUN_TEST(a_refused_pulse_is_tried_again);
    RUN_TEST(a_one_shot_filter_leaves_a_zoom_its_deadline);
    RUN_TEST(calibration_is_offered_before_the_heads_tokens);
    RUN_TEST(a_calibration_goes_to_the_head);
}

GREATEST_MAIN_DEFS();

int main(int argc, char **argv) {
    GREATEST_MAIN_BEGIN();
    RUN_SUITE(motion_report_suite);
    GREATEST_MAIN_END();
}
