// src/plugin.c's command adapter: what each answer of the engine becomes on
// the ABI. The engine, motion.c and the settings description are stubbed, so
// this pins the words the core and the WebUI read and the NULL the core turns
// into a 400.

#include <greatest.h>

#include <stdarg.h>
#include <string.h>

#include "actuator.h"
#include "motion.h"
#include "schema.h"
#include <majestic/af.h>
#include <majestic/af_plugin_abi.h>
#include <majestic/log.h>

// ---- the engine, motion.c and the settings, stubbed -------------------------

static enum MotionCalibrate cal_answer = MOTION_CALIBRATE_NONE;
static int cal_calls, moves, halts;

enum MotionCalibrate af_ptz_calibrate(void) {
    cal_calls++;
    return cal_answer;
}
bool af_ptz_move(enum PtzVerb v, int ms) {
    (void)ms;
    halts += v == PTZ_STOP;
    return true;
}
bool af_ptz_move_at(enum PtzVerb v, int ms, int pct) {
    (void)v, (void)ms, (void)pct;
    moves++;
    return true;
}
bool af_ptz_step(enum PtzVerb v, int steps, int pct) {
    (void)v, (void)steps, (void)pct;
    return true;
}
static enum MotionTurn turn_answer;
static double turn_right, turn_up;
static int turn_speed, turns;
enum MotionTurn af_ptz_turn(double right, double up, int pct) {
    turns++;
    turn_right = right, turn_up = up, turn_speed = pct;
    return turn_answer;
}
bool af_ptz_position(double *pan, double *tilt, bool *pan_known, bool *tilt_known) {
    (void)pan, (void)tilt;
    *pan_known = *tilt_known = false;
    return false;
}
bool af_ptz_preset(enum PtzPresetOp op, int n) {
    (void)op, (void)n;
    return true;
}
const char *motion_describe(char *buf, size_t n) {
    snprintf(buf, n, "actuator=fake state=ready verbs=stop calibrate=1");
    return buf;
}
static int follows = 0, followed_night = -1;
static bool follow_takes = true;   /* a filter's motor took the pulse */
bool motion_follow_night(bool night) {
    follows++;
    followed_night = night;
    return follow_takes;
}
const char *af_status(void) { return "idle"; }
int af_trigger(bool settle) {
    (void)settle;
    return 0;
}
int af_cancel_pass(void) { return 1; }
static int daynight_bookings = 0;
const char *af_book_daynight(void) { daynight_bookings++; return "booked"; }
void af_engine_start(void) {}
void af_engine_stop(void) {}
void af_engine_ensure(void) {}
bool schema_write(char *buf, size_t cap, const ActuatorChoice *(*choice)(unsigned i),
                  const ActuatorChoice *(*head)(unsigned i)) {
    (void)choice, (void)head;
    snprintf(buf, cap, "{}");
    return true;
}
const ActuatorChoice *actuator_choice(unsigned i) {
    (void)i;
    return NULL;
}
const ActuatorChoice *actuator_head_choice(unsigned i) {
    (void)i;
    return NULL;
}
void log_log(enum LogType level, const char *file, int line, const char *func,
             const char *fmt, ...) {
    (void)level, (void)file, (void)line, (void)func, (void)fmt;
}

static void reset(void) {
    cal_answer = MOTION_CALIBRATE_NONE;
    cal_calls = moves = halts = 0;
}

// ---- the tests ----------------------------------------------------------------

// "calibrate" is no verb of the wire's, and still reaches the engine: its three
// answers are the ABI's three, NULL where the head cannot calibrate.
TEST calibrate_answers_what_the_engine_says(void) {
    reset();
    cal_answer = MOTION_CALIBRATE_RUNNING;
    ASSERT_STR_EQ("calibrating", af_plugin_call("ptz", "calibrate"));
    cal_answer = MOTION_CALIBRATE_UNAVAILABLE;
    ASSERT_STR_EQ("unavailable", af_plugin_call("ptz", "calibrate"));
    cal_answer = MOTION_CALIBRATE_NONE;
    ASSERT_EQ(NULL, af_plugin_call("ptz", "calibrate"));
    ASSERT_EQ(3, cal_calls);
    ASSERT_EQ(0, moves);
    ASSERT_EQ(0, halts);
    PASS();
}

// It takes no duration or speed, and only the ptz command carries it.
TEST calibrate_takes_nothing_more(void) {
    reset();
    cal_answer = MOTION_CALIBRATE_RUNNING;
    ASSERT_EQ(NULL, af_plugin_call("ptz", "calibrate:500"));
    ASSERT_EQ(NULL, af_plugin_call("ptz", "calibrate:500:50"));
    ASSERT_EQ(NULL, af_plugin_call("ptz", "calibrated"));
    ASSERT_EQ(NULL, af_plugin_call("ptzstep", "calibrate:10"));
    ASSERT_EQ(NULL, af_plugin_call("zoom", "calibrate"));
    ASSERT_EQ(0, cal_calls);
    PASS();
}

// A turn by a share of the picture: both axes in one command, three answers.
TEST a_turn_is_a_share_of_the_picture(void) {
    turn_answer = MOTION_TURN_MOVING;
    ASSERT_STR_EQ("moving", af_plugin_call("ptzturn", "0.25:-0.5:40"));
    ASSERT_IN_RANGE(0.25, turn_right, 1e-9);
    ASSERT_IN_RANGE(-0.5, turn_up, 1e-9);
    ASSERT_EQ(40, turn_speed);
    turn_answer = MOTION_TURN_THERE;
    ASSERT_STR_EQ("there", af_plugin_call("ptzturn", "0:0"));
    ASSERT_EQ(0, turn_speed);
    turn_answer = MOTION_TURN_REFUSED;
    ASSERT_STR_EQ("unavailable", af_plugin_call("ptzturn", "1:1"));
    ASSERT_EQ(3, turns);
    ASSERT_EQ(NULL, af_plugin_call("ptzturn", "right:20"));
    ASSERT_EQ(NULL, af_plugin_call("ptzturn", ""));
    ASSERT_EQ(3, turns);
    PASS();
}

// The verbs and the capability line are answered as before.
TEST the_other_verbs_are_unchanged(void) {
    reset();
    ASSERT_STR_EQ("moving left", af_plugin_call("ptz", "left"));
    ASSERT_STR_EQ("stopped", af_plugin_call("ptz", "stop"));
    ASSERT_EQ(NULL, af_plugin_call("ptz", "sideways"));
    ASSERT(strstr(af_plugin_call("ptz", ""), "calibrate=1"));
    ASSERT_EQ(1, moves);
    ASSERT_EQ(1, halts);
    ASSERT_EQ(0, cal_calls);
    PASS();
}

// The mode night mode starts in moves the filter and books no focus pass: it
// is no switch. A switch does both.
TEST a_start_sets_the_filter_and_books_no_pass(void) {
    follows = daynight_bookings = 0;
    ASSERT_STR_EQ("set", af_plugin_call("autofocus", "daynight:night:start"));
    ASSERT_EQ(1, follows);
    ASSERT_EQ(1, followed_night);
    ASSERT_STR_EQ("set", af_plugin_call("autofocus", "daynight:day:start"));
    ASSERT_EQ(0, followed_night);
    ASSERT_EQ(0, daynight_bookings);
    ASSERT_STR_EQ("booked", af_plugin_call("autofocus", "daynight:night"));
    ASSERT_EQ(3, follows);
    ASSERT_EQ(1, daynight_bookings);
    ASSERT_EQ(NULL, af_plugin_call("autofocus", "daynight:dusk:start"));
    // No filter took a pulse -- none here, or one not open yet -- so nothing
    // moved, and the core has no movement to blank motion detection for.
    follow_takes = false;
    ASSERT_STR_EQ("none", af_plugin_call("autofocus", "daynight:day:start"));
    follow_takes = true;
    PASS();
}

SUITE(plugin_suite) {
    RUN_TEST(calibrate_answers_what_the_engine_says);
    RUN_TEST(calibrate_takes_nothing_more);
    RUN_TEST(a_turn_is_a_share_of_the_picture);
    RUN_TEST(the_other_verbs_are_unchanged);
    RUN_TEST(a_start_sets_the_filter_and_books_no_pass);
}

GREATEST_MAIN_DEFS();

int main(int argc, char **argv) {
    GREATEST_MAIN_BEGIN();
    RUN_SUITE(plugin_suite);
    GREATEST_MAIN_END();
}
