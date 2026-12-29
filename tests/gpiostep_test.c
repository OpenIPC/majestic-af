// The gpiostep backend's logic, pinned: the board's head as majestic.yaml
// describes it, the verb->axis mapping with the board's direction signs, and
// the clamp that keeps the head off its gearbox stops.

#include <greatest.h>

#include <stdarg.h>

#include "act_gpiostep.h"
#include "config_stub.h"
#include "majestic/log.h"

// The log lines the backend writes, counted.
static int logs;
void log_log(enum LogType level, const char *file, int line, const char *func,
             const char *fmt, ...) {
    (void)level;
    (void)file;
    (void)line;
    (void)func;
    (void)fmt;
    logs++;
}

// Nothing set: the motors run, but nothing is known about the head.
TEST defaults_know_no_limits(void) {
    GsConfig c;
    cfg_clear();
    gs_config_read(&c);
    ASSERT_EQ(0, c.travel[GS_PAN]);
    ASSERT_EQ(0, c.travel[GS_TILT]);
    ASSERT_EQ(1, c.left_sign);
    ASSERT_EQ(1, c.up_sign);
    ASSERT_EQ(2000, c.delay_us[GS_PAN]);
    ASSERT_EQ(3000, c.delay_us[GS_TILT]);
    ASSERT_EQ(2000, c.home_delay_us[GS_PAN]);
    ASSERT_EQ(3000, c.home_delay_us[GS_TILT]);
    ASSERT_FALSE(c.home);
    PASS();
}

// A board's head in majestic.yaml (with the pan motor wired backwards).
TEST config_reads_a_board(void) {
    GsConfig c;
    cfg_lines("headPanTravel=580\nheadTiltTravel=170\nheadPanLeft=false\nheadTiltUp=true\n"
              "headPanSpeed=150\nheadTiltSpeed=50\nheadCalibrate=true\n");
    gs_config_read(&c);
    ASSERT_EQ(580, c.travel[GS_PAN]);
    ASSERT_EQ(170, c.travel[GS_TILT]);
    ASSERT_EQ(-1, c.left_sign);
    ASSERT_EQ(1, c.up_sign);
    ASSERT_EQ(833, c.delay_us[GS_PAN]);    // 150 steps/s, 8 microsteps a step
    ASSERT_EQ(2500, c.delay_us[GS_TILT]);
    ASSERT(c.home);
    PASS();
}

// A rate is in steps per second, of 8 microsteps; the module takes a delay per
// microstep from 200 us to 100 ms, and a rate outside that is the head's own.
TEST a_rate_becomes_the_modules_delay(void) {
    ASSERT_EQ(2000, gs_delay_of_speed(0, 2000));
    ASSERT_EQ(2016, gs_delay_of_speed(62, 0));   // 62 steps/s, rounded
    ASSERT_EQ(200, gs_delay_of_speed(GS_SPEED_MAX, 0));
    ASSERT_EQ(62500, gs_delay_of_speed(GS_SPEED_MIN, 0));
    ASSERT_EQ(3000, gs_delay_of_speed(GS_SPEED_MAX + 1, 3000));   // faster than a coil follows
    ASSERT_EQ(3000, gs_delay_of_speed(1, 3000));                  // 125 ms: slower than one ioctl
    ASSERT_EQ(3000, gs_delay_of_speed(-5, 3000));
    PASS();
}

// Homing has a rate of its own, and is never faster than the running rate:
// a head configured to run fast still seeks its stops slowly.
TEST homing_runs_slow_whatever_the_running_rate(void) {
    GsConfig c;
    cfg_clear();
    gs_config_read(&c);
    ASSERT_EQ(2000, gs_home_delay(&c, GS_PAN));    // defaults: as every head has homed
    ASSERT_EQ(3000, gs_home_delay(&c, GS_TILT));
    cfg_lines("headPanSpeed=150\nheadTiltSpeed=150\n");
    gs_config_read(&c);
    ASSERT_EQ(2000, gs_home_delay(&c, GS_PAN));    // running faster homes no faster
    ASSERT_EQ(3000, gs_home_delay(&c, GS_TILT));
    cfg_lines("headPanSpeed=150\nheadPanCalibrateSpeed=31\nheadTiltSpeed=25\n");
    gs_config_read(&c);
    ASSERT_EQ(4032, gs_home_delay(&c, GS_PAN));    // a board may home slower still
    ASSERT_EQ(5000, gs_home_delay(&c, GS_TILT));   // and never faster than it runs
    cfg_lines("headTiltSpeed=25\nheadTiltCalibrateSpeed=1000\n");   // faster than a coil
    gs_config_read(&c);
    ASSERT_EQ(5000, gs_home_delay(&c, GS_TILT));
    PASS();
}

// A homing ioctl lasts at most ~0.4 s, so a stop or shutdown during the seek
// waits no longer than that -- down to one step at the slowest delay accepted.
TEST homing_chunks_stay_short_at_any_rate(void) {
    ASSERT_EQ(20, gs_home_chunk(2000));     // 0.32 s: as homing always chunked
    ASSERT_EQ(16, gs_home_chunk(3000));     // 0.38 s
    ASSERT_EQ(20, gs_home_chunk(200));      // never more than 20 steps
    ASSERT_EQ(1, gs_home_chunk(100000));    // 0.8 s: one step, the least there is
    for (int d = 200; d <= 100000; d += 100) {
        int n = gs_home_chunk(d);
        ASSERT(n >= 1 && n <= 20);
        ASSERT(n == 1 || 8L * d * n <= GS_HOME_CHUNK_US);
    }
    PASS();
}

// A speed below the top stretches the delay by 63/speed, so the step rate
// scales with it; none asked for, or the top, is the configured rate.
TEST speed_scales_the_step_rate(void) {
    GsConfig c;
    cfg_lines("headPanSpeed=150\n");
    gs_config_read(&c);
    ASSERT_EQ(833, gs_speed_delay(&c, GS_PAN, 0));
    ASSERT_EQ(833, gs_speed_delay(&c, GS_PAN, 63));
    ASSERT_EQ(833 * 63 / 32, gs_speed_delay(&c, GS_PAN, 32));
    ASSERT_EQ(833 * 63 / 8, gs_speed_delay(&c, GS_PAN, 8));
    ASSERT_EQ(3000 * 63 / 16, gs_speed_delay(&c, GS_TILT, 16));
    ASSERT_EQ(GS_RUN_CHUNK_US / 8, gs_speed_delay(&c, GS_TILT, 2));   // floored: one step <= 100 ms
    ASSERT_EQ(GS_RUN_CHUNK_US / 8, gs_speed_delay(&c, GS_PAN, 1));   // one step fits a running ioctl
    cfg_lines("headTiltSpeed=6\n");
    gs_config_read(&c);
    ASSERT_EQ(20833, gs_speed_delay(&c, GS_TILT, 1));   // a board configured slower keeps its own rate
    PASS();
}

// A running ioctl lasts at most GS_RUN_CHUNK_US at any speed, so a stop, a
// deadline or a shutdown lands within it -- down to one step where the board
// itself is configured slower than that.
TEST running_chunks_stay_short_at_any_speed(void) {
    ASSERT_EQ(GS_CHUNK_MAX, gs_run_chunk(833));
    ASSERT_EQ(GS_CHUNK_MAX, gs_run_chunk(3000));
    ASSERT_EQ(1, gs_run_chunk(GS_RUN_CHUNK_US / 8));
    ASSERT_EQ(1, gs_run_chunk(100000));
    GsConfig c;
    gs_config_defaults(&c);
    for (int d = 200; d <= 5000; d += 50) {
        c.delay_us[GS_PAN] = d;
        for (int sp = 0; sp <= 63; sp++) {
            int delay = gs_speed_delay(&c, GS_PAN, sp);
            ASSERT(8L * delay * gs_run_chunk(delay) <= GS_RUN_CHUNK_US);
        }
    }
    PASS();
}

// A value outside a key's range is the default, and a rate the module cannot
// step at is the head's own; the log says which.
TEST config_refuses_nonsense(void) {
    GsConfig c;
    cfg_lines("headPanTravel=-5\nheadTiltSpeed=1000\nheadPanFrame=100001\n");
    logs = 0;
    gs_config_read(&c);
    ASSERT_EQ(0, c.travel[GS_PAN]);
    ASSERT_EQ(3000, c.delay_us[GS_TILT]);
    ASSERT_EQ(0, c.frame_steps[GS_PAN]);
    ASSERT_EQ(3, logs);
    PASS();
}

#define DIRS_EQ(c, v, pan, tilt)                                                \
    do {                                                                        \
        int d_[GS_AXES] = {9, 9};                                               \
        ASSERT(gs_verb_dirs((c), (v), d_));                                     \
        ASSERT_EQ_FMT((pan), d_[GS_PAN], "%d");                                 \
        ASSERT_EQ_FMT((tilt), d_[GS_TILT], "%d");                               \
    } while (0)

// left/right and up/down are opposite, the board's sign decides which is +, and
// an axis a verb leaves alone is 0.
TEST verbs_follow_the_board_signs(void) {
    GsConfig c;
    gs_config_defaults(&c);
    DIRS_EQ(&c, PTZ_LEFT, 1, 0);
    DIRS_EQ(&c, PTZ_RIGHT, -1, 0);
    DIRS_EQ(&c, PTZ_UP, 0, 1);
    DIRS_EQ(&c, PTZ_DOWN, 0, -1);
    c.left_sign = -1;
    c.up_sign = -1;
    DIRS_EQ(&c, PTZ_LEFT, -1, 0);
    DIRS_EQ(&c, PTZ_DOWN, 0, 1);
    PASS();
}

// A diagonal turns both axes, each the way its own verb would.
TEST diagonals_turn_both_axes(void) {
    GsConfig c;
    gs_config_defaults(&c);
    DIRS_EQ(&c, PTZ_UPLEFT, 1, 1);
    DIRS_EQ(&c, PTZ_UPRIGHT, -1, 1);
    DIRS_EQ(&c, PTZ_DOWNLEFT, 1, -1);
    DIRS_EQ(&c, PTZ_DOWNRIGHT, -1, -1);
    c.left_sign = -1;
    c.up_sign = -1;
    DIRS_EQ(&c, PTZ_UPLEFT, -1, -1);
    DIRS_EQ(&c, PTZ_DOWNRIGHT, 1, 1);
    PASS();
}

// Two armed axes take turns, pan first after a tilt step; one armed axis steps
// alone whatever stepped last; none, nothing.
TEST axes_take_turns_on_a_diagonal(void) {
    int both[GS_AXES] = {1, -1}, pan[GS_AXES] = {-1, 0}, tilt[GS_AXES] = {0, 1};
    int still[GS_AXES] = {0, 0};
    ASSERT_EQ(GS_PAN, gs_next_axis(both, GS_TILT));
    ASSERT_EQ(GS_TILT, gs_next_axis(both, GS_PAN));
    ASSERT_EQ(GS_PAN, gs_next_axis(pan, GS_PAN));
    ASSERT_EQ(GS_PAN, gs_next_axis(pan, GS_TILT));
    ASSERT_EQ(GS_TILT, gs_next_axis(tilt, GS_TILT));
    ASSERT_EQ(GS_TILT, gs_next_axis(tilt, GS_PAN));
    ASSERT_EQ(-1, gs_next_axis(still, GS_PAN));
    // Ten steps of a diagonal: five on each axis, alternating.
    int last = GS_TILT, n[GS_AXES] = {0, 0};
    for (int i = 0; i < 10; i++) {
        int a = gs_next_axis(both, last);
        ASSERT(a != last);
        n[a]++;
        last = a;
    }
    ASSERT_EQ(5, n[GS_PAN]);
    ASSERT_EQ(5, n[GS_TILT]);
    PASS();
}

// A pan count then a tilt count: both run, each its own. A held direction is
// replaced by a count, a count by a held direction, and a count on the same
// axis by the new count.
TEST counts_on_two_axes_run_together(void) {
    int cur[GS_AXES] = {0, 0}, left[GS_AXES] = {-1, -1}, sp[GS_AXES] = {0, 0};
    bool armed[GS_AXES];
    int pan[GS_AXES] = {1, 0}, tilt[GS_AXES] = {0, -1}, both[GS_AXES] = {-1, 1};
    gs_arm_axes(pan, 40, 63, cur, left, sp, armed);
    ASSERT(armed[GS_PAN] && !armed[GS_TILT]);
    gs_arm_axes(tilt, 12, 20, cur, left, sp, armed);
    ASSERT(!armed[GS_PAN] && armed[GS_TILT]);
    ASSERT_EQ(63, sp[GS_PAN]);    // the pan count keeps its own speed
    ASSERT_EQ(20, sp[GS_TILT]);
    ASSERT_EQ(1, cur[GS_PAN]);   ASSERT_EQ(40, left[GS_PAN]);
    ASSERT_EQ(-1, cur[GS_TILT]); ASSERT_EQ(12, left[GS_TILT]);
    // a new pan count replaces the pan count, the tilt one goes on
    int back[GS_AXES] = {-1, 0};
    gs_arm_axes(back, 5, 30, cur, left, sp, armed);
    ASSERT_EQ(-1, cur[GS_PAN]);  ASSERT_EQ(5, left[GS_PAN]);
    ASSERT_EQ(-1, cur[GS_TILT]); ASSERT_EQ(12, left[GS_TILT]);
    // held until stopped: replaces both
    gs_arm_axes(pan, -1, 30, cur, left, sp, armed);
    ASSERT_EQ(1, cur[GS_PAN]);   ASSERT_EQ(-1, left[GS_PAN]);
    ASSERT_EQ(0, cur[GS_TILT]);
    // a count over a held direction on the other axis stops it
    gs_arm_axes(tilt, 7, 30, cur, left, sp, armed);
    ASSERT_EQ(0, cur[GS_PAN]);
    ASSERT_EQ(-1, cur[GS_TILT]); ASSERT_EQ(7, left[GS_TILT]);
    // a diagonal count arms both
    gs_arm_axes(both, 3, 30, cur, left, sp, armed);
    ASSERT(armed[GS_PAN] && armed[GS_TILT]);
    ASSERT_EQ(3, left[GS_PAN]); ASSERT_EQ(3, left[GS_TILT]);
    PASS();
}

// The steps a whole frame takes are the board's, and only the board's.
TEST frame_steps_come_from_the_board(void) {
    GsConfig c;
    cfg_clear();
    gs_config_read(&c);
    ASSERT_EQ(0, c.frame_steps[GS_PAN]);
    ASSERT_EQ(0, c.frame_steps[GS_TILT]);
    cfg_lines("headPanFrame=134\nheadTiltFrame=62\n");
    gs_config_read(&c);
    ASSERT_EQ(134, c.frame_steps[GS_PAN]);
    ASSERT_EQ(62, c.frame_steps[GS_TILT]);
    cfg_lines("headPanFrame=100001\n");
    gs_config_read(&c);
    ASSERT_EQ(0, c.frame_steps[GS_PAN]);
    cfg_lines("headPanFrame=2014\n");   // half of it is more than one ptzstep
    gs_config_read(&c);
    ASSERT_EQ(2014, c.frame_steps[GS_PAN]);
    PASS();
}

// A pan/tilt head carries no zoom, focus or ICR verb, and stop is not a move.
TEST verbs_a_head_does_not_carry(void) {
    GsConfig c;
    gs_config_defaults(&c);
    int d[GS_AXES];
    ASSERT_FALSE(gs_verb_dirs(&c, PTZ_STOP, d));
    ASSERT_FALSE(gs_verb_dirs(&c, PTZ_NEAR, d));
    ASSERT_FALSE(gs_verb_dirs(&c, PTZ_FAR, d));
    ASSERT_FALSE(gs_verb_dirs(&c, PTZ_TELE, d));
    ASSERT_FALSE(gs_verb_dirs(&c, PTZ_WIDE, d));
    ASSERT_FALSE(gs_verb_dirs(&c, PTZ_DAY, d));
    ASSERT_FALSE(gs_verb_dirs(&c, PTZ_NIGHT, d));
    PASS();
}

// The clamp never carries the head past a stop, from either end.
TEST clamp_stops_short_of_the_stops(void) {
    ASSERT_EQ(2, gs_clamp_step(100, 1, 2, 580));   // mid-travel: the whole chunk
    ASSERT_EQ(1, gs_clamp_step(579, 1, 2, 580));   // the remainder at the edge
    ASSERT_EQ(0, gs_clamp_step(580, 1, 2, 580));   // nothing AT the edge
    ASSERT_EQ(2, gs_clamp_step(100, -1, 2, 580));
    ASSERT_EQ(1, gs_clamp_step(1, -1, 2, 580));
    ASSERT_EQ(0, gs_clamp_step(0, -1, 2, 580));
    ASSERT_EQ(0, gs_clamp_step(50, 1, 0, 580));    // no move asked
    PASS();
}

// Travel unknown: no limit at all, in either direction.
TEST clamp_without_travel_allows_all(void) {
    ASSERT_EQ(2, gs_clamp_step(0, -1, 2, 0));
    ASSERT_EQ(2, gs_clamp_step(100000, 1, 2, 0));
    PASS();
}

// A saved position is trusted axis by axis: one axis without a travel, or a
// value past its travel, does not cost the other its limits.
TEST saved_position_is_per_axis(void) {
    GsConfig c;
    gs_config_defaults(&c);
    c.travel[GS_PAN] = 580;
    c.travel[GS_TILT] = 170;
    int pos[GS_AXES] = {-1, -1};
    bool known[GS_AXES];

    ASSERT_EQ(2, gs_parse_pos(&c, "290 85\n", pos, known));
    ASSERT(known[GS_PAN] && known[GS_TILT]);
    ASSERT_EQ(290, pos[GS_PAN]);
    ASSERT_EQ(85, pos[GS_TILT]);

    // A tilt past its stop is not a position; the pan still is.
    ASSERT_EQ(1, gs_parse_pos(&c, "300 171", pos, known));
    ASSERT(known[GS_PAN] && !known[GS_TILT]);
    ASSERT_EQ(300, pos[GS_PAN]);

    // A head whose tilt travel nobody measured: the pan keeps its position.
    c.travel[GS_TILT] = 0;
    ASSERT_EQ(1, gs_parse_pos(&c, "10 85", pos, known));
    ASSERT(known[GS_PAN] && !known[GS_TILT]);

    ASSERT_EQ(0, gs_parse_pos(&c, "", pos, known));
    ASSERT_EQ(0, gs_parse_pos(&c, "moving", pos, known));
    ASSERT_EQ(0, gs_parse_pos(&c, "-1 5", pos, known));
    ASSERT(!known[GS_PAN]);
    PASS();
}

// A position is -1..1 across the travel, right and up positive whichever way
// the board is wired: a raw positive step turns left when left_sign is +1.
TEST a_position_runs_right_and_up_across_the_travel(void) {
    GsConfig c;
    gs_config_defaults(&c);
    c.travel[GS_PAN] = 400;
    c.travel[GS_TILT] = 200;
    c.left_sign = 1;
    c.up_sign = 1;
    ASSERT_IN_RANGE(1.0, gs_norm_pos(&c, GS_PAN, 0), 1e-9);    // raw 0: the right stop
    ASSERT_IN_RANGE(0.0, gs_norm_pos(&c, GS_PAN, 200), 1e-9);
    ASSERT_IN_RANGE(-1.0, gs_norm_pos(&c, GS_PAN, 400), 1e-9);
    ASSERT_IN_RANGE(-1.0, gs_norm_pos(&c, GS_TILT, 0), 1e-9);  // raw 0: the bottom
    ASSERT_IN_RANGE(0.5, gs_norm_pos(&c, GS_TILT, 150), 1e-9);
    c.left_sign = -1;   // wired the other way round
    c.up_sign = -1;
    ASSERT_IN_RANGE(-1.0, gs_norm_pos(&c, GS_PAN, 0), 1e-9);
    ASSERT_IN_RANGE(1.0, gs_norm_pos(&c, GS_TILT, 0), 1e-9);
    // The sign the verbs use: a step right from the middle reads right.
    int dir[GS_AXES];
    ASSERT(gs_verb_dirs(&c, PTZ_RIGHT, dir));
    ASSERT(gs_norm_pos(&c, GS_PAN, 200 + dir[GS_PAN]) > 0.0);
    ASSERT(gs_verb_dirs(&c, PTZ_UP, dir));
    ASSERT(gs_norm_pos(&c, GS_TILT, 100 + dir[GS_TILT]) > 0.0);
    ASSERT_IN_RANGE(1.0, gs_norm_pos(&c, GS_TILT, -5), 1e-9);  // clamped to the stop
    PASS();
}

SUITE(gpiostep_suite) {
    RUN_TEST(defaults_know_no_limits);
    RUN_TEST(config_reads_a_board);
    RUN_TEST(a_rate_becomes_the_modules_delay);
    RUN_TEST(homing_runs_slow_whatever_the_running_rate);
    RUN_TEST(homing_chunks_stay_short_at_any_rate);
    RUN_TEST(speed_scales_the_step_rate);
    RUN_TEST(running_chunks_stay_short_at_any_speed);
    RUN_TEST(config_refuses_nonsense);
    RUN_TEST(verbs_follow_the_board_signs);
    RUN_TEST(diagonals_turn_both_axes);
    RUN_TEST(axes_take_turns_on_a_diagonal);
    RUN_TEST(counts_on_two_axes_run_together);
    RUN_TEST(frame_steps_come_from_the_board);
    RUN_TEST(verbs_a_head_does_not_carry);
    RUN_TEST(clamp_stops_short_of_the_stops);
    RUN_TEST(clamp_without_travel_allows_all);
    RUN_TEST(saved_position_is_per_axis);
    RUN_TEST(a_position_runs_right_and_up_across_the_travel);
}
