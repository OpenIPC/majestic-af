// The MS32006 backend, pinned. The first suite is its pure logic: the register
// bytes, the ramp, the clamp and the board file. The second runs the backend
// itself, stepping thread and all, against the register model in
// tests/ms32006_fake.c: the bytes of the start-up and of a move as the vendor
// firmware writes them, the coil bits a GO must keep, the motor outputs
// switched off at the end of every move, the ramp, stops, counted moves, the
// position, the filter pulse, a chip with no reference clock, and a close
// while the head turns.

#include <greatest.h>

#include <limits.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "act_ms32006.h"
#include "actuator.h"
#include "config_stub.h"
#include "ms32006_fake.h"
#include <majestic/log.h>

extern const Actuator act_ms32006;
#define ACT act_ms32006

// ---- the core, stubbed ----------------------------------------------------

static pthread_mutex_t t_mu = PTHREAD_MUTEX_INITIALIZER;
static struct {
    int moving, axis;
    long upper_ms;
    long long at_ms;   // on the model's clock
} rep[256];
static int rep_n;
static char logbuf[16384];

void ptz_motion_report(int moving, int axis, long upper_ms) {
    pthread_mutex_lock(&t_mu);
    if (rep_n < 256) {
        rep[rep_n].moving = moving;
        rep[rep_n].axis = axis;
        rep[rep_n].upper_ms = upper_ms;
        rep[rep_n].at_ms = fake_now_ms();
        rep_n++;
    }
    pthread_mutex_unlock(&t_mu);
}

void log_log(enum LogType level, const char *file, int line, const char *func,
             const char *fmt, ...) {
    (void)level, (void)file, (void)line, (void)func;
    pthread_mutex_lock(&t_mu);
    size_t used = strlen(logbuf);
    if (used + 2 < sizeof logbuf) {
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(logbuf + used, sizeof logbuf - used - 1, fmt, ap);
        va_end(ap);
        strcat(logbuf, "\n");
    }
    pthread_mutex_unlock(&t_mu);
}

static int reports(void) {
    pthread_mutex_lock(&t_mu);
    int n = rep_n;
    pthread_mutex_unlock(&t_mu);
    return n;
}

static bool logged(const char *s) {
    pthread_mutex_lock(&t_mu);
    bool r = strstr(logbuf, s) != NULL;
    pthread_mutex_unlock(&t_mu);
    return r;
}

static int logged_times(const char *s) {
    pthread_mutex_lock(&t_mu);
    int n = 0;
    for (const char *p = strstr(logbuf, s); p; p = strstr(p + 1, s)) {
        n++;
    }
    pthread_mutex_unlock(&t_mu);
    return n;
}

// ---- the calculation unit -------------------------------------------------

// The period bytes the vendor firmware writes for its three rates.
TEST period_bytes_are_the_vendor_ones(void) {
    unsigned char lo, hi;
    ms6_period_bytes(600, 0x80, &lo, &hi);
    ASSERT_EQ(0xC3, lo);
    ASSERT_EQ(0x80, hi);
    ms6_period_bytes(1200, 0x80, &lo, &hi);
    ASSERT_EQ(0x61, lo);
    ASSERT_EQ(0x80, hi);
    ms6_period_bytes(400, 0x80, &lo, &hi);
    ASSERT_EQ(0x24, lo);
    ASSERT_EQ(0x81, hi);
    ms6_period_bytes(400, 0x7F, &lo, &hi);   // the top two bits as found, the rest the period
    ASSERT_EQ(0x41, hi);
    ASSERT_EQ(195, ms6_period(600));
    ASSERT_EQ(MS6_PERIOD_MAX, ms6_period(1));
    // 120 steps at 600: 120 periods of 195 x 128 clocks at 15 MHz.
    ASSERT_EQ(199680, ms6_run_us(120, 600));
    PASS();
}

TEST arm_and_control_bytes(void) {
    ASSERT_EQ(0xC0, ms6_arm_byte(1, 120));
    ASSERT_EQ(0x78, ms6_count_lo(120));
    // The count has twelve bits, and bits 5..4 are always 0.
    ASSERT_EQ(0x80 | 0x02, ms6_arm_byte(0, 0x1234));
    ASSERT_EQ(0x80 | 0x0F, ms6_arm_byte(0, 0x0FFF));
    ASSERT_EQ(0x34, ms6_count_lo(0x1234));
    ASSERT_EQ(0x80, ms6_arm_byte(0, 0));
    // A GO adds its bit to what was read, coil bits included.
    ASSERT_EQ(0x88, ms6_ctrl_go(0x08, MS6_PAN));
    ASSERT_EQ(0x44, ms6_ctrl_go(0x04, MS6_TILT));
    ASSERT_EQ(0x40, ms6_ctrl_go(0x80, MS6_TILT));   // pan's reads as set while it turns
    // A coil write changes the coil bits only, and never sets both.
    ASSERT_EQ(0x88, ms6_ctrl_coil(0x84, MS6_ICR_DAY));
    ASSERT_EQ(0x44, ms6_ctrl_coil(0x48, MS6_ICR_NIGHT));
    ASSERT_EQ(0x40, ms6_ctrl_coil(0x4C, 0));
    ASSERT_EQ(0x00, ms6_ctrl_coil(0x08, MS6_ICR_BITS));
    PASS();
}

// Pan direction bit 1 turns the head left, tilt direction bit 1 turns it up.
TEST verbs_axes_and_direction_bits(void) {
    Ms6Config c;
    ms6_config_defaults(&c);
    int dir[MS6_AXES];
    ASSERT(ms6_verb_dirs(PTZ_LEFT, dir));
    ASSERT(dir[MS6_PAN] == -1 && dir[MS6_TILT] == 0);
    ASSERT(ms6_verb_dirs(PTZ_DOWNRIGHT, dir));
    ASSERT(dir[MS6_PAN] == 1 && dir[MS6_TILT] == -1);
    ASSERT_EQ(1, ms6_dir_bit(&c, MS6_PAN, -1));
    ASSERT_EQ(0, ms6_dir_bit(&c, MS6_PAN, 1));
    ASSERT_EQ(1, ms6_dir_bit(&c, MS6_TILT, 1));
    ASSERT_EQ(0, ms6_dir_bit(&c, MS6_TILT, -1));
    ASSERT_FALSE(ms6_verb_dirs(PTZ_STOP, dir));
    ASSERT_FALSE(ms6_verb_dirs(PTZ_TELE, dir));
    ASSERT_FALSE(ms6_verb_dirs(PTZ_DAY, dir));
    PASS();
}

static void fast(Ms6Config *c) {
    ms6_config_defaults(c);
    c->speed[MS6_PAN] = c->speed[MS6_TILT] = 1600;
    c->start_speed[MS6_PAN] = c->start_speed[MS6_TILT] = 600;
    c->ramp_steps = 300;
}

TEST speed_scales_the_top_rate(void) {
    Ms6Config c;
    fast(&c);
    ASSERT_EQ(1600, ms6_speed_hz(&c, MS6_PAN, 0));
    ASSERT_EQ(1600, ms6_speed_hz(&c, MS6_PAN, 63));
    ASSERT_EQ(812, ms6_speed_hz(&c, MS6_PAN, 32));
    ASSERT_EQ(MS6_SPEED_MIN, ms6_speed_hz(&c, MS6_PAN, 1));
    // A step at the slowest rate the ramp gives the move sizes its deadline.
    ASSERT_EQ(2, ms6_step_ms(&c, MS6_PAN, 0));
    ASSERT_EQ(4, ms6_step_ms(&c, MS6_PAN, 12));
    PASS();
}

// A counted move as the stepping thread plans it: from the start rate to the
// top one over ramp_steps, back down before its end, every step accounted for
// and no change of rate from one segment to the next faster than the ramp.
TEST the_ramp(void) {
    Ms6Config c;
    fast(&c);
    static const int moves[] = {2, 17, 50, 299, 500, 5000};
    for (size_t k = 0; k < sizeof moves / sizeof moves[0]; k++) {
        int left = moves[k], hz = 0, prev = 600, top = 0;
        while (left > 0) {
            Ms6Segment s = ms6_plan(&c, MS6_TILT, 1600, hz, left);
            ASSERT(s.count > 0 && s.count <= left);
            ASSERT(ms6_run_us(s.count, s.hz) >= MS6_SEEN_MS * 1000);
            int at = s.hz < 600 ? 600 : s.hz;   // a few steps alone run slower
            ASSERT(at - prev < 175 && prev - at < 175);
            left -= s.count;
            ASSERT(ms6_brake_steps(&c, MS6_TILT, s.end_hz) <= left + MS6_BRAKE_SPARE);
            prev = at;
            top = s.hz > top ? s.hz : top;
            hz = s.end_hz;
        }
        ASSERT(prev < 700);
        ASSERT(moves[k] < 5000 ? top < 1600 : top == 1600);
    }
    ASSERT_EQ(300, ms6_brake_steps(&c, MS6_PAN, 1600));
    ASSERT_EQ(0, ms6_brake_steps(&c, MS6_PAN, 600));
    ASSERT_EQ(300, ms6_plan(&c, MS6_TILT, 300, 0, -1).hz);   // under the start rate: no ramp
    ASSERT_EQ(0, ms6_plan(&c, MS6_TILT, 600, 0, 0).count);
    c.ramp_steps = 0;
    ASSERT_EQ(1600, ms6_plan(&c, MS6_TILT, 1600, 0, -1).hz);
    PASS();
}

TEST clamp_position_and_calibration_arithmetic(void) {
    Ms6Config c;
    ms6_config_defaults(&c);
    c.travel[MS6_PAN] = 7360;
    c.travel[MS6_TILT] = 1240;
    ASSERT_EQ(100, ms6_clamp(100, -1, 1000, 7360));
    ASSERT_EQ(0, ms6_clamp(0, -1, 1000, 7360));
    ASSERT_EQ(1000, ms6_clamp(0, 1, 1000, 7360));
    ASSERT_EQ(60, ms6_clamp(7300, 1, 1000, 7360));
    ASSERT_EQ(1000, ms6_clamp(0, -1, 1000, 0));   // no travel: no limit
    ASSERT_EQ(8288, ms6_calibrate_steps(7360));
    ASSERT_EQ(0, ms6_calibrate_steps(0));
    Ms6Config slow = c;
    slow.speed[MS6_TILT] = 350;
    ASSERT_EQ(600, ms6_calibrate_hz(&slow, MS6_PAN));
    ASSERT_EQ(350, ms6_calibrate_hz(&slow, MS6_TILT));
    slow.calibrate_speed[MS6_TILT] = 1200;   // the board's own rate is taken as written
    ASSERT_EQ(1200, ms6_calibrate_hz(&slow, MS6_TILT));
    ASSERT_EQ(8288, ms6_seek_steps(&slow, MS6_PAN));
    slow.calibrate_over = 100;
    ASSERT_EQ(7460, ms6_seek_steps(&slow, MS6_PAN));
    ASSERT_EQ(-1.0, ms6_norm_pos(&c, MS6_PAN, 0));
    ASSERT_EQ(0.0, ms6_norm_pos(&c, MS6_PAN, 3680));
    ASSERT_EQ(1.0, ms6_norm_pos(&c, MS6_TILT, 1240));
    int pos[MS6_AXES];
    bool known[MS6_AXES];
    ASSERT_EQ(2, ms6_parse_pos(&c, "3680 620\n", pos, known));
    ASSERT_EQ(3680, pos[MS6_PAN]);
    ASSERT_EQ(1, ms6_parse_pos(&c, "-1 620\n", pos, known));
    ASSERT_FALSE(known[MS6_PAN]);
    ASSERT(known[MS6_TILT]);
    ASSERT_EQ(0, ms6_parse_pos(&c, "9000 2000\n", pos, known));
    ASSERT_EQ(0, ms6_parse_pos(&c, "rubbish\n", pos, known));
    c.travel[MS6_TILT] = 0;
    ASSERT_EQ(1, ms6_parse_pos(&c, "3680 620\n", pos, known));   // no travel, nothing to vouch for
    PASS();
}

// Nothing set: the chip where the one known board has it, no travel, no
// calibration. Then a board's head in majestic.yaml.
TEST the_board_settings(void) {
    Ms6Config c;
    cfg_clear();
    ms6_config_read(&c);
    ASSERT_STR_EQ("/dev/i2c-2", c.device);
    ASSERT_EQ(0x10, c.address);
    ASSERT_EQ(0, c.travel[MS6_PAN]);
    ASSERT_EQ(1, c.left_bit);
    ASSERT_EQ(1, c.up_bit);
    ASSERT_EQ(600, c.speed[MS6_PAN]);
    ASSERT_EQ(350, c.start_speed[MS6_TILT]);
    ASSERT_EQ(60, c.ramp_steps);
    ASSERT_EQ(0, c.calibrate_speed[MS6_PAN]);
    ASSERT_EQ(-1, c.calibrate_over);
    ASSERT_FALSE(c.calibrate);
    ASSERT(c.restore);
    ASSERT_EQ(0, c.calibrate_after_steps);
    ASSERT_EQ(30000, c.calibrate_after_idle_ms);
    ASSERT_STR_EQ(MS6_POS_PATH, c.pos_file);
    ASSERT_STR_EQ(MS6_PRESET_PATH, c.preset_file);
    cfg_lines("headDevice=/dev/i2c-1\nheadAddress=0x11\nheadPanTravel=18000\n"
              "headTiltTravel=3000\nheadPanLeft=false\nheadTiltSpeed=500\n"
              "headCalibrate=true\nheadRestore=false\nheadPositionFile=/mnt/mtd/ms32006.pos\n"
              "headRecalibrateSteps=58800\nheadRecalibrateIdleMs=5000\n"
              "headPresetFile=/mnt/mtd/ms32006.presets\nheadPanCalibrateSpeed=300\n"
              "headCalibrateOver=40\nheadRampSteps=0\n");
    ms6_config_read(&c);
    ASSERT_STR_EQ("/dev/i2c-1", c.device);
    ASSERT_EQ(0x11, c.address);
    ASSERT_EQ(18000, c.travel[MS6_PAN]);
    ASSERT_EQ(3000, c.travel[MS6_TILT]);
    ASSERT_EQ(0, c.left_bit);
    ASSERT_EQ(1, c.up_bit);
    ASSERT_EQ(500, c.speed[MS6_TILT]);
    ASSERT_EQ(600, c.speed[MS6_PAN]);
    ASSERT(c.calibrate);
    ASSERT_FALSE(c.restore);
    ASSERT_STR_EQ("/mnt/mtd/ms32006.pos", c.pos_file);
    ASSERT_EQ(58800, c.calibrate_after_steps);
    ASSERT_EQ(5000, c.calibrate_after_idle_ms);
    ASSERT_STR_EQ("/mnt/mtd/ms32006.presets", c.preset_file);
    ASSERT_EQ(300, c.calibrate_speed[MS6_PAN]);
    ASSERT_EQ(40, c.calibrate_over);
    ASSERT_EQ(0, c.ramp_steps);
    PASS();
}

// A value out of range is the default, a rate the chip cannot run at is the
// head's own, a path that is not absolute is the default path -- and each is
// said in the log.
TEST settings_out_of_range_are_the_defaults(void) {
    Ms6Config c;
    cfg_lines("headPanSpeed=50\nheadTiltTravel=-7\nheadDevice=i2c-2\n"
              "headRecalibrateIdleMs=0\nheadAddress=0\n");
    pthread_mutex_lock(&t_mu);
    logbuf[0] = 0;
    pthread_mutex_unlock(&t_mu);
    ms6_config_read(&c);
    ASSERT_EQ(600, c.speed[MS6_PAN]);
    ASSERT_EQ(0, c.travel[MS6_TILT]);
    ASSERT_STR_EQ("/dev/i2c-2", c.device);
    ASSERT_EQ(30000, c.calibrate_after_idle_ms);
    ASSERT_EQ(0x10, c.address);
    ASSERT(logged("ptz.headPanSpeed=50"));
    ASSERT(logged("ptz.headTiltTravel=-7"));
    ASSERT(logged("ptz.headDevice='i2c-2'"));
    ASSERT(logged("ptz.headRecalibrateIdleMs=0 is outside 1000..3600000"));
    ASSERT(logged("ptz.headAddress=0 is outside 8..119"));
    ASSERT(logged("ptz.headTiltTravel=-7 is outside 0..100000"));
    PASS();
}

// A preset line is its number and a saved position; an axis outside the
// travel is not vouched for, and a line with neither axis is no preset.
TEST preset_lines(void) {
    Ms6Config c;
    ms6_config_defaults(&c);
    c.travel[MS6_PAN] = 7360;
    c.travel[MS6_TILT] = 1240;
    int n, pos[MS6_AXES];
    bool known[MS6_AXES];
    ASSERT(ms6_parse_preset(&c, "3 1000 200\n", &n, pos, known));
    ASSERT_EQ(3, n);
    ASSERT(known[MS6_PAN] && known[MS6_TILT]);
    ASSERT_EQ(1000, pos[MS6_PAN]);
    ASSERT_EQ(200, pos[MS6_TILT]);
    ASSERT(ms6_parse_preset(&c, "255 -1 1240", &n, pos, known));
    ASSERT_EQ(255, n);
    ASSERT_FALSE(known[MS6_PAN]);
    ASSERT(known[MS6_TILT]);
    ASSERT_FALSE(ms6_parse_preset(&c, "0 1000 200", &n, pos, known));
    ASSERT_FALSE(ms6_parse_preset(&c, "256 1000 200", &n, pos, known));
    ASSERT_FALSE(ms6_parse_preset(&c, "4 -1 -1", &n, pos, known));
    ASSERT_FALSE(ms6_parse_preset(&c, "4 9000 2000", &n, pos, known));
    ASSERT_FALSE(ms6_parse_preset(&c, "x", &n, pos, known));
    PASS();
}

TEST what_the_status_says(void) {
    ASSERT_EQ(MS6_HEALTHY, ms6_probe(0x80, 0x80));
    ASSERT_EQ(MS6_HEALTHY, ms6_probe(0x00, 0x00));
    ASSERT_EQ(MS6_SILENT, ms6_probe(-1, 0x80));
    ASSERT_EQ(MS6_HOT, ms6_probe(0x80, 0xA0));
    ASSERT(ms6_status_running(0x90));
    ASSERT_FALSE(ms6_status_running(0x80));
    ASSERT(strstr(ms6_health_text(MS6_DORMANT), "no 15 MHz reference clock") != NULL);
    PASS();
}

// The filter coil is on this chip, so night mode's switch reaches it, and as
// ptz.head it carries day and night (motion.c, head_carries()).
TEST the_filter_follows_night_mode(void) {
    ASSERT(ACT.ircut_follows_night);
    ASSERT(ACT.has(PTZ_DAY));
    ASSERT(ACT.has(PTZ_NIGHT));
    PASS();
}

// The bound of a calibration covers the seek into the stop at the calibration
// rate and the whole travel back at the top rate, ramps included, each given
// all the time the stepping thread waits for it before it gives up.
TEST the_bound_of_a_calibration(void) {
    Ms6Config c;
    ms6_config_defaults(&c);
    ASSERT_EQ(0, ms6_calibrate_ms(&c, MS6_PAN));   // no travel
    c.travel[MS6_PAN] = 7360;
    c.travel[MS6_TILT] = 1240;
    long in = (long)(ms6_run_us(ms6_calibrate_steps(7360), ms6_calibrate_hz(&c, MS6_PAN)) / 1000);
    long back = (long)(ms6_run_us(7360, c.speed[MS6_PAN]) / 1000);
    long pan = ms6_calibrate_ms(&c, MS6_PAN);
    ASSERT(pan > MS6_STUCK_TIMES * (in + back) + 2 * MS6_STUCK_MS);
    long tilt = ms6_calibrate_ms(&c, MS6_TILT);
    ASSERT(tilt > MS6_STUCK_TIMES * (long)(ms6_run_us(ms6_calibrate_steps(1240), 400) / 1000));
    ASSERT_EQ(2 * MS6_STUCK_MS * 1000LL + MS6_STUCK_TIMES * 199680 +
                  MS6_MOVE_SLACK_MS * 1000LL,
              ms6_move_max_us(199680));
    PASS();
}

SUITE(ms32006_calc_suite) {
    RUN_TEST(period_bytes_are_the_vendor_ones);
    RUN_TEST(arm_and_control_bytes);
    RUN_TEST(verbs_axes_and_direction_bits);
    RUN_TEST(speed_scales_the_top_rate);
    RUN_TEST(the_ramp);
    RUN_TEST(clamp_position_and_calibration_arithmetic);
    RUN_TEST(the_board_settings);
    RUN_TEST(settings_out_of_range_are_the_defaults);
    RUN_TEST(preset_lines);
    RUN_TEST(what_the_status_says);
    RUN_TEST(the_filter_follows_night_mode);
    RUN_TEST(the_bound_of_a_calibration);
}

// ---- the backend on the model ---------------------------------------------

// Behind the short ramp of a fast head: the queue has the least time there.
#define FAST \
    "headPanSpeed=1600\nheadTiltSpeed=1600\nheadPanStartSpeed=600\nheadTiltStartSpeed=600\n" \
    "headRampSteps=300\nheadPanCalibrateSpeed=1600\nheadTiltCalibrateSpeed=1600\n"
#define TRAVEL "headPanTravel=7360\nheadTiltTravel=1240\n" FAST

static void write_file(const char *path, const char *text) {
    if (!text) {
        unlink(path);
        return;
    }
    FILE *f = fopen(path, "w");
    if (f) {
        fputs(text, f);
        fclose(f);
    }
}

static bool read_pos(int *pan, int *tilt) {
    FILE *f = fopen(MS6_POS_PATH, "r");
    if (!f) {
        return false;
    }
    bool ok = fscanf(f, "%d %d", pan, tilt) == 2;
    fclose(f);
    return ok;
}

// A fresh chip and a fresh core, with `board` as the board file (NULL: none)
// and `saved` as the position the last run left (NULL: none).
static bool read_text(const char *path, char *buf, size_t cap) {
    FILE *f = fopen(path, "r");
    if (!f) {
        return false;
    }
    size_t n = fread(buf, 1, cap - 1, f);
    buf[n] = 0;
    fclose(f);
    return true;
}

// The position and preset files are written by the stepping thread after the
// head has stopped, through a temporary file, an fsync and a rename, so they
// can land after wait_idle() has seen the clock settle (on CI's disks the
// fsync alone outlasts it). Poll for the expected content instead of reading
// once. ANY matches whatever the axis holds.
#define ANY INT_MIN
static bool wait_pos(int want_pan, int want_tilt) {
    int pan = 0, tilt = 0;
    for (int i = 0; i < 4000; i++) {
        if (read_pos(&pan, &tilt) && (want_pan == ANY || pan == want_pan) &&
            (want_tilt == ANY || tilt == want_tilt)) {
            return true;
        }
        usleep(1000);
    }
    fprintf(stderr, "position file never became %d %d\n", want_pan, want_tilt);
    return false;
}

static bool wait_text(const char *path, const char *want) {
    char text[256] = "";
    for (int i = 0; i < 4000; i++) {
        if (read_text(path, text, sizeof text) && !strcmp(text, want)) {
            return true;
        }
        usleep(1000);
    }
    fprintf(stderr, "%s holds \"%s\", wanted \"%s\"\n", path, text, want);
    return false;
}

// The backend's test points (MS6_TEST_HOOKS): what runs once a calibration
// has written the position file, whether close() has reached its join, and
// whether the stepping thread waits for work with none given it since (or
// there is no thread).
static void (*on_saved)(void);
static volatile int at_join;
static volatile int t_waiting = 1;
void ms6_test_waiting(bool waiting) { t_waiting = waiting; }
void ms6_test_saved(void) {
    void (*fn)(void) = on_saved;
    if (fn) {
        fn();
    }
}
void ms6_test_joining(void) { at_join = 1; }

// Poll `cond` for up to four seconds of real time, for what another thread
// does with the model's clock standing still.
#define WAIT_FOR(cond)                                     \
    do {                                                   \
        for (int i_ = 0; i_ < 4000 && !(cond); i_++) {     \
            usleep(1000);                                  \
        }                                                  \
    } while (0)

// The model runs a seek in milliseconds, so a test that must act while the
// stepping thread is at a given point holds it there in a clock hook
// (fake_at_ms) until the test sets held_in_hook to 2.
static volatile int held_in_hook;
static void hold_here(void) {
    held_in_hook = 1;
    while (held_in_hook == 1) {
        usleep(200);
    }
}

static void setup(const char *board, const char *saved) {
    ACT.close();
    on_saved = NULL;
    at_join = 0;
    t_waiting = 1;
    fake_reset();
    ms32006_set_io(&fake_io);
    pthread_mutex_lock(&t_mu);
    rep_n = 0;
    logbuf[0] = 0;
    pthread_mutex_unlock(&t_mu);
    cfg_lines(board);
    write_file(MS6_POS_PATH, saved);
    write_file(MS6_PRESET_PATH, NULL);
}

// Until the stepping thread waits for work with none given it since, which is
// after everything a move or a calibration does at its end: the position file
// written, the stop reported, the calibration over. The model's clock
// standing still does not show it: on a loaded machine the thread can go
// unscheduled for longer than any stillness a test could wait out.
static void wait_idle(void) {
    for (int i = 0; i < 40000 && !t_waiting; i++) {
        usleep(500);
    }
}

static bool open_idle(void) {
    bool ok = ACT.open();
    wait_idle();
    return ok;
}

static void do_stop(void) { ACT.emit(PTZ_STOP, 0); }
static void do_night(void) { ACT.emit(PTZ_NIGHT, 0); }
static void heat(void) { fake_heat(true); }

// The writes from `from` on must be exactly `want` (pairs of register, value).
static int writes_match(int from, const unsigned char (*want)[2], int n) {
    if (fake_writes() - from < n) {
        return -2;
    }
    for (int i = 0; i < n; i++) {
        FakeWrite w = fake_write_at(from + i);
        if (w.reg != want[i][0] || w.val != want[i][1]) {
            return i;
        }
    }
    return -1;
}

// Whether `axis` was switched off last: its last arm write a 0, a GO of its
// own after that, and its outputs off in the model.
static bool released(int axis) {
    int last_arm = -1;
    for (int i = 0; i < fake_writes(); i++) {
        if (fake_write_at(i).reg == MS6_REG_ARM(axis)) {
            last_arm = i;
        }
    }
    if (last_arm < 0 || fake_write_at(last_arm).val != 0) {
        return false;
    }
    bool go = false;
    for (int i = last_arm + 1; i < fake_writes() && !go; i++) {
        FakeWrite w = fake_write_at(i);
        go = w.reg == MS6_REG_CTRL && (w.val & MS6_GO(axis));
    }
    return go && !fake_holding(axis) && fake_reg(MS6_REG_ARM(axis)) == 0;
}

// How many times the arm register of `axis` was written 0 from write `from` on.
static int arm_clears(int axis, int from) {
    int n = 0;
    for (int i = from; i < fake_writes(); i++) {
        FakeWrite w = fake_write_at(i);
        n += w.reg == MS6_REG_ARM(axis) && w.val == 0;
    }
    return n;
}

TEST open_issues_the_vendor_start_up(void) {
    setup(TRAVEL "headPanSpeed=600\nheadTiltSpeed=600\n", NULL);
    ASSERT(open_idle());
    ASSERT_STR_EQ("/dev/i2c-2", fake_device());
    ASSERT_EQ(0x10, fake_address());
    // The start-up, then both motors switched off.
    static const unsigned char want[][2] = {
        {0x00, 0x00}, {0x00, 0x01}, {0x00, 0x81}, {0x01, 0xC3}, {0x02, 0x80},
        {0x02, 0x80}, {0x05, 0xC3}, {0x06, 0x80}, {0x06, 0x80}, {0x00, 0x81},
        {0x03, 0x00}, {0x04, 0x00}, {0x09, 0x80}, {0x07, 0x00}, {0x08, 0x00}, {0x09, 0x40},
    };
    ASSERT_EQ(-1, writes_match(0, want, 16));
    ASSERT(fake_write_at(2).us - fake_write_at(1).us >= MS6_RESET_MS * 1000);
    // Nothing else: no calibration unless the board asks, so no move at open.
    ASSERT_EQ(16, fake_writes());
    ASSERT_EQ(0, fake_runs());
    bool pk, tk;
    double p, t;
    ASSERT_FALSE(ACT.position(&p, &t, &pk, &tk));
    PASS();
}

// A coil bit found set at start is cleared: nothing is left carrying current.
TEST open_clears_a_coil_bit_left_set(void) {
    setup(TRAVEL, NULL);
    fake_poke(MS6_REG_CTRL, MS6_ICR_NIGHT);
    ASSERT(open_idle());
    ASSERT_EQ(0, fake_reg(MS6_REG_CTRL) & MS6_ICR_BITS);
    PASS();
}

// Motor outputs left on by an earlier run are switched off at open.
TEST open_switches_the_motors_off(void) {
    setup(TRAVEL, NULL);
    fake_energise(MS6_PAN);
    fake_energise(MS6_TILT);
    ASSERT(open_idle());
    ASSERT(released(MS6_PAN));
    ASSERT(released(MS6_TILT));
    PASS();
}

// 48 steps left at 600 with no ramp: the zero-count move first, then two
// segments of 24 in the order and with the bytes of the stock firmware's
// trace, the second queued while the first runs. At the end the count is
// cleared and the motor switched off.
TEST a_move_writes_the_vendor_sequence(void) {
    setup(TRAVEL "headPanSpeed=600\nheadRampSteps=0\n", "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_forget();
    ASSERT(ACT.move_steps(PTZ_LEFT, 48, 0));
    wait_idle();
    static const unsigned char want[][2] = {
        {0x03, 0x00}, {0x04, 0xC0}, {0x00, 0x81}, {0x09, 0x80},
        {0x01, 0xC3}, {0x02, 0x80}, {0x03, 0x18}, {0x04, 0xC0}, {0x00, 0x81}, {0x09, 0x80},
        {0x01, 0xC3}, {0x02, 0x80}, {0x03, 0x18}, {0x04, 0xC0}, {0x00, 0x81}, {0x09, 0x80},
        {0x03, 0x00}, {0x04, 0x00}, {0x09, 0x80},
    };
    ASSERT_EQ(-1, writes_match(0, want, 19));
    ASSERT_EQ(19, fake_writes());
    ASSERT(released(MS6_PAN));
    ASSERT_EQ(2, fake_runs());
    ASSERT_EQ(3632, fake_head(MS6_PAN));
    ASSERT(wait_pos(3632, 620));
    // The start was told from where the chip was seen running, then the stop.
    ASSERT_EQ(2, reports());
    ASSERT_EQ(1, rep[0].moving);
    ASSERT_EQ(MS6_PAN, rep[0].axis);
    ASSERT_EQ(0, rep[1].moving);
    PASS();
}

// Tilt fires with its own GO bit, and every GO write keeps the coil bits as
// they were read, the one that switches the motor off included.
TEST go_keeps_the_coil_bits(void) {
    setup(TRAVEL "headRampSteps=0\n", "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_poke(MS6_REG_CTRL, MS6_ICR_NIGHT);
    fake_forget();
    ASSERT(ACT.move_steps(PTZ_UP, 60, 0));   // one segment at 1600
    wait_idle();
    int gos = 0;
    for (int i = 0; i < fake_writes(); i++) {
        FakeWrite w = fake_write_at(i);
        if (w.reg == MS6_REG_CTRL) {
            ASSERT_EQ(MS6_ICR_NIGHT, w.val & MS6_ICR_BITS);
            ASSERT_EQ(MS6_GO(MS6_TILT), w.val & 0xC0);
            gos++;
        }
    }
    ASSERT_EQ(3, gos);
    ASSERT(released(MS6_TILT));
    ASSERT_EQ(MS6_ICR_NIGHT, fake_reg(MS6_REG_CTRL) & MS6_ICR_BITS);
    ASSERT_EQ(680, fake_head(MS6_TILT));
    PASS();
}

// Tilt up from rest starts slow, climbs, and slows before the end, one
// segment on the heels of the other. The model's motor stalls from rest above
// 700 and on a jump of more than 175 steps per second; it never does.
TEST tilt_up_ramps_from_a_slow_start(void) {
    setup("headPanTravel=7360\nheadTiltTravel=3000\n" FAST, "3680 0\n");
    fake_place(3680, 0);
    fake_stall_above(MS6_TILT, 700);
    ASSERT(open_idle());
    fake_forget();
    ASSERT(ACT.move_steps(PTZ_UP, 2000, 0));
    wait_idle();
    int top = 0;
    for (int i = 0; i < fake_runs(); i++) {
        FakeRun r = fake_run_at(i);
        ASSERT_EQ(MS6_TILT, r.axis);
        ASSERT_EQ(1, r.dir_bit);
        ASSERT_FALSE(r.stalled);
        ASSERT(i == 0 || r.start_us == fake_run_at(i - 1).end_us);
        top = fake_run_hz(r) > top ? fake_run_hz(r) : top;
    }
    ASSERT(top >= 1600);
    ASSERT(fake_run_hz(fake_run_at(fake_runs() - 1)) < 700);
    ASSERT_EQ(2000, fake_head(MS6_TILT));
    ASSERT_FALSE(fake_go_while_full());
    ASSERT_FALSE(logged("ran out of steps"));
    PASS();
}

// A stop at full speed brakes the head down the ramp, and the position is what
// the head really did.
TEST a_stop_brakes(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_forget();
    long long t0 = fake_now_ms();
    fake_at_ms(t0 + 1000, do_stop);
    ASSERT(ACT.emit(PTZ_RIGHT, 0));
    wait_idle();
    FakeRun last = fake_run_at(fake_runs() - 1);
    ASSERT(fake_run_hz(last) < 700);
    // Two segments may be on the chip, and 300 steps at 1100 on average follow.
    ASSERT(last.end_us <= (t0 + 1000 + 2 * MS6_SEGMENT_MS + 300) * 1000);
    ASSERT(fake_head(MS6_PAN) > 3680 + 1000);
    ASSERT(wait_pos(fake_head(MS6_PAN), ANY));
    ASSERT_EQ(0, rep[reports() - 1].moving);
    PASS();
}

// A counted move asked for while the head turns is counted from the position
// it reports then, whether it is too short to brake in or the other way.
static double pos_at_ask;
static long long asked_ms;
static enum PtzVerb ask_verb;
static int ask_speed;
static long turn_at_ask;
static void ask_for_40(void) {
    double t;
    bool pk, tk;
    ACT.position(&pos_at_ask, &t, &pk, &tk);
    asked_ms = fake_now_ms();
    turn_at_ask = ACT.turn_ms(ask_verb);
    ACT.move_steps(ask_verb, 40, ask_speed);
}

// With no rates set, a stop is over soon enough to aim by hand.
TEST a_stop_is_short_by_default(void) {
    setup("headPanTravel=7360\nheadTiltTravel=1240\n", "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    long long t0 = fake_now_ms();
    fake_at_ms(t0 + 3000, do_stop);
    ASSERT(ACT.emit(PTZ_RIGHT, 0));
    wait_idle();
    ASSERT(fake_run_at(fake_runs() - 1).end_us <= (t0 + 3000 + 250) * 1000);
    PASS();
}

TEST a_count_while_turning_starts_from_the_position(void) {
    // The last two brake for longer than the 40 steps take.
    for (int i = 0; i < 6; i++) {
        setup(i < 4 ? TRAVEL : "headPanTravel=7360\nheadTiltTravel=1240\n" "headRampSteps=600\n", "3680 620\n");
        fake_place(3680, 620);
        ASSERT(open_idle());
        ASSERT_EQ(0, ACT.turn_ms(PTZ_RIGHT));
        ask_speed = i < 2 || i > 3 ? 0 : 6;
        ask_verb = i % 2 ? PTZ_LEFT : PTZ_RIGHT;
        fake_at_ms(fake_now_ms() + 1000, ask_for_40);
        ASSERT(ACT.emit(PTZ_RIGHT, 0));
        wait_idle();
        int from = (int)((pos_at_ask + 1.0) * 7360 / 2 + 0.5);
        ASSERT(from > (i < 4 ? 4680 : 4000));
        // Inside motion.c's deadline for 40 steps, at the slowest rate as well.
        long due = 40 * ACT.step_ms(ask_verb, ask_speed) * 3 / 2 + 1000 + turn_at_ask;
        ASSERT(fake_run_at(fake_runs() - 1).end_us / 1000 - asked_ms < due);
        ASSERT_EQ(from + (i % 2 ? -40 : 40), fake_head(MS6_PAN));
        ASSERT(wait_pos(fake_head(MS6_PAN), 620));
    }
    PASS();
}

static void stall_200(void) { fake_advance_ms(200); }

// A motor stopped from speed may have lost steps. The head finds its stops again
// where it may do that by itself, and otherwise waits for an operator.
TEST a_late_thread_costs_the_position(void) {
    for (int i = 0; i < 2; i++) {
        setup(i ? TRAVEL "headCalibrate=true\n" : TRAVEL, "3680 620\n");
        fake_place(3680, 620);
        fake_stops(7360, 1240);
        ASSERT(open_idle());
        fake_at_ms(fake_now_ms() + 700, stall_200);
        ASSERT(ACT.move_steps(PTZ_RIGHT, 1500, 0));
        wait_idle();
        ASSERT(logged("ran out of steps"));
        ASSERT_EQ(i == 1, logged("calibrated, at"));
        ASSERT_EQ(i == 1, ACT.admits(PTZ_RIGHT));
        ASSERT(ACT.admits(PTZ_UP));
        ASSERT_EQ(5180, fake_head(MS6_PAN));
        ASSERT(wait_pos(i ? 5180 : -1, 620));
    }
    PASS();
}

// The same with a held move on a head that does not calibrate by itself. The
// move has no count of its own, so the position it started from keeps it off
// the stop until it is stopped, and is withdrawn then. The model has no stops
// here, so a move that ran past the travel shows.
TEST a_late_thread_keeps_the_limit_of_a_held_move(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    long long t0 = fake_now_ms();
    fake_at_ms(t0 + 700, stall_200);
    fake_at_ms(t0 + 6000, do_stop);
    ASSERT(ACT.emit(PTZ_RIGHT, 0));
    wait_idle();
    ASSERT(logged("ran out of steps"));
    ASSERT(logged("stays still after this move"));
    ASSERT_EQ(7360, fake_head(MS6_PAN));
    ASSERT_FALSE(ACT.admits(PTZ_RIGHT));
    ASSERT(wait_pos(-1, 620));
    double p, t;
    bool pk, tk;
    ACT.position(&p, &t, &pk, &tk);
    ASSERT_FALSE(pk);
    PASS();
}

// The chip gets too hot in the middle of a move: the head has not gone where
// the count says, so the axis is refused until the chip has cooled down and
// the head was calibrated.
TEST too_hot_ends_the_move_and_the_position(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    fake_stops(7360, 1240);
    ASSERT(open_idle());
    fake_at_ms(fake_now_ms() + 500, heat);
    ASSERT(ACT.move_steps(PTZ_RIGHT, 2000, 0));
    wait_idle();
    ASSERT(logged("over temperature"));
    ASSERT(released(MS6_PAN));
    double p, t;
    bool pk, tk;
    ACT.position(&p, &t, &pk, &tk);
    ASSERT_FALSE(pk);
    ASSERT(tk);
    fake_advance_ms(20000);
    ASSERT_FALSE(ACT.calibrate());   // looks at the chip again: still hot
    wait_idle();
    ASSERT_FALSE(ACT.admits(PTZ_UP));
    fake_heat(false);
    fake_advance_ms(20000);
    ASSERT_FALSE(ACT.calibrate());
    wait_idle();
    ASSERT(ACT.admits(PTZ_UP));
    ASSERT_FALSE(ACT.admits(PTZ_RIGHT));
    ASSERT(ACT.calibrate());
    wait_idle();
    ASSERT_EQ(3680, fake_head(MS6_PAN));
    ASSERT(ACT.admits(PTZ_RIGHT));
    PASS();
}

// The stepping thread comes 45 ms late at some point of a move, whichever:
// the motor stops from speed, and it is not started again at speed. One
// transfer, the GO itself, is all that can still come too late.
static void stall_45(void) { fake_advance_ms(45); }

TEST a_late_thread_restarts_from_the_ramp(void) {
    int stalled = 0;
    for (int at = 0; at < 1500; at += 5) {
        setup(TRAVEL, "3680 620\n");
        fake_place(3680, 620);
        fake_stall_above(MS6_PAN, 700);
        ASSERT(open_idle());
        fake_at_ms(fake_now_ms() + at, stall_45);
        ASSERT(ACT.move_steps(PTZ_RIGHT, 1500, 0));
        wait_idle();
        ASSERT_FALSE(logged("no 15 MHz"));
        bool s = false;
        for (int i = 0; i < fake_runs(); i++) {
            s = s || fake_run_at(i).stalled;
        }
        stalled += s;
        ASSERT(s || fake_head(MS6_PAN) == 5180);
    }
    ASSERT(stalled <= 6);
    PASS();
}

// Speed 20 of 63 runs the motor at about a third of the top rate, and below
// the ramp's start rate there is no ramp.
TEST speed_scales_the_step_rate(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_forget();
    fake_at_ms(fake_now_ms() + 800, do_stop);
    ASSERT(ACT.emit(PTZ_RIGHT, 20));
    wait_idle();
    ASSERT(fake_runs() >= 3);
    for (int i = 0; i < fake_runs(); i++) {
        ASSERT_EQ(ms6_period(507), fake_run_at(i).period);
    }
    PASS();
}

// A counted move is exact and ends well inside the deadline motion.c gives it
// from step_ms (steps x step_ms x 1.5 + 1 s).
TEST a_counted_move_is_exact_and_inside_its_deadline(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_forget();
    long per = ACT.step_ms(PTZ_RIGHT, 0);
    ASSERT_EQ(2, per);
    long long t0 = fake_now_us();
    ASSERT(ACT.move_steps(PTZ_RIGHT, 1000, 0));
    wait_idle();
    ASSERT_EQ(4680, fake_head(MS6_PAN));
    long long took_ms = (fake_run_at(fake_runs() - 1).end_us - t0) / 1000;
    ASSERT(took_ms < 1000 * per * 3 / 2 + 1000);
    ASSERT(took_ms > 1000 * 1000 / 1600);
    PASS();
}

// The model time from the first step of the runs logged to the last.
static long long runs_ms(void) {
    long long from = LLONG_MAX, to = 0;
    for (int i = 0; i < fake_runs(); i++) {
        FakeRun r = fake_run_at(i);
        from = r.start_us < from ? r.start_us : from;
        to = r.end_us > to ? r.end_us : to;
    }
    return (to - from) / 1000;
}

// A count on the other axis joins the one that runs, whether it comes at once
// or later. The move is over when both are, and only then reported still.
static void up_200(void) { ACT.move_steps(PTZ_UP, 200, 0); }

TEST counts_on_both_axes_run_together(void) {
    for (int late = 0; late < 2; late++) {
        setup(TRAVEL, "3680 620\n");
        fake_place(3680, 620);
        ASSERT(open_idle());
        fake_forget();
        if (late) {
            fake_at_ms(fake_now_ms() + 300, up_200);
        }
        ASSERT(ACT.move_steps(PTZ_RIGHT, 1000, 0));
        if (!late) {
            up_200();
        }
        wait_idle();
        ASSERT_EQ(4680, fake_head(MS6_PAN));
        ASSERT_EQ(820, fake_head(MS6_TILT));
        ASSERT(runs_ms() < 850);   // pan alone takes 800 ms
        ASSERT(released(MS6_PAN) && released(MS6_TILT));
        ASSERT_EQ(2, reports());
        ASSERT(rep[1].moving == 0 && rep[1].axis == -1);
        ASSERT_FALSE(fake_go_while_full());
        ASSERT(wait_pos(4680, 820));
    }
    PASS();
}

static volatile int limit_holding[MS6_AXES];
static void look_at_limit(void) {
    limit_holding[MS6_PAN] = fake_holding(MS6_PAN);
    limit_holding[MS6_TILT] = fake_holding(MS6_TILT);
}

// A diagonal turns both axes, by the same count or until stopped. One that
// meets its limit is switched off while the other goes on.
TEST diagonals(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    ASSERT(ACT.move_steps(PTZ_DOWNLEFT, 300, 0));
    wait_idle();
    ASSERT_EQ(3380, fake_head(MS6_PAN));
    ASSERT_EQ(320, fake_head(MS6_TILT));
    fake_at_ms(fake_now_ms() + 1400, look_at_limit);
    fake_at_ms(fake_now_ms() + 1500, do_stop);
    ASSERT(ACT.emit(PTZ_UPRIGHT, 0));
    wait_idle();
    ASSERT_EQ(1240, fake_head(MS6_TILT));
    ASSERT(limit_holding[MS6_PAN]);
    ASSERT_FALSE(limit_holding[MS6_TILT]);
    ASSERT(fake_head(MS6_PAN) > 3380 + 2000);
    ASSERT(wait_pos(fake_head(MS6_PAN), 1240));
    ASSERT(released(MS6_PAN) && released(MS6_TILT));
    PASS();
}

// One axis fails while both turn: the other stops from speed, so neither
// position is kept.
TEST a_fault_on_one_axis_withdraws_both(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_at_ms(fake_now_ms() + 300, heat);
    ASSERT(ACT.move_steps(PTZ_UPLEFT, 600, 0));
    wait_idle();
    double p, t;
    bool pk, tk;
    ACT.position(&p, &t, &pk, &tk);
    ASSERT_FALSE(pk || tk);
    ASSERT(released(MS6_PAN) && released(MS6_TILT));
    PASS();
}

// With a position known, a move is cut short of the stop and the next one
// toward it goes nowhere.
TEST moves_are_clamped_at_the_stops(void) {
    setup(TRAVEL, "100 620\n");
    fake_place(100, 620);
    fake_stops(7360, 1240);
    ASSERT(open_idle());
    ASSERT(ACT.move_steps(PTZ_LEFT, 1000, 0));
    wait_idle();
    ASSERT_EQ(0, fake_head(MS6_PAN));
    double p, t;
    bool pk, tk;
    ASSERT(ACT.position(&p, &t, &pk, &tk));
    ASSERT(pk && tk);
    ASSERT_EQ(-1.0, p);
    ASSERT_EQ(0.0, t);
    fake_forget();
    ACT.emit(PTZ_LEFT, 0);
    wait_idle();
    ASSERT_EQ(0, fake_runs());
    ASSERT(logged("pan at its limit"));
    PASS();
}

// No travel, or nothing saved and no calibration: the head moves where it is told
// and the position is not claimed.
TEST no_position_without_a_reference(void) {
    setup(FAST, "3680 620\n");
    ASSERT(open_idle());
    double p, t;
    bool pk, tk;
    ASSERT_FALSE(ACT.position(&p, &t, &pk, &tk));
    ASSERT(ACT.move_steps(PTZ_LEFT, 500, 0));
    wait_idle();
    ASSERT_EQ(-500, fake_head(MS6_PAN));
    ASSERT_FALSE(ACT.position(&p, &t, &pk, &tk));
    setup(TRAVEL "headRestore=0\n", "3680 620\n");
    ASSERT(open_idle());
    ASSERT_FALSE(ACT.position(&p, &t, &pk, &tk));
    PASS();
}

// The saved file comes back when the head stops, whatever moved: a move on an
// axis the file did not vouch for keeps the other axis, and a move the chip
// never ran keeps both.
TEST the_saved_position_survives_a_move_that_counts_nothing(void) {
    setup(TRAVEL, "-1 620\n");
    ASSERT(open_idle());
    ASSERT(ACT.move_steps(PTZ_LEFT, 100, 0));
    wait_idle();
    ASSERT(wait_pos(-1, 620));
    setup(TRAVEL, "3680 620\n");
    ASSERT(open_idle());
    fake_clock(false);
    ASSERT(ACT.move_steps(PTZ_RIGHT, 100, 0));
    wait_idle();
    ASSERT_EQ(0, fake_runs());
    ASSERT(wait_pos(3680, 620));
    PASS();
}

// calibrate=1 with nothing saved: each axis seeks its stop at 0 once, with one
// bounded run past the travel, then goes to the middle.
TEST calibrating_when_the_board_asks(void) {
    setup(TRAVEL "headCalibrate=1\n", NULL);
    fake_place(5000, 900);
    fake_stops(7360, 1240);
    ASSERT(open_idle());
    ASSERT_EQ(3680, fake_head(MS6_PAN));
    ASSERT_EQ(620, fake_head(MS6_TILT));
    FakeRun first = fake_run_at(0);
    ASSERT_EQ(MS6_PAN, first.axis);
    ASSERT_EQ(1, first.dir_bit);   // left, toward 0
    int toward0[MS6_AXES] = {0, 0};
    for (int i = 0; i < fake_runs(); i++) {
        FakeRun r = fake_run_at(i);
        if ((r.axis == MS6_PAN) == (r.dir_bit == 1)) {
            toward0[r.axis] += r.count;
        }
    }
    ASSERT_EQ(ms6_calibrate_steps(7360), toward0[MS6_PAN]);
    ASSERT_EQ(ms6_calibrate_steps(1240), toward0[MS6_TILT]);
    double p, t;
    bool pk, tk;
    ASSERT(ACT.position(&p, &t, &pk, &tk));
    ASSERT_EQ(0.0, p);
    ASSERT_EQ(0.0, t);
    ASSERT(wait_pos(3680, 620));
    PASS();
}

// A saved position spares the seek, and only the axis it does not vouch for
// is calibrated.
TEST calibrating_only_what_was_not_saved(void) {
    setup(TRAVEL "headCalibrate=1\n", "3680 620\n");
    ASSERT(open_idle());
    ASSERT_EQ(0, fake_runs());
    setup(TRAVEL "headCalibrate=1\n", "-1 300\n");
    fake_place(5000, 300);
    fake_stops(7360, 1240);
    ASSERT(open_idle());
    for (int i = 0; i < fake_runs(); i++) {
        ASSERT_EQ(MS6_PAN, fake_run_at(i).axis);
    }
    ASSERT_EQ(3680, fake_head(MS6_PAN));
    ASSERT(wait_pos(3680, 300));
    PASS();
}

// A preset is where the head was when it was set, kept across a restart; a
// go-to drives each axis back to it, and a cleared one goes nowhere.
TEST presets_set_go_and_clear(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    fake_stops(7360, 1240);
    ASSERT(open_idle());
    ASSERT(ACT.has_presets());
    ASSERT_FALSE(ACT.preset(PTZ_PRESET_GO, 3));   // not set yet
    ASSERT(ACT.preset(PTZ_PRESET_SET, 1));
    wait_idle();   // the stepping thread writes the file
    ASSERT(wait_text(MS6_PRESET_PATH, "1 3680 620\n"));
    ASSERT(ACT.move_steps(PTZ_RIGHT, 1500, 0));
    ASSERT(ACT.move_steps(PTZ_DOWN, 400, 0));
    wait_idle();
    ASSERT(ACT.preset(PTZ_PRESET_SET, 7));
    ASSERT(ACT.preset(PTZ_PRESET_GO, 1));
    wait_idle();
    ASSERT_EQ(3680, fake_head(MS6_PAN));
    ASSERT_EQ(620, fake_head(MS6_TILT));
    ACT.close();
    ASSERT(open_idle());
    ASSERT(ACT.preset(PTZ_PRESET_GO, 7));
    wait_idle();
    ASSERT_EQ(5180, fake_head(MS6_PAN));
    ASSERT_EQ(220, fake_head(MS6_TILT));
    ASSERT(ACT.preset(PTZ_PRESET_CLEAR, 7));
    wait_idle();
    ASSERT(wait_text(MS6_PRESET_PATH, "1 3680 620\n"));
    ASSERT_FALSE(ACT.preset(PTZ_PRESET_GO, 7));
    ASSERT_FALSE(ACT.preset(PTZ_PRESET_GO, 0));
    ASSERT_FALSE(ACT.preset(PTZ_PRESET_SET, 256));
    PASS();
}

// A go-to that arrives while the head turns counts from where it comes to rest.
static void go_to_2(void) { ACT.preset(PTZ_PRESET_GO, 2); }

TEST a_go_to_during_a_move_lands_on_the_preset(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    fake_stops(7360, 1240);
    ASSERT(open_idle());
    ASSERT(ACT.preset(PTZ_PRESET_SET, 2));
    for (int i = 0; i < 2; i++) {
        fake_at_ms(fake_now_ms() + 300, go_to_2);
        ACT.emit(i ? PTZ_UP : PTZ_RIGHT, 0);
        wait_idle();
        ASSERT_EQ(3680, fake_head(MS6_PAN));
        ASSERT_EQ(620, fake_head(MS6_TILT));
    }
    PASS();
}

// Home is preset 1. Until it is stored, calibration and a go-to home take the
// head to the middle of the travel; once stored, to where it was stored.
TEST home_is_the_middle_until_preset_1_is_stored(void) {
    setup(TRAVEL "headCalibrate=1\n", NULL);
    fake_place(5000, 900);
    fake_stops(7360, 1240);
    ASSERT(open_idle());
    ASSERT_EQ(3680, fake_head(MS6_PAN));
    ASSERT_EQ(620, fake_head(MS6_TILT));
    ASSERT(ACT.move_steps(PTZ_RIGHT, 1000, 0));
    wait_idle();
    ASSERT(ACT.preset(PTZ_PRESET_GO, 1));
    wait_idle();
    ASSERT_EQ(3680, fake_head(MS6_PAN));
    ASSERT_EQ(620, fake_head(MS6_TILT));
    ASSERT(ACT.move_steps(PTZ_RIGHT, 500, 0));
    ASSERT(ACT.move_steps(PTZ_DOWN, 300, 0));
    wait_idle();
    ASSERT(ACT.preset(PTZ_PRESET_SET, 1));
    ACT.close();
    write_file(MS6_POS_PATH, NULL);   // nothing saved: the next open calibrates
    fake_place(1000, 100);
    ASSERT(open_idle());
    ASSERT_EQ(4180, fake_head(MS6_PAN));
    ASSERT_EQ(320, fake_head(MS6_TILT));
    ASSERT(ACT.preset(PTZ_PRESET_CLEAR, 1));
    ASSERT(ACT.preset(PTZ_PRESET_GO, 1));
    wait_idle();
    ASSERT_EQ(3680, fake_head(MS6_PAN));
    ASSERT_EQ(620, fake_head(MS6_TILT));
    PASS();
}

// Once an axis has turned calibrate_after_steps and the head has stood still
// for calibrate_after_idle_ms, that axis is calibrated and put back where it
// stood; the other axis is left alone.
TEST calibrating_again_after_enough_travel(void) {
    setup(TRAVEL "headRecalibrateSteps=2000\nheadRecalibrateIdleMs=5000\n", "3680 620\n");
    fake_place(3680, 620);
    fake_stops(7360, 1240);
    ASSERT(open_idle());
    ASSERT(ACT.move_steps(PTZ_RIGHT, 1500, 0));
    ASSERT(ACT.move_steps(PTZ_UP, 300, 0));
    wait_idle();
    ASSERT_FALSE(logged("since its last calibration"));   // 1500 is not enough
    fake_forget();
    ASSERT(ACT.move_steps(PTZ_LEFT, 1000, 0));
    wait_idle();
    ASSERT(logged("pan has turned 2500 steps since its last calibration"));
    ASSERT_EQ(4180, fake_head(MS6_PAN));
    ASSERT_EQ(920, fake_head(MS6_TILT));
    // The seek is the first run after a pause: the head stood still for
    // calibrate_after_idle_ms before it.
    int seek = -1, toward0 = 0;
    for (int i = 1; i < fake_runs() && seek < 0; i++) {
        if (fake_run_at(i).start_us - fake_run_at(i - 1).end_us >= 5000 * 1000LL) {
            seek = i;
        }
    }
    ASSERT(seek > 0);
    for (int i = seek; i < fake_runs(); i++) {
        FakeRun r = fake_run_at(i);
        ASSERT_EQ(MS6_PAN, r.axis);
        toward0 += r.dir_bit == 1 ? r.count : 0;
    }
    ASSERT_EQ(ms6_calibrate_steps(7360), toward0);
    double p, t;
    bool pk, tk;
    ASSERT(ACT.position(&p, &t, &pk, &tk));
    ASSERT(pk && tk);
    PASS();
}

// A stop that arrives while the head recalibrates by itself (the WebUI sends
// one on every button release) lets the seek finish: the axis comes back
// known and takes moves again.
TEST a_stop_during_a_recalibration_lets_it_finish(void) {
    setup(TRAVEL "headRecalibrateSteps=2000\nheadRecalibrateIdleMs=5000\n", "3680 620\n");
    fake_place(3680, 620);
    fake_stops(7360, 1240);
    ASSERT(open_idle());
    fake_at_ms(fake_now_ms() + 9000, do_stop);   // mid-seek
    ASSERT(ACT.move_steps(PTZ_RIGHT, 2100, 0));
    wait_idle();
    ASSERT(logged("calibrating pan"));
    ASSERT(logged("calibrated, at"));
    ASSERT_FALSE(logged("did not finish"));
    ASSERT_EQ(5780, fake_head(MS6_PAN));
    double p, t;
    bool pk, tk;
    ASSERT(ACT.position(&p, &t, &pk, &tk));
    ASSERT(pk);
    ASSERT(ACT.move_steps(PTZ_LEFT, 100, 0));
    wait_idle();
    ASSERT_EQ(5680, fake_head(MS6_PAN));
    PASS();
}

// Night mode switches once; a switch that lands during the start-up
// calibration or a recalibration is kept and pulsed once the seek is over.
TEST day_and_night_during_a_calibration_are_kept(void) {
    setup(TRAVEL "headCalibrate=1\n", NULL);
    fake_place(5000, 900);
    fake_stops(7360, 1240);
    held_in_hook = 0;
    fake_at_ms(1000, hold_here);   // inside the start-up seek, or it may be over first
    ASSERT(ACT.open());
    WAIT_FOR(held_in_hook == 1);
    ASSERT_EQ(1, held_in_hook);
    ASSERT(ACT.admits(PTZ_NIGHT));
    ASSERT_FALSE(ACT.admits(PTZ_LEFT));
    ASSERT(ACT.emit(PTZ_NIGHT, 0));
    held_in_hook = 2;
    wait_idle();
    ASSERT_EQ(1, fake_pulses());
    ASSERT_EQ(MS6_ICR_NIGHT, fake_pulse_at(0).bit);
    ASSERT(fake_pulse_at(0).on_us >= fake_run_at(fake_runs() - 1).end_us);
    ASSERT_FALSE(fake_coil_while_running());

    setup(TRAVEL "headRecalibrateSteps=2000\nheadRecalibrateIdleMs=5000\n", "3680 620\n");
    fake_place(3680, 620);
    fake_stops(7360, 1240);
    ASSERT(open_idle());
    fake_at_ms(fake_now_ms() + 9000, do_night);   // mid-seek
    ASSERT(ACT.move_steps(PTZ_RIGHT, 2100, 0));
    wait_idle();
    ASSERT(logged("calibrated, at"));
    ASSERT_EQ(1, fake_pulses());
    ASSERT_EQ(MS6_ICR_NIGHT, fake_pulse_at(0).bit);
    ASSERT_FALSE(fake_coil_while_running());
    PASS();
}

// A set that finds no counted position refuses and keeps the preset it had.
TEST a_failed_set_keeps_the_old_preset(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    ASSERT(ACT.preset(PTZ_PRESET_SET, 4));
    wait_idle();
    ACT.close();
    write_file(MS6_POS_PATH, NULL);   // reopened with no position
    ASSERT(open_idle());
    ASSERT_FALSE(ACT.preset(PTZ_PRESET_SET, 4));
    wait_idle();
    ASSERT(wait_text(MS6_PRESET_PATH, "4 3680 620\n"));
    PASS();
}

// With no travel there is no position to store, and no presets are offered.
TEST no_presets_without_a_travel(void) {
    setup(FAST, NULL);
    ASSERT(open_idle());
    ASSERT_FALSE(ACT.has_presets());
    ASSERT_FALSE(ACT.preset(PTZ_PRESET_SET, 1));
    PASS();
}

// One coil bit for 300 ms, then both clear; never both, never left set.
TEST day_and_night_pulse_the_coil(void) {
    setup(TRAVEL, NULL);
    ASSERT(open_idle());
    ASSERT(ACT.emit(PTZ_DAY, 0));
    wait_idle();
    ASSERT(ACT.emit(PTZ_NIGHT, 0));
    wait_idle();
    ASSERT_EQ(2, fake_pulses());
    FakePulse d = fake_pulse_at(0), n = fake_pulse_at(1);
    ASSERT_EQ(MS6_ICR_DAY, d.bit);
    ASSERT_EQ(MS6_ICR_NIGHT, n.bit);
    long long dlen = d.off_us - d.on_us, nlen = n.off_us - n.on_us;
    ASSERT(dlen >= MS6_ICR_PULSE_MS * 1000 && dlen < (MS6_ICR_PULSE_MS + 5) * 1000);
    ASSERT(nlen >= MS6_ICR_PULSE_MS * 1000 && nlen < (MS6_ICR_PULSE_MS + 5) * 1000);
    ASSERT(n.on_us >= d.off_us);
    ASSERT_FALSE(fake_coil_both());
    ASSERT_EQ(0, fake_reg(MS6_REG_CTRL) & MS6_ICR_BITS);
    ASSERT_EQ(0, fake_runs());
    ASSERT_EQ(0, reports());   // the filter is not the head moving
    PASS();
}

// A filter verb during a held move brakes it and pulses the coil, with no step taken while a coil bit is set, and the move goes on after it.
TEST a_pulse_waits_for_the_motor(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_forget();
    long long t0 = fake_now_ms();
    fake_at_ms(t0 + 500, do_night);
    fake_at_ms(t0 + 1500, do_stop);
    ASSERT(ACT.emit(PTZ_RIGHT, 0));
    wait_idle();
    ASSERT_EQ(1, fake_pulses());
    FakePulse n = fake_pulse_at(0);
    ASSERT(n.off_us > n.on_us);
    ASSERT(fake_run_at(fake_runs() - 1).start_us >= n.off_us);
    ASSERT_FALSE(fake_coil_while_running());
    ASSERT_FALSE(fake_go_while_full());
    PASS();
}

// Night mode switching during a counted move: the move still runs its whole
// count, as motion.c, which goes on tracking it, expects.
TEST night_mode_leaves_a_counted_move_to_finish(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_forget();
    fake_at_ms(fake_now_ms() + 500, do_night);
    ASSERT(ACT.move_steps(PTZ_RIGHT, 1000, 0));
    wait_idle();
    ASSERT_EQ(1, fake_pulses());
    ASSERT_EQ(4680, fake_head(MS6_PAN));
    ASSERT_FALSE(fake_coil_while_running());
    PASS();
}

// No reference clock at open: the status registers read the same as with one,
// so the backend opens, and the first move it is given finds the clock missing.
TEST no_clock_at_open_is_found_by_the_first_move(void) {
    setup(TRAVEL, NULL);
    fake_clock(false);
    ASSERT(open_idle());
    ASSERT(ACT.emit(PTZ_LEFT, 0));
    wait_idle();
    ASSERT_EQ(0, fake_runs());
    ASSERT_EQ(0, reports());
    ASSERT(logged("no 15 MHz reference clock"));
    ASSERT_FALSE(ACT.admits(PTZ_LEFT));
    ASSERT_FALSE(ACT.emit(PTZ_DAY, 0));
    // Once the clock is there, the next start-up after the back-off lets it move.
    fake_clock(true);
    fake_advance_ms(20000);
    ASSERT_FALSE(ACT.admits(PTZ_LEFT));
    wait_idle();
    ASSERT(ACT.admits(PTZ_LEFT));
    PASS();
}

// The clock lost after open: the chip takes a move and does not run it. No
// motion is reported, the position stands, every verb is refused, and the
// head is driven again only once a new start-up finds the chip running.
TEST no_clock_after_open_is_found_by_the_first_move(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_clock(false);
    ASSERT(ACT.move_steps(PTZ_RIGHT, 500, 0));
    wait_idle();
    ASSERT_EQ(0, fake_runs());
    ASSERT_EQ(0, reports());
    ASSERT(logged("no 15 MHz reference clock"));
    double p, t;
    bool pk, tk;
    ASSERT(ACT.position(&p, &t, &pk, &tk));
    ASSERT(pk);
    ASSERT_EQ(0.0, p);
    ASSERT_FALSE(ACT.admits(PTZ_RIGHT));
    ASSERT_FALSE(ACT.emit(PTZ_RIGHT, 0));
    ASSERT_FALSE(ACT.emit(PTZ_NIGHT, 0));
    ASSERT(ACT.emit(PTZ_STOP, 0));
    wait_idle();
    // Still no clock when it is asked again: the start-up cannot tell, so the
    // next move is taken, does not run, and the verbs are refused again.
    fake_advance_ms(20000);
    ASSERT_FALSE(ACT.admits(PTZ_RIGHT));
    wait_idle();
    ASSERT_FALSE(logged("the chip runs again"));
    ASSERT(ACT.move_steps(PTZ_RIGHT, 500, 0));
    wait_idle();
    ASSERT_EQ(0, fake_runs());
    ASSERT_FALSE(ACT.admits(PTZ_RIGHT));
    // The clock is back: the refusal asks again, and the head moves.
    fake_clock(true);
    fake_advance_ms(20000);
    ASSERT_FALSE(ACT.admits(PTZ_RIGHT));
    wait_idle();
    ASSERT(ACT.admits(PTZ_RIGHT));
    ASSERT(ACT.move_steps(PTZ_RIGHT, 100, 0));
    wait_idle();
    ASSERT_EQ(3780, fake_head(MS6_PAN));
    PASS();
}

// The bus fails in the middle of a move: what the head did is no longer
// known, so the position is withdrawn and moves are refused.
TEST a_bus_failure_withdraws_the_position(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_fail_after(40);
    ASSERT(ACT.move_steps(PTZ_RIGHT, 2000, 0));
    wait_idle();
    double p, t;
    bool pk, tk;
    ACT.position(&p, &t, &pk, &tk);
    ASSERT_FALSE(pk);
    ASSERT(tk);
    ASSERT_FALSE(ACT.admits(PTZ_RIGHT));
    ASSERT(logged("does not answer"));
    if (reports() > 0) {
        ASSERT_EQ(0, rep[reports() - 1].moving);
    }
    PASS();
}

// The clock stops during a move: the chip reads idle at once, and the steps it
// held are counted though they did not run. The move ends as a missing clock,
// and the position is withdrawn.
static void clock_off(void) { fake_clock(false); }
TEST a_clock_lost_during_a_move_withdraws_the_position(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_at_ms(fake_now_ms() + 400, clock_off);
    ASSERT(ACT.move_steps(PTZ_RIGHT, 2000, 0));
    wait_idle();
    ASSERT(logged("The SoC provides that clock"));
    double p, t;
    bool pk, tk;
    ACT.position(&p, &t, &pk, &tk);
    ASSERT_FALSE(pk);
    ASSERT_FALSE(ACT.admits(PTZ_RIGHT));
    PASS();
}

// The bus fails while both motors turn, and comes back a minute later with no
// verb asked meanwhile: both motors are switched off then.
static void bus_down(void) { fake_fail_after(0); }
static void bus_up(void) { fake_fail_after(-1); }
TEST motors_left_on_by_a_bus_failure_go_off_when_it_answers(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    long long t0 = fake_now_ms();
    fake_at_ms(t0 + 400, bus_down);
    fake_at_ms(t0 + 60000, bus_up);
    ASSERT(ACT.emit(PTZ_UPRIGHT, 0));
    wait_idle();
    ASSERT(logged("answers again"));
    ASSERT_FALSE(fake_holding(MS6_PAN));
    ASSERT_FALSE(fake_holding(MS6_TILT));
    PASS();
}

// The chip runs hot and the bus fails just after: the switch-off fails with
// the health already set, and is tried again 10 s apart until the stepping
// thread gives up and waits.
static void heat_then_bus(void) {
    fake_heat(true);
    fake_at_ms(fake_now_ms() + 30, bus_down);
}
TEST a_failed_switch_off_while_hot_is_spaced_out(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_at_ms(fake_now_ms() + 500, heat_then_bus);
    ASSERT(ACT.move_steps(PTZ_RIGHT, 2000, 0));
    wait_idle();
    ASSERT(t_waiting);
    ASSERT(logged("over temperature"));
    PASS();
}

// close() during a held move: the thread brakes, the motor is idle, the coil at rest, the stop reported, the position saved, the device
// closed.
TEST close_while_moving(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    ASSERT(ACT.emit(PTZ_RIGHT, 0));
    for (int i = 0; i < 2000 && fake_runs() == 0; i++) {
        usleep(500);
    }
    ACT.close();
    ASSERT_FALSE(fake_is_open());
    ASSERT_EQ(0, fake_reg(MS6_REG_CTRL) & (MS6_GO(MS6_PAN) | MS6_GO(MS6_TILT) | MS6_ICR_BITS));
    ASSERT(reports() >= 2);
    ASSERT_EQ(0, rep[reports() - 1].moving);
    ASSERT(wait_pos(fake_head(MS6_PAN), ANY));
    ASSERT(fake_head(MS6_PAN) > 3680);
    PASS();
}

// ---- the motors switched off at rest ----------------------------------------

// A counted move of many segments keeps its motor on from the first to the
// last, and switches it off once, at the end.
TEST a_counted_move_switches_its_motor_off_at_the_end(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_forget();
    ASSERT(ACT.move_steps(PTZ_RIGHT, 1000, 0));
    wait_idle();
    ASSERT(fake_runs() > 3);
    ASSERT_EQ(4680, fake_head(MS6_PAN));
    ASSERT_EQ(1, arm_clears(MS6_PAN, 0));
    ASSERT(released(MS6_PAN));
    ASSERT_EQ(0, arm_clears(MS6_TILT, 0));   // the axis that did not move is left alone
    PASS();
}

// A move held until stopped is not switched off between its segments, and is
// once the stop has landed.
static volatile int mid_jog_holding = -1, mid_jog_clears = -1;
static void look_mid_jog(void) {
    mid_jog_holding = fake_holding(MS6_PAN);
    mid_jog_clears = arm_clears(MS6_PAN, 0);
}

TEST a_held_move_keeps_its_motor_on_until_the_stop(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_forget();
    mid_jog_holding = mid_jog_clears = -1;
    long long t0 = fake_now_ms();
    fake_at_ms(t0 + 900, look_mid_jog);
    fake_at_ms(t0 + 1200, do_stop);
    ASSERT(ACT.emit(PTZ_RIGHT, 0));
    wait_idle();
    ASSERT(fake_runs() > 3);
    ASSERT_EQ(1, mid_jog_holding);
    ASSERT_EQ(0, mid_jog_clears);
    ASSERT_EQ(1, arm_clears(MS6_PAN, 0));
    ASSERT(released(MS6_PAN));
    PASS();
}

// A stop in the middle of a counted move switches the motor off where the
// move ends.
TEST a_stopped_count_switches_its_motor_off(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_forget();
    fake_at_ms(fake_now_ms() + 200, do_stop);
    ASSERT(ACT.move_steps(PTZ_UP, 500, 0));
    wait_idle();
    ASSERT(fake_head(MS6_TILT) > 620 && fake_head(MS6_TILT) < 1120);
    ASSERT(released(MS6_TILT));
    PASS();
}

// A go-to moves both axes at once. Each is switched off when its part is done.
TEST a_go_to_switches_each_motor_off(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    fake_stops(7360, 1240);
    ASSERT(open_idle());
    ASSERT(ACT.preset(PTZ_PRESET_SET, 2));
    ASSERT(ACT.move_steps(PTZ_RIGHT, 800, 0));
    wait_idle();
    ASSERT(ACT.move_steps(PTZ_DOWN, 300, 0));
    wait_idle();
    fake_forget();
    ASSERT(ACT.preset(PTZ_PRESET_GO, 2));
    wait_idle();
    ASSERT_EQ(3680, fake_head(MS6_PAN));
    ASSERT_EQ(620, fake_head(MS6_TILT));
    ASSERT_EQ(1, arm_clears(MS6_PAN, 0));
    ASSERT_EQ(1, arm_clears(MS6_TILT, 0));
    ASSERT(released(MS6_PAN));
    ASSERT(released(MS6_TILT));
    // Tilt has less far to go, and does not stand energised until pan is there.
    int tilt_off = -1, last = fake_writes() - 1;
    for (int i = 0; i <= last; i++) {
        FakeWrite w = fake_write_at(i);
        tilt_off = w.reg == MS6_REG_ARM(MS6_TILT) && w.val == 0 ? i : tilt_off;
    }
    ASSERT(fake_write_at(last).us - fake_write_at(tilt_off).us > 200 * 1000);
    PASS();
}

// A calibration leaves both motors off once the head is home.
TEST a_calibration_switches_the_motors_off(void) {
    setup(TRAVEL "headCalibrate=1\n", NULL);
    fake_place(5000, 900);
    fake_stops(7360, 1240);
    ASSERT(open_idle());
    ASSERT_EQ(3680, fake_head(MS6_PAN));
    ASSERT_EQ(620, fake_head(MS6_TILT));
    ASSERT(released(MS6_PAN));
    ASSERT(released(MS6_TILT));
    fake_forget();
    ASSERT(ACT.calibrate());
    wait_idle();
    ASSERT(released(MS6_PAN));
    ASSERT(released(MS6_TILT));
    PASS();
}

// A close switches both motors off after the coil is at rest.
TEST close_switches_the_motors_off(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_forget();
    fake_energise(MS6_TILT);
    ACT.close();
    ASSERT_FALSE(fake_is_open());
    ASSERT(released(MS6_PAN));
    ASSERT(released(MS6_TILT));
    PASS();
}

// A chip that took a move and did not run it is still switched off: it
// answers on the bus.
TEST a_move_that_did_not_run_switches_its_motor_off(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_clock(false);
    fake_forget();
    ASSERT(ACT.move_steps(PTZ_RIGHT, 500, 0));
    wait_idle();
    ASSERT(logged("no 15 MHz reference clock"));
    ASSERT(released(MS6_PAN));
    PASS();
}

// A chip that did not end a count may still be stepping, so nothing is
// written to it to switch the motor off, at rest or at close.
TEST a_stuck_chip_is_left_alone(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_stick(MS6_PAN);
    fake_forget();
    ASSERT(ACT.move_steps(PTZ_RIGHT, 500, 0));
    wait_idle();
    ASSERT(logged("did not end a move"));
    ACT.close();
    ASSERT_EQ(0, arm_clears(MS6_PAN, 0));
    ASSERT(fake_holding(MS6_PAN));
    PASS();
}

static void stick_pan(void) { fake_stick(MS6_PAN); }

// However long the pan ran before, a chip that hangs is noticed within seconds.
TEST a_chip_stuck_late_is_noticed_soon(void) {
    setup("headPanTravel=7360\nheadTiltTravel=1240\n", "100 620\n");
    fake_place(100, 620);
    ASSERT(open_idle());
    long long t0 = fake_now_ms();
    fake_at_ms(t0 + 8000, stick_pan);
    ASSERT(ACT.emit(PTZ_RIGHT, 0));
    wait_idle();
    ASSERT(logged("did not end a move"));
    ASSERT(fake_now_ms() - t0 < 8000 + 4000);
    PASS();
}

// The other motor is still switched off.
TEST a_stuck_axis_leaves_the_other_switched_off(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_stick(MS6_PAN);
    ASSERT(ACT.move_steps(PTZ_UPLEFT, 600, 12));
    wait_idle();
    ASSERT(logged("did not end a move"));
    ASSERT(fake_holding(MS6_PAN));
    ASSERT(released(MS6_TILT));
    PASS();
}

// One transfer fails while the motor is switched off: tried again, and the
// chip is not taken for silent.
TEST a_lost_switch_off_is_tried_again(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_fail_arm_clears(1);
    ASSERT(ACT.move_steps(PTZ_RIGHT, 500, 0));
    wait_idle();
    ASSERT(released(MS6_PAN));
    ASSERT(ACT.admits(PTZ_RIGHT));
    PASS();
}

// A transfer lost on the bus costs nothing.
TEST a_lost_transfer_is_tried_again(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_fail_running(MS6_TRIES - 1);
    ASSERT(ACT.move_steps(PTZ_RIGHT, 500, 0));
    wait_idle();
    ASSERT_FALSE(logged("does not answer"));
    ASSERT_EQ(4180, fake_head(MS6_PAN));
    ASSERT(ACT.admits(PTZ_RIGHT));
    ASSERT(wait_pos(4180, 620));
    PASS();
}

// One read fails while a count runs and the bus works again: the motor is
// switched off only once the count has ended.
TEST a_read_lost_mid_count_waits_for_the_count_to_end(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_fail_running(MS6_TRIES);
    ASSERT(ACT.move_steps(PTZ_RIGHT, 500, 0));
    wait_idle();
    ASSERT(logged("does not answer"));
    ASSERT_FALSE(fake_off_while_running());
    ASSERT_FALSE(fake_go_while_full());
    ASSERT(released(MS6_PAN));
    PASS();
}

// The first axis of a go-to to arrive cannot be switched off: the other one's
// count is dropped, so the chip answering again starts nothing, and that axis,
// cut off while turning, waits for a calibration.
TEST a_failed_switch_off_ends_the_go_to(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    fake_stops(7360, 1240);
    ASSERT(open_idle());
    ASSERT(ACT.preset(PTZ_PRESET_SET, 2));
    ASSERT(ACT.move_steps(PTZ_RIGHT, 800, 0));
    wait_idle();
    ASSERT(ACT.move_steps(PTZ_DOWN, 300, 0));
    wait_idle();
    fake_fail_arm_clears(MS6_TRIES);
    ASSERT(ACT.preset(PTZ_PRESET_GO, 2));
    wait_idle();
    ASSERT(logged("stopped answering while the"));
    ASSERT(fake_head(MS6_PAN) != 3680 || fake_head(MS6_TILT) != 620);
    int runs = fake_runs();
    fake_advance_ms(20000);
    ASSERT_FALSE(ACT.admits(PTZ_RIGHT));
    wait_idle();
    ASSERT(ACT.admits(PTZ_UP));
    ASSERT_FALSE(ACT.admits(PTZ_RIGHT));
    ASSERT_EQ(runs, fake_runs());
    PASS();
}

// A start-up that cannot switch pan off still switches tilt off and clears
// the coil before it gives up, and the next attempt switches pan off.
TEST a_failed_start_up_switches_off_what_it_can(void) {
    setup(TRAVEL, NULL);
    fake_poke(MS6_REG_CTRL, MS6_ICR_NIGHT);
    fake_energise(MS6_TILT);
    fake_fail_arm_clears(MS6_TRIES);
    ASSERT_FALSE(ACT.open());
    ASSERT(released(MS6_TILT));
    ASSERT_EQ(0, fake_reg(MS6_REG_CTRL) & MS6_ICR_BITS);
    fake_advance_ms(20000);   // past the wait between two attempts
    ASSERT(open_idle());
    ASSERT(released(MS6_PAN));
    PASS();
}

// What the head carries: pan, tilt, the diagonals, stop and the filter; no
// zoom or focus.
TEST what_the_head_carries(void) {
    ASSERT(ACT.has(PTZ_LEFT) && ACT.has(PTZ_RIGHT) && ACT.has(PTZ_UP) && ACT.has(PTZ_DOWN));
    ASSERT(ACT.has(PTZ_STOP) && ACT.has(PTZ_DAY) && ACT.has(PTZ_NIGHT));
    ASSERT(ACT.has(PTZ_UPLEFT) && ACT.has(PTZ_DOWNRIGHT));
    ASSERT_FALSE(ACT.has(PTZ_TELE));
    ASSERT_FALSE(ACT.has(PTZ_NEAR));
    ASSERT(ACT.honours_speed);
    ASSERT(ACT.reports_motion);
    ASSERT(ACT.frame_steps == NULL);
    ASSERT(ACT.preset != NULL && ACT.has_presets != NULL);
    ASSERT_EQ(-1, ACT.fd());
    PASS();
}

// ---- calibration an operator asks for ----------------------------------------

// The steps each axis ran toward its stop at 0, from run `from` on.
static void steps_toward_0(int from, int out[MS6_AXES]) {
    out[MS6_PAN] = out[MS6_TILT] = 0;
    for (int i = from; i < fake_runs(); i++) {
        FakeRun r = fake_run_at(i);
        if ((r.axis == MS6_PAN) == (r.dir_bit == 1)) {
            out[r.axis] += r.count;
        }
    }
}

static bool cal_again;   // what a second request answered, mid-seek
static void ask_again(void) { cal_again = ACT.calibrate(); }

// What the head said of itself and the verbs it was given, mid-seek.
static struct {
    bool admits_left, emit_left, steps_right, go_1, set_2, pos, admits_night, night;
    bool pan_known, tilt_known, calibrating, clear_1;
} mid;
static void look_mid_seek(void) {
    double p, t;
    mid.admits_left = ACT.admits(PTZ_LEFT);
    mid.emit_left = ACT.emit(PTZ_LEFT, 0);
    mid.steps_right = ACT.move_steps(PTZ_RIGHT, 100, 0);
    mid.go_1 = ACT.preset(PTZ_PRESET_GO, 1);
    mid.set_2 = ACT.preset(PTZ_PRESET_SET, 2);
    mid.pos = ACT.position(&p, &t, &mid.pan_known, &mid.tilt_known);
    mid.admits_night = ACT.admits(PTZ_NIGHT);
    mid.night = ACT.emit(PTZ_NIGHT, 0);
    mid.calibrating = ACT.calibrating();
    mid.clear_1 = ACT.preset(PTZ_PRESET_CLEAR, MS6_HOME_PRESET);
}

static void setup_head_at(int pan, int tilt) {
    char saved[32];
    snprintf(saved, sizeof saved, "%d %d\n", pan, tilt);
    setup(TRAVEL, saved);
    fake_place(pan, tilt);
    fake_stops(7360, 1240);
}

// Asked for, both axes seek their stop once, at the same time, and the head ends in the middle
// of the travel while preset 1 is not stored, and at preset 1 once it is. The
// board's calibrate key is off: an operator asking is what starts it.
TEST an_operator_calibration_ends_at_home(void) {
    setup_head_at(5000, 900);
    ASSERT(open_idle());
    ASSERT(ACT.can_calibrate());
    ASSERT_FALSE(ACT.calibrating());
    int from = fake_runs();
    ASSERT(ACT.calibrate());   // while it runs: other_verbs_wait_for_a_calibration
    wait_idle();
    ASSERT_FALSE(ACT.calibrating());
    ASSERT(logged("calibrating pan tilt"));
    int toward0[MS6_AXES];
    steps_toward_0(from, toward0);
    ASSERT_EQ(ms6_calibrate_steps(7360), toward0[MS6_PAN]);
    ASSERT_EQ(ms6_calibrate_steps(1240), toward0[MS6_TILT]);
    // Pan sets how long it takes: 8288 steps and back 3680, at 1600.
    ASSERT(fake_run_at(fake_runs() - 1).end_us - fake_run_at(from).start_us < 8500 * 1000);
    // Each motor is switched off at open, at its stop and at home.
    ASSERT_EQ(3, arm_clears(MS6_PAN, 0));
    ASSERT_EQ(3, arm_clears(MS6_TILT, 0));
    ASSERT_FALSE(fake_go_while_full());
    ASSERT_FALSE(logged("ran out of steps"));
    ASSERT_EQ(3680, fake_head(MS6_PAN));
    ASSERT_EQ(620, fake_head(MS6_TILT));
    ASSERT(wait_pos(3680, 620));

    ASSERT(ACT.move_steps(PTZ_RIGHT, 1000, 0));
    ASSERT(ACT.move_steps(PTZ_DOWN, 200, 0));
    wait_idle();
    ASSERT(ACT.preset(PTZ_PRESET_SET, MS6_HOME_PRESET));
    ASSERT(ACT.move_steps(PTZ_LEFT, 3000, 0));
    wait_idle();
    ASSERT(ACT.calibrate());
    wait_idle();
    ASSERT_EQ(4680, fake_head(MS6_PAN));
    ASSERT_EQ(420, fake_head(MS6_TILT));
    double p, t;
    bool pk, tk;
    ASSERT(ACT.position(&p, &t, &pk, &tk));
    ASSERT(pk && tk);
    PASS();
}

// A second request while one runs answers that it runs, and starts nothing.
TEST a_second_request_starts_no_second_seek(void) {
    setup_head_at(3680, 620);
    ASSERT(open_idle());
    int from = fake_runs();
    cal_again = false;
    held_in_hook = 0;
    long long t0 = fake_now_ms();
    fake_at_ms(t0 + 100, hold_here);     // the seek has begun
    fake_at_ms(t0 + 4000, ask_again);    // and further into it
    ASSERT(ACT.calibrate());
    // Held, or the model could finish the whole seek before the next line.
    WAIT_FOR(held_in_hook == 1);
    ASSERT_EQ(1, held_in_hook);
    ASSERT(ACT.calibrate());
    held_in_hook = 2;
    wait_idle();
    ASSERT(cal_again);
    ASSERT_EQ(1, logged_times("calibrating pan tilt"));
    int toward0[MS6_AXES];
    steps_toward_0(from, toward0);
    ASSERT_EQ(ms6_calibrate_steps(7360), toward0[MS6_PAN]);
    ASSERT_EQ(ms6_calibrate_steps(1240), toward0[MS6_TILT]);
    PASS();
}

// The WebUI sends a stop on every button release: one during an operator's
// calibration lets it finish.
TEST a_stop_does_not_end_an_operator_calibration(void) {
    setup_head_at(5000, 900);
    ASSERT(open_idle());
    fake_at_ms(fake_now_ms() + 4000, do_stop);   // mid-seek
    ASSERT(ACT.calibrate());
    ASSERT(ACT.emit(PTZ_STOP, 0));   // and as soon as it is asked for
    wait_idle();
    ASSERT(logged("calibrated, at"));
    ASSERT_FALSE(logged("did not finish"));
    ASSERT_EQ(3680, fake_head(MS6_PAN));
    ASSERT_EQ(620, fake_head(MS6_TILT));
    PASS();
}

// While it runs, pan/tilt verbs, counted moves and presets (clearing one
// included: the seek ends at preset 1) are refused and the position is
// withheld; night mode's switch is kept and pulsed after.
TEST other_verbs_wait_for_a_calibration(void) {
    setup_head_at(3680, 620);
    ASSERT(open_idle());
    ASSERT(ACT.preset(PTZ_PRESET_SET, MS6_HOME_PRESET));
    wait_idle();
    // Refused from the request on, before the thread has taken it: the
    // thread is held inside a move while the request arrives.
    held_in_hook = 0;
    fake_at_ms(fake_now_ms() + 100, hold_here);
    ASSERT(ACT.emit(PTZ_RIGHT, 0));
    WAIT_FOR(held_in_hook == 1);
    ASSERT_EQ(1, held_in_hook);
    ASSERT(ACT.calibrate());
    ASSERT_FALSE(ACT.admits(PTZ_LEFT));
    ASSERT_FALSE(ACT.preset(PTZ_PRESET_CLEAR, MS6_HOME_PRESET));
    double p, t;
    bool pk = true, tk = true;
    ASSERT_FALSE(ACT.position(&p, &t, &pk, &tk));
    memset(&mid, 0, sizeof mid);
    fake_at_ms(fake_now_ms() + 4000, look_mid_seek);
    held_in_hook = 2;
    wait_idle();
    ASSERT_FALSE(mid.admits_left);
    ASSERT_FALSE(mid.emit_left);
    ASSERT_FALSE(mid.steps_right);
    ASSERT_FALSE(mid.go_1);
    ASSERT_FALSE(mid.set_2);
    ASSERT_FALSE(mid.clear_1);
    ASSERT(wait_text(MS6_PRESET_PATH, "1 3680 620\n"));   // preset 1 is still there
    ASSERT_FALSE(mid.pos);
    ASSERT_FALSE(mid.pan_known || mid.tilt_known);
    ASSERT(mid.calibrating);
    ASSERT(mid.admits_night);
    ASSERT(mid.night);
    ASSERT_EQ(1, fake_pulses());
    ASSERT(fake_pulse_at(0).on_us >= fake_run_at(fake_runs() - 1).end_us);
    ASSERT_FALSE(fake_coil_while_running());
    ASSERT(ACT.admits(PTZ_LEFT));
    ASSERT(ACT.position(&p, &t, &pk, &tk));
    ASSERT(pk && tk);
    PASS();
}

// A start-up seek that a stop ended leaves both axes lost and refusing moves.
// Asked for, a calibration finds them again without a restart.
TEST a_lost_axis_comes_back(void) {
    setup(TRAVEL "headCalibrate=1\n", NULL);
    fake_place(5000, 900);
    fake_stops(7360, 1240);
    fake_at_ms(500, do_stop);
    ASSERT(open_idle());
    ASSERT(logged("did not finish"));
    ASSERT_FALSE(ACT.admits(PTZ_LEFT));
    ASSERT_FALSE(ACT.admits(PTZ_UP));
    ASSERT(ACT.calibrate());
    wait_idle();
    ASSERT_EQ(3680, fake_head(MS6_PAN));
    ASSERT_EQ(620, fake_head(MS6_TILT));
    ASSERT(ACT.admits(PTZ_LEFT));
    ASSERT(ACT.move_steps(PTZ_LEFT, 100, 0));
    wait_idle();
    ASSERT_EQ(3580, fake_head(MS6_PAN));
    PASS();
}

// Asked for during the start-up seek: that seek is the one asked for, so it
// is not started again, and a stop no longer ends it.
TEST a_request_during_the_start_up_seek_holds_it(void) {
    setup(TRAVEL "headCalibrate=1\n", NULL);
    fake_place(5000, 900);
    fake_stops(7360, 1240);
    held_in_hook = 0;
    fake_at_ms(1000, hold_here);   // inside the start-up seek
    fake_at_ms(5000, do_stop);
    ASSERT(ACT.open());
    WAIT_FOR(held_in_hook == 1);
    ASSERT_EQ(1, held_in_hook);
    ASSERT(ACT.calibrate());
    held_in_hook = 2;
    wait_idle();
    ASSERT(logged("calibrated, at"));
    ASSERT_FALSE(logged("did not finish"));
    int toward0[MS6_AXES];
    steps_toward_0(0, toward0);
    ASSERT_EQ(ms6_calibrate_steps(7360), toward0[MS6_PAN]);
    ASSERT_EQ(ms6_calibrate_steps(1240), toward0[MS6_TILT]);
    PASS();
}

// The seek is one move to the core, on both axes (-1), from its first step to
// the end of the way back, with a bound it ends within. A move it replaces is
// reported still first.
TEST the_seek_is_one_move_with_a_bound(void) {
    setup_head_at(3680, 620);
    ASSERT(open_idle());
    int from = fake_runs();
    ASSERT(ACT.calibrate());
    wait_idle();
    ASSERT_EQ(2, reports());
    ASSERT_EQ(1, rep[0].moving);
    ASSERT_EQ(-1, rep[0].axis);
    ASSERT_EQ(0, rep[1].moving);
    long took = (long)((fake_run_at(fake_runs() - 1).end_us - fake_run_at(from).start_us) / 1000);
    ASSERT(rep[0].upper_ms >= took);
    Ms6Config c;
    ms6_config_defaults(&c);
    c.travel[MS6_PAN] = 7360;
    c.travel[MS6_TILT] = 1240;
    ASSERT(rep[0].upper_ms <= ms6_calibrate_ms(&c, MS6_PAN) + ms6_calibrate_ms(&c, MS6_TILT));

    pthread_mutex_lock(&t_mu);
    rep_n = 0;
    pthread_mutex_unlock(&t_mu);
    cal_again = false;
    fake_at_ms(fake_now_ms() + 1000, ask_again);
    ASSERT(ACT.emit(PTZ_RIGHT, 0));
    wait_idle();
    ASSERT(cal_again);
    ASSERT_EQ(4, reports());
    ASSERT(rep[0].moving == 1 && rep[0].axis == MS6_PAN && rep[0].upper_ms == -1);
    ASSERT(rep[1].moving == 0);
    ASSERT(rep[2].moving == 1 && rep[2].axis == -1 && rep[2].upper_ms > 0);
    ASSERT(rep[3].moving == 0);
    ASSERT_EQ(3680, fake_head(MS6_PAN));
    PASS();
}

// The model runs a seek in milliseconds, so the close is made to land inside
// it: the stepping thread is held in a hook until close() has begun.
static void *close_thread(void *arg) {
    (void)arg;
    ACT.close();
    return NULL;
}

// Closing mid-seek (a restart of majestic, a reload of the plugin) ends it
// once it has braked: the head is still, the stop reported, and
// no position is left behind for the next open to trust.
TEST a_close_mid_seek_ends_cleanly(void) {
    setup_head_at(5000, 900);
    ASSERT(open_idle());
    held_in_hook = 0;
    fake_at_ms(fake_now_ms() + 500, hold_here);
    ASSERT(ACT.calibrate());
    for (int i = 0; i < 10000 && held_in_hook != 1; i++) {
        usleep(200);
    }
    ASSERT_EQ(1, held_in_hook);
    pthread_t closer;
    pthread_create(&closer, NULL, close_thread, NULL);
    WAIT_FOR(at_join);   // close() has stopped the thread's run and waits to join it
    ASSERT(at_join);
    held_in_hook = 2;
    pthread_join(closer, NULL);
    ASSERT(fake_head(MS6_PAN) > 0 && fake_head(MS6_PAN) < 5000);   // mid-seek
    ASSERT_FALSE(fake_is_open());
    ASSERT_EQ(0, fake_reg(MS6_REG_CTRL) & (MS6_GO(MS6_PAN) | MS6_GO(MS6_TILT) | MS6_ICR_BITS));
    ASSERT(reports() >= 2);
    ASSERT_EQ(0, rep[reports() - 1].moving);
    int pan, tilt;
    ASSERT_FALSE(read_pos(&pan, &tilt));
    ASSERT(open_idle());
    double p, t;
    bool pk, tk;
    ASSERT_FALSE(ACT.position(&p, &t, &pk, &tk));
    ASSERT(ACT.calibrate());
    wait_idle();
    ASSERT(ACT.position(&p, &t, &pk, &tk));
    ASSERT(pk && tk);
    PASS();
}

// With no travel there is no stop to seek and nothing to vouch for after.
TEST no_calibration_without_a_travel(void) {
    setup(FAST, NULL);
    ASSERT(open_idle());
    ASSERT_FALSE(ACT.can_calibrate());
    ASSERT_FALSE(ACT.calibrate());
    ASSERT_FALSE(ACT.calibrating());
    wait_idle();
    ASSERT_EQ(0, fake_runs());
    PASS();
}

// A chip that does not run refuses, and is asked again in the background.
TEST a_chip_that_does_not_run_refuses_a_calibration(void) {
    setup_head_at(3680, 620);
    ASSERT(open_idle());
    fake_clock(false);
    ASSERT(ACT.move_steps(PTZ_RIGHT, 500, 0));
    wait_idle();
    ASSERT(logged("no 15 MHz reference clock"));
    ASSERT(ACT.can_calibrate());
    ASSERT_FALSE(ACT.calibrate());
    ASSERT_FALSE(ACT.calibrating());
    wait_idle();
    ASSERT_EQ(0, fake_runs());
    ACT.close();
    ASSERT(ACT.can_calibrate());   // still offered: the board says it can
    ASSERT_FALSE(ACT.calibrate());
    PASS();
}

// The core's view of the calibration seek that ended last: one move on both
// axes, told still before the bound it was given ran out. Returns the index
// of its moving report, or -1.
static int one_seek_inside_its_bound(void) {
    int n = reports();
    if (n < 2 || rep[n - 1].moving != 0 || rep[n - 2].moving != 1 || rep[n - 2].axis != -1) {
        return -1;
    }
    for (int i = 0; i < n - 2; i++) {
        if (rep[i].axis == -1 && rep[i].moving == 1) {
            return -1;   // the seek was told twice
        }
    }
    if (rep[n - 2].upper_ms <= 0 || rep[n - 1].at_ms > rep[n - 2].at_ms + rep[n - 2].upper_ms) {
        return -1;
    }
    return n - 2;
}

// Every count takes three and a half times its count's time, which the
// stepping thread still waits for: the seek runs to its end, and the core is
// told it is over before the bound it was given has run out.
TEST a_slow_seek_stays_inside_its_bound(void) {
    setup_head_at(5000, 900);
    ASSERT(open_idle());
    fake_late(350);
    ASSERT(ACT.calibrate());
    wait_idle();
    ASSERT(logged("calibrated, at"));
    ASSERT_FALSE(logged("did not finish"));
    ASSERT_EQ(3680, fake_head(MS6_PAN));
    ASSERT_EQ(620, fake_head(MS6_TILT));
    ASSERT_EQ(2, reports());
    ASSERT(one_seek_inside_its_bound() == 0);
    PASS();
}

static int toward0_at_ask[MS6_AXES];
static void ask_and_count(void) {
    steps_toward_0(0, toward0_at_ask);
    cal_again = ACT.calibrate();
}

// The start-up seek covers only the axis the saved file did not vouch for and
// a stop would end it. Asked for during it, it covers every axis, ends at
// home, and a stop no longer ends it; it stays one seek with one bound.
TEST a_request_during_a_partial_start_up_seek_covers_every_axis(void) {
    for (int stored = 0; stored < 2; stored++) {
        setup(TRAVEL "headCalibrate=1\n", "5000 -1\n");
        if (stored) {
            write_file(MS6_PRESET_PATH, "1 4000 500\n");
        }
        fake_place(5000, 900);
        fake_stops(7360, 1240);
        cal_again = false;
        fake_at_ms(500, ask_and_count);   // tilt is seeking its stop
        fake_at_ms(1000, do_stop);
        ASSERT(open_idle());
        ASSERT(cal_again);
        ASSERT_EQ(0, toward0_at_ask[MS6_PAN]);   // pan was not part of it then
        ASSERT(toward0_at_ask[MS6_TILT] > 0);
        ASSERT_FALSE(logged("did not finish"));
        int toward0[MS6_AXES];
        steps_toward_0(0, toward0);
        ASSERT_EQ(ms6_calibrate_steps(7360), toward0[MS6_PAN]);
        ASSERT_EQ(ms6_calibrate_steps(1240), toward0[MS6_TILT]);
        ASSERT_EQ(stored ? 4000 : 3680, fake_head(MS6_PAN));
        ASSERT_EQ(stored ? 500 : 620, fake_head(MS6_TILT));
        double p, t;
        bool pk, tk;
        ASSERT(ACT.position(&p, &t, &pk, &tk));
        ASSERT(pk && tk);
        ASSERT(one_seek_inside_its_bound() >= 0);
        ACT.close();
    }
    PASS();
}

// A recalibration covers the axis that is due and goes back to where the head
// stood. Asked for during it, it covers every axis and ends at home instead.
TEST a_request_during_a_recalibration_covers_every_axis(void) {
    for (int stored = 0; stored < 2; stored++) {
        setup(TRAVEL "headRecalibrateSteps=2000\nheadRecalibrateIdleMs=5000\n",
              "3680 620\n");
        if (stored) {
            write_file(MS6_PRESET_PATH, "1 4000 500\n");
        }
        fake_place(3680, 620);
        fake_stops(7360, 1240);
        ASSERT(open_idle());
        cal_again = false;
        int from = fake_runs();
        // Into the recalibration's way back, once pan has met its stop.
        fake_at_ms(fake_now_ms() + 13000, ask_and_count);
        fake_at_ms(fake_now_ms() + 13500, do_stop);
        ASSERT(ACT.move_steps(PTZ_RIGHT, 2100, 0));
        wait_idle();
        ASSERT(cal_again);
        ASSERT(logged("pan has turned 2100 steps"));
        ASSERT(logged("now covers every axis"));
        ASSERT_FALSE(logged("did not finish"));
        ASSERT_EQ(ms6_calibrate_steps(7360), toward0_at_ask[MS6_PAN]);   // pan had met its stop
        ASSERT_EQ(0, toward0_at_ask[MS6_TILT]);
        int toward0[MS6_AXES];
        steps_toward_0(from, toward0);
        // Pan is not sought again: after its stop it only comes back from
        // where the recalibration was taking it.
        ASSERT(toward0[MS6_PAN] - ms6_calibrate_steps(7360) <= 5780 - 3680);
        ASSERT_EQ(ms6_calibrate_steps(1240), toward0[MS6_TILT]);
        ASSERT_EQ(stored ? 4000 : 3680, fake_head(MS6_PAN));
        ASSERT_EQ(stored ? 500 : 620, fake_head(MS6_TILT));
        ASSERT(one_seek_inside_its_bound() >= 0);
        ACT.close();
    }
    PASS();
}

// An operator's request sends pan on from where the recalibration put it back,
// and the head is closed on the way: pan's position is not kept.
TEST a_close_on_the_way_home_keeps_no_position(void) {
    setup(TRAVEL "headRecalibrateSteps=2000\nheadRecalibrateIdleMs=5000\n", "3680 620\n");
    fake_place(3680, 620);
    fake_stops(7360, 1240);
    ASSERT(open_idle());
    held_in_hook = 0;
    fake_at_ms(fake_now_ms() + 13000, ask_and_count);
    ASSERT(ACT.move_steps(PTZ_RIGHT, 2100, 0));
    // Pan is back at 5780 some 16 s in and reaches home 1.5 s later.
    fake_at_ms(fake_now_ms() + 16500, hold_here);
    WAIT_FOR(held_in_hook == 1);
    ASSERT_EQ(1, held_in_hook);
    int head = fake_head(MS6_PAN);
    ASSERT(head > 3680 && head < 5780);
    pthread_t closer;
    pthread_create(&closer, NULL, close_thread, NULL);
    WAIT_FOR(at_join);
    held_in_hook = 2;
    pthread_join(closer, NULL);
    int pan = 0, tilt = 0;
    ASSERT(!read_pos(&pan, &tilt) || pan == -1);
    PASS();
}

// A request that lands after the last step, while the position file is
// written (on the camera's flash that takes a while), is answered and starts
// nothing: the calibration running has done all it was going to. That holds
// for the operator's own and for a recalibration, which keeps its way back.
static bool saved_answer, saved_still_calibrating;
static void ask_while_saving(void) {
    on_saved = NULL;
    saved_still_calibrating = ACT.calibrating();
    saved_answer = ACT.calibrate();
}

TEST a_request_while_the_position_is_written_starts_nothing(void) {
    for (int recal = 0; recal < 2; recal++) {
        if (recal) {
            setup(TRAVEL "headRecalibrateSteps=2000\nheadRecalibrateIdleMs=5000\n",
                  "3680 620\n");
            fake_place(3680, 620);
            fake_stops(7360, 1240);
        } else {
            setup_head_at(5000, 900);
        }
        ASSERT(open_idle());
        saved_answer = saved_still_calibrating = false;
        on_saved = ask_while_saving;
        if (recal) {
            ASSERT(ACT.move_steps(PTZ_RIGHT, 2100, 0));
        } else {
            ASSERT(ACT.calibrate());
        }
        wait_idle();
        ASSERT(saved_still_calibrating);
        ASSERT(saved_answer);
        int runs = fake_runs();
        wait_idle();
        ASSERT_EQ(runs, fake_runs());
        ASSERT_EQ(1, logged_times(recal ? "calibrating pan\n" : "calibrating pan tilt"));
        ASSERT_EQ(1, logged_times("calibrated, at"));
        ASSERT_FALSE(logged("now covers every axis"));
        ASSERT_EQ(recal ? 5780 : 3680, fake_head(MS6_PAN));
        ASSERT_EQ(620, fake_head(MS6_TILT));
        ASSERT(ACT.admits(PTZ_LEFT));
        ACT.close();
    }
    PASS();
}

static void backend_teardown(void *arg) {
    (void)arg;
    ACT.close();
}

SUITE(ms32006_backend_suite) {
    SET_TEARDOWN(backend_teardown, NULL);
    RUN_TEST(open_issues_the_vendor_start_up);
    RUN_TEST(open_clears_a_coil_bit_left_set);
    RUN_TEST(open_switches_the_motors_off);
    RUN_TEST(a_move_writes_the_vendor_sequence);
    RUN_TEST(go_keeps_the_coil_bits);
    RUN_TEST(tilt_up_ramps_from_a_slow_start);
    RUN_TEST(a_stop_brakes);
    RUN_TEST(a_stop_is_short_by_default);
    RUN_TEST(a_count_while_turning_starts_from_the_position);
    RUN_TEST(a_late_thread_restarts_from_the_ramp);
    RUN_TEST(a_late_thread_costs_the_position);
    RUN_TEST(a_late_thread_keeps_the_limit_of_a_held_move);
    RUN_TEST(too_hot_ends_the_move_and_the_position);
    RUN_TEST(speed_scales_the_step_rate);
    RUN_TEST(a_counted_move_is_exact_and_inside_its_deadline);
    RUN_TEST(counts_on_both_axes_run_together);
    RUN_TEST(diagonals);
    RUN_TEST(a_fault_on_one_axis_withdraws_both);
    RUN_TEST(moves_are_clamped_at_the_stops);
    RUN_TEST(no_position_without_a_reference);
    RUN_TEST(the_saved_position_survives_a_move_that_counts_nothing);
    RUN_TEST(calibrating_when_the_board_asks);
    RUN_TEST(calibrating_only_what_was_not_saved);
    RUN_TEST(presets_set_go_and_clear);
    RUN_TEST(a_go_to_during_a_move_lands_on_the_preset);
    RUN_TEST(home_is_the_middle_until_preset_1_is_stored);
    RUN_TEST(calibrating_again_after_enough_travel);
    RUN_TEST(a_stop_during_a_recalibration_lets_it_finish);
    RUN_TEST(day_and_night_during_a_calibration_are_kept);
    RUN_TEST(a_failed_set_keeps_the_old_preset);
    RUN_TEST(no_presets_without_a_travel);
    RUN_TEST(day_and_night_pulse_the_coil);
    RUN_TEST(a_pulse_waits_for_the_motor);
    RUN_TEST(night_mode_leaves_a_counted_move_to_finish);
    RUN_TEST(no_clock_at_open_is_found_by_the_first_move);
    RUN_TEST(no_clock_after_open_is_found_by_the_first_move);
    RUN_TEST(a_bus_failure_withdraws_the_position);
    RUN_TEST(a_clock_lost_during_a_move_withdraws_the_position);
    RUN_TEST(motors_left_on_by_a_bus_failure_go_off_when_it_answers);
    RUN_TEST(a_failed_switch_off_while_hot_is_spaced_out);
    RUN_TEST(close_while_moving);
    RUN_TEST(a_counted_move_switches_its_motor_off_at_the_end);
    RUN_TEST(a_held_move_keeps_its_motor_on_until_the_stop);
    RUN_TEST(a_stopped_count_switches_its_motor_off);
    RUN_TEST(a_go_to_switches_each_motor_off);
    RUN_TEST(a_calibration_switches_the_motors_off);
    RUN_TEST(close_switches_the_motors_off);
    RUN_TEST(a_move_that_did_not_run_switches_its_motor_off);
    RUN_TEST(a_stuck_chip_is_left_alone);
    RUN_TEST(a_chip_stuck_late_is_noticed_soon);
    RUN_TEST(a_stuck_axis_leaves_the_other_switched_off);
    RUN_TEST(a_lost_switch_off_is_tried_again);
    RUN_TEST(a_lost_transfer_is_tried_again);
    RUN_TEST(a_read_lost_mid_count_waits_for_the_count_to_end);
    RUN_TEST(a_failed_switch_off_ends_the_go_to);
    RUN_TEST(a_failed_start_up_switches_off_what_it_can);
    RUN_TEST(what_the_head_carries);
    RUN_TEST(an_operator_calibration_ends_at_home);
    RUN_TEST(a_second_request_starts_no_second_seek);
    RUN_TEST(a_stop_does_not_end_an_operator_calibration);
    RUN_TEST(other_verbs_wait_for_a_calibration);
    RUN_TEST(a_lost_axis_comes_back);
    RUN_TEST(a_request_during_the_start_up_seek_holds_it);
    RUN_TEST(the_seek_is_one_move_with_a_bound);
    RUN_TEST(a_close_mid_seek_ends_cleanly);
    RUN_TEST(no_calibration_without_a_travel);
    RUN_TEST(a_chip_that_does_not_run_refuses_a_calibration);
    RUN_TEST(a_slow_seek_stays_inside_its_bound);
    RUN_TEST(a_request_during_a_partial_start_up_seek_covers_every_axis);
    RUN_TEST(a_request_during_a_recalibration_covers_every_axis);
    RUN_TEST(a_close_on_the_way_home_keeps_no_position);
    RUN_TEST(a_request_while_the_position_is_written_starts_nothing);
}
