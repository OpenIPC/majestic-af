// The MS32006 backend, pinned. The first suite is its pure logic: the register
// bytes, the ramp, the clamp and the board file. The second runs the backend
// itself, stepping thread and all, against the register model in
// tests/ms32006_fake.c: the bytes of the start-up and of a move as the vendor
// firmware writes them, the coil bits a GO must keep, the ramp, stops, counted
// moves, the position, the filter pulse, a chip with no reference clock, and
// a close while the head turns.

#include <greatest.h>

#include <limits.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "act_ms32006.h"
#include "actuator.h"
#include "ms32006_fake.h"
#include <majestic/log.h>

extern const Actuator act_ms32006;
#define ACT act_ms32006

// ---- the core, stubbed ----------------------------------------------------

static pthread_mutex_t t_mu = PTHREAD_MUTEX_INITIALIZER;
static struct {
    int moving, axis;
} rep[256];
static int rep_n;
static char logbuf[16384];

void ptz_motion_report(int moving, int axis, long upper_ms) {
    (void)upper_ms;
    pthread_mutex_lock(&t_mu);
    if (rep_n < 256) {
        rep[rep_n].moving = moving;
        rep[rep_n].axis = axis;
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
    ASSERT_EQ(0xC0, ms6_arm_byte(0, 1, 120));
    ASSERT_EQ(0x78, ms6_count_lo(120));
    // The count has twelve bits, and bits 5..4 are kept as read.
    ASSERT_EQ(0x80 | 0x02, ms6_arm_byte(0, 0, 0x1234));
    ASSERT_EQ(0x80 | 0x30 | 0x0F, ms6_arm_byte(0xFF & ~0xC0, 0, 0x0FFF));
    ASSERT_EQ(0x34, ms6_count_lo(0x1234));
    ASSERT_EQ(0x80, ms6_arm_byte(0, 0, 0));
    // A GO adds its bit to what was read, coil bits included.
    ASSERT_EQ(0x88, ms6_ctrl_go(0x08, MS6_PAN));
    ASSERT_EQ(0x44, ms6_ctrl_go(0x04, MS6_TILT));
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
    int axis, dir;
    ASSERT(ms6_verb_axis(PTZ_LEFT, &axis, &dir));
    ASSERT_EQ(MS6_PAN, axis);
    ASSERT_EQ(-1, dir);
    ASSERT_EQ(1, ms6_dir_bit(&c, axis, dir));
    ASSERT(ms6_verb_axis(PTZ_RIGHT, &axis, &dir));
    ASSERT_EQ(0, ms6_dir_bit(&c, axis, dir));
    ASSERT(ms6_verb_axis(PTZ_UP, &axis, &dir));
    ASSERT_EQ(MS6_TILT, axis);
    ASSERT_EQ(1, dir);
    ASSERT_EQ(1, ms6_dir_bit(&c, axis, dir));
    ASSERT(ms6_verb_axis(PTZ_DOWN, &axis, &dir));
    ASSERT_EQ(0, ms6_dir_bit(&c, axis, dir));
    ASSERT_FALSE(ms6_verb_axis(PTZ_UPLEFT, &axis, &dir));
    ASSERT_FALSE(ms6_verb_axis(PTZ_STOP, &axis, &dir));
    ASSERT_FALSE(ms6_verb_axis(PTZ_TELE, &axis, &dir));
    ASSERT_FALSE(ms6_verb_axis(PTZ_DAY, &axis, &dir));
    PASS();
}

TEST speed_scales_the_top_rate(void) {
    Ms6Config c;
    ms6_config_defaults(&c);
    ASSERT_EQ(600, ms6_speed_hz(&c, MS6_PAN, 0));
    ASSERT_EQ(600, ms6_speed_hz(&c, MS6_PAN, 63));
    ASSERT_EQ(304, ms6_speed_hz(&c, MS6_PAN, 32));
    ASSERT_EQ(MS6_SPEED_MIN, ms6_speed_hz(&c, MS6_PAN, 1));
    // A step at the slowest rate the ramp gives the move sizes its deadline.
    ASSERT_EQ(3, ms6_step_ms(&c, MS6_PAN, 0));
    ASSERT_EQ(4, ms6_step_ms(&c, MS6_PAN, 32));
    PASS();
}

// A move starts at start_speed, climbs over ramp_steps, and a counted one
// comes back down before its end. No segment is so short that it could end
// before the first look at the chip.
TEST the_ramp(void) {
    Ms6Config c;
    ms6_config_defaults(&c);
    Ms6Segment s = ms6_plan(&c, MS6_TILT, 600, 0, -1);
    ASSERT_EQ(350, s.hz);
    ASSERT_EQ(87, s.count);
    s = ms6_plan(&c, MS6_TILT, 600, 300, -1);
    ASSERT_EQ(475, s.hz);
    s = ms6_plan(&c, MS6_TILT, 600, 600, -1);
    ASSERT_EQ(600, s.hz);
    ASSERT_EQ(150, s.count);
    s = ms6_plan(&c, MS6_TILT, 600, 5000, 100);   // near the end of a count
    ASSERT(s.hz < 400);
    ASSERT(s.count <= 100);
    s = ms6_plan(&c, MS6_TILT, 600, 5000, 2);
    ASSERT_EQ(2, s.count);
    ASSERT(ms6_run_us(s.count, s.hz) >= MS6_SEEN_MS * 1000);
    s = ms6_plan(&c, MS6_TILT, 300, 0, -1);   // under the start rate: no ramp at all
    ASSERT_EQ(300, s.hz);
    ASSERT_EQ(0, ms6_plan(&c, MS6_TILT, 600, 0, 0).count);
    c.ramp_steps = 0;
    ASSERT_EQ(600, ms6_plan(&c, MS6_TILT, 600, 0, -1).hz);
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

// No file: the chip where the one known board has it, no travel, no calibration.
TEST the_board_file(void) {
    Ms6Config c;
    ms6_config_defaults(&c);
    ASSERT_STR_EQ("/dev/i2c-2", c.device);
    ASSERT_EQ(0x10, c.address);
    ASSERT_EQ(0, c.travel[MS6_PAN]);
    ASSERT_FALSE(c.calibrate);
    ASSERT(c.restore);
    ASSERT(ms6_config_line(&c, "# a comment"));
    ASSERT(ms6_config_line(&c, ""));
    ASSERT(ms6_config_line(&c, "device = /dev/i2c-1"));
    ASSERT(ms6_config_line(&c, "address=0x11"));
    ASSERT(ms6_config_line(&c, "pan_travel=18000"));
    ASSERT(ms6_config_line(&c, "tilt_travel=3000"));
    ASSERT(ms6_config_line(&c, "pan_left=0"));
    ASSERT(ms6_config_line(&c, "tilt_speed=500"));
    ASSERT(ms6_config_line(&c, "calibrate=1"));
    ASSERT(ms6_config_line(&c, "restore=0"));
    ASSERT(ms6_config_line(&c, "pos_file=/mnt/mtd/ms32006.pos"));
    ASSERT_STR_EQ("/dev/i2c-1", c.device);
    ASSERT_EQ(0x11, c.address);
    ASSERT_EQ(18000, c.travel[MS6_PAN]);
    ASSERT_EQ(3000, c.travel[MS6_TILT]);
    ASSERT_EQ(0, c.left_bit);
    ASSERT_EQ(500, c.speed[MS6_TILT]);
    ASSERT(c.calibrate);
    ASSERT_FALSE(c.restore);
    ASSERT_STR_EQ("/mnt/mtd/ms32006.pos", c.pos_file);
    ASSERT_EQ(0, c.calibrate_after_steps);
    ASSERT_EQ(30000, c.calibrate_after_idle_ms);
    ASSERT(ms6_config_line(&c, "calibrate_after_steps=58800"));
    ASSERT(ms6_config_line(&c, "calibrate_after_idle_ms=5000"));
    ASSERT_EQ(58800, c.calibrate_after_steps);
    ASSERT_EQ(5000, c.calibrate_after_idle_ms);
    ASSERT_FALSE(ms6_config_line(&c, "calibrate_after_idle_ms=10"));
    ASSERT(ms6_config_line(&c, "preset_file=/mnt/mtd/ms32006.presets"));
    ASSERT_STR_EQ("/mnt/mtd/ms32006.presets", c.preset_file);
    // Refused, and the config left as it was.
    ASSERT_FALSE(ms6_config_line(&c, "pan_speed=5000"));
    ASSERT_FALSE(ms6_config_line(&c, "tilt_travel=-1"));
    ASSERT_FALSE(ms6_config_line(&c, "device=i2c-2"));
    ASSERT_FALSE(ms6_config_line(&c, "frobnicate=1"));
    ASSERT_FALSE(ms6_config_line(&c, "calibrate"));
    ASSERT_EQ(3000, c.travel[MS6_TILT]);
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

SUITE(ms32006_calc_suite) {
    RUN_TEST(period_bytes_are_the_vendor_ones);
    RUN_TEST(arm_and_control_bytes);
    RUN_TEST(verbs_axes_and_direction_bits);
    RUN_TEST(speed_scales_the_top_rate);
    RUN_TEST(the_ramp);
    RUN_TEST(clamp_position_and_calibration_arithmetic);
    RUN_TEST(the_board_file);
    RUN_TEST(preset_lines);
    RUN_TEST(what_the_status_says);
    RUN_TEST(the_filter_follows_night_mode);
}

// ---- the backend on the model ---------------------------------------------

#define TRAVEL "pan_travel=7360\ntilt_travel=1240\n"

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

static void setup(const char *board, const char *saved) {
    ACT.close();
    fake_reset();
    ms32006_set_io(&fake_io);
    pthread_mutex_lock(&t_mu);
    rep_n = 0;
    logbuf[0] = 0;
    pthread_mutex_unlock(&t_mu);
    write_file(MS6_CONF_PATH, board);
    write_file(MS6_POS_PATH, saved);
    write_file(MS6_PRESET_PATH, NULL);
}

// Until the stepping thread waits for work: the model's clock moves on every
// transfer and every sleep, and stands still only while nothing touches it.
static void wait_idle(void) {
    long long last = -1;
    int still = 0;
    for (int i = 0; i < 40000 && still < 100; i++) {
        long long now = fake_now_us();
        still = now == last ? still + 1 : 0;
        last = now;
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

TEST open_issues_the_vendor_start_up(void) {
    setup(TRAVEL, NULL);
    ASSERT(open_idle());
    ASSERT_STR_EQ("/dev/i2c-2", fake_device());
    ASSERT_EQ(0x10, fake_address());
    static const unsigned char want[][2] = {
        {0x00, 0x00}, {0x00, 0x01}, {0x00, 0x81}, {0x01, 0xC3}, {0x02, 0x80},
        {0x02, 0x80}, {0x05, 0xC3}, {0x06, 0x80}, {0x06, 0x80}, {0x00, 0x81},
    };
    ASSERT_EQ(-1, writes_match(0, want, 10));
    ASSERT(fake_write_at(2).us - fake_write_at(1).us >= MS6_RESET_MS * 1000);
    // Nothing else: no calibration unless the board asks, so no move at open.
    ASSERT_EQ(10, fake_writes());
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

// 120 steps left at 600 with no ramp: the zero-count move first, then the
// count, in the order and with the bytes of the stock firmware's trace.
TEST a_move_writes_the_vendor_sequence(void) {
    setup(TRAVEL "ramp_steps=0\n", "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_forget();
    ASSERT(ACT.move_steps(PTZ_LEFT, 120, 0));
    wait_idle();
    static const unsigned char want[][2] = {
        {0x03, 0x00}, {0x04, 0xC0}, {0x00, 0x81}, {0x09, 0x80}, {0x01, 0xC3},
        {0x02, 0x80}, {0x03, 0x78}, {0x04, 0xC0}, {0x00, 0x81}, {0x09, 0x80},
    };
    ASSERT_EQ(-1, writes_match(0, want, 10));
    ASSERT_EQ(10, fake_writes());
    ASSERT_EQ(1, fake_runs());
    ASSERT_EQ(3560, fake_head(MS6_PAN));
    ASSERT(wait_pos(3560, 620));
    // The start was told from where the chip was seen running, then the stop.
    ASSERT_EQ(2, reports());
    ASSERT_EQ(1, rep[0].moving);
    ASSERT_EQ(MS6_PAN, rep[0].axis);
    ASSERT_EQ(0, rep[1].moving);
    PASS();
}

// Tilt fires with its own GO bit, and every GO write keeps the coil bits as
// they were read.
TEST go_keeps_the_coil_bits(void) {
    setup(TRAVEL "ramp_steps=0\n", "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_poke(MS6_REG_CTRL, MS6_ICR_NIGHT);
    fake_forget();
    ASSERT(ACT.move_steps(PTZ_UP, 60, 0));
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
    ASSERT_EQ(2, gos);
    ASSERT_EQ(680, fake_head(MS6_TILT));
    PASS();
}

// Tilt up from rest starts slow and climbs. The model's motor stalls from rest
// above 400 and on a jump of more than 150 steps per second; it never does.
TEST tilt_up_ramps_from_a_slow_start(void) {
    setup("pan_travel=7360\ntilt_travel=3000\n", "3680 0\n");
    fake_place(3680, 0);
    fake_stall_above(MS6_TILT, 400);
    ASSERT(open_idle());
    fake_forget();
    ASSERT(ACT.move_steps(PTZ_UP, 2000, 0));
    wait_idle();
    ASSERT(fake_runs() > 4);
    int top = 0, prev = 0;
    for (int i = 0; i < fake_runs(); i++) {
        FakeRun r = fake_run_at(i);
        int hz = fake_run_hz(r);
        ASSERT_EQ(MS6_TILT, r.axis);
        ASSERT_EQ(1, r.dir_bit);
        ASSERT_FALSE(r.stalled);
        if (i == 0) {
            ASSERT(hz <= 360);
        } else {
            ASSERT(hz - prev <= 150);
        }
        prev = hz;
        top = hz > top ? hz : top;
    }
    ASSERT(top >= 590);
    ASSERT(fake_run_hz(fake_run_at(fake_runs() - 1)) < 450);   // and slows before the end
    ASSERT_EQ(2000, fake_head(MS6_TILT));
    PASS();
}

// A stop lands at the end of the segment in progress, and the position is
// what the head really did.
TEST a_stop_lands_within_a_segment(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_forget();
    long long t0 = fake_now_ms();
    fake_at_ms(t0 + 1000, do_stop);
    ASSERT(ACT.emit(PTZ_RIGHT, 0));
    wait_idle();
    ASSERT(fake_runs() > 2);
    FakeRun last = fake_run_at(fake_runs() - 1);
    ASSERT(last.start_us < (t0 + 1000 + 5) * 1000);   // its writes may straddle the stop
    ASSERT(last.end_us <= (t0 + 1000 + MS6_SEGMENT_MS + 20) * 1000);
    int moved = fake_head(MS6_PAN) - 3680;
    ASSERT(moved > 300);
    ASSERT(wait_pos(fake_head(MS6_PAN), ANY));
    ASSERT_EQ(0, rep[reports() - 1].moving);
    PASS();
}

// Speed 32 of 63 runs the motor at about half the top rate, and below the
// ramp's start rate there is no ramp.
TEST speed_scales_the_step_rate(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    fake_forget();
    fake_at_ms(fake_now_ms() + 800, do_stop);
    ASSERT(ACT.emit(PTZ_RIGHT, 32));
    wait_idle();
    ASSERT(fake_runs() >= 3);
    for (int i = 0; i < fake_runs(); i++) {
        ASSERT_EQ(ms6_period(304), fake_run_at(i).period);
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
    ASSERT_EQ(3, per);
    long long t0 = fake_now_us();
    ASSERT(ACT.move_steps(PTZ_RIGHT, 1000, 0));
    wait_idle();
    ASSERT_EQ(4680, fake_head(MS6_PAN));
    long long took_ms = (fake_run_at(fake_runs() - 1).end_us - t0) / 1000;
    ASSERT(took_ms < 1000 * per * 3 / 2 + 1000);
    ASSERT(took_ms > 1000 * 1000 / 600);
    PASS();
}

// A count on the other axis while one runs joins it: they run in turn.
TEST counts_on_both_axes_run_in_turn(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    ASSERT(open_idle());
    ASSERT(ACT.move_steps(PTZ_RIGHT, 300, 0));
    ASSERT(ACT.move_steps(PTZ_DOWN, 200, 0));
    wait_idle();
    ASSERT_EQ(3980, fake_head(MS6_PAN));
    ASSERT_EQ(420, fake_head(MS6_TILT));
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
    setup(NULL, "3680 620\n");
    ASSERT(open_idle());
    double p, t;
    bool pk, tk;
    ASSERT_FALSE(ACT.position(&p, &t, &pk, &tk));
    ASSERT(ACT.move_steps(PTZ_LEFT, 500, 0));
    wait_idle();
    ASSERT_EQ(-500, fake_head(MS6_PAN));
    ASSERT_FALSE(ACT.position(&p, &t, &pk, &tk));
    setup(TRAVEL "restore=0\n", "3680 620\n");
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
    setup(TRAVEL "calibrate=1\n", NULL);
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
    setup(TRAVEL "calibrate=1\n", "3680 620\n");
    ASSERT(open_idle());
    ASSERT_EQ(0, fake_runs());
    setup(TRAVEL "calibrate=1\n", "-1 300\n");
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

// A go-to that arrives while a segment is on the chip counts from where that
// segment leaves the head.
static void go_to_2(void) { ACT.preset(PTZ_PRESET_GO, 2); }

TEST a_go_to_during_a_segment_lands_on_the_preset(void) {
    setup(TRAVEL, "3680 620\n");
    fake_place(3680, 620);
    fake_stops(7360, 1240);
    ASSERT(open_idle());
    ASSERT(ACT.preset(PTZ_PRESET_SET, 2));
    for (int i = 0; i < 2; i++) {
        ACT.emit(i ? PTZ_UP : PTZ_RIGHT, 0);
        fake_at_ms(fake_now_ms() + 1100, go_to_2);
        wait_idle();
        ASSERT_EQ(3680, fake_head(MS6_PAN));
        ASSERT_EQ(620, fake_head(MS6_TILT));
    }
    PASS();
}

// Home is preset 1. Until it is stored, calibration and a go-to home take the
// head to the middle of the travel; once stored, to where it was stored.
TEST home_is_the_middle_until_preset_1_is_stored(void) {
    setup(TRAVEL "calibrate=1\n", NULL);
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
    setup(TRAVEL "calibrate_after_steps=2000\ncalibrate_after_idle_ms=5000\n", "3680 620\n");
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
    setup(TRAVEL "calibrate_after_steps=2000\ncalibrate_after_idle_ms=5000\n", "3680 620\n");
    fake_place(3680, 620);
    fake_stops(7360, 1240);
    ASSERT(open_idle());
    ASSERT(ACT.move_steps(PTZ_RIGHT, 2100, 0));
    fake_at_ms(fake_now_ms() + 12000, do_stop);   // mid-seek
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
    setup(TRAVEL "calibrate=1\n", NULL);
    fake_place(5000, 900);
    fake_stops(7360, 1240);
    ASSERT(ACT.open());
    ASSERT(ACT.admits(PTZ_NIGHT));
    ASSERT_FALSE(ACT.admits(PTZ_LEFT));
    ASSERT(ACT.emit(PTZ_NIGHT, 0));
    wait_idle();
    ASSERT_EQ(1, fake_pulses());
    ASSERT_EQ(MS6_ICR_NIGHT, fake_pulse_at(0).bit);
    ASSERT(fake_pulse_at(0).on_us >= fake_run_at(fake_runs() - 1).end_us);
    ASSERT_FALSE(fake_coil_while_running());

    setup(TRAVEL "calibrate_after_steps=2000\ncalibrate_after_idle_ms=5000\n", "3680 620\n");
    fake_place(3680, 620);
    fake_stops(7360, 1240);
    ASSERT(open_idle());
    ASSERT(ACT.move_steps(PTZ_RIGHT, 2100, 0));
    fake_at_ms(fake_now_ms() + 12000, do_night);   // mid-seek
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
    setup(NULL, NULL);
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

// A filter verb during a held move pulses the coil between two segments, with
// no step taken while a coil bit is set, and the move goes on after it.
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
    ASSERT_FALSE(fake_go_while_running());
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

// close() during a held move: the thread finishes its segment, the motor is
// idle, the coil at rest, the stop reported, the position saved, the device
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

// What the head carries: pan, tilt, stop and the filter; no diagonals (one
// axis runs at a time), no zoom or focus.
TEST what_the_head_carries(void) {
    ASSERT(ACT.has(PTZ_LEFT) && ACT.has(PTZ_RIGHT) && ACT.has(PTZ_UP) && ACT.has(PTZ_DOWN));
    ASSERT(ACT.has(PTZ_STOP) && ACT.has(PTZ_DAY) && ACT.has(PTZ_NIGHT));
    ASSERT_FALSE(ACT.has(PTZ_UPLEFT));
    ASSERT_FALSE(ACT.has(PTZ_TELE));
    ASSERT_FALSE(ACT.has(PTZ_NEAR));
    ASSERT(ACT.honours_speed);
    ASSERT(ACT.reports_motion);
    ASSERT(ACT.frame_steps == NULL);
    ASSERT(ACT.preset != NULL && ACT.has_presets != NULL);
    ASSERT_EQ(-1, ACT.fd());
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
    RUN_TEST(a_move_writes_the_vendor_sequence);
    RUN_TEST(go_keeps_the_coil_bits);
    RUN_TEST(tilt_up_ramps_from_a_slow_start);
    RUN_TEST(a_stop_lands_within_a_segment);
    RUN_TEST(speed_scales_the_step_rate);
    RUN_TEST(a_counted_move_is_exact_and_inside_its_deadline);
    RUN_TEST(counts_on_both_axes_run_in_turn);
    RUN_TEST(moves_are_clamped_at_the_stops);
    RUN_TEST(no_position_without_a_reference);
    RUN_TEST(the_saved_position_survives_a_move_that_counts_nothing);
    RUN_TEST(calibrating_when_the_board_asks);
    RUN_TEST(calibrating_only_what_was_not_saved);
    RUN_TEST(presets_set_go_and_clear);
    RUN_TEST(a_go_to_during_a_segment_lands_on_the_preset);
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
    RUN_TEST(close_while_moving);
    RUN_TEST(what_the_head_carries);
}
