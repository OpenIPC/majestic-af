// The MS41908 backend's board settings, pinned. The first suite is pure logic: the
// tracking table parser, the burst size per gear ratio, the tracking curve and the verb
// mapping of a lens whose focus homes far. The second reads the board's settings
// and runs the backend itself, stepping thread and all, against the register
// model in tests/ms41908_fake.c:
// the register bytes of the board that sets nothing, and a board on a sysfs strobe
// with its own gear ratios, an inverted zoom motor, homing, the soft stops and
// zoom-to-focus tracking.

#include <greatest.h>

#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "act_ms41908.h"
#include "config_stub.h"
#include "actuator.h"
#include "ms41908_fake.h"
#include <majestic/af_plugin_abi.h>
#include <majestic/log.h>

extern Actuator act_ms41908;
#define ACT act_ms41908

// ---- the core, stubbed ----------------------------------------------------

static pthread_mutex_t t_mu = PTHREAD_MUTEX_INITIALIZER;
static char logbuf[65536];
static bool t_fv_reads = true;
static float t_mag = -1.0f;

// What the core was told of the zoom: moves started and ended.
static int t_zoom_starts, t_zoom_stops;

void ptz_motion_report(int moving, int axis, long upper_ms) {
    (void)upper_ms;
    if (axis != 2) return;
    pthread_mutex_lock(&t_mu);
    if (moving) t_zoom_starts++;
    else t_zoom_stops++;
    pthread_mutex_unlock(&t_mu);
}

void af_zoom_report(float mag) {
    pthread_mutex_lock(&t_mu);
    t_mag = mag;
    pthread_mutex_unlock(&t_mu);
}

bool sdk_get_focus_value(unsigned *fv) {
    *fv = 1000;
    return t_fv_reads;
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

static void log_clear(void) {
    pthread_mutex_lock(&t_mu);
    logbuf[0] = 0;
    pthread_mutex_unlock(&t_mu);
}

static bool logged(const char *s) {
    pthread_mutex_lock(&t_mu);
    bool r = strstr(logbuf, s) != NULL;
    pthread_mutex_unlock(&t_mu);
    return r;
}

static void msleep(long ms) {
    struct timespec ts = {ms / 1000, (ms % 1000) * 1000000L};
    nanosleep(&ts, NULL);
}

// Until no pulse has come for 150 ms of real time. The model clock runs the
// cadence in no time, so a stepping thread with work pulses continuously.
static void wait_idle(void) {
    int last = -1, still = 0;
    for (int i = 0; i < 2000 && still < 15; i++) {
        int n = fake_bursts();
        still = n == last ? still + 1 : 0;
        last = n;
        msleep(10);
    }
}

static void stop_lens(void) { ACT.emit(PTZ_STOP, 0); }

// ---- the calculation unit -------------------------------------------------

// The board the backend was written for: what a camera that sets nothing gets.
TEST no_settings_are_the_hisilicon_board(void) {
    MsBoard b;
    cfg_clear();
    ms_board_read(&b);
    ASSERT_STR_EQ("/dev/spidev1.0", b.spidev);
    ASSERT(b.hisilicon);
    ASSERT_EQ(-1, b.strobe_gpio);
    ASSERT_EQ(5000000, b.spi_hz);
    ASSERT_EQ(4, b.units[MS_ZOOM]);
    ASSERT_EQ(4, b.units[MS_FOCUS]);
    ASSERT_FALSE(b.reverse[MS_ZOOM]);
    ASSERT_EQ(MS_STOP_CLEAR, b.stop_clear);
    ASSERT(b.wait_stream);
    ASSERT(b.autofocus);
    ASSERT_EQ(0, b.zoom_out_overshoot);
    ASSERT_EQ(0, b.track_n);
    PASS();
}

// A board's ptz.lens* keys in majestic.yaml.
TEST board_settings(void) {
    MsBoard b;
    cfg_lines("lensSpidev=/dev/spidev2.1\nlensHisilicon=false\nlensStrobeGpio=227\n"
              "lensSpiMode=3\nlensSpiHz=4000000\nlensZoomUnits=16\nlensFocusUnits=20\n"
              "lensZoomInverted=true\nlensWaitStream=false\nlensAutofocus=false\n"
              "lensZoomOvershoot=40\nlensStopClear=8\n"
              "lensTrack= 0:300, 522:500 ,1044:900\n");
    ms_board_read(&b);
    ASSERT_STR_EQ("/dev/spidev2.1", b.spidev);
    ASSERT_FALSE(b.hisilicon);
    ASSERT_EQ(227, b.strobe_gpio);
    ASSERT_EQ(3, b.spi_mode);
    ASSERT_EQ(4000000, b.spi_hz);
    ASSERT_EQ(16, b.units[MS_ZOOM]);
    ASSERT_EQ(20, b.units[MS_FOCUS]);
    ASSERT(b.reverse[MS_ZOOM]);
    ASSERT_FALSE(b.reverse[MS_FOCUS]);
    ASSERT_FALSE(b.wait_stream);
    ASSERT_FALSE(b.autofocus);
    ASSERT_EQ(40, b.zoom_out_overshoot);
    ASSERT_EQ(8, b.stop_clear);
    ASSERT_EQ(3, b.track_n);
    ASSERT_EQ(522, b.track_zoom[1]);
    ASSERT_EQ(900, b.track_focus[2]);
    PASS();
}

// A value out of range is the default, a spidev that is not a path and a table
// that does not parse are the default too, and the log says which.
TEST board_settings_out_of_range_are_the_defaults(void) {
    MsBoard b;
    cfg_lines("lensZoomUnits=0\nlensSpiMode=4\nlensSpidev=spidev1.0\n"
              "lensTrack=0:300,0:400\n");
    log_clear();
    ms_board_read(&b);
    ASSERT_EQ(4, b.units[MS_ZOOM]);
    ASSERT_EQ(0, b.spi_mode);
    ASSERT_STR_EQ("/dev/spidev1.0", b.spidev);
    ASSERT_EQ(0, b.track_n);
    ASSERT(logged("ptz.lensZoomUnits=0 is outside 1..255"));
    ASSERT(logged("ptz.lensSpiMode=4 is outside 0..3"));
    ASSERT(logged("ptz.lensSpidev='spidev1.0'"));
    ASSERT(logged("ptz.lensTrack='0:300,0:400'"));
    PASS();
}

// A tracking table, as the board gives it.
TEST tracking_tables(void) {
    MsBoard b;
    ms_board_defaults(&b);
    ASSERT(ms_board_track(&b, "0:300,522:500,1044:900"));
    MsBoard keep = b;
    ASSERT_FALSE(ms_board_track(&b, "0:300,0:400"));   // zoom must ascend
    ASSERT_FALSE(ms_board_track(&b, "0:300;10:400"));
    ASSERT_FALSE(ms_board_track(&b, ""));
    ASSERT_FALSE(ms_board_track(&b, "300"));
    ASSERT_MEM_EQ(&keep, &b, sizeof b);   // each refused one left it as it was
    PASS();
}

// A burst is at most MS_STEP_BURST steps, and never more than the PSUM field
// holds: 240 units of a 16-unit gear, 240 of a 20-unit one.
TEST burst_steps_per_gear_ratio(void) {
    ASSERT_EQ(MS_STEP_BURST, ms_burst_steps(4));
    ASSERT_EQ(15, ms_burst_steps(16));
    ASSERT_EQ(12, ms_burst_steps(20));
    ASSERT_EQ(1, ms_burst_steps(255));
    PASS();
}

TEST tracking_curve(void) {
    MsBoard b;
    ms_board_defaults(&b);
    ASSERT_EQ(-1, ms_track_focus(&b, 100));
    ASSERT(ms_board_track(&b, "100:300,300:200,500:600"));
    ASSERT_EQ(300, ms_track_focus(&b, 0));     // flat before the first point
    ASSERT_EQ(300, ms_track_focus(&b, 100));
    ASSERT_EQ(250, ms_track_focus(&b, 200));   // down the first segment
    ASSERT_EQ(200, ms_track_focus(&b, 300));
    ASSERT_EQ(400, ms_track_focus(&b, 400));   // up the second
    ASSERT_EQ(402, ms_track_focus(&b, 401));
    ASSERT_EQ(600, ms_track_focus(&b, 9000));  // flat past the last
    ASSERT(ms_board_track(&b, "0:0,3:1"));
    ASSERT_EQ(0, ms_track_focus(&b, 1));       // 0.33 rounds down
    ASSERT_EQ(1, ms_track_focus(&b, 2));       // 0.67 rounds up
    PASS();
}

TEST focus_homed_far_swaps_near_and_far(void) {
    MsLens l = MS_LENS_DEFAULT;
    bool zoom;
    int dir;
    ASSERT(ms_lens_verb_axis(&l, PTZ_NEAR, &zoom, &dir));
    ASSERT_EQ(-1, dir);
    l.focus_reversed = true;
    ASSERT(ms_lens_verb_axis(&l, PTZ_NEAR, &zoom, &dir));
    ASSERT_FALSE(zoom);
    ASSERT_EQ(+1, dir);
    ASSERT(ms_lens_verb_axis(&l, PTZ_FAR, &zoom, &dir));
    ASSERT_EQ(-1, dir);
    ASSERT(ms_lens_verb_axis(&l, PTZ_TELE, &zoom, &dir));   // zoom untouched
    ASSERT(zoom);
    ASSERT_EQ(-1, dir);
    PASS();
}

SUITE(ms41908_calc_suite) {
    RUN_TEST(tracking_tables);
    RUN_TEST(burst_steps_per_gear_ratio);
    RUN_TEST(tracking_curve);
    RUN_TEST(focus_homed_far_swaps_near_and_far);
}

// ---- the backend on the model ---------------------------------------------

// A lens of 16 PSUM units per zoom step and 20 per focus step, the zoom motor
// wired the other way round, a VD_FZ GPIO, no focus statistic, and a curve.
static const char *BOARD =
    "lensHisilicon=0\n"
    "lensStrobeGpio=227\n"
    "lensSpiMode=3\n"
    "lensSpiHz=4000000\n"
    "lensZoomUnits=16\n"
    "lensFocusUnits=20\n"
    "lensZoomInverted=1\n"
    "lensZoomSteps=1044\n"
    "lensFocusSteps=1550\n"
    "lensZoomReversed=true\n"
    "lensZoomMax=2.9\n"
    "lensHome=1\n"
    "lensStopClear=8\n"
    "lensWaitStream=0\n"
    "lensAutofocus=0\n"
    "lensTrack=0:300,522:500,1044:900\n";

// The board's ptz.lens* keys, leaving the lens record alone.
static void write_conf(const char *text) { cfg_lines(text); }

// The board's keys, and no lens record: NULL is a board that sets none.
static void write_board(const char *text) {
    unlink(MS_LENS_STATE);
    cfg_lines(text);
}

static void setup(void *arg) {
    (void)arg;
    cfg_clear();
    pthread_mutex_lock(&t_mu);
    t_zoom_starts = t_zoom_stops = 0;
    pthread_mutex_unlock(&t_mu);
    fake_reset();
    fake_device_present(true);
    ms41908_set_io(&fake_io);
    pthread_mutex_lock(&t_mu);
    logbuf[0] = 0;
    t_mag = -1.0f;
    pthread_mutex_unlock(&t_mu);
    t_fv_reads = true;
}

static void teardown(void *arg) {
    (void)arg;
    ACT.close();
    ACT.seed_focus(1000000, 0);   // a saved focus no lens has: the next open has none
    ms41908_set_io(NULL);
    write_board(NULL);
}

// No file: the init sequence and the burst bytes libxmaf writes. TELE drives
// toward the home stop, four PSUM units a step, at the moving duty. A lens that
// stands is pulsed once with no steps at the rest duty, after open and after
// every move.
TEST no_file_writes_what_it_always_wrote(void) {
    write_board(NULL);
    fake_motor(0, 0, false);
    fake_motor(1, 0, false);
    fake_place(0, 5000);
    fake_place(1, 5000);
    ASSERT(ACT.open());
    wait_idle();
    ASSERT_STR_EQ("/dev/spidev1.0", fake_device());
    static const FakeWrite init[] = {
        {0x20, 0x5C02}, {0x22, 0x0001}, {0x27, 0x0001}, {0x23, 0xD0D0}, {0x28, 0xD0D0},
        {0x25, 0x0160}, {0x2A, 0x0160}, {0x0B, 0x8480}, {0x21, 0x0087},
        {0x23, 0x4A4A}, {0x24, 0x0400}, {0x28, 0x4A4A}, {0x29, 0x0400},
    };
    ASSERT_EQ(13, fake_writes());
    for (int i = 0; i < 13; i++) {
        ASSERT_EQ(init[i].reg, fake_write_at(i).reg);
        ASSERT_EQ(init[i].val, fake_write_at(i).val);
    }
    ASSERT_EQ(1, fake_bursts());
    ASSERT_EQ(0x4A, fake_duty(0));
    ASSERT_EQ(0x4A, fake_duty(1));
    ASSERT_FALSE(ACT.own_focus);
    ASSERT_FALSE(ACT.ircut_follows_night);   // no filter on this chip
    fake_forget();
    fake_at_burst(1, stop_lens);
    ASSERT(ACT.emit(PTZ_TELE, 0));
    wait_idle();
    ASSERT_EQ(2, fake_bursts());
    static const FakeWrite move[] = {
        {0x23, 0xD0D0}, {0x25, 0}, {0x24, 0x0400 | 160}, {0x23, 0x4A4A}, {0x24, 0x0400},
    };
    ASSERT_EQ(5, fake_writes());
    for (int i = 0; i < 5; i++) {
        ASSERT_EQ(move[i].reg, fake_write_at(i).reg);
        if (move[i].reg != 0x25) ASSERT_EQ(move[i].val, fake_write_at(i).val);
    }
    ASSERT_EQ((unsigned)ms_burst_intct(160, MS_OSCIN_MIN_HZ, MS_ROT_US), fake_write_at(1).val);
    FakeBurst b = fake_burst_at(0);
    ASSERT_EQ(160, b.units[0]);
    ASSERT_EQ(0xD0, b.duty[0]);
    ASSERT_EQ(0x4A, b.duty[1]);
    ASSERT_EQ(0, fake_burst_at(1).units[0]);
    ASSERT_EQ(0x4A, fake_duty(0));
    ASSERT_EQ(0x4A, fake_duty(1));
    ASSERT_EQ(5000 - 160, fake_pos(0));
    ASSERT_EQ(5000, fake_pos(1));
    PASS();
}

// A close in the middle of a move leaves the lens at the rest duty.
TEST close_during_a_move_lowers_the_current(void) {
    write_board(NULL);
    fake_motor(0, 0, false);
    fake_motor(1, 0, false);
    fake_place(0, 50000);
    ASSERT(ACT.open());
    wait_idle();
    ASSERT(ACT.emit(PTZ_TELE, 0));
    bool moving = false;
    for (int i = 0; i < 2000 && !moving; i++) {
        moving = fake_duty(0) == 0xD0;
        if (!moving) msleep(1);
    }
    ASSERT(moving);
    ACT.close();
    ASSERT_EQ(0x4A, fake_duty(0));
    ASSERT_EQ(0x4A, fake_duty(1));
    PASS();
}

// The pulses that moved a motor, leaving out those that only held the lens.
static int moving_bursts(void) {
    int n = 0;
    for (int i = 0; i < fake_bursts(); i++) {
        FakeBurst b = fake_burst_at(i);
        n += b.units[0] > 0 || b.units[1] > 0;
    }
    return n;
}

// Opens the board on a lens left mid-travel and waits for homing and the move
// onto the curve to end.
static void open_board(void) {
    write_board(BOARD);
    fake_motor(0, 1044 * 16, true);
    fake_motor(1, 1550 * 20, false);
    fake_place(0, 1044 * 8);
    fake_place(1, 1550 * 10);
    t_fv_reads = false;   // no focus statistic on this board: nothing waits for one
}

TEST board_homes_onto_the_stops_then_the_curve(void) {
    open_board();
    ASSERT(ACT.open());
    ASSERT(ACT.own_focus);   // autofocus=0: no pass after a zoom
    ASSERT_FALSE(ACT.ircut_follows_night);
    ASSERT_STR_EQ("/dev/spidev1.0", fake_device());
    wait_idle();
    ASSERT(logged("homed, zoom at 0 of 1044, focus at 0 of 1550"));
    // Both motors went into their stops at 0, the zoom through its inverted wiring.
    ASSERT_EQ(0, fake_pos(0));
    ASSERT(fake_lost(0) > 0);
    // Then focus went out to the curve value for zoom 0.
    ASSERT_EQ(300 * 20, fake_pos(1));
    ASSERT_EQ(300, ACT.focus_pos());
    // Every burst stays inside the PSUM field: 15 zoom steps, 12 focus steps.
    for (int i = 0; i < fake_bursts(); i++) {
        FakeBurst b = fake_burst_at(i);
        ASSERT(b.units[0] <= 15 * 16);
        ASSERT(b.units[1] <= 12 * 20);
    }
    PASS();
}

TEST zoom_carries_focus_along_the_curve(void) {
    open_board();
    ASSERT(ACT.open());
    wait_idle();
    fake_forget();
    // TELE is away from the wide home stop: four bursts of 15 steps.
    fake_at_burst(4, stop_lens);
    ASSERT(ACT.emit(PTZ_TELE, 0));
    wait_idle();
    ASSERT_EQ(4, moving_bursts());
    ASSERT_EQ(60 * 16, fake_pos(0));
    // Focus moved on the same pulses, to the curve value 323 for zoom 60.
    ASSERT_EQ(323 * 20, fake_pos(1));
    for (int i = 0; i < 4; i++) {
        FakeBurst b = fake_burst_at(i);
        ASSERT_EQ(15 * 16, b.units[0]);
        ASSERT_EQ(+1, b.dir[0]);
        ASSERT(b.units[1] > 0);
        ASSERT_EQ(+1, b.dir[1]);
    }
    pthread_mutex_lock(&t_mu);
    float mag = t_mag;
    pthread_mutex_unlock(&t_mu);
    MsLens l = MS_LENS_DEFAULT;
    l.zoom_max = 1044;
    l.mag_max = 2.9f;
    l.zoom_reversed = true;
    ASSERT_IN_RANGE(ms_lens_zoom_mag(&l, 60), mag, 0.001f);
    PASS();
}

TEST manual_focus_is_kept_through_a_zoom_and_stops_hold(void) {
    open_board();
    ASSERT(ACT.open());
    wait_idle();
    // FAR, three bursts of 12: 36 steps past the curve.
    fake_at_burst(3, stop_lens);
    ASSERT(ACT.emit(PTZ_FAR, 0));
    wait_idle();
    ASSERT_EQ(336 * 20, fake_pos(1));
    // TELE held to the far stop: zoom ends on its travel, focus 36 past the curve.
    // Homing lost units into the stops; nothing after it may.
    int lost_zoom = fake_lost(0), lost_focus = fake_lost(1);
    ASSERT(ACT.emit(PTZ_TELE, 0));
    wait_idle();
    ASSERT_EQ(1044 * 16, fake_pos(0));
    ASSERT_EQ(lost_zoom, fake_lost(0));
    ASSERT_EQ(936 * 20, fake_pos(1));
    // WIDE held: zoom stops stop_clear short of its home stop, focus still 36 past.
    ASSERT(ACT.emit(PTZ_WIDE, 0));
    wait_idle();
    ASSERT_EQ(8 * 16, fake_pos(0));
    ASSERT_EQ(lost_zoom, fake_lost(0));
    ASSERT_EQ((300 + 3 + 36) * 20, fake_pos(1));
    // NEAR held: focus stops stop_clear short of its stop.
    ASSERT(ACT.emit(PTZ_NEAR, 0));
    wait_idle();
    ASSERT_EQ(8 * 20, fake_pos(1));
    ASSERT_EQ(lost_focus, fake_lost(1));
    ASSERT(ACT.emit(PTZ_STOP, 0));
    PASS();
}

// The rest record saved at close brings the lens back without homing, and the
// focus it left off the curve stays off it.
TEST reopened_lens_stays_where_it_was(void) {
    open_board();
    ASSERT(ACT.open());
    wait_idle();
    fake_at_burst(2, stop_lens);
    ASSERT(ACT.emit(PTZ_NEAR, 0));
    wait_idle();
    ASSERT_EQ(276 * 20, fake_pos(1));
    ACT.close();
    fake_forget();
    ASSERT(ACT.open());
    wait_idle();
    ASSERT(logged("no homing"));
    ASSERT_EQ(0, moving_bursts());
    ASSERT_EQ(276, ACT.focus_pos());
    PASS();
}

// A table of all the points it may have is one line longer than most.
// A lens of less than 2x is a lens; 1x is none, and is the default instead:
// the setting's range refuses it, and the lens would too.
TEST a_zoom_ratio_under_2x_is_a_lens(void) {
    open_board();
    cfg_set("lensZoomMax", "1.88");
    ASSERT(ACT.open());
    wait_idle();
    ASSERT_FALSE(logged("is no zoom"));
    ACT.close();
    open_board();
    cfg_set("lensZoomMax", "1");
    log_clear();
    ASSERT(ACT.open());
    wait_idle();
    ASSERT(logged("ptz.lensZoomMax=1 is not a number in 1.1..60; using 16"));
    PASS();
}

// The focus gear's slack is the board's when it gives one, and the built-in
// estimate when it does not -- including after a board that gave one.
TEST focus_backlash_is_the_boards_while_it_gives_one(void) {
    open_board();
    cfg_set("lensFocusBacklash", "17");
    ASSERT(ACT.open());
    wait_idle();
    ASSERT_EQ(17, ACT.focus_backlash_steps);
    ACT.close();
    open_board();
    ASSERT(ACT.open());
    wait_idle();
    ASSERT_EQ(MS_FOCUS_BACKLASH, ACT.focus_backlash_steps);
    PASS();
}

// A timed step is one burst, held to what one burst may take, and counted as
// it is started: the sweep's next frame is what waits it out.
TEST a_timed_step_is_one_burst(void) {
    open_board();
    ASSERT(ACT.open());
    wait_idle();
    ASSERT(ACT.focus_step_timed != NULL);
    ASSERT(ACT.focus_step_timed_max > 0);
    int before = ACT.focus_pos();
    int moved = ACT.focus_step_timed(+1, 1000, 30000);
    ASSERT_EQ(ACT.focus_step_timed_max, moved);
    ASSERT_EQ(before + moved, ACT.focus_pos());
    moved = ACT.focus_step_timed(-1, 3, 30000);
    ASSERT_EQ(3, moved);
    ASSERT_EQ(before + ACT.focus_step_timed_max - 3, ACT.focus_pos());
    PASS();
}

// A timed burst is started and not waited for, so whatever moves the lens next
// -- an operator's move that preempts the sweep, a stepped search after it --
// waits for it to finish turning rather than cut it short.
static long long t_pulse[2];
static void second_pulse(void) { t_pulse[1] = fake_now_us(); }
static void first_pulse(void) {
    t_pulse[0] = fake_now_us();
    fake_at_burst(1, second_pulse);
}
TEST the_next_burst_waits_for_a_timed_one(void) {
    open_board();
    ASSERT(ACT.open());
    wait_idle();
    t_pulse[0] = t_pulse[1] = 0;
    fake_at_burst(1, first_pulse);
    ASSERT_EQ(5, ACT.focus_step_timed(+1, 5, 30000));
    ASSERT_EQ(5, ACT.focus_step(+1, 5));
    ASSERT(t_pulse[0] > 0 && t_pulse[1] > 0);
    ASSERT(t_pulse[1] - t_pulse[0] >= 30000);
    PASS();
}

TEST full_track_table_loads(void) {
    char text[2048];
    size_t at = (size_t)snprintf(text, sizeof text, "%s", BOARD);
    at += (size_t)snprintf(text + at, sizeof text - at, "lensTrack=");
    for (int i = 0; i < MS_TRACK_MAX; i++)
        at += (size_t)snprintf(text + at, sizeof text - at, "%s%d:%d", i ? ", " : "",
                               i * 33, 300 + i * 20);
    snprintf(text + at, sizeof text - at, "\n");
    open_board();
    write_board(text);
    ASSERT(ACT.open());
    wait_idle();
    ASSERT_FALSE(logged("ignoring"));
    ASSERT_EQ(300, ACT.focus_pos());
    // TELE to the far stop: focus on the last point of the table.
    ASSERT(ACT.emit(PTZ_TELE, 0));
    wait_idle();
    ASSERT_EQ(1044 * 16, fake_pos(0));
    ASSERT_EQ(300 + 31 * 20, ACT.focus_pos());
    PASS();
}

// A pulse the GPIO did not give moved nothing, so the count stays where the lens is.
TEST failed_pulse_is_not_counted(void) {
    open_board();
    ASSERT(ACT.open());
    wait_idle();
    ASSERT_EQ(300, ACT.focus_pos());
    fake_strobe_fails(true);
    ASSERT(ACT.emit(PTZ_FAR, 0));
    msleep(50);
    ASSERT(ACT.emit(PTZ_STOP, 0));
    wait_idle();
    ASSERT_EQ(300 * 20, fake_pos(1));
    ASSERT_EQ(300, ACT.focus_pos());
    PASS();
}

// Positions count in steps of the gear from the stop the direction bit sends
// homing to: a record made with another gear or another bit is of positions this
// lens does not have. Calling the other end tele moves no stop.
static bool reopens_homing(const char *change) {
    char text[1024];
    open_board();
    if (!ACT.open()) return false;
    wait_idle();
    ACT.close();
    snprintf(text, sizeof text, "%s%s", BOARD, change);
    write_conf(text);
    log_clear();
    if (!ACT.open()) return false;
    bool homing = logged("homing the lens") && !logged("no homing");
    ACT.close();
    return homing;
}

TEST rewired_lens_homes_again(void) {
    ASSERT(reopens_homing("lensFocusUnits=10\n"));
    ASSERT(reopens_homing("lensZoomUnits=8\n"));
    ASSERT(reopens_homing("lensZoomInverted=0\n"));
    ASSERT(reopens_homing("lensFocusInverted=1\n"));
    ASSERT_FALSE(reopens_homing("lensZoomReversed=false\n"));
    PASS();
}

// A lens that starts from its own record says what magnification that is, at
// open and in answer to the engine's restored figure: the engine's file is its
// own, written on another schedule, and stood for the lens's until the next zoom
// (x1.4 reported with the lens at the wide stop).
TEST a_lens_from_its_record_reports_its_own_zoom(void) {
    open_board();
    ASSERT(ACT.open());
    wait_idle();
    ASSERT(ACT.emit(PTZ_TELE, 0));
    msleep(30);
    ASSERT(ACT.emit(PTZ_STOP, 0));
    wait_idle();
    ACT.close();
    write_conf(BOARD);   // the lens record stays
    ASSERT(ACT.seed_mag(2.5f));   // a figure seeded while closed, kept for the next open
    t_mag = -1.0f;
    log_clear();
    ASSERT(ACT.open());
    wait_idle();
    ASSERT(logged("where the last run left it"));
    MsLens l = MS_LENS_DEFAULT;
    l.zoom_max = 1044;
    l.mag_max = 2.9f;
    l.zoom_reversed = true;
    const int zoom = fake_pos(0) / 16;
    const float own = ms_lens_zoom_mag(&l, zoom);
    ASSERT_IN_RANGE(own, t_mag, 0.001f);
    t_mag = -1.0f;
    ASSERT(ACT.seed_mag(2.5f));   // the engine's figure, from its own file
    ASSERT_IN_RANGE(own, t_mag, 0.001f);
    ASSERT_EQ(zoom * 16, fake_pos(0));   // and the lens stays where it is
    // Nothing of that figure is kept: a later open with no record to read homes,
    // and comes back to no zoom the engine once named.
    ACT.close();
    unlink(MS_LENS_STATE);
    log_clear();
    ASSERT(ACT.open());
    wait_idle();
    ASSERT(logged("homing the lens"));
    ASSERT(logged("homed, zoom at 0 of 1044"));
    PASS();
}

// Focus homed by a pass stays on its stop: no zoom has moved, so there is nothing
// for tracking to follow, and the pass steps from where it homed.
TEST focus_homed_by_a_pass_stays_put(void) {
    char text[1024];
    open_board();
    snprintf(text, sizeof text, "%slensHome=0\n", BOARD);
    write_board(text);
    ASSERT(ACT.open());
    ASSERT(ACT.emit(PTZ_WIDE, 0));   // toward the zoom's home stop, until it is found
    wait_idle();
    ASSERT(ACT.emit(PTZ_STOP, 0));
    ASSERT(ACT.focus_home());
    ASSERT_EQ(0, ACT.focus_pos());
    fake_forget();
    wait_idle();
    ASSERT_EQ(0, moving_bursts());
    ASSERT_EQ(0, ACT.focus_pos());
    PASS();
}

// NEAR, as soon as homing has ended and lets it through: the first burst after
// homing is tracking's, taking focus from its stop toward the curve.
static int near_at = 0;
static void near_once_homed(void) {
    if (ACT.emit(PTZ_NEAR, 0)) near_at = fake_bursts();
    else fake_at_burst(1, near_once_homed);
}

// NEAR held on a focus below stop_clear has nowhere to go. Tracking does not take
// focus out from under it: the operator holds focus where it is.
TEST held_focus_at_its_stop_is_not_tracked(void) {
    char text[1024];
    open_board();
    snprintf(text, sizeof text, "%slensStopClear=100\n", BOARD);
    write_board(text);
    near_at = 0;
    fake_at_burst(1, near_once_homed);
    ASSERT(ACT.open());
    wait_idle();
    ASSERT(near_at > 0);
    ASSERT(ACT.emit(PTZ_STOP, 0));
    wait_idle();
    for (int i = near_at; i < fake_bursts(); i++) ASSERT(fake_burst_at(i).dir[1] <= 0);
    ASSERT_EQ(12, ACT.focus_pos());
    ASSERT_EQ(12 * 20, fake_pos(1));
    PASS();
}

// A focus saved on the home stop is a saved focus like any other: homing ends
// there, and tracking keeps it.
TEST saved_focus_at_zero_is_kept(void) {
    open_board();
    fake_place(1, 0);   // where the last run left it
    ACT.seed_focus(0, 0);
    ASSERT(ACT.open());
    wait_idle();
    ASSERT(logged("homed, zoom at 0 of 1044, focus at 0 of 1550"));
    ASSERT_EQ(0, ACT.focus_pos());
    ASSERT_EQ(0, fake_pos(1));
    PASS();
}

// The zoom count, read back from the magnification the backend reported.
static int zoom_count(void) {
    pthread_mutex_lock(&t_mu);
    float mag = t_mag;
    pthread_mutex_unlock(&t_mu);
    MsLens l = MS_LENS_DEFAULT;
    l.zoom_max = 1044;
    l.mag_max = 2.9f;
    l.zoom_reversed = true;
    return ms_lens_zoom_pos_for_mag(&l, mag);
}

// The board, with zoom_out_overshoot as given (<0: the key left out), on a zoom
// gear with 25 steps of slack. Opened and homed.
#define SLACK (25 * 16)
static bool open_with_slack(int overshoot) {
    char text[1024];
    open_board();
    if (overshoot >= 0)
        snprintf(text, sizeof text, "%slensZoomOvershoot=%d\n", BOARD, overshoot);
    else
        snprintf(text, sizeof text, "%s", BOARD);
    write_board(text);
    fake_backlash(0, SLACK);
    if (!ACT.open()) return false;
    wait_idle();
    return true;
}

// Held `bursts` zoom bursts of `v`, then stopped.
static void zoom_for(enum PtzVerb v, int bursts) {
    fake_at_burst(bursts, stop_lens);
    ACT.emit(v, 0);
    wait_idle();
}

static int zoom_bursts_since(int from) {
    int n = 0;
    for (int i = from; i < fake_bursts(); i++) n += fake_burst_at(i).units[0] > 0;
    return n;
}

// The gear's slack leaves a zoom-out that many units more tele than its count.
// With an overshoot past the slack the zoom ends approached from wide, as a
// tele move leaves it: at its count less the slack, as the table was measured.
// Focus ends on the table's value for that count either way.
TEST zoom_out_overshoot_takes_up_the_slack(void) {
    MsBoard b;
    ms_board_defaults(&b);
    ASSERT(ms_board_track(&b, "0:300,522:500,1044:900"));
    for (int over = 0; over < 2; over++) {
        ASSERT(open_with_slack(over ? 40 : -1));
        zoom_for(PTZ_TELE, 20);
        ASSERT_EQ(300, zoom_count());
        ASSERT_EQ(300 * 16 - SLACK, fake_pos(0));   // a tele approach: the table's
        pthread_mutex_lock(&t_mu);
        t_zoom_starts = t_zoom_stops = 0;
        pthread_mutex_unlock(&t_mu);
        int from = fake_bursts();
        zoom_for(PTZ_WIDE, 6);
        ASSERT_EQ(210, zoom_count());
        ASSERT_EQ(over ? 210 * 16 - SLACK : 210 * 16, fake_pos(0));
        // The wide leg and the tele leg, 40 steps each.
        ASSERT_EQ(6 + (over ? 6 : 0), zoom_bursts_since(from));
        ASSERT_EQ(ms_track_focus(&b, 210), ACT.focus_pos());
        ASSERT_EQ(ms_track_focus(&b, 210) * 20, fake_pos(1));
        // One move to the core, the bounce included.
        pthread_mutex_lock(&t_mu);
        int starts = t_zoom_starts, stops = t_zoom_stops;
        pthread_mutex_unlock(&t_mu);
        ASSERT_EQ(1, starts);
        ASSERT_EQ(1, stops);
        ACT.close();
    }
    PASS();
}

// A stop during the bounce ends it where it is, and nothing starts it again.
static int t_first_stop_at;
static void stop_and_stop_again(void) {
    t_first_stop_at = fake_bursts();
    ACT.emit(PTZ_STOP, 0);
    fake_at_burst(1, stop_lens);
}

TEST a_stop_during_the_bounce_ends_it(void) {
    ASSERT(open_with_slack(40));
    zoom_for(PTZ_TELE, 20);
    fake_at_burst(6, stop_and_stop_again);
    ASSERT(ACT.emit(PTZ_WIDE, 0));
    wait_idle();
    ASSERT_EQ(1, zoom_bursts_since(t_first_stop_at));   // the wide leg's first burst
    ASSERT_EQ(210 - 15, zoom_count());
    PASS();
}

static void stop_and_fail(void) {
    ACT.emit(PTZ_STOP, 0);
    fake_strobe_fails(true);
}

// A failed burst ends the bounce: nothing else would, and the core hears the zoom
// stop while the bus is still failing. A bus that recovers is not bounced later.
TEST a_failed_burst_ends_the_bounce(void) {
    ASSERT(open_with_slack(40));
    zoom_for(PTZ_TELE, 20);
    pthread_mutex_lock(&t_mu);
    t_zoom_starts = t_zoom_stops = 0;
    pthread_mutex_unlock(&t_mu);
    fake_at_burst(6, stop_and_fail);
    ASSERT(ACT.emit(PTZ_WIDE, 0));
    int stops = 0;
    for (int i = 0; i < 200 && !stops; i++) {
        msleep(5);
        pthread_mutex_lock(&t_mu);
        stops = t_zoom_stops;
        pthread_mutex_unlock(&t_mu);
    }
    ASSERT_EQ(1, stops);
    int from = fake_bursts();
    fake_strobe_fails(false);
    wait_idle();
    ASSERT_EQ(0, zoom_bursts_since(from));
    ASSERT_EQ(210, zoom_count());
    ASSERT_EQ(210 * 16, fake_pos(0));   // the slack is left in
    PASS();
}

// A zoom-out held to the wide end has no room to go on: no bounce. One stopped a
// few steps short of it goes on as far as there is room, and comes back as far.
TEST no_bounce_at_the_wide_end(void) {
    ASSERT(open_with_slack(40));
    zoom_for(PTZ_TELE, 4);
    ASSERT(ACT.emit(PTZ_WIDE, 0));
    wait_idle();
    int from = fake_bursts();
    ASSERT(ACT.emit(PTZ_STOP, 0));
    wait_idle();
    ASSERT_EQ(0, zoom_bursts_since(from));
    ASSERT_EQ(8, zoom_count());
    zoom_for(PTZ_TELE, 2);
    from = fake_bursts();
    zoom_for(PTZ_WIDE, 1);
    ASSERT_EQ(23, zoom_count());
    ASSERT_EQ(3, zoom_bursts_since(from));   // the move, 15 of the 40 wide, 15 back
    FakeBurst wide = fake_burst_at(from + 1), back = fake_burst_at(from + 2);
    ASSERT_EQ(15 * 16, wide.units[0]);
    ASSERT_EQ(-1, wide.dir[0]);
    ASSERT_EQ(15 * 16, back.units[0]);
    ASSERT_EQ(+1, back.dir[0]);
    PASS();
}

// On a lens whose zoom homes at tele, homing takes the zoom back by driving it wide,
// which ends as a zoom-out does and is bounced like one. The zoom comes to rest at
// its saved count approached from wide, where a tele approach to that count leaves
// it, and focus is on the table for it. The core hears one move.
// The saved magnification outlives the test, so it runs last.
TEST homing_back_wide_is_bounced(void) {
    char text[1024];
    MsBoard b;
    ms_board_defaults(&b);
    ASSERT(ms_board_track(&b, "0:300,522:500,1044:900"));
    MsLens l = MS_LENS_DEFAULT;
    l.zoom_max = 1044;
    l.mag_max = 2.9f;
    open_board();
    snprintf(text, sizeof text, "%slensZoomReversed=false\nlensZoomOvershoot=40\n", BOARD);
    write_board(text);
    fake_backlash(0, SLACK);
    fake_place(0, 300 * 16);   // where the saved magnification says
    ASSERT(ACT.seed_mag(ms_lens_zoom_mag(&l, 300)));
    ASSERT(ACT.open());
    wait_idle();
    ASSERT(logged("homed, zoom at 300 of 1044"));
    ASSERT_EQ(300 * 16, fake_pos(0));
    ASSERT_EQ(ms_track_focus(&b, 300), ACT.focus_pos());
    ASSERT_EQ(ms_track_focus(&b, 300) * 20, fake_pos(1));
    // From the end: the tele leg, then the return and the wide leg as one run.
    int up = 0, down = 0;
    for (int i = fake_bursts() - 1; i >= 0; i--) {
        FakeBurst z = fake_burst_at(i);
        if (!z.units[0]) continue;
        if (z.dir[0] < 0 && up) break;
        if (z.dir[0] < 0) down += z.units[0];
        else up += z.units[0];
    }
    ASSERT_EQ(40 * 16, down);
    ASSERT_EQ((300 + 40) * 16, up);
    pthread_mutex_lock(&t_mu);
    int starts = t_zoom_starts, stops = t_zoom_stops;
    pthread_mutex_unlock(&t_mu);
    ASSERT_EQ(2, starts);   // the seek into the stop, then the return with its bounce
    ASSERT_EQ(2, stops);
    PASS();
}

TEST board_needs_its_bus(void) {
    open_board();
    fake_device_present(false);
    ASSERT_FALSE(ACT.open());
    fake_device_present(true);
    ASSERT(ACT.open());
    PASS();
}

static void wait_writes(int n) {
    for (int i = 0; i < 2000 && fake_writes() < n; i++) usleep(1000);
}

// The filter on an MS41929: one 100 ms pulse a switch, the output off after it, no
// motor turned, and nothing of it on a board that does not declare it.
TEST ircut_filter_is_pulsed(void) {
    write_board("lensHisilicon=0\nlensStrobeGpio=99\nlensResetGpio=98\nlensIrcut=1\n"
                "lensWaitStream=0\n");
    ASSERT(ACT.open());
    ASSERT(ACT.ircut_follows_night);
    ASSERT(ACT.has(PTZ_DAY));
    ASSERT_EQ(0x1E03, fake_reg(0x20));
    ASSERT_EQ(0x0000, fake_reg(0x0B));
    ASSERT_EQ(0x0004, fake_reg(0x2C));
    for (int i = 0; i < 2000 && !fake_bursts(); i++) usleep(1000);   // the rest pulse
    usleep(20000);
    const int night_first[2] = {0x0005, 0x0006};
    const enum PtzVerb verbs[2] = {PTZ_NIGHT, PTZ_DAY};
    for (int i = 0; i < 2; i++) {
        fake_forget();
        long long t0 = fake_now_us();
        ASSERT(ACT.emit(verbs[i], 0));
        wait_writes(2);
        ASSERT_EQ(2, fake_writes());
        ASSERT_EQ(0x2C, fake_write_at(0).reg);
        ASSERT_EQ((unsigned)night_first[i], fake_write_at(0).val);
        ASSERT_EQ(0x2C, fake_write_at(1).reg);
        ASSERT_EQ(0x0004, fake_write_at(1).val);
        ASSERT(fake_now_us() - t0 >= 100000);
        ASSERT_EQ(0, fake_bursts());
    }
    ACT.close();
    write_board(NULL);
    ASSERT(ACT.open());
    ASSERT_FALSE(ACT.ircut_follows_night);
    ASSERT_FALSE(ACT.has(PTZ_DAY));
    ASSERT_FALSE(ACT.emit(PTZ_DAY, 0));
    PASS();
}

// A chip that does not answer is no lens, except on an MS41929 board, whose vendor
// firmware never reads it: that one is driven blind.
TEST a_chip_that_cannot_be_read(void) {
    write_board("lensHisilicon=0\nlensStrobeGpio=99\nlensWaitStream=0\n");
    fake_deaf(true);
    bool plain = ACT.open();
    write_board("lensHisilicon=0\nlensStrobeGpio=99\nlensIrcut=1\nlensWaitStream=0\n");
    bool ircut = ACT.open();
    fake_deaf(false);
    ASSERT_FALSE(plain);
    ASSERT(ircut);
    PASS();
}

#define IRCUT_BOARD "lensHisilicon=0\nlensStrobeGpio=99\nlensIrcut=1\nlensWaitStream=0\n"

static bool open_ircut(const char *more) {
    char text[256];
    snprintf(text, sizeof text, IRCUT_BOARD "%s", more);
    write_board(text);
    if (!ACT.open()) return false;
    for (int i = 0; i < 2000 && !fake_bursts(); i++) usleep(1000);   // the rest pulse
    usleep(20000);
    fake_forget();
    return true;
}

// The filter is latching: a pulse the bus did not take is sent again by itself.
TEST ircut_pulse_is_sent_again(void) {
    ASSERT(open_ircut(""));
    fake_write_fails(0x2C, 0, 1);   // the drive; the off after it arrives
    ASSERT(ACT.emit(PTZ_NIGHT, 0));
    wait_writes(3);
    ASSERT_EQ(3, fake_writes());
    ASSERT_EQ(0x0004, fake_write_at(0).val);
    ASSERT_EQ(0x0005, fake_write_at(1).val);
    ASSERT_EQ(0x0004, fake_write_at(2).val);
    usleep(700000);
    ASSERT_EQ(3, fake_writes());   // and no more after it
    PASS();
}

// The coil must not stay on: the off is sent until it arrives.
TEST ircut_output_goes_off_later(void) {
    ASSERT(open_ircut(""));
    fake_write_fails(0x2C, 1, 7);
    ASSERT(ACT.emit(PTZ_DAY, 0));
    wait_writes(2);
    ASSERT_EQ(0x0006, fake_write_at(0).val);
    ASSERT_EQ(0x0004, fake_write_at(1).val);
    ASSERT_EQ(0x0004, fake_reg(0x2C));
    ASSERT_EQ(0, fake_resets());
    PASS();
}

// A bus that never takes the off: the chip's reset puts it off, here and at a close.
TEST ircut_output_goes_off_by_reset(void) {
    ASSERT(open_ircut("lensResetGpio=98\n"));
    fake_write_fails(0x2C, 1, -1);
    ASSERT(ACT.emit(PTZ_DAY, 0));
    for (int i = 0; i < 2000 && !fake_resets(); i++) usleep(1000);
    ASSERT_EQ(1, fake_resets());
    ASSERT_EQ(0, fake_reg(0x2C) & 3);
    usleep(50000);
    ASSERT_EQ(1, fake_resets());
    PASS();
}

// After that reset the chip is set up until it takes it, and then the current is lowered anew.
TEST ircut_reset_is_followed_by_the_setup(void) {
    ASSERT(open_ircut("lensResetGpio=98\n"));
    fake_write_fails(-1, 1, 5 * 3 + 10);   // the offs, then the writes of one setup
    ASSERT(ACT.emit(PTZ_DAY, 0));
    for (int i = 0; i < 2000 && !fake_bursts(); i++) usleep(1000);   // the rest pulse
    ASSERT_EQ(1, fake_resets());
    ASSERT_EQ(0x1E03, fake_reg(0x20));
    ASSERT_EQ(0x0087, fake_reg(0x21));
    ASSERT_EQ(0x0004, fake_reg(0x2C));
    ASSERT(fake_bursts() > 0);
    PASS();
}

// An output that cannot be put off at all: a focus request is answered, not kept waiting.
TEST ircut_fault_lets_a_focus_request_go(void) {
    ASSERT(open_ircut(""));
    fake_write_fails(0x2C, 1, -1);
    ASSERT(ACT.emit(PTZ_DAY, 0));
    wait_writes(1);
    ASSERT_FALSE(ACT.focus_home());
    PASS();
}

// The lens homes its focus for an autofocus pass: the filter does not wait for the end.
static bool s_pulsed_by_then;
static void look_at_filter(void) {
    for (int i = 0; i < fake_writes(); i++)
        if (fake_write_at(i).reg == 0x2C) s_pulsed_by_then = true;
}
static void switch_filter(void) {
    ACT.emit(PTZ_NIGHT, 0);
    fake_at_burst(2, look_at_filter);
}
TEST ircut_does_not_wait_for_focus_homing(void) {
    ASSERT(open_ircut(""));
    s_pulsed_by_then = false;
    fake_at_burst(3, switch_filter);
    ASSERT(ACT.focus_home());
    ASSERT(s_pulsed_by_then);
    ASSERT(fake_bursts() > 10);   // the homing went on after it
    PASS();
}

TEST ircut_directions_and_bit_order(void) {
    ASSERT_EQ(6, ms_ircut_drive(true, false));
    ASSERT_EQ(5, ms_ircut_drive(false, false));
    ASSERT_EQ(5, ms_ircut_drive(true, true));
    ASSERT_EQ(6, ms_ircut_drive(false, true));
    ASSERT_EQ(0x34, ms_rev8(0x2C));
    ASSERT_EQ(0x80, ms_rev8(0x01));
    for (int v = 0; v < 256; v++) ASSERT_EQ(v, ms_rev8(ms_rev8((uint8_t)v)));
    PASS();
}

SUITE(ms41908_backend_suite) {
    RUN_TEST(no_settings_are_the_hisilicon_board);
    RUN_TEST(board_settings);
    RUN_TEST(board_settings_out_of_range_are_the_defaults);
    SET_SETUP(setup, NULL);
    SET_TEARDOWN(teardown, NULL);
    RUN_TEST(no_file_writes_what_it_always_wrote);
    RUN_TEST(close_during_a_move_lowers_the_current);
    RUN_TEST(board_homes_onto_the_stops_then_the_curve);
    RUN_TEST(zoom_carries_focus_along_the_curve);
    RUN_TEST(manual_focus_is_kept_through_a_zoom_and_stops_hold);
    RUN_TEST(reopened_lens_stays_where_it_was);
    RUN_TEST(a_zoom_ratio_under_2x_is_a_lens);
    RUN_TEST(focus_backlash_is_the_boards_while_it_gives_one);
    RUN_TEST(a_timed_step_is_one_burst);
    RUN_TEST(the_next_burst_waits_for_a_timed_one);
    RUN_TEST(full_track_table_loads);
    RUN_TEST(failed_pulse_is_not_counted);
    RUN_TEST(rewired_lens_homes_again);
    RUN_TEST(a_lens_from_its_record_reports_its_own_zoom);
    RUN_TEST(focus_homed_by_a_pass_stays_put);
    RUN_TEST(held_focus_at_its_stop_is_not_tracked);
    RUN_TEST(saved_focus_at_zero_is_kept);
    RUN_TEST(board_needs_its_bus);
    RUN_TEST(ircut_filter_is_pulsed);
    RUN_TEST(ircut_pulse_is_sent_again);
    RUN_TEST(ircut_output_goes_off_later);
    RUN_TEST(ircut_output_goes_off_by_reset);
    RUN_TEST(ircut_reset_is_followed_by_the_setup);
    RUN_TEST(ircut_fault_lets_a_focus_request_go);
    RUN_TEST(ircut_does_not_wait_for_focus_homing);
    RUN_TEST(a_chip_that_cannot_be_read);
    RUN_TEST(ircut_directions_and_bit_order);
    RUN_TEST(zoom_out_overshoot_takes_up_the_slack);
    RUN_TEST(a_stop_during_the_bounce_ends_it);
    RUN_TEST(a_failed_burst_ends_the_bounce);
    RUN_TEST(no_bounce_at_the_wide_end);
    RUN_TEST(homing_back_wide_is_bounced);   // last: its saved magnification stays
}
