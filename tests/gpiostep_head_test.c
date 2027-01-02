// The gpiostep backend with its stepping thread, against a head that only counts
// the steps it is told to make: what a stop, a close and a reopen do to homing.

#include <greatest.h>

#include <stdarg.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <unistd.h>

#include <fcntl.h>
#include <sys/ioctl.h>

#include "config_stub.h"

static int fake_open(const char *path, int flags);
static int fake_ioctl(int fd, unsigned long req, const void *arg);
#define open(path, flags) fake_open(path, flags)
#define ioctl(fd, req, arg) fake_ioctl(fd, req, arg)
#include "act_gpiostep.c"
#undef open
#undef ioctl

#define ACT (&act_gpiostep)

void log_log(enum LogType level, const char *file, int line, const char *func,
             const char *fmt, ...) {
    (void)level;
    (void)file;
    (void)line;
    (void)func;
    (void)fmt;
}
void ptz_motion_report(int moving, int axis, long upper_ms) {
    (void)moving;
    (void)axis;
    (void)upper_ms;
}

static atomic_int moves;   // ioctls made: chunks of the seek, then of moves
static atomic_int at_pan, at_tilt;   // where the coils have turned the head, stops included
static atomic_bool broken;  // the motor refuses every move
static atomic_int hold_at; // the ioctl of this number waits until it is 0 again
static void turn(atomic_int *at, int by, int travel) {
    int to = atomic_load(at) + by;
    atomic_store(at, to < 0 ? 0 : to > travel ? travel : to);
}
static int fake_open(const char *path, int flags) {
    (void)path;
    (void)flags;
    return dup(0);
}
static int fake_ioctl(int fd, unsigned long req, const void *arg) {
    (void)fd;
    (void)req;
    const struct gpiostep_move *m = arg;
    if (atomic_load(&broken)) {
        errno = EIO;
        return -1;
    }
    turn(&at_pan, m->pan, 406);
    turn(&at_tilt, m->tilt, 144);
    int n = atomic_fetch_add(&moves, 1) + 1;
    do {
        usleep(1000);
    } while (n == atomic_load(&hold_at));
    return 0;
}

static bool known(void) {
    double pan, tilt;
    bool p = false, t = false;
    ACT->position(&pan, &tilt, &p, &t);
    return p && t;
}
static bool within(bool (*what)(void), int ms) {
    for (int i = 0; i < ms && !what(); i++) {
        usleep(1000);
    }
    return what();
}
static bool homing(void) { return atomic_load(&moves) >= 3; }

static bool closing(void) {
    pthread_mutex_lock(&s_mu);
    bool r = !s_run;
    pthread_mutex_unlock(&s_mu);
    return r;
}
static void *closer(void *arg) {
    (void)arg;
    ACT->close();
    return NULL;
}

// Whatever a test left, its failed assertion included.
static void clean(void *arg) {
    (void)arg;
    atomic_store(&hold_at, 0);
    atomic_store(&broken, false);
    ACT->close();
}

static bool held(void) { return atomic_load(&moves) >= atomic_load(&hold_at); }

static bool idle(void) {
    pthread_mutex_lock(&s_mu);
    bool r = !s_starting && !s_homing && !s_goto && !s_dir[GS_PAN] && !s_dir[GS_TILT] &&
             !s_told_moving && !s_presets_dirty;
    pthread_mutex_unlock(&s_mu);
    return r;
}
static bool at(int pan, int tilt) {
    return within(idle, 5000) && atomic_load(&at_pan) == pan && atomic_load(&at_tilt) == tilt;
}
static bool next_boot(void) {
    ACT->close();
    unlink(GS_POS_PATH);
    return (ACT->open)() && within(known, 5000);
}

static void fresh(void) {
    unlink(GS_POS_PATH);
    unlink(GS_PRESET_PATH);
    atomic_store(&at_pan, 300);   // wherever it was left
    atomic_store(&at_tilt, 20);
    atomic_store(&moves, 0);
    cfg_lines("headPanTravel=406\nheadTiltTravel=144\nheadCalibrate=true\n");
}

TEST a_stop_leaves_homing_to_finish(void) {
    fresh();
    ASSERT((ACT->open)());
    ASSERT(within(homing, 2000));
    ASSERT_FALSEm("a move waits for homing", ACT->emit(PTZ_LEFT, 0));
    ASSERT(ACT->emit(PTZ_STOP, 0));   // the button let go
    ASSERT_FALSE(known());
    ASSERTm("homing did not finish after a stop", within(known, 5000));
    ASSERTm("the head refuses moves after a stop", ACT->move_steps(PTZ_LEFT, 5, 0));
    ASSERT(ACT->move_steps(PTZ_UP, 5, 0));
    PASS();
}

// The motor is held in the middle of the seek until the close has begun, so what
// comes after it does not depend on which thread runs first.
TEST a_close_ends_homing_and_the_next_open_homes(void) {
    fresh();
    atomic_store(&hold_at, 3);
    ASSERT((ACT->open)());
    ASSERT(within(homing, 2000));
    pthread_t t;
    ASSERT_EQ(0, pthread_create(&t, NULL, closer, NULL));
    bool begun = within(closing, 2000);
    atomic_store(&hold_at, 0);
    pthread_join(t, NULL);
    ASSERT(begun);
    ASSERT_EQm("the seek outlived the close", 3, atomic_load(&moves));
    ASSERT_FALSE(known());
    ASSERT((ACT->open)());
    ASSERT(within(known, 5000));
    ASSERT(ACT->emit(PTZ_RIGHT, 0));
    PASS();
}

TEST a_preset_brings_the_head_back(void) {
    fresh();
    ASSERT_FALSE(ACT->has_presets());
    ASSERT((ACT->open)());
    ASSERT(ACT->has_presets());
    ASSERT(within(known, 5000));
    ASSERT(at(203, 72));
    ASSERT_FALSEm("a preset nobody stored", ACT->preset(PTZ_PRESET_GO, 2));
    ASSERT(ACT->move_steps(PTZ_LEFT, 31, 0));
    ASSERT(ACT->move_steps(PTZ_UP, 9, 0));
    ASSERT(at(234, 81));
    ASSERT(ACT->preset(PTZ_PRESET_SET, 2));
    ASSERT(ACT->preset(PTZ_PRESET_GO, 1));   // home is the middle until it is stored
    ASSERT(at(203, 72));
    ASSERT(ACT->preset(PTZ_PRESET_GO, 2));
    ASSERT(at(234, 81));
    ASSERT(ACT->preset(PTZ_PRESET_CLEAR, 2));
    ASSERT_FALSE(ACT->preset(PTZ_PRESET_GO, 2));
    ASSERT_FALSE(ACT->preset(PTZ_PRESET_SET, 0));
    ASSERT_FALSE(ACT->preset(PTZ_PRESET_SET, GS_PRESETS + 1));
    PASS();
}

TEST the_seek_at_boot_ends_at_home(void) {
    fresh();
    ASSERT((ACT->open)());
    ASSERT(within(known, 5000));
    ASSERT(ACT->move_steps(PTZ_RIGHT, 40, 0));
    ASSERT(ACT->move_steps(PTZ_DOWN, 11, 0));
    ASSERT(at(163, 61));
    ASSERT(ACT->preset(PTZ_PRESET_SET, 1));
    ASSERT(ACT->preset(PTZ_PRESET_SET, 7));
    ASSERT(next_boot());
    ASSERT(at(163, 61));
    ASSERT(ACT->preset(PTZ_PRESET_CLEAR, 1));
    ASSERT(next_boot());
    ASSERT(at(203, 72));
    ASSERTm("preset 7 did not outlast the boots", ACT->preset(PTZ_PRESET_GO, 7));
    ASSERT(at(163, 61));
    PASS();
}

TEST presets_wait_for_homing(void) {
    fresh();
    atomic_store(&hold_at, 3);
    ASSERT((ACT->open)());
    ASSERT(within(held, 2000));
    ASSERT(ACT->calibrating());
    ASSERT(ACT->has_presets());
    ASSERT_FALSE(ACT->preset(PTZ_PRESET_SET, 1));
    ASSERT_FALSE(ACT->preset(PTZ_PRESET_GO, 1));
    ASSERT_FALSE(ACT->preset(PTZ_PRESET_CLEAR, 1));
    atomic_store(&hold_at, 0);
    ASSERT(within(known, 5000));
    ASSERT(at(203, 72));
    ASSERT_FALSE(ACT->calibrating());
    PASS();
}

TEST no_presets_where_homing_failed(void) {
    fresh();
    atomic_store(&broken, true);
    ASSERT((ACT->open)());
    ASSERT(within(idle, 5000));
    ASSERT_FALSE(ACT->has_presets());
    ASSERT_FALSE(ACT->calibrating());
    PASS();
}

// Start a go-to home and hold the motor on its sixth chunk.
static bool go_home_held(void) {
    atomic_store(&hold_at, atomic_load(&moves) + 6);
    return ACT->preset(PTZ_PRESET_GO, 1) && within(held, 2000);
}

TEST a_command_takes_the_head_from_a_go_to(void) {
    fresh();
    ASSERT((ACT->open)());
    ASSERT(within(known, 5000));
    ASSERT(ACT->move_steps(PTZ_LEFT, 150, 0));
    ASSERT(ACT->move_steps(PTZ_UP, 60, 0));
    ASSERT(at(353, 132));
    ASSERT(go_home_held());
    ASSERT_FALSEm("a preset stored on the way", ACT->preset(PTZ_PRESET_SET, 3));
    ASSERT(ACT->emit(PTZ_STOP, 0));
    atomic_store(&hold_at, 0);
    ASSERT(within(idle, 5000));
    ASSERT(atomic_load(&at_tilt) > 72 && atomic_load(&at_pan) > 203);

    ASSERT(go_home_held());
    ASSERT(ACT->move_steps(PTZ_LEFT, 4, 0));   // pan only: the go-to's tilt ends as well
    atomic_store(&hold_at, 0);
    ASSERT(within(idle, 5000));
    ASSERT(atomic_load(&at_tilt) > 72);
    PASS();
}

TEST a_clear_leaves_a_go_to_its_target(void) {
    fresh();
    ASSERT((ACT->open)());
    ASSERT(within(known, 5000));
    ASSERT(ACT->preset(PTZ_PRESET_SET, 4));
    atomic_store(&hold_at, atomic_load(&moves) + 1);
    ASSERT(ACT->move_steps(PTZ_LEFT, 50, 0));
    ASSERT(within(held, 2000));
    ASSERT(ACT->preset(PTZ_PRESET_GO, 4));   // waits for the chunk the motor is on
    ASSERT(ACT->preset(PTZ_PRESET_CLEAR, 4));
    atomic_store(&hold_at, 0);
    ASSERT(at(203, 72));
    PASS();
}

TEST it_counts_until_the_last_step(void) {
    fresh();
    ASSERT((ACT->open)());
    ASSERT(within(known, 5000));
    ASSERT_EQ(0, ACT->steps_left());
    atomic_store(&hold_at, atomic_load(&moves) + 2);
    ASSERT(ACT->move_steps(PTZ_LEFT, 20, 0));
    ASSERT(within(held, 2000));
    int left = ACT->steps_left();
    ASSERT(left > 0 && left <= 20);
    atomic_store(&hold_at, 0);
    ASSERT(at(223, 72));
    ASSERT_EQ(0, ACT->steps_left());
    ASSERT(ACT->move_steps(PTZ_UP, 200, 0));   // further than the head goes
    ASSERT(at(223, 144));
    ASSERT_EQm("still counting at the stop", 0, ACT->steps_left());
    atomic_store(&hold_at, atomic_load(&moves) + 1);
    ASSERT(ACT->emit(PTZ_RIGHT, 0));
    ASSERT(within(held, 2000));
    ASSERT_EQm("a held direction is not a count", 0, ACT->steps_left());
    ASSERT(ACT->emit(PTZ_STOP, 0));
    PASS();
}

GREATEST_MAIN_DEFS();
int main(int argc, char **argv) {
    GREATEST_MAIN_BEGIN();
    SET_TEARDOWN(clean, NULL);
    RUN_TEST(a_stop_leaves_homing_to_finish);
    RUN_TEST(a_close_ends_homing_and_the_next_open_homes);
    RUN_TEST(a_preset_brings_the_head_back);
    RUN_TEST(the_seek_at_boot_ends_at_home);
    RUN_TEST(presets_wait_for_homing);
    RUN_TEST(no_presets_where_homing_failed);
    RUN_TEST(a_command_takes_the_head_from_a_go_to);
    RUN_TEST(a_clear_leaves_a_go_to_its_target);
    RUN_TEST(it_counts_until_the_last_step);
    unlink(GS_POS_PATH);
    unlink(GS_PRESET_PATH);
    GREATEST_MAIN_END();
}
