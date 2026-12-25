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
static int fake_open(const char *path, int flags) {
    (void)path;
    (void)flags;
    return dup(0);
}
static int fake_ioctl(int fd, unsigned long req, const void *arg) {
    (void)fd;
    (void)req;
    (void)arg;
    atomic_fetch_add(&moves, 1);
    usleep(1000);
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

static void fresh(void) {
    unlink(GS_POS_PATH);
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
    ACT->close();
    PASS();
}

TEST a_close_ends_homing_and_the_next_open_homes(void) {
    fresh();
    ASSERT((ACT->open)());
    ASSERT(within(homing, 2000));
    ACT->close();
    ASSERTm("the seek outlived the close", atomic_load(&moves) < 20);
    ASSERT_FALSE(known());
    ASSERT((ACT->open)());
    ASSERT(within(known, 5000));
    ASSERT(ACT->emit(PTZ_RIGHT, 0));
    ACT->close();
    PASS();
}

GREATEST_MAIN_DEFS();
int main(int argc, char **argv) {
    GREATEST_MAIN_BEGIN();
    RUN_TEST(a_stop_leaves_homing_to_finish);
    RUN_TEST(a_close_ends_homing_and_the_next_open_homes);
    unlink(GS_POS_PATH);
    GREATEST_MAIN_END();
}
