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
static atomic_int hold_at; // the ioctl of this number waits until it is 0 again
static int fake_open(const char *path, int flags) {
    (void)path;
    (void)flags;
    return dup(0);
}
static int fake_ioctl(int fd, unsigned long req, const void *arg) {
    (void)fd;
    (void)req;
    (void)arg;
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
    ACT->close();
}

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

GREATEST_MAIN_DEFS();
int main(int argc, char **argv) {
    GREATEST_MAIN_BEGIN();
    SET_TEARDOWN(clean, NULL);
    RUN_TEST(a_stop_leaves_homing_to_finish);
    RUN_TEST(a_close_ends_homing_and_the_next_open_homes);
    unlink(GS_POS_PATH);
    GREATEST_MAIN_END();
}
