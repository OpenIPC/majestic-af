// act_kmotor — the Xiongmai V200 series' pan/tilt heads, through their motor
// driver: the vendor's kmotor.ko or OpenIPC/openxiongmai's open_motor.ko, both
// /dev/motor with the same ioctls (include/act_kmotor.h).
//
// The driver steps both coils itself from a hardware timer, so this backend is
// thin: a verb is one ioctl that starts a move (or a stop), and the driver runs
// it until the next command or the end of the travel. The ioctl only queues the
// command for the driver's own thread, so emit() never blocks, as the vtable
// asks. The eight directions are the driver's own commands, diagonals included.
//
// Where the head is comes from the driver's step count, which means something
// only after its end-to-end sweep has driven both axes into their low ends.
// The module runs that sweep at load unless it is given auto_test=0 (the
// vendor's loader passes 0); with 0 the count starts wherever the head happens
// to be, so no position is claimed. The sweep is not started from here: it
// blocks until it is over and ignores a stop, so a reload of majestic would
// wait out a whole sweep.

#include "act_kmotor.h"
#include "actuator.h"

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <majestic/log.h>

static pthread_mutex_t k_mu = PTHREAD_MUTEX_INITIALIZER;
static int k_fd = -1;
static bool k_swept = false;  // the driver swept the head at load: its count is a position
static uint32_t k_max[2];     // each axis's travel in steps, from the driver; 0 until read
static int k_last_errno = 0;  // the last refusal said, so a held button logs once
static int k_open_errno = 0;  // the last open failure said: the motion layer retries an
                              // open on every press, and one line per press floods the log

// Whether the module that owns /dev/motor ran its sweep at load.
static bool swept_at_load(void) {
    static const char *const params[] = {
        "/sys/module/open_motor/parameters/auto_test",
        "/sys/module/kmotor/parameters/auto_test",
    };
    for (size_t i = 0; i < sizeof params / sizeof *params; i++) {
        FILE *f = fopen(params[i], "r");
        if (!f) {
            continue;
        }
        int v = 0;
        bool read = fscanf(f, "%d", &v) == 1;
        fclose(f);
        return read && v != 0;
    }
    return false;
}

// Each axis's travel, from the driver, into k_max; under k_mu. False if the
// driver did not say, which leaves k_max as it was (0 before a first answer),
// so the next position read asks again rather than a failure sticking.
static bool read_travel_locked(void) {
    uint32_t info[6] = {0};
    if (k_fd < 0 || ioctl(k_fd, KM_IOC_INFO, info) != 0) {
        return false;
    }
    k_max[0] = info[1];
    k_max[1] = info[2];
    return true;
}

static bool km_open(void) {
    int fd = open(KM_DEV, O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        pthread_mutex_lock(&k_mu);
        bool said = errno == k_open_errno;
        k_open_errno = errno;
        pthread_mutex_unlock(&k_mu);
        if (!said) {
            log_w("kmotor: %s: %s (is the motor module loaded? motor_params in the "
                  "boot environment loads it)", KM_DEV, strerror(errno));
        }
        return false;
    }
    pthread_mutex_lock(&k_mu);
    k_fd = fd;
    k_open_errno = 0;
    k_last_errno = 0;
    k_max[0] = k_max[1] = 0;
    bool have_info = read_travel_locked();
    k_swept = swept_at_load();
    uint32_t max0 = k_max[0], max1 = k_max[1];
    pthread_mutex_unlock(&k_mu);
    log_i("kmotor: pan/tilt head on %s, travel %u x %u steps%s, position %s", KM_DEV,
          max0, max1, have_info ? "" : " (not read yet)",
          k_swept ? "known (swept at load)" : "not known (no sweep at load)");
    return true;
}

static void km_close(void) {
    pthread_mutex_lock(&k_mu);
    if (k_fd >= 0) {
        // The driver runs a move until it is told otherwise, and nothing will
        // tell it once this closes: the stop is tried twice and a refusal said.
        struct km_cmd c;
        km_make_cmd(PTZ_STOP, 0, &c);
        if (ioctl(k_fd, KM_IOC_CMD, &c) != 0 && ioctl(k_fd, KM_IOC_CMD, &c) != 0) {
            log_e("kmotor: the driver refused the stop at close (%s): the head may "
                  "run on to the end of its travel", strerror(errno));
        }
        close(k_fd);
        k_fd = -1;
    }
    pthread_mutex_unlock(&k_mu);
}

static bool km_emit(enum PtzVerb v, int speed) {
    struct km_cmd c;
    if (!km_make_cmd(v, speed, &c)) {
        return false;
    }
    pthread_mutex_lock(&k_mu);
    bool ok = k_fd >= 0 && ioctl(k_fd, KM_IOC_CMD, &c) == 0;
    if (!ok && k_fd >= 0 && errno != k_last_errno) {
        // EBUSY: the driver is still sweeping the head at load, or scanning
        k_last_errno = errno;
        log_w("kmotor: the driver refused command %#x: %s", c.c, strerror(errno));
    } else if (ok) {
        k_last_errno = 0;
    }
    pthread_mutex_unlock(&k_mu);
    return ok;
}

static bool km_position(double *pan, double *tilt, bool *pan_known, bool *tilt_known) {
    uint32_t st[6] = {0};
    pthread_mutex_lock(&k_mu);
    if (k_fd >= 0 && k_swept && (!k_max[0] || !k_max[1])) {
        read_travel_locked();   // the read at open failed: ask again
    }
    bool ok = k_fd >= 0 && k_swept && ioctl(k_fd, KM_IOC_STATUS, st) == 0;
    uint32_t max[2] = {k_max[0], k_max[1]};
    pthread_mutex_unlock(&k_mu);
    *pan_known = ok && km_norm_pos(st[1], max[0], pan);
    *tilt_known = ok && km_norm_pos(st[2], max[1], tilt);
    return *pan_known || *tilt_known;
}

static bool km_has(enum PtzVerb v) { return km_verb_cmd(v) != 0; }

static const char *km_proto_name(void) { return "kmotor"; }
static bool km_wake_noop(void) { return true; }  // nothing to wake
static int km_fd_none(void) { return -1; }       // no UART: the zoom reader stays off

const Actuator act_kmotor = {
    .name = "kmotor",
    .reports_motion = false,  // motion.c reports from the verbs
    .honours_speed = true,
    .proto_name = km_proto_name,
    .open = km_open,
    .close = km_close,
    .emit = km_emit,
    .position = km_position,
    .has = km_has,
    .wake_blob = km_wake_noop,
    .wake = km_wake_noop,
    .fd = km_fd_none,
    .derives_mag = false,  // no zoom, so no magnification from anywhere
};
