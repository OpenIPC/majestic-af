// ms32006_harness: drive the ms32006 backend through its Actuator vtable on a
// camera (or an emulator) where majestic cannot load the plugin.
//
// It links src/act_ms32006.c and src/ms32006_calc.c with stand-ins for what
// the plugin would get from motion.c and majestic: the log and the motion
// report, both printed. The commands come from the command line, one per
// argument, and run in order:
//
//   open | close
//   left | right | up | down | stop | day | night   (emit, at the board's rate)
//   steps:<verb>:<n>[:<speed>]                       (move_steps)
//   speed:<verb>:<speed>                             (emit at a speed, 1..63)
//   wait:<ms>
//   pos                                              (position)
//   stepms:<verb>[:<speed>]                          (step_ms)
//
// Every line it prints starts with a monotonic time in ms. With -t the chip is
// reached through a copy of the backend's own I2C framing that also prints
// every register read and write.
//
// Built statically for the camera:
//   arm-linux-gcc -static -O2 -Iinclude -DFILE_BASENAME='"ms32006"'
//       -o ms32006_harness tools/ms32006_harness.c src/act_ms32006.c
//       src/ms32006_calc.c src/proto.c -lpthread

#include "act_ms32006.h"
#include "actuator.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#include <majestic/log.h>

extern const Actuator act_ms32006;

static long long now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000LL + ts.tv_nsec / 1000000;
}

static long long t0;

static void say(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    printf("%7lld ", now_ms() - t0);
    vprintf(fmt, ap);
    putchar('\n');
    fflush(stdout);
    va_end(ap);
}

// ---- what the plugin would get from majestic and motion.c --------------------

void log_log(enum LogType level, const char *file, int line, const char *func, const char *fmt,
             ...) {
    static const char *names[] = {
#ifndef NDEBUG
        "T",
#endif
        "V", "D", "I", "W", "E", "F"};
    (void)file;
    (void)line;
    (void)func;
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    say("log %s %s", names[level], buf);
}

void ptz_motion_report(int moving, int axis, long upper_ms) {
    say("motion moving=%d axis=%d upper_ms=%ld", moving, axis, upper_ms);
}

// ---- a traced copy of the backend's I2C framing --------------------------------

static int t_fd = -1;

static bool t_open(const char *device, int address) {
    t_fd = open(device, O_RDWR | O_CLOEXEC);
    if (t_fd < 0 || ioctl(t_fd, I2C_SLAVE_FORCE, address) < 0) {
        say("i2c open %s 0x%02x failed: %s", device, address, strerror(errno));
        return false;
    }
    return true;
}

static void t_close(void) {
    if (t_fd >= 0) {
        close(t_fd);
        t_fd = -1;
    }
}

static int t_xfer(unsigned char rw, unsigned char reg, union i2c_smbus_data *d) {
    struct i2c_smbus_ioctl_data a = {
        .read_write = rw, .command = reg, .size = I2C_SMBUS_I2C_BLOCK_DATA, .data = d};
    return ioctl(t_fd, I2C_SMBUS, &a);
}

static int t_read(unsigned char reg) {
    union i2c_smbus_data d;
    memset(&d, 0, sizeof d);
    d.block[0] = 1;
    int v = t_xfer(I2C_SMBUS_READ, reg, &d) < 0 || d.block[0] != 1 ? -1 : d.block[1];
    say("rd %02x = %02x", reg, v & 0xff);
    return v;
}

static bool t_write(unsigned char reg, unsigned char val) {
    union i2c_smbus_data d;
    memset(&d, 0, sizeof d);
    d.block[0] = 1;
    d.block[1] = val;
    bool ok = t_xfer(I2C_SMBUS_WRITE, reg, &d) >= 0;
    say("wr %02x : %02x%s", reg, val, ok ? "" : " FAILED");
    return ok;
}

static void t_sleep(long ms) {
    struct timespec ts = {ms / 1000, (ms % 1000) * 1000000L};
    while (nanosleep(&ts, &ts) < 0 && errno == EINTR) {
    }
}

static const Ms6Io traced = {t_open, t_close, t_read, t_write, now_ms, t_sleep};

// ---- the commands ------------------------------------------------------------

static bool verb(const char *s, enum PtzVerb *v) {
    static const struct {
        const char *name;
        enum PtzVerb v;
    } t[] = {{"left", PTZ_LEFT}, {"right", PTZ_RIGHT}, {"up", PTZ_UP},     {"down", PTZ_DOWN},
             {"stop", PTZ_STOP}, {"day", PTZ_DAY},     {"night", PTZ_NIGHT}};
    for (size_t i = 0; i < sizeof t / sizeof t[0]; i++) {
        if (!strcmp(s, t[i].name)) {
            *v = t[i].v;
            return true;
        }
    }
    return false;
}

static bool run(const Actuator *a, char *cmd) {
    char *f[4] = {0};
    int n = 0;
    for (char *p = strtok(cmd, ":"); p && n < 4; p = strtok(NULL, ":")) {
        f[n++] = p;
    }
    enum PtzVerb v;
    if (!strcmp(f[0], "open")) {
        say("open -> %d", a->open());
    } else if (!strcmp(f[0], "close")) {
        a->close();
        say("closed");
    } else if (!strcmp(f[0], "wait") && n == 2) {
        t_sleep(atol(f[1]));
    } else if (!strcmp(f[0], "pos")) {
        double p = 0, t = 0;
        bool pk = false, tk = false;
        bool any = a->position(&p, &t, &pk, &tk);
        say("position -> %d pan=%s%.5f tilt=%s%.5f", any, pk ? "" : "?", p, tk ? "" : "?", t);
    } else if (!strcmp(f[0], "steps") && n >= 3 && verb(f[1], &v)) {
        int speed = n > 3 ? atoi(f[3]) : 0;
        say("move_steps %s %d speed %d -> %d", f[1], atoi(f[2]), speed,
            a->move_steps(v, atoi(f[2]), speed));
    } else if (!strcmp(f[0], "speed") && n == 3 && verb(f[1], &v)) {
        say("emit %s speed %d -> %d", f[1], atoi(f[2]), a->emit(v, atoi(f[2])));
    } else if (!strcmp(f[0], "stepms") && n >= 2 && verb(f[1], &v)) {
        say("step_ms %s -> %ld", f[1], a->step_ms(v, n > 2 ? atoi(f[2]) : 0));
    } else if (n == 1 && verb(f[0], &v)) {
        say("emit %s -> %d (admits %d)", f[0], a->emit(v, 0), a->admits(v));
    } else {
        return false;
    }
    return true;
}

int main(int argc, char **argv) {
    t0 = now_ms();
    int i = 1;
    if (i < argc && !strcmp(argv[i], "-t")) {
        ms32006_set_io(&traced);
        i++;
    }
    if (i >= argc) {
        fprintf(stderr, "usage: %s [-t] command...\n", argv[0]);
        return 2;
    }
    const Actuator *a = &act_ms32006;
    for (; i < argc; i++) {
        if (!run(a, argv[i])) {
            fprintf(stderr, "bad command: %s\n", argv[i]);
            a->close();
            return 2;
        }
    }
    return 0;
}
