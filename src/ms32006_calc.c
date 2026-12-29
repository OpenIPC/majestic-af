// The ms32006 backend's logic: the board's settings, the register bytes, the
// ramp and the position arithmetic. No device and no thread; the settings come
// through settings.c, so tests/ms32006_test.c stubs the core's config.

#include "act_ms32006.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "majestic/log.h"
#include "settings.h"

void ms6_config_defaults(Ms6Config *c) {
    memset(c, 0, sizeof *c);
    // Where the one board known to carry the chip has it.
    snprintf(c->device, sizeof c->device, "/dev/i2c-2");
    c->address = 0x10;
    c->left_bit = 1;
    c->up_bit = 1;
    // 600 is the rate the vendor firmware programs at start, and 350 the rate
    // a tilt motor lifting the head was started at without stalling.
    c->speed[MS6_PAN] = 600;
    c->speed[MS6_TILT] = 600;
    c->start_speed[MS6_PAN] = 350;
    c->start_speed[MS6_TILT] = 350;
    c->ramp_steps = 60;
    c->calibrate_over = -1;
    c->calibrate = false;
    c->restore = true;
    c->calibrate_after_steps = 0;
    c->calibrate_after_idle_ms = 30000;
    snprintf(c->pos_file, sizeof c->pos_file, "%s", MS6_POS_PATH);
    snprintf(c->preset_file, sizeof c->preset_file, "%s", MS6_PRESET_PATH);
}

// A path is absolute, or it is the default; the log says which.
static void read_path(const Setting *set, char *out, size_t cap) {
    const char *v = setting_string(set);
    size_t n = strlen(v);
    if (n < 2 || n >= cap || v[0] != '/') {
        log_w("ms32006: ptz.%s='%s' is not an absolute path; using %s", set->key, v,
              set->def_str);
        v = set->def_str;
    }
    snprintf(out, cap, "%s", v);
}

// A rate of 0 is the head's own (the default already in place); any other
// outside MS6_SPEED_MIN..MAX is said and is the head's own too.
static void read_speed(const Setting *set, int *out) {
    int v = setting_int(set);
    if (v >= MS6_SPEED_MIN && v <= MS6_SPEED_MAX) {
        *out = v;
    } else if (v != 0) {
        log_w("ms32006: ptz.%s=%d is outside %d..%d; using %d", set->key, v, MS6_SPEED_MIN,
              MS6_SPEED_MAX, *out);
    }
}

void ms6_config_read(Ms6Config *c) {
    ms6_config_defaults(c);
    read_path(&SET_HEAD_DEVICE, c->device, sizeof c->device);
    c->address = setting_int(&SET_HEAD_ADDRESS);
    c->travel[MS6_PAN] = setting_int(&SET_HEAD_PAN_TRAVEL);
    c->travel[MS6_TILT] = setting_int(&SET_HEAD_TILT_TRAVEL);
    c->left_bit = setting_bool(&SET_HEAD_PAN_LEFT) ? 1 : 0;
    c->up_bit = setting_bool(&SET_HEAD_TILT_UP) ? 1 : 0;
    read_speed(&SET_HEAD_PAN_SPEED, &c->speed[MS6_PAN]);
    read_speed(&SET_HEAD_TILT_SPEED, &c->speed[MS6_TILT]);
    read_speed(&SET_HEAD_PAN_START_SPEED, &c->start_speed[MS6_PAN]);
    read_speed(&SET_HEAD_TILT_START_SPEED, &c->start_speed[MS6_TILT]);
    c->ramp_steps = setting_int(&SET_HEAD_RAMP_STEPS);
    read_speed(&SET_HEAD_PAN_CALIBRATE_SPEED, &c->calibrate_speed[MS6_PAN]);
    read_speed(&SET_HEAD_TILT_CALIBRATE_SPEED, &c->calibrate_speed[MS6_TILT]);
    c->calibrate = setting_bool(&SET_HEAD_CALIBRATE);
    c->restore = setting_bool(&SET_HEAD_RESTORE);
    c->calibrate_after_steps = setting_int(&SET_HEAD_RECALIBRATE_STEPS);
    c->calibrate_after_idle_ms = setting_int(&SET_HEAD_RECALIBRATE_IDLE_MS);
    c->calibrate_over = setting_int(&SET_HEAD_CALIBRATE_OVER);
    read_path(&SET_HEAD_POSITION_FILE, c->pos_file, sizeof c->pos_file);
    read_path(&SET_HEAD_PRESET_FILE, c->preset_file, sizeof c->preset_file);
}

int ms6_period(int hz) {
    if (hz < 1) {
        hz = 1;
    }
    long p = (MS6_CLOCK_HZ / hz) >> 7;
    return p < 1 ? 1 : p > MS6_PERIOD_MAX ? MS6_PERIOD_MAX : (int)p;
}

void ms6_period_bytes(int hz, unsigned char old_hi, unsigned char *lo, unsigned char *hi) {
    int p = ms6_period(hz);
    *lo = (unsigned char)(p & 0xFF);
    *hi = (unsigned char)((old_hi & MS6_PERIOD_KEEP) | ((p >> 8) & 0x3F));
}

long long ms6_run_us(int count, int hz) {
    if (count <= 0) {
        return 0;
    }
    return (long long)count * ms6_period(hz) * 128 * 1000000 / MS6_CLOCK_HZ;
}

unsigned char ms6_arm_byte(int dir_bit, int count) {
    return (unsigned char)(MS6_ARM | (dir_bit ? MS6_DIR : 0) | ((count >> 8) & 0x0F));
}

unsigned char ms6_count_lo(int count) { return (unsigned char)(count & 0xFF); }

unsigned char ms6_ctrl_go(unsigned char ctrl, int axis) {
    return (unsigned char)((ctrl & ~(MS6_GO(MS6_PAN) | MS6_GO(MS6_TILT))) | MS6_GO(axis));
}

unsigned char ms6_ctrl_coil(unsigned char ctrl, unsigned char coil) {
    coil &= MS6_ICR_BITS;
    if (coil == MS6_ICR_BITS) {
        coil = 0;   // the vendor firmware never sets both, and neither does this
    }
    return (unsigned char)((ctrl & ~MS6_ICR_BITS) | coil);
}

enum Ms6Health ms6_probe(int status_pan, int status_tilt) {
    if (status_pan < 0 || status_tilt < 0) {
        return MS6_SILENT;
    }
    // On the camera both status registers read 0x00 at idle whether or not the
    // clock runs, so they cannot tell a dormant chip apart. A missing clock shows
    // up as the first segment that is accepted and never run.
    return (status_pan | status_tilt) & MS6_ST_HOT ? MS6_HOT : MS6_HEALTHY;
}

bool ms6_status_running(int status) { return status >= 0 && (status & MS6_ST_RUNNING); }

const char *ms6_health_text(enum Ms6Health h) {
    switch (h) {
    case MS6_HEALTHY: return "runs";
    case MS6_DORMANT: return "answers and does not run: no 15 MHz reference clock";
    case MS6_SILENT: return "does not answer";
    case MS6_HOT: return "is over temperature and has switched its outputs off";
    default: return "did not end a move";
    }
}

bool ms6_verb_dirs(enum PtzVerb v, int dir[MS6_AXES]) {
    return ptz_verb_dirs(v, &dir[MS6_PAN], &dir[MS6_TILT]) && (dir[MS6_PAN] || dir[MS6_TILT]);
}

int ms6_dir_bit(const Ms6Config *c, int axis, int dir) {
    if (axis == MS6_PAN) {
        return dir < 0 ? c->left_bit : !c->left_bit;
    }
    return dir > 0 ? c->up_bit : !c->up_bit;
}

int ms6_speed_hz(const Ms6Config *c, int axis, int speed) {
    int top = c->speed[axis];
    if (speed <= 0 || speed >= 63) {
        return top;
    }
    int hz = (int)((long)top * speed / 63);
    return hz < MS6_SPEED_MIN ? MS6_SPEED_MIN : hz;
}

int ms6_calibrate_hz(const Ms6Config *c, int axis) {
    if (c->calibrate_speed[axis] > 0) {
        return c->calibrate_speed[axis];
    }
    int hz = axis == MS6_TILT ? 400 : 600;
    return hz < c->speed[axis] ? hz : c->speed[axis];
}

static int isqrt(long long x) {
    if (x <= 0) {
        return 0;
    }
    long long r = x, next = (x + 1) / 2;
    while (next < r) {
        r = next;
        next = (r + x / r) / 2;
    }
    return (int)r;
}

// How much the square of the rate changes per step, which is what a constant
// acceleration keeps the same. 0 when the board has no ramp.
static long long slope(const Ms6Config *c, int axis) {
    long long v0 = c->start_speed[axis], v1 = ms6_calibrate_hz(c, axis);
    v1 = v1 > c->speed[axis] ? v1 : c->speed[axis];
    return c->ramp_steps > 0 && v1 > v0 ? (v1 * v1 - v0 * v0 + c->ramp_steps - 1) / c->ramp_steps
                                        : 0;
}

int ms6_brake_steps(const Ms6Config *c, int axis, int hz) {
    long long v0 = c->start_speed[axis], k = slope(c, axis);
    return k > 0 && hz > v0 ? (int)(((long long)hz * hz - v0 * v0 + k - 1) / k) : 0;
}

// The rate `n` steps on from `now_hz` toward `top_hz`, and no higher than one
// the axis can come down from in the `left` steps that remain after those.
static int rate_after(const Ms6Config *c, int axis, int top_hz, int now_hz, int n, int left) {
    long long v0 = c->start_speed[axis], k = slope(c, axis);
    if (k == 0) {
        return top_hz;
    }
    long long from = now_hz > 0 ? now_hz : v0;
    int hz = top_hz;
    if (from < top_hz) {
        int up = isqrt(from * from + k * n) + 1;   // the lost fraction must not hold it down
        hz = up < hz ? up : hz;
    } else if (from > top_hz && from > v0) {
        int down = isqrt(from * from - k * n);
        hz = down > hz ? down : hz;
    }
    if (left >= 0) {
        int end = isqrt(v0 * v0 + k * (left > n ? left - n : 0));
        hz = end < hz ? end : hz;
    }
    return hz;
}

Ms6Segment ms6_plan(const Ms6Config *c, int axis, int top_hz, int now_hz, int left) {
    Ms6Segment s = {0, top_hz, top_hz};
    if (left == 0) {
        return s;
    }
    // The rate halfway through the segment, whose length depends on the rate.
    s.hz = rate_after(c, axis, top_hz, now_hz, 0, left);
    long n = (long)s.hz * MS6_SEGMENT_MS / 1000;
    s.hz = rate_after(c, axis, top_hz, now_hz, (int)(n / 2), left);
    n = (long)s.hz * MS6_SEGMENT_MS / 1000;
    if (n < 1) {
        n = 1;
    }
    if (n > MS6_COUNT_MAX) {
        n = MS6_COUNT_MAX;
    }
    // A remainder too short for a segment of its own goes with this one.
    if (left > 0 && left - n < (long)s.hz * MS6_SEEN_MS / 1000 + 1) {
        n = left;
    }
    s.count = (int)n;
    s.end_hz = rate_after(c, axis, top_hz, now_hz, s.count, left);
    if (n * 1000 < (long)s.hz * MS6_SEEN_MS) {
        // A millisecond to spare: the period's shift rounds the rate up.
        int slow = (int)(n * 1000 / (MS6_SEEN_MS + 1));
        s.hz = s.end_hz = slow < MS6_SPEED_MIN ? MS6_SPEED_MIN : slow;
    }
    return s;
}

long ms6_step_ms(const Ms6Config *c, int axis, int speed) {
    int hz = ms6_speed_hz(c, axis, speed);
    if (c->ramp_steps > 0 && c->start_speed[axis] < hz) {
        hz = c->start_speed[axis];
    }
    return (long)((ms6_run_us(1, hz) + 999) / 1000);
}

int ms6_clamp(int pos, int dir, int want, int travel) {
    if (want <= 0) {
        return 0;
    }
    if (travel <= 0) {
        return want;
    }
    int room = dir > 0 ? travel - pos : pos;
    if (room <= 0) {
        return 0;
    }
    return want < room ? want : room;
}

int ms6_calibrate_steps(int travel) { return travel > 0 ? travel + travel / 8 + 8 : 0; }

int ms6_seek_steps(const Ms6Config *c, int axis) {
    int travel = c->travel[axis];
    if (travel <= 0 || c->calibrate_over < 0) {
        return ms6_calibrate_steps(travel);
    }
    return travel + c->calibrate_over;
}

long long ms6_move_max_us(long long run_us) {
    return 2 * MS6_STUCK_MS * 1000LL + MS6_STUCK_TIMES * run_us + MS6_MOVE_SLACK_MS * 1000LL;
}

// `steps` of `axis` toward `top_hz` from rest, as the stepping thread runs them.
static long long counted_us(const Ms6Config *c, int axis, int top_hz, int steps) {
    long long us = 0;
    int hz = 0;
    for (int done = 0; done < steps;) {
        Ms6Segment s = ms6_plan(c, axis, top_hz, hz, steps - done);
        if (s.count <= 0) {
            break;
        }
        us += ms6_run_us(s.count, s.hz);
        done += s.count;
        hz = s.end_hz;
    }
    return us;
}

long ms6_turn_ms(const Ms6Config *c, int axis) {
    int top = c->speed[axis];
    int past = 2 * top * MS6_SEGMENT_MS / 1000 + ms6_brake_steps(c, axis, top);
    // Braking over them takes no longer than running them from rest to rest.
    return (long)((2 * counted_us(c, axis, top, past) + 999) / 1000);
}

long ms6_calibrate_ms(const Ms6Config *c, int axis) {
    int travel = c->travel[axis];
    if (travel <= 0) {
        return 0;
    }
    long long us = ms6_move_max_us(counted_us(c, axis, ms6_calibrate_hz(c, axis),
                                              ms6_seek_steps(c, axis))) +
                   ms6_move_max_us(counted_us(c, axis, c->speed[axis], travel));
    return (long)((us + 999) / 1000);
}

double ms6_norm_pos(const Ms6Config *c, int axis, int pos) {
    int travel = c->travel[axis];
    if (travel <= 0) {
        return 0.0;
    }
    double u = 2.0 * pos / travel - 1.0;
    return u < -1.0 ? -1.0 : u > 1.0 ? 1.0 : u;
}

int ms6_parse_pos(const Ms6Config *c, const char *line, int pos[MS6_AXES],
                  bool known[MS6_AXES]) {
    int v[MS6_AXES];
    int n = 0;
    bool parsed = sscanf(line, "%d %d", &v[MS6_PAN], &v[MS6_TILT]) == 2;
    for (int a = 0; a < MS6_AXES; a++) {
        known[a] = parsed && c->travel[a] > 0 && v[a] >= 0 && v[a] <= c->travel[a];
        if (known[a]) {
            pos[a] = v[a];
            n++;
        }
    }
    return n;
}

bool ms6_parse_preset(const Ms6Config *c, const char *line, int *n, int pos[MS6_AXES],
                      bool known[MS6_AXES]) {
    int num, used = 0;
    if (sscanf(line, "%d%n", &num, &used) != 1 || num < 1 || num > MS6_PRESETS) {
        return false;
    }
    *n = num;
    return ms6_parse_pos(c, line + used, pos, known) > 0;
}
