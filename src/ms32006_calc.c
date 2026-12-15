// The ms32006 backend's pure logic: the board config parser, the register
// bytes, the ramp and the position arithmetic. No device, no thread, no HAL
// seam, so tests/ms32006_test.c links it with nothing stubbed.

#include "act_ms32006.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
    c->ramp_steps = 600;
    c->calibrate_over = -1;
    c->calibrate = false;
    c->restore = true;
    c->calibrate_after_steps = 0;
    c->calibrate_after_idle_ms = 30000;
    snprintf(c->pos_file, sizeof c->pos_file, "%s", MS6_POS_PATH);
    snprintf(c->preset_file, sizeof c->preset_file, "%s", MS6_PRESET_PATH);
}

static bool parse_int(const char *s, long lo, long hi, long *out) {
    char *end;
    // Decimal, or hexadecimal with 0x, the way an I2C address is usually written.
    bool hex = s[0] == '0' && (s[1] == 'x' || s[1] == 'X');
    long v = strtol(s, &end, hex ? 16 : 10);
    while (*end && isspace((unsigned char)*end)) {
        end++;
    }
    if (end == s || *end || v < lo || v > hi) {
        return false;
    }
    *out = v;
    return true;
}

// A path value: absolute, and short enough to keep whole.
static bool parse_path(const char *s, char *out, size_t cap) {
    size_t n = strlen(s);
    while (n && isspace((unsigned char)s[n - 1])) {
        n--;
    }
    if (n < 2 || n >= cap || s[0] != '/') {
        return false;
    }
    memcpy(out, s, n);
    out[n] = 0;
    return true;
}

bool ms6_config_line(Ms6Config *c, const char *line) {
    while (*line && isspace((unsigned char)*line)) {
        line++;
    }
    if (!*line || *line == '#') {
        return true;
    }
    const char *eq = strchr(line, '=');
    if (!eq) {
        return false;
    }
    size_t klen = (size_t)(eq - line);
    while (klen && isspace((unsigned char)line[klen - 1])) {
        klen--;
    }
    const char *val = eq + 1;
    while (*val && isspace((unsigned char)*val)) {
        val++;
    }

    if (klen == 6 && !strncmp(line, "device", klen)) {
        return parse_path(val, c->device, sizeof c->device);
    }
    if (klen == 8 && !strncmp(line, "pos_file", klen)) {
        return parse_path(val, c->pos_file, sizeof c->pos_file);
    }
    if (klen == 11 && !strncmp(line, "preset_file", klen)) {
        return parse_path(val, c->preset_file, sizeof c->preset_file);
    }

    // Travel up to 100000 steps: the head this was written against turns
    // 7360 and 1240 in the vendor's count, and an older measurement of the
    // same head said 18000 and 3000. Addresses are the 7-bit ones a device may
    // have. A ramp longer than a count can hold is a typo.
    static const struct {
        const char *key;
        long lo, hi;
    } keys[] = {
        {"address", 0x08, 0x77},
        {"pan_travel", 0, 100000},
        {"tilt_travel", 0, 100000},
        {"pan_left", 0, 1},
        {"tilt_up", 0, 1},
        {"pan_speed", MS6_SPEED_MIN, MS6_SPEED_MAX},
        {"tilt_speed", MS6_SPEED_MIN, MS6_SPEED_MAX},
        {"pan_start_speed", MS6_SPEED_MIN, MS6_SPEED_MAX},
        {"tilt_start_speed", MS6_SPEED_MIN, MS6_SPEED_MAX},
        {"ramp_steps", 0, MS6_RAMP_MAX},
        {"pan_calibrate_speed", MS6_SPEED_MIN, MS6_SPEED_MAX},
        {"tilt_calibrate_speed", MS6_SPEED_MIN, MS6_SPEED_MAX},
        {"calibrate", 0, 1},
        {"restore", 0, 1},
        {"calibrate_after_steps", 0, 10000000},
        {"calibrate_after_idle_ms", 1000, 3600000},
        {"calibrate_over", 0, 100000},
    };
    for (size_t i = 0; i < sizeof keys / sizeof *keys; i++) {
        if (strlen(keys[i].key) != klen || strncmp(keys[i].key, line, klen)) {
            continue;
        }
        long v;
        if (!parse_int(val, keys[i].lo, keys[i].hi, &v)) {
            return false;
        }
        switch (i) {
        case 0: c->address = (int)v; break;
        case 1: c->travel[MS6_PAN] = (int)v; break;
        case 2: c->travel[MS6_TILT] = (int)v; break;
        case 3: c->left_bit = (int)v; break;
        case 4: c->up_bit = (int)v; break;
        case 5: c->speed[MS6_PAN] = (int)v; break;
        case 6: c->speed[MS6_TILT] = (int)v; break;
        case 7: c->start_speed[MS6_PAN] = (int)v; break;
        case 8: c->start_speed[MS6_TILT] = (int)v; break;
        case 9: c->ramp_steps = (int)v; break;
        case 10: c->calibrate_speed[MS6_PAN] = (int)v; break;
        case 11: c->calibrate_speed[MS6_TILT] = (int)v; break;
        case 12: c->calibrate = v != 0; break;
        case 13: c->restore = v != 0; break;
        case 14: c->calibrate_after_steps = (int)v; break;
        case 15: c->calibrate_after_idle_ms = (int)v; break;
        case 16: c->calibrate_over = (int)v; break;
        }
        return true;
    }
    return false;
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

unsigned char ms6_arm_byte(unsigned char old, int dir_bit, int count) {
    return (unsigned char)((old & MS6_ARM_KEEP) | MS6_ARM | (dir_bit ? MS6_DIR : 0) |
                           ((count >> 8) & 0x0F));
}

unsigned char ms6_count_lo(int count) { return (unsigned char)(count & 0xFF); }

unsigned char ms6_ctrl_go(unsigned char ctrl, int axis) {
    return (unsigned char)(ctrl | MS6_GO(axis));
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
    (void)status_pan;
    (void)status_tilt;
    return MS6_HEALTHY;
}

bool ms6_status_running(int status) { return status >= 0 && (status & MS6_ST_RUNNING); }

const char *ms6_health_text(enum Ms6Health h) {
    switch (h) {
    case MS6_HEALTHY: return "runs";
    case MS6_DORMANT: return "answers and does not run: no 15 MHz reference clock";
    case MS6_SILENT: return "does not answer";
    default: return "did not end a move";
    }
}

bool ms6_verb_axis(enum PtzVerb v, int *axis, int *dir) {
    int pan, tilt;
    if (!ptz_verb_dirs(v, &pan, &tilt) || (pan && tilt) || (!pan && !tilt)) {
        return false;
    }
    *axis = pan ? MS6_PAN : MS6_TILT;
    *dir = pan ? pan : tilt;
    return true;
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

// The rate the ramp allows `n` steps from one of its ends.
static int ramp_hz(const Ms6Config *c, int axis, int top_hz, int n) {
    int start = c->start_speed[axis];
    if (c->ramp_steps <= 0 || top_hz <= start || n >= c->ramp_steps) {
        return top_hz;
    }
    return start + (int)((long)(top_hz - start) * n / c->ramp_steps);
}

Ms6Segment ms6_plan(const Ms6Config *c, int axis, int top_hz, int done, int left) {
    Ms6Segment s = {0, top_hz};
    if (left == 0) {
        return s;
    }
    int up = ramp_hz(c, axis, top_hz, done < 0 ? 0 : done);
    int down = left > 0 ? ramp_hz(c, axis, top_hz, left) : top_hz;
    s.hz = up < down ? up : down;
    long n = (long)s.hz * MS6_SEGMENT_MS / 1000;
    if (n < 1) {
        n = 1;
    }
    if (n > MS6_COUNT_MAX) {
        n = MS6_COUNT_MAX;
    }
    if (left > 0 && n > left) {
        n = left;
    }
    s.count = (int)n;
    if (n * 1000 < (long)s.hz * MS6_SEEN_MS) {
        // A millisecond to spare: the period's shift rounds the rate up.
        int slow = (int)(n * 1000 / (MS6_SEEN_MS + 1));
        s.hz = slow < MS6_SPEED_MIN ? MS6_SPEED_MIN : slow;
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

long long ms6_segment_max_us(Ms6Segment s) {
    return MS6_STUCK_MS * 1000LL + MS6_STUCK_TIMES * ms6_run_us(s.count, s.hz) +
           MS6_STUCK_MS * 1000LL + MS6_SEGMENT_SLACK_MS * 1000LL;
}

// `steps` of `axis` toward `top_hz` from rest, as the stepping thread runs them.
static long long counted_us(const Ms6Config *c, int axis, int top_hz, int steps) {
    long long us = 0;
    for (int done = 0; done < steps;) {
        Ms6Segment s = ms6_plan(c, axis, top_hz, done, steps - done);
        if (s.count <= 0) {
            break;
        }
        us += ms6_segment_max_us(s);
        done += s.count;
    }
    return us;
}

long ms6_calibrate_ms(const Ms6Config *c, int axis) {
    int travel = c->travel[axis];
    if (travel <= 0) {
        return 0;
    }
    long long us = counted_us(c, axis, ms6_calibrate_hz(c, axis), ms6_seek_steps(c, axis)) +
                   counted_us(c, axis, c->speed[axis], travel);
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
