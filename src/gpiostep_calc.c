// The gpiostep backend's logic: the board's settings, verb -> axis, and the
// soft-limit clamp. No device and no thread; the settings come through
// settings.c, so tests/gpiostep_test.c stubs the core's config and nothing else.

#include "act_gpiostep.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "settings.h"
#include "majestic/log.h"

void gs_config_defaults(GsConfig *c) {
    c->travel[GS_PAN] = 0;
    c->travel[GS_TILT] = 0;
    c->left_sign = 1;
    c->up_sign = 1;
    c->delay_us[GS_PAN] = 2000;
    c->delay_us[GS_TILT] = 3000;
    // The rates every head has homed at so far, before running speeds became
    // configurable upwards of them.
    c->home_delay_us[GS_PAN] = 2000;
    c->home_delay_us[GS_TILT] = 3000;
    c->home = false;
    c->frame_steps[GS_PAN] = 0;
    c->frame_steps[GS_TILT] = 0;
}

int gs_delay_of_speed(int steps_per_s, int def_us) {
    if (steps_per_s < GS_SPEED_MIN || steps_per_s > GS_SPEED_MAX) {
        return def_us;
    }
    return (int)((1000000L + 4L * steps_per_s) / (8L * steps_per_s));
}

// A rate the module cannot step at is said, as a value out of a key's range is.
static int delay_of(const Setting *s, int def_us) {
    int hz = setting_int(s);
    int d = gs_delay_of_speed(hz, def_us);
    if (hz > 0 && gs_delay_of_speed(hz, 0) == 0) {
        log_w("gpiostep: ptz.%s=%d is outside the %d..%d steps/s the module steps at; "
              "using the head's own", s->key, hz, GS_SPEED_MIN, GS_SPEED_MAX);
    }
    return d;
}

void gs_config_read(GsConfig *c) {
    gs_config_defaults(c);
    c->travel[GS_PAN] = setting_int(&SET_HEAD_PAN_TRAVEL);
    c->travel[GS_TILT] = setting_int(&SET_HEAD_TILT_TRAVEL);
    c->left_sign = setting_bool(&SET_HEAD_PAN_LEFT) ? 1 : -1;
    c->up_sign = setting_bool(&SET_HEAD_TILT_UP) ? 1 : -1;
    c->delay_us[GS_PAN] = delay_of(&SET_HEAD_PAN_SPEED, c->delay_us[GS_PAN]);
    c->delay_us[GS_TILT] = delay_of(&SET_HEAD_TILT_SPEED, c->delay_us[GS_TILT]);
    c->home = setting_bool(&SET_HEAD_CALIBRATE);
    c->home_delay_us[GS_PAN] = delay_of(&SET_HEAD_PAN_CALIBRATE_SPEED, c->home_delay_us[GS_PAN]);
    c->home_delay_us[GS_TILT] = delay_of(&SET_HEAD_TILT_CALIBRATE_SPEED, c->home_delay_us[GS_TILT]);
    c->frame_steps[GS_PAN] = setting_int(&SET_HEAD_PAN_FRAME);
    c->frame_steps[GS_TILT] = setting_int(&SET_HEAD_TILT_FRAME);
}

int gs_home_delay(const GsConfig *c, int axis) {
    return c->home_delay_us[axis] > c->delay_us[axis] ? c->home_delay_us[axis]
                                                      : c->delay_us[axis];
}

int gs_speed_delay(const GsConfig *c, int axis, int speed) {
    int d = c->delay_us[axis];
    if (speed <= 0 || speed >= 63) {
        return d;
    }
    // One step is 8 microsteps; it must fit a running ioctl's budget.
    long floor_us = GS_RUN_CHUNK_US / 8;
    long cap = d > floor_us ? d : floor_us;
    long slow = (long)d * 63 / speed;
    return slow > cap ? (int)cap : (int)slow;
}

int gs_run_chunk(int delay_us) {
    long per_step = 8L * (delay_us > 0 ? delay_us : 1);
    long n = GS_RUN_CHUNK_US / per_step;
    return n < 1 ? 1 : n > GS_CHUNK_MAX ? GS_CHUNK_MAX : (int)n;
}

int gs_home_chunk(int delay_us) {
    // A step is one 8-phase cycle: 8 microsteps at delay_us each.
    long per_step = 8L * (delay_us > 0 ? delay_us : 1);
    long n = GS_HOME_CHUNK_US / per_step;
    return n < 1 ? 1 : n > 20 ? 20 : (int)n;
}

bool gs_verb_dirs(const GsConfig *c, enum PtzVerb v, int dir[GS_AXES]) {
    int pan, tilt;
    if (!ptz_verb_dirs(v, &pan, &tilt)) {
        return false;
    }
    // ptz_verb_dirs says right and up are +1; the board says which raw sign
    // turns the head left and which up.
    dir[GS_PAN] = pan * -c->left_sign;
    dir[GS_TILT] = tilt * c->up_sign;
    return true;
}

void gs_arm_axes(const int dir[GS_AXES], int steps, int speed, int cur_dir[GS_AXES],
                 int cur_left[GS_AXES], int cur_speed[GS_AXES], bool armed[GS_AXES]) {
    for (int a = 0; a < GS_AXES; a++) {
        armed[a] = false;
        if (!dir[a] && steps > 0 && cur_dir[a] && cur_left[a] > 0) {
            continue;   // that axis's own count goes on, at its own speed
        }
        cur_dir[a] = dir[a];
        cur_left[a] = dir[a] ? steps : -1;
        if (dir[a]) {
            cur_speed[a] = speed;
        }
        armed[a] = dir[a] != 0;
    }
}

int gs_next_axis(const int dir[GS_AXES], int last) {
    bool pan = dir[GS_PAN] != 0, tilt = dir[GS_TILT] != 0;
    if (pan && tilt) {
        return last == GS_PAN ? GS_TILT : GS_PAN;
    }
    return pan ? GS_PAN : tilt ? GS_TILT : -1;
}

double gs_norm_pos(const GsConfig *c, int axis, int pos) {
    int travel = c->travel[axis];
    if (travel <= 0) {
        return 0.0;
    }
    double u = 2.0 * pos / travel - 1.0;   // -1 at raw 0, 1 at the far stop
    if (u < -1.0) {
        u = -1.0;
    } else if (u > 1.0) {
        u = 1.0;
    }
    // A raw positive step turns the head left when left_sign is +1 and up when
    // up_sign is +1 (gs_verb_dirs), so right is raw positive only for -1.
    return axis == GS_PAN ? u * -c->left_sign : u * c->up_sign;
}

int gs_parse_pos(const GsConfig *c, const char *line, int pos[GS_AXES],
                 bool known[GS_AXES]) {
    int v[GS_AXES];
    int n = 0;
    bool parsed = sscanf(line, "%d %d", &v[GS_PAN], &v[GS_TILT]) == 2;
    for (int a = 0; a < GS_AXES; a++) {
        known[a] = parsed && c->travel[a] > 0 && v[a] >= 0 && v[a] <= c->travel[a];
        if (known[a]) {
            pos[a] = v[a];
            n++;
        }
    }
    return n;
}

bool gs_parse_preset(const GsConfig *c, const char *line, int *n, int pos[GS_AXES],
                     bool known[GS_AXES]) {
    int used = 0;
    if (sscanf(line, "%d%n", n, &used) != 1 || *n < 1 || *n > GS_PRESETS) {
        return false;
    }
    return gs_parse_pos(c, line + used, pos, known) > 0;
}

int gs_clamp_step(int pos, int dir, int want, int travel) {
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
