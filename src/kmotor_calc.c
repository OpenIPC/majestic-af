// kmotor backend — its pure logic, split out so tests/kmotor_test.c pins it with
// no device (see include/act_kmotor.h).

#include "act_kmotor.h"

#include <string.h>

uint32_t km_verb_cmd(enum PtzVerb v) {
    switch (v) {
    case PTZ_STOP: return KM_STOP;
    case PTZ_LEFT: return KM_LEFT;
    case PTZ_RIGHT: return KM_RIGHT;
    case PTZ_UP: return KM_UP;
    case PTZ_DOWN: return KM_DOWN;
    case PTZ_UPLEFT: return KM_UP | KM_LEFT;
    case PTZ_UPRIGHT: return KM_UP | KM_RIGHT;
    case PTZ_DOWNLEFT: return KM_DOWN | KM_LEFT;
    case PTZ_DOWNRIGHT: return KM_DOWN | KM_RIGHT;
    default: return 0;
    }
}

uint32_t km_speed(int speed) {
    if (speed <= 0) {
        return KM_SPEED_DEFAULT;
    }
    if (speed > 63) {
        speed = 63;
    }
    // 1 is the slowest the driver has, 63 its fastest
    return (uint32_t)(((speed - 1) * KM_SPEED_MAX + 31) / 62);
}

bool km_make_cmd(enum PtzVerb v, int speed, struct km_cmd *out) {
    uint32_t c = km_verb_cmd(v);
    if (!c) {
        return false;
    }
    memset(out, 0, sizeof *out);
    out->c = c;
    if (c != KM_STOP) {
        out->a[0] = out->a[1] = km_speed(speed);
    }
    return true;
}

bool km_norm_pos(uint32_t pos, uint32_t max, double *out) {
    if (!max || pos > max) {
        return false;
    }
    *out = 2.0 * pos / max - 1.0;
    return true;
}
