// MS41908M backend — the pure, hardware-free logic: the verb->axis mapping, the
// soft-limit clamp, and the zoom-position->magnification curve. Split out of
// act_ms41908.c so tests/actuator_test.c can pin it without pulling in SPI,
// /dev/mem, the stepping thread, or the log/HAL seams.

#include "act_ms41908.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

bool ms_verb_axis(enum PtzVerb v, bool *is_zoom, int *dir) {
    MsLens l = MS_LENS_DEFAULT;
    return ms_lens_verb_axis(&l, v, is_zoom, dir);
}

bool ms_lens_verb_axis(const MsLens *l, enum PtzVerb v, bool *is_zoom, int *dir) {
    // A reversed lens has its WIDE end at the home stop: the zoom verbs swap.
    int tele = l->zoom_reversed ? +1 : -1;
    int near = l->focus_reversed ? +1 : -1;
    switch (v) {
    case PTZ_NEAR: *is_zoom = false; *dir = near; return true;
    case PTZ_FAR:  *is_zoom = false; *dir = -near; return true;
    // Zoom direction is set by the lens's mechanics, verified on hardware by
    // photographing both stops: driving the motor toward its home stop (dir < 0)
    // narrows the field of view -- that stop is TELE (fully zoomed IN), not wide.
    // So TELE drives toward 0 and WIDE away from it; the magnification curve below
    // is inverted to match (pos 0 = max zoom). Getting this backwards put "wide"
    // and "tele" the wrong way round and left "wide" dead at the max-zoom stop.
    case PTZ_TELE: *is_zoom = true;  *dir = tele; return true;
    case PTZ_WIDE: *is_zoom = true;  *dir = -tele; return true;
    default: return false;   // stop, and the pan/tilt/aux verbs this lens lacks
    }
}

int ms_clamp_step(int pos, int dir, int want, int max) {
    if (want < 0) want = 0;
    if (dir > 0) {
        int room = max - pos;
        return room < want ? (room < 0 ? 0 : room) : want;
    }
    if (dir < 0) {
        return pos < want ? (pos < 0 ? 0 : pos) : want;
    }
    return 0;
}

int ms_clamp_span(int pos, int dir, int want, int lo, int max) {
    if (dir < 0) {
        if (pos <= lo) return 0;
        return ms_clamp_step(pos - lo, dir, want, max - lo);
    }
    return ms_clamp_step(pos, dir, want, max);
}

int ms_home_seek(int known, int max) {
    if (known < 0 || known > max) return max;
    // A quarter of the figure for a count that lost steps on the way there, and a
    // tenth of the travel for a figure near the stop, where a quarter is nothing.
    int seek = known + known / 4 + max / 10;
    return seek < max ? seek : max;
}

int ms_unhomed_step(int dir, int want) {
    return dir < 0 && want > 0 ? want : 0;
}

int ms_burst_intct(int psum, unsigned oscin_hz, long rot_us) {
    if (psum < 1 || rot_us < 1) return 1;
    unsigned long long v = (unsigned long long)oscin_hz * (unsigned long long)rot_us /
                           (24ull * (unsigned)psum * 1000000ull);
    return v < 1 ? 1 : v > 65535 ? 65535 : (int)v;
}

unsigned ms_oscin_from_rotation(int intct, int psum, long rot_us) {
    if (intct < 1 || psum < 1 || rot_us < 1) return 0;
    unsigned long long hz = 24ull * (unsigned)intct * (unsigned)psum * 1000000ull /
                            (unsigned long long)rot_us;
    return hz >= MS_OSCIN_MIN_HZ && hz <= MS_OSCIN_MAX_HZ ? (unsigned)hz : 0;
}

void ms_lens_state_format(char *buf, size_t n, int zoom, int focus, const MsLens *l,
                          const MsBoard *b, bool swap, bool rest) {
    snprintf(buf, n, "%d %d %d %d %d %s %d %d %d %d\n", zoom, focus, l->zoom_max,
             l->focus_max, swap ? 1 : 0, rest ? "rest" : "moving", b->units[MS_ZOOM],
             b->units[MS_FOCUS], b->reverse[MS_ZOOM] ? 1 : 0, b->reverse[MS_FOCUS] ? 1 : 0);
}

bool ms_lens_state_parse(const char *line, const MsLens *l, const MsBoard *b, bool swap,
                         int *zoom, int *focus) {
    int z, f, zmax, fmax, sw, zu, fu, zrev, frev;
    char what[8];
    if (!line) return false;
    int got = sscanf(line, "%d %d %d %d %d %7s %d %d %d %d", &z, &f, &zmax, &fmax, &sw,
                     what, &zu, &fu, &zrev, &frev);
    if (got == 6) {
        // Every build before the board file: 4 units a step, the direction bits as wired.
        zu = fu = 4;
        zrev = frev = 0;
    } else if (got != 10) {
        return false;
    }
    if (strcmp(what, "rest") != 0) return false;
    if (zmax != l->zoom_max || fmax != l->focus_max || (sw != 0) != swap) return false;
    if (zu != b->units[MS_ZOOM] || fu != b->units[MS_FOCUS]) return false;
    if ((zrev != 0) != b->reverse[MS_ZOOM] || (frev != 0) != b->reverse[MS_FOCUS]) return false;
    if (z < 0 || z > zmax || f < 0 || f > fmax) return false;
    *zoom = z;
    *focus = f;
    return true;
}

// pos is microsteps from the TELE (home) stop, verified on hardware to be the
// MAX-zoom / narrowest-FOV end: pos 0 is fully zoomed IN (mag MAX), pos
// MS_ZOOM_MAX is fully WIDE (mag MIN). The curve is therefore DESCENDING in pos.
float ms_zoom_mag(int zoom_pos) {
    MsLens l = MS_LENS_DEFAULT;
    return ms_lens_zoom_mag(&l, zoom_pos);
}

float ms_lens_zoom_mag(const MsLens *l, int zoom_pos) {
    // The fraction of the travel from the TELE end, whichever end is home.
    float f = (float)zoom_pos / l->zoom_max;
    if (f < 0.0f) f = 0.0f;
    if (f > 1.0f) f = 1.0f;
    if (l->zoom_reversed) f = 1.0f - f;
    return l->mag_max - (l->mag_max - MS_MAG_MIN) * f;
}

// Inverse of ms_zoom_mag(): the step position that reports `mag`, clamped to
// [0, MS_ZOOM_MAX]. Used to seed the dead-reckoned zoom position from a restored
// magnification so /zoom reports correctly from boot without a physical home seek.
int ms_zoom_pos_for_mag(float mag) {
    MsLens l = MS_LENS_DEFAULT;
    return ms_lens_zoom_pos_for_mag(&l, mag);
}

int ms_lens_zoom_pos_for_mag(const MsLens *l, float mag) {
    if (mag > l->mag_max) mag = l->mag_max;
    if (mag < MS_MAG_MIN) mag = MS_MAG_MIN;
    float f = (l->mag_max - mag) / (l->mag_max - MS_MAG_MIN);   // from the TELE end
    if (l->zoom_reversed) f = 1.0f - f;
    return (int)(f * l->zoom_max + 0.5f);
}

// ---- the board -----------------------------------------------------------------

void ms_board_defaults(MsBoard *b) {
    memset(b, 0, sizeof *b);
    snprintf(b->spidev, sizeof b->spidev, "/dev/spidev1.0");
    b->spi_mode = 0;
    b->spi_hz = 5000000;
    b->hisilicon = true;
    b->strobe_gpio = -1;
    // libxmaf writes four PSUM units per step.
    b->units[MS_ZOOM] = b->units[MS_FOCUS] = 4;
    b->travel[MS_ZOOM] = b->travel[MS_FOCUS] = -1;
    b->zoom_home_wide = -1;
    b->focus_home_far = -1;
    b->swap = -1;
    b->home = -1;
    b->stop_clear = MS_STOP_CLEAR;
    b->wait_stream = true;
    b->autofocus = true;
}

static bool board_int(const char *s, long lo, long hi, long *out) {
    char *end;
    bool hex = s[0] == '0' && (s[1] == 'x' || s[1] == 'X');
    long v = strtol(s, &end, hex ? 16 : 10);
    while (*end && isspace((unsigned char)*end)) end++;
    if (end == s || *end || v < lo || v > hi) return false;
    *out = v;
    return true;
}

static int board_word(const char *s, const char *zero, const char *one) {
    size_t n = strlen(s);
    while (n && isspace((unsigned char)s[n - 1])) n--;
    if (n == strlen(zero) && !strncmp(s, zero, n)) return 0;
    if (n == strlen(one) && !strncmp(s, one, n)) return 1;
    return -1;
}

// "zoom:focus,zoom:focus,...", zoom strictly ascending.
static bool board_track(MsBoard *b, const char *s) {
    int n = 0, z[MS_TRACK_MAX], f[MS_TRACK_MAX];
    while (*s) {
        char *end;
        while (isspace((unsigned char)*s)) s++;
        if (!*s) break;
        if (n == MS_TRACK_MAX) return false;
        long zv = strtol(s, &end, 10);
        if (end == s || *end != ':') return false;
        s = end + 1;
        long fv = strtol(s, &end, 10);
        if (end == s || zv < 0 || zv > 20000 || fv < 0 || fv > 20000) return false;
        if (n && zv <= z[n - 1]) return false;
        z[n] = (int)zv;
        f[n] = (int)fv;
        n++;
        s = end;
        while (isspace((unsigned char)*s)) s++;
        if (*s == ',') s++;
        else if (*s) return false;
    }
    if (n < 1) return false;
    b->track_n = n;
    memcpy(b->track_zoom, z, sizeof z[0] * n);
    memcpy(b->track_focus, f, sizeof f[0] * n);
    return true;
}

bool ms_board_line(MsBoard *b, const char *line) {
    while (*line && isspace((unsigned char)*line)) line++;
    if (!*line || *line == '#') return true;
    const char *eq = strchr(line, '=');
    if (!eq) return false;
    size_t klen = (size_t)(eq - line);
    while (klen && isspace((unsigned char)line[klen - 1])) klen--;
    const char *val = eq + 1;
    while (*val && isspace((unsigned char)*val)) val++;
#define KEY(k) (klen == sizeof k - 1 && !strncmp(line, k, klen))

    if (KEY("spidev")) {
        size_t n = strlen(val);
        while (n && isspace((unsigned char)val[n - 1])) n--;
        if (n < 2 || n >= sizeof b->spidev || val[0] != '/') return false;
        memcpy(b->spidev, val, n);
        b->spidev[n] = 0;
        return true;
    }
    if (KEY("zoom_home")) {
        int w = board_word(val, "tele", "wide");
        if (w < 0) return false;
        b->zoom_home_wide = w;
        return true;
    }
    if (KEY("focus_home")) {
        int w = board_word(val, "near", "far");
        if (w < 0) return false;
        b->focus_home_far = w;
        return true;
    }
    if (KEY("zoom_mag")) {
        char *end;
        float m = strtof(val, &end);
        while (*end && isspace((unsigned char)*end)) end++;
        if (end == val || *end || !(m > MS_MAG_MIN) || m > 60.0f) return false;
        b->zoom_mag = m;
        return true;
    }
    if (KEY("track")) return board_track(b, val);

    // The travel range is the one ptz.lensZoomSteps / lensFocusSteps take.
    static const struct {
        const char *key;
        long lo, hi;
    } keys[] = {
        {"spi_mode", 0, 3},
        {"spi_hz", 100000, 50000000},
        {"hisilicon", 0, 1},
        {"strobe_gpio", 0, 4095},
        {"zoom_units", 1, MS_PSUM_MAX},
        {"focus_units", 1, MS_PSUM_MAX},
        {"zoom_reverse", 0, 1},
        {"focus_reverse", 0, 1},
        {"zoom_travel", 200, 20000},
        {"focus_travel", 200, 20000},
        {"swap", 0, 1},
        {"home", 0, 1},
        {"stop_clear", 0, 1000},
        {"wait_stream", 0, 1},
        {"autofocus", 0, 1},
        {"zoom_out_overshoot", 0, 1000},
    };
#undef KEY
    for (size_t i = 0; i < sizeof keys / sizeof *keys; i++) {
        if (strlen(keys[i].key) != klen || strncmp(keys[i].key, line, klen)) continue;
        long v;
        if (!board_int(val, keys[i].lo, keys[i].hi, &v)) return false;
        switch (i) {
        case 0: b->spi_mode = (int)v; break;
        case 1: b->spi_hz = (int)v; break;
        case 2: b->hisilicon = v != 0; break;
        case 3: b->strobe_gpio = (int)v; break;
        case 4: b->units[MS_ZOOM] = (int)v; break;
        case 5: b->units[MS_FOCUS] = (int)v; break;
        case 6: b->reverse[MS_ZOOM] = v != 0; break;
        case 7: b->reverse[MS_FOCUS] = v != 0; break;
        case 8: b->travel[MS_ZOOM] = (int)v; break;
        case 9: b->travel[MS_FOCUS] = (int)v; break;
        case 10: b->swap = (int)v; break;
        case 11: b->home = (int)v; break;
        case 12: b->stop_clear = (int)v; break;
        case 13: b->wait_stream = v != 0; break;
        case 14: b->autofocus = v != 0; break;
        case 15: b->zoom_out_overshoot = (int)v; break;
        }
        return true;
    }
    return false;
}

int ms_burst_steps(int units) {
    if (units < 1) units = 1;
    int most = MS_PSUM_MAX / units;
    if (most < 1) most = 1;
    return most < MS_STEP_BURST ? most : MS_STEP_BURST;
}

int ms_track_focus(const MsBoard *b, int zoom) {
    int n = b->track_n;
    if (n < 1) return -1;
    if (zoom <= b->track_zoom[0]) return b->track_focus[0];
    if (zoom >= b->track_zoom[n - 1]) return b->track_focus[n - 1];
    int i = 1;
    while (b->track_zoom[i] < zoom) i++;
    int z0 = b->track_zoom[i - 1], z1 = b->track_zoom[i];
    int f0 = b->track_focus[i - 1], f1 = b->track_focus[i];
    // Rounded to the nearer step, either way the curve slopes.
    long num = (long)(f1 - f0) * (zoom - z0);
    long den = z1 - z0;
    long q = num >= 0 ? (num + den / 2) / den : -((-num + den / 2) / den);
    return f0 + (int)q;
}
