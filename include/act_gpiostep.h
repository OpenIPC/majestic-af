// gpiostep backend — the hardware-free helpers, exposed so the unit test
// (tests/gpiostep_test.c) can pin the board's settings, the verb mapping and
// the soft-limit clamp without a camera. The transport (/dev/motorDev) and the
// stepping thread stay private to src/act_gpiostep.c.

#ifndef MAJESTIC_AF_ACT_GPIOSTEP_H
#define MAJESTIC_AF_ACT_GPIOSTEP_H

#include <stdbool.h>

#include "proto.h"

// The board description, from the ptz.head* keys of majestic.yaml (gs_config_read).
// Everything here is a property of the camera, not of this plugin: which way the
// coils turn the head, how far it can turn before the gearbox hits its stop, and
// how fast the motors may be stepped without losing steps. A board that sets none
// gets the defaults, which drive the motors but know no limits.

enum { GS_PAN = 0, GS_TILT = 1, GS_AXES = 2 };

typedef struct GsConfig {
    // Full travel stop to stop, in gpiostep steps (one 8-phase cycle each);
    // 0 = unknown, so no soft limit and no homing on that axis.
    int travel[GS_AXES];
    // The sign of a raw step that turns the head left (pan) or up (tilt):
    // +1 or -1. Wiring decides it, and so does how the camera is mounted.
    int left_sign;
    int up_sign;
    // Per-microstep delay handed to the module, in microseconds.
    int delay_us[GS_AXES];
    // The same for the homing seek. Homing drives each axis into its gearbox
    // stop and stalls there for as long as the overshoot lasts, and a head
    // slammed into a stop at speed can slip somewhere homing cannot see -- on a
    // GK7205V510 head the view moved for good relative to the stops. So the
    // seek runs at this rate whatever delay_us is set to (see gs_home_delay()).
    int home_delay_us[GS_AXES];
    // Seek both stops once per boot to learn where the head is.
    bool home;
    // How many steps turn the head by one whole frame of the picture, across
    // (pan) and down (tilt), measured on the board by image shift: what turns
    // a point tapped on the picture into a move that centres it. 0 = unknown,
    // and then nothing offers that. At most PTZ_PICTURE_STEPS_MAX.
    int frame_steps[GS_AXES];
} GsConfig;

void gs_config_defaults(GsConfig *c);

// The rates the module steps at, in steps per second: 625 is a microstep each
// 200 us, the fastest a stepper of this class follows unloaded; 2 is 62.5 ms a
// step, inside the 100 ms a running ioctl may take.
#define GS_SPEED_MIN 2
#define GS_SPEED_MAX 625

// The defaults, then what majestic.yaml says (the head keys in settings.c).
void gs_config_read(GsConfig *c);

// The per-microstep delay for a rate in steps per second (a step is 8
// microsteps), or `def_us` for 0 and for a rate outside GS_SPEED_MIN..MAX, which
// the module cannot step at.
int gs_delay_of_speed(int steps_per_s, int def_us);

// The delay the homing seek steps an axis at: home_delay_us, or delay_us when
// that is slower still. Never faster than either.
int gs_home_delay(const GsConfig *c, int axis);

// Steps per ioctl while homing at `delay_us`: long enough not to waste time on
// ioctls, short enough (GS_HOME_CHUNK_US, ~0.4 s) that a stop or a shutdown
// during the seek is not held up by one -- at least 1 step, at most 20.
#define GS_HOME_CHUNK_US 400000
int gs_home_chunk(int delay_us);

// A running move's ioctls last at most this long, so a stop, an expired
// deadline or a shutdown lands within it: the stepping thread notices them only
// between ioctls.
#define GS_RUN_CHUNK_US 100000

// The delay an axis steps at for a move at `speed` (motion.c's 1..63, 63 the
// configured top rate; 0 also the configured rate): the configured delay
// stretched by 63/speed, so the step rate scales with speed -- but never so far
// that one step outlasts GS_RUN_CHUNK_US, unless the board is configured that
// slow to begin with.
int gs_speed_delay(const GsConfig *c, int axis, int speed);

// Steps per ioctl while running at `delay_us`: GS_CHUNK_MAX, or fewer so the
// ioctl fits GS_RUN_CHUNK_US -- never fewer than 1.
#define GS_CHUNK_MAX 2
int gs_run_chunk(int delay_us);

// verb -> the raw step direction of each axis (+1/-1, already signed by the
// config; 0 for an axis the verb leaves alone). A diagonal sets both. Returns
// false for stop and for every verb a pan/tilt head does not carry.
bool gs_verb_dirs(const GsConfig *c, enum PtzVerb v, int dir[GS_AXES]);

// The axis to step next, given each axis's armed direction and the axis that
// stepped last: the two take turns while both are armed (a diagonal: the module
// runs one coil at a time), otherwise the one that is. -1 when neither is.
int gs_next_axis(const int dir[GS_AXES], int last);

// Arm `dir` (raw per axis, from gs_verb_dirs) as a counted move of `steps` on
// each axis it turns, or with steps < 0 until stopped, at `speed`, over what
// each axis is doing (cur_dir, cur_left, cur_speed: the same, updated in
// place). A counted move leaves a count still running on the other axis
// alone -- its count and its speed -- so a pan count and a tilt count sent one
// after the other run together; anything else replaces both. armed[a] says
// which axes the new command took.
void gs_arm_axes(const int dir[GS_AXES], int steps, int speed, int cur_dir[GS_AXES],
                 int cur_left[GS_AXES], int cur_speed[GS_AXES], bool armed[GS_AXES]);

// Clamp a move of `want` (>= 0) steps in direction `dir` from `pos` to [0, travel].
// Returns the allowed magnitude: 0 at the stop in that direction. A travel of 0
// (unknown) allows the whole move.
int gs_clamp_step(int pos, int dir, int want, int travel);

// Position `pos` (0..travel, raw steps from the stop a raw negative step runs
// into) as -1..1 across the travel of `axis`, right (pan) and up (tilt)
// positive whichever way the board is wired. Only for an axis with a travel.
double gs_norm_pos(const GsConfig *c, int axis, int pos);

// Read a saved position, "pan tilt", into `pos`, marking in `known` the axes it
// can vouch for: an axis with a travel and a value inside [0, travel]. An axis
// with no travel is never known -- there is nothing to measure it against.
// Returns how many axes are known.
int gs_parse_pos(const GsConfig *c, const char *line, int pos[GS_AXES],
                 bool known[GS_AXES]);

// The presets the head keeps (ptz.presetMax offers at most as many), and the one the
// seek at boot ends at.
#define GS_PRESETS 255
#define GS_HOME_PRESET 1

// Read a stored preset, "number pan tilt", as gs_parse_pos does the position. False
// for a number outside 1..GS_PRESETS and for one with no known axis.
bool gs_parse_preset(const GsConfig *c, const char *line, int *n, int pos[GS_AXES],
                     bool known[GS_AXES]);

#endif
