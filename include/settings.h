// The plugin's own settings. Each is a key under ptz in majestic.yaml, the one
// configuration file there is: no setting of this plugin lives anywhere else.
//
// One Setting says all there is about a key -- what the core declares from the
// "schema" answer (schema_write), so the settings page draws it and the setter
// takes it, and how the plugin reads it back (setting_*). The two cannot drift
// apart: a key is added to the table in settings.c and nowhere else.

#ifndef MAJESTIC_AF_SETTINGS_H
#define MAJESTIC_AF_SETTINGS_H

#include <stdbool.h>

#include "actuator.h"   // ActuatorChoice: a value a string setting may take

typedef enum { SETTING_BOOL, SETTING_INT, SETTING_STRING, SETTING_NUMBER } SettingType;

typedef struct Setting {
    const char *key;     // under ptz
    SettingType type;
    int def;             // BOOL (0/1), INT and NUMBER
    int min, max;        // INT: a value outside them reads as the default
    float num_min, num_max;   // NUMBER: the same, with a fraction where it needs one
    const char *def_str; // STRING
    // STRING: the i-th value it may take, NULL past the last; NULL: any string.
    const ActuatorChoice *(*choices)(unsigned i);
    const char *unit;    // "x-unit", or NULL
    const char *title;
    const char *help;    // or NULL
} Setting;

// The plugin's settings, in the order the schema answer lists them, NULL-ended.
extern const Setting *const settings_all[];

extern const Setting SET_HEAD, SET_HEAD_PORT, SET_HEAD_BAUD;
extern const Setting SET_PAN_INVERT, SET_TILT_INVERT, SET_RS485_PIN;
extern const Setting SET_PRESET_MAX, SET_PRESET_MS;
// a continuous lens board's focus after a zoom (engine.c, motion.c)
extern const Setting SET_FOCUS_SEARCH_MS, SET_FOCUS_MIN_RISE, SET_ZOOM_OUT_SETTLE_MS;
extern const Setting SET_LENS_ZOOM_STEPS, SET_LENS_FOCUS_STEPS, SET_LENS_ZOOM_MAX;
extern const Setting SET_LENS_ZOOM_REVERSED, SET_LENS_SWAP, SET_LENS_HOME;
extern const Setting SET_AF_ALGORITHM, SET_AF_FAST, SET_AF_SNAPSHOTS, SET_AF_TRIGGER;
extern const Setting SET_FRAME_WIDTH, SET_FRAME_HEIGHT;
// a pan/tilt head of stepper motors (gpiostep, ms32006)
extern const Setting SET_HEAD_PAN_TRAVEL, SET_HEAD_TILT_TRAVEL, SET_HEAD_PAN_LEFT, SET_HEAD_TILT_UP;
extern const Setting SET_HEAD_PAN_SPEED, SET_HEAD_TILT_SPEED, SET_HEAD_CALIBRATE;
extern const Setting SET_HEAD_PAN_CALIBRATE_SPEED, SET_HEAD_TILT_CALIBRATE_SPEED;
extern const Setting SET_HEAD_PAN_FRAME, SET_HEAD_TILT_FRAME;
// the frame worked out from the travel in degrees and the field of view (fov.h)
extern const Setting SET_HEAD_PAN_DEGREES, SET_HEAD_TILT_DEGREES, SET_LENS_FOV_H, SET_LENS_FOV_V;
extern const Setting SET_LENS_PROJECTION;
// the ms32006 head alone
extern const Setting SET_HEAD_DEVICE, SET_HEAD_ADDRESS;
extern const Setting SET_HEAD_PAN_START_SPEED, SET_HEAD_TILT_START_SPEED, SET_HEAD_RAMP_STEPS;
extern const Setting SET_HEAD_RESTORE, SET_HEAD_RECALIBRATE_STEPS, SET_HEAD_RECALIBRATE_IDLE_MS;
extern const Setting SET_HEAD_CALIBRATE_OVER, SET_HEAD_POSITION_FILE, SET_HEAD_PRESET_FILE;
// the MS41908 lens: where the chip is and how the lens is wired to it
extern const Setting SET_LENS_SPIDEV, SET_LENS_SPI_MODE, SET_LENS_SPI_HZ, SET_LENS_HISILICON;
extern const Setting SET_LENS_STROBE_GPIO, SET_LENS_RESET_GPIO;
extern const Setting SET_LENS_IRCUT, SET_LENS_IRCUT_INVERTED;
extern const Setting SET_LENS_ZOOM_UNITS, SET_LENS_FOCUS_UNITS;
extern const Setting SET_LENS_ZOOM_INVERTED, SET_LENS_FOCUS_INVERTED, SET_LENS_FOCUS_REVERSED;
extern const Setting SET_LENS_STOP_CLEAR, SET_LENS_WAIT_STREAM, SET_LENS_AUTOFOCUS;
extern const Setting SET_LENS_ZOOM_OVERSHOOT, SET_LENS_TRACK, SET_LENS_FOCUS_BACKLASH;
extern const Setting SET_LENS_SWEEP_LAG, SET_LENS_SWEEP_STEP_HZ, SET_LENS_SWEEP_TURN;

// The value majestic.yaml holds, or the setting's default where it holds none:
// the core answers a key the file does not hold with false, 0 or NULL, not with
// the declared default. An integer outside the setting's range, and an empty
// string, read as the default too.
bool setting_bool(const Setting *s);
int setting_int(const Setting *s);
float setting_number(const Setting *s);   // a NUMBER, which may have a fraction
const char *setting_string(const Setting *s);   // never NULL

// The same rules, on a value already read: pure, for the tests.
int setting_int_of(const Setting *s, int v);
const char *setting_string_of(const Setting *s, const char *v);

#endif
