// See settings.h. The table of the plugin's settings, and how each is read.

#include "settings.h"

#include <pthread.h>
#include <stddef.h>
#include <stdlib.h>

#include "act_ms32006.h"   // the MS32006 head's ranges
#include "act_ms41908.h"   // the MS41908 lens's defaults
#include "proto.h"         // PTZ_PICTURE_STEPS_MAX
#include "majestic/af_plugin_abi.h"
#include "majestic/log.h"

// ---- reading -----------------------------------------------------------------

int setting_int_of(const Setting *s, int v) {
    return v >= s->min && v <= s->max ? v : s->def;
}

const char *setting_string_of(const Setting *s, const char *v) {
    if (v && *v) {
        return v;
    }
    return s->def_str ? s->def_str : "";
}

// Whether majestic.yaml holds the key at all. The plugin reads its settings as it
// loads, and at those reads the core answered a key the file does not hold with
// NULL here, and with false or 0 from config_get_boolean and config_get_int --
// not with the default the key is declared with. So the default is applied here:
// lensAutofocus, headRestore and the other keys that default to true read false
// while unset, and an unset ramp read 0.
static bool held(const Setting *s) {
    return config_get_string("ptz", s->key) != NULL;
}

bool setting_bool(const Setting *s) {
    return held(s) ? config_get_boolean("ptz", s->key) : s->def != 0;
}

// A value the owner wrote that is outside the key's range is not used, and
// that is said: once per key and value, since some keys are read on every
// retry of an open.
#define SETTINGS_TRACKED 128
static pthread_mutex_t warn_mu = PTHREAD_MUTEX_INITIALIZER;
static const Setting *warned_key[SETTINGS_TRACKED];
static int warned_value[SETTINGS_TRACKED];

static void warn_out_of_range(const Setting *s, int v) {
    pthread_mutex_lock(&warn_mu);
    unsigned i = 0;
    while (i < SETTINGS_TRACKED && warned_key[i] && warned_key[i] != s) {
        i++;
    }
    bool said = i < SETTINGS_TRACKED && warned_key[i] == s && warned_value[i] == v;
    if (i < SETTINGS_TRACKED) {
        warned_key[i] = s;
        warned_value[i] = v;
    }
    pthread_mutex_unlock(&warn_mu);
    if (!said) {
        log_w("ptz.%s=%d is outside %d..%d; using %d", s->key, v, s->min, s->max, s->def);
    }
}

int setting_int(const Setting *s) {
    if (!held(s)) {
        return s->def;
    }
    int v = config_get_int("ptz", s->key);
    int r = setting_int_of(s, v);
    if (r != v) {
        warn_out_of_range(s, v);
    }
    return r;
}

float setting_number(const Setting *s) {
    const char *v = config_get_string("ptz", s->key);
    if (!v || !*v) {
        return (float)s->def;
    }
    char *end;
    float f = strtof(v, &end);
    while (*end == ' ') {
        end++;
    }
    if (end == v || *end || !(f >= s->num_min && f <= s->num_max)) {
        log_w("ptz.%s=%s is not a number in %g..%g; using %d", s->key, v, (double)s->num_min,
              (double)s->num_max, s->def);
        return (float)s->def;
    }
    return f;
}

const char *setting_string(const Setting *s) {
    return setting_string_of(s, config_get_string("ptz", s->key));
}

// ---- the table ---------------------------------------------------------------

#define BOOL(k, d, t, h) {.key = (k), .type = SETTING_BOOL, .def = (d), .title = (t), .help = (h)}
#define INT(k, d, lo, hi, u, t, h)                                                          \
    {.key = (k), .type = SETTING_INT, .def = (d), .min = (lo), .max = (hi), .unit = (u),     \
     .title = (t), .help = (h)}
#define STRING(k, d, c, t, h)                                                               \
    {.key = (k), .type = SETTING_STRING, .def_str = (d), .choices = (c), .title = (t),       \
     .help = (h)}

// ptz.head's values are actuator.c's (actuator_head_choice). schema_write is
// handed that list, so the entry here names none and stays free of the backends.
const Setting SET_HEAD = STRING("head", "none", NULL, "Pan/tilt head",
    "A pan/tilt base on its own wire, beside the lens named above: pan and tilt go to it, "
    "zoom and focus to the lens. A serial head uses the serial port, speed and address set "
    "here, or the head port below.");

// Where the head is when it is not on ptz.port (act_uart.c, uart_open).
const Setting SET_HEAD_PORT = STRING("headPort", "", NULL, "Head port",
    "The head's own port, when the lens has the serial port above: another tty such as "
    "/dev/ttyAMA1, or tcp://host:port for a base wired to a serial gateway on the network. "
    "The host is an IP address, not a name. Empty: the head uses the serial port above.");

const Setting SET_HEAD_BAUD = INT("headBaud", 0, 0, 115200, NULL, "Head speed",
    "The line speed of a head port that is a tty, when it differs from the lens's. 0: the "
    "speed above. Over tcp:// the gateway sets the speed.");

// The two directions a pan/tilt motor may turn the wrong way from the picture
// (motion.c, mo_pan_invert): off on every camera but one that says so.
const Setting SET_PAN_INVERT = BOOL("panInvert", 0, "Pan inverted",
    "Turn the head the other way for left and right: for a head mounted so that the arrows "
    "move it backwards even with the picture upright.");

const Setting SET_TILT_INVERT = BOOL("tiltInvert", 0, "Tilt inverted",
    "Turn the head the other way for up and down.");

// The transceiver's direction on a half-duplex head (act_uart.c, dir_open).
// Up to 4095: a kernel that numbers its GPIO chips from 512 puts every pin past 511.
const Setting SET_RS485_PIN = INT("rs485Pin", -1, -1, 4095, NULL, "RS-485 direction pin",
    "The GPIO that turns an RS-485 transceiver round: high while a frame goes out, low "
    "otherwise. -1 for a plain serial line.");

// The head's stored positions (motion.c, motion_preset): how many are offered,
// and how long a go-to holds the wire while the head travels.
const Setting SET_PRESET_MAX = INT("presetMax", 32, 0, 255, NULL, "Presets offered",
    "Stored positions 1 to this number, on a head that has them (Pelco-D). Many bases use 33 "
    "and up for menu and command calls; 0 offers none.");

const Setting SET_PRESET_MS = INT("presetMs", 4000, 500, 30000, "ms", "Preset travel time",
    "How long a go-to-preset holds the head before another command may take it: about the "
    "longest swing between two presets.");

// A continuous lens board's after-zoom focus (engine.c, af_run_one_pass; motion.c,
// zoom_settle_locked). The defaults are af2's own and the actuator's, measured on the XM
// 85H50AI, so a board that sets none is as before. A board that tracks its lens badly after
// a zoom sets them (OpenIPC/majestic#373).
const Setting SET_FOCUS_SEARCH_MS = INT("focusSearchMs", 4000, 1000, 20000, "ms",
    "Focus search reach",
    "How far either side of where the lens board left focus autofocus searches, in focus motor "
    "time, when it finds nothing close by. Raise it for a lens board that leaves focus far off "
    "after a zoom; a pass with nothing to focus on then takes longer to give up.");

const Setting SET_FOCUS_MIN_RISE = INT("focusMinRise", 0, 0, 1000, "%", "Focus peak threshold",
    "How far above the blurred picture's sharpness a peak must rise to count as focus, in "
    "percent. 0: worked out from the picture. Raise it when autofocus reports done on a "
    "picture that is still blurred.");

const Setting SET_ZOOM_OUT_SETTLE_MS = INT("zoomOutSettleMs", 0, 0, 60000, "ms",
    "Settle after zoom-out",
    "How long autofocus waits after a zoom-out for the lens board to finish moving focus by "
    "itself. 0: as long as after a zoom-in.");

// The MS41908M lens's geometry (act_ms41908.c, ms_lens_from_config). The
// defaults are the 16x LH13 lens's, so a board that sets none is as before.
const Setting SET_LENS_ZOOM_STEPS = INT("lensZoomSteps", MS_ZOOM_MAX, 200, 20000, "steps",
    "Lens zoom travel", "MS41908: zoom microsteps from one end stop to the other.");

const Setting SET_LENS_FOCUS_STEPS = INT("lensFocusSteps", MS_FOCUS_MAX, 200, 20000, "steps",
    "Lens focus travel", "MS41908: focus microsteps from one end stop to the other.");

// 1.1 at the least: 1x is no zoom, and the magnification curve would divide by
// nothing (ms41908 refuses it too).
const Setting SET_LENS_ZOOM_MAX = {.key = "lensZoomMax", .type = SETTING_NUMBER,
    .def = (int)MS_MAG_MAX, .num_min = 1.1f, .num_max = 60, .unit = "x", .title = "Lens zoom ratio",
    .help = "MS41908: the magnification at the tele end, more than 1; 1.88 is a "
            "1.88x lens."};

const Setting SET_LENS_ZOOM_REVERSED = BOOL("lensZoomReversed", 0, "Lens zoom reversed",
    "MS41908: the zoom motor's home stop is the wide end, not the tele end.");

const Setting SET_LENS_SWAP = BOOL("lensSwap", 0, "Lens motors swapped",
    "MS41908: zoom is on the focus motor and focus on the zoom motor.");

// Where the chip is and how this lens is wired to it. The defaults are the
// Hi3516A board the backend was written for (HI3516D_N81820), so it needs none.
const Setting SET_LENS_SPIDEV = STRING("lensSpidev", "/dev/spidev1.0", NULL, "Lens SPI device",
    "MS41908: the chip's SPI device.");

const Setting SET_LENS_SPI_MODE = INT("lensSpiMode", 0, 0, 3, NULL, "Lens SPI mode",
    "MS41908: clock polarity and phase.");

const Setting SET_LENS_SPI_HZ = INT("lensSpiHz", 5000000, 100000, 50000000, "Hz",
    "Lens SPI clock", NULL);

const Setting SET_LENS_HISILICON = BOOL("lensHisilicon", 1, "Lens on the Hi3516A pads",
    "MS41908: reach the chip's pads and signals through /dev/mem, as on the Hi3516A. "
    "Off: plain spidev, with VD_FZ on a GPIO.");

const Setting SET_LENS_STROBE_GPIO = INT("lensStrobeGpio", -1, -1, 4095, NULL,
    "Lens VD_FZ GPIO", "MS41908, not on the Hi3516A pads: a sysfs GPIO.");

const Setting SET_LENS_RESET_GPIO = INT("lensResetGpio", -1, -1, 4095, NULL,
    "Lens reset GPIO", "MS41908: the chip's reset, a sysfs GPIO. -1: none.");

const Setting SET_LENS_IRCUT = BOOL("lensIrcut", 0, "IR-cut filter on the lens chip",
    "MS41929: its DC output moves the IR-cut filter, with night mode.");

const Setting SET_LENS_IRCUT_INVERTED = BOOL("lensIrcutInverted", 0, "IR-cut filter inverted",
    "Swap the filter's two directions.");

const Setting SET_LENS_ZOOM_UNITS = INT("lensZoomUnits", 4, 1, MS_PSUM_MAX, NULL,
    "Lens zoom gear", "MS41908: the chip's units per counted zoom step.");

const Setting SET_LENS_FOCUS_UNITS = INT("lensFocusUnits", 4, 1, MS_PSUM_MAX, NULL,
    "Lens focus gear", "MS41908: the chip's units per counted focus step.");

const Setting SET_LENS_ZOOM_INVERTED = BOOL("lensZoomInverted", 0, "Lens zoom wired backwards",
    "MS41908: the zoom motor's direction bit is wired the other way.");

const Setting SET_LENS_FOCUS_INVERTED = BOOL("lensFocusInverted", 0,
    "Lens focus wired backwards", "MS41908: the focus motor's direction bit is "
    "wired the other way.");

const Setting SET_LENS_FOCUS_REVERSED = BOOL("lensFocusReversed", 0, "Lens focus reversed",
    "MS41908: the focus motor's home stop is the far end, not the near end.");

const Setting SET_LENS_STOP_CLEAR = INT("lensStopClear", MS_STOP_CLEAR, 0, 1000, "steps",
    "Lens stop clearance", "MS41908: steps a move stays off a home stop.");

const Setting SET_LENS_WAIT_STREAM = BOOL("lensWaitStream", 1, "Lens waits for the stream",
    "MS41908: hold every move until the focus statistic reads.");

const Setting SET_LENS_AUTOFOCUS = BOOL("lensAutofocus", 1, "Lens autofocus after a zoom",
    "MS41908: off books no autofocus pass after a zoom; /autofocus still runs one.");

const Setting SET_LENS_ZOOM_OVERSHOOT = INT("lensZoomOvershoot", 0, 0, 1000, "steps",
    "Lens zoom-out overshoot", "MS41908: steps a zoom-out runs past its stop and "
    "back, to take up the gear's slack. 0: off.");

const Setting SET_LENS_FOCUS_BACKLASH = INT("lensFocusBacklash", 0, 0, 1000, "steps",
    "Lens focus backlash", "MS41908: slack in the focus gear on a reversal, which "
    "autofocus takes up. 0: the built-in estimate.");

// The search that moves the lens once a frame and reads every frame (afsweep):
// off unless the board measured how late the statistic shows the lens.
const Setting SET_LENS_SWEEP_LAG = INT("lensSweepLag", 0, 0, 1000, "1/100 frame",
    "Lens sweep lag", "MS41908: frames from a focus position to the reading that "
    "shows it, in hundredths (205: 2.05). Set, autofocus sweeps once and reads every "
    "frame, where the core has a frame clock. 0: off.");

const Setting SET_LENS_SWEEP_STEP_HZ = INT("lensSweepStepHz", 400, 50, 2000, "steps/s",
    "Lens sweep step rate", "MS41908: the focus steps a second the motor keeps "
    "count at during a sweep.");

const Setting SET_LENS_SWEEP_TURN = INT("lensSweepTurn", 75, 10, 95, "%",
    "Lens sweep burst", "MS41908: how much of each frame a sweep's burst turns for.");

const Setting SET_LENS_TRACK = STRING("lensTrack", "", NULL, "Lens focus tracking",
    "MS41908: zoom:focus,... in steps from the home stops, zoom ascending. Focus "
    "follows the zoom along it. Empty: none.");

const Setting SET_LENS_HOME = BOOL("lensHome", 0, "Home the lens at start",
    "MS41908: drive zoom and focus into their end stops when the lens opens, then "
    "back to where they were.");

static const ActuatorChoice af_algorithms[] = {
    {"af2", "AF2 bounded search"},
    {"blind_seek", "Blind seek (multi-peak tournament)"},
};
static const ActuatorChoice *af_algorithm_at(unsigned i) {
    return i < sizeof af_algorithms / sizeof *af_algorithms ? &af_algorithms[i] : NULL;
}

const Setting SET_AF_ALGORITHM = STRING("afAlgorithm", "af2", af_algorithm_at,
    "Autofocus algorithm",
    "Focus search method for continuous or timed-pulse lenses without position feedback.");

const Setting SET_AF_FAST = BOOL("afFast", 0, "Fast autofocus",
    "Blind seek only: skip the reverse sweep and multi-peak verification once a clear peak "
    "is found.");

const Setting SET_AF_SNAPSHOTS = BOOL("afSnapshots", 0, "Save AF peak snapshots",
    "Blind seek only: save candidate peak JPEGs for the WebUI AF Peaks gallery.");

static const ActuatorChoice af_triggers[] = {
    {"zoom_only", "Zoom only"},
    {"pan_tilt_only", "Pan & tilt only"},
    {"ptz", "Pan, tilt & zoom"},
    {"manual", "Manual only"},
};
static const ActuatorChoice *af_trigger_at(unsigned i) {
    return i < sizeof af_triggers / sizeof *af_triggers ? &af_triggers[i] : NULL;
}

const Setting SET_AF_TRIGGER = STRING("afTrigger", "zoom_only", af_trigger_at,
    "Autofocus trigger axes", "Which PTZ axes trigger automatic refocus after stopping.");

const Setting SET_FRAME_WIDTH = INT("frameWidth", 0, 0, PTZ_PICTURE_STEPS_MAX, "steps", "Frame pan travel",
    "motorsd only: 1x pan travel in 10 ms steps (100 = 1 s). "
    "0: not known.");

const Setting SET_FRAME_HEIGHT = INT("frameHeight", 0, 0, PTZ_PICTURE_STEPS_MAX, "steps", "Frame tilt travel",
    "motorsd only: 1x tilt travel in 10 ms steps (100 = 1 s). "
    "0: not known.");


// ---- a pan/tilt head of stepper motors: gpiostep and ms32006 -----------------
// What the board's head is like. A key both heads have means the same on each;
// where their figures differ by default, 0 is "the backend's own".

const Setting SET_HEAD_PAN_TRAVEL = INT("headPanTravel", 0, 0, 100000, "steps",
    "Head pan travel", "gpiostep and ms32006 heads: steps from one pan stop to the other. "
    "0: not known, so no soft limits, no position and no calibration on that axis.");

const Setting SET_HEAD_TILT_TRAVEL = INT("headTiltTravel", 0, 0, 100000, "steps",
    "Head tilt travel", "gpiostep and ms32006 heads: steps from one tilt stop to the other. "
    "0: not known.");

const Setting SET_HEAD_PAN_LEFT = BOOL("headPanLeft", 1, "Head pans left forward",
    "gpiostep and ms32006 heads: the pan motor's forward direction turns the head left. "
    "Off: it turns it right. The wiring decides it.");

const Setting SET_HEAD_TILT_UP = BOOL("headTiltUp", 1, "Head tilts up forward",
    "gpiostep and ms32006 heads: the tilt motor's forward direction turns the head up. "
    "Off: it turns it down.");

const Setting SET_HEAD_PAN_SPEED = INT("headPanSpeed", 0, 0, MS6_SPEED_MAX, "steps/s",
    "Head pan speed", "gpiostep and ms32006 heads: the top pan rate, what a move runs at "
    "when no speed is asked for. 0: the head's own (gpiostep 62, ms32006 600).");

const Setting SET_HEAD_TILT_SPEED = INT("headTiltSpeed", 0, 0, MS6_SPEED_MAX, "steps/s",
    "Head tilt speed", "gpiostep and ms32006 heads: the top tilt rate. 0: the head's own "
    "(gpiostep 41, ms32006 600).");

const Setting SET_HEAD_CALIBRATE = BOOL("headCalibrate", 0, "Calibrate the head",
    "gpiostep and ms32006 heads: drive each axis into its stops to learn where the head is, "
    "once per boot, or when no saved position can be restored. Needs the travel.");

const Setting SET_HEAD_PAN_CALIBRATE_SPEED = INT("headPanCalibrateSpeed", 0, 0, MS6_SPEED_MAX,
    "steps/s", "Head pan calibration speed",
    "gpiostep and ms32006 heads: the pan rate of the seek into the stops, never faster than "
    "the pan speed. 0: the head's own.");

const Setting SET_HEAD_TILT_CALIBRATE_SPEED = INT("headTiltCalibrateSpeed", 0, 0, MS6_SPEED_MAX,
    "steps/s", "Head tilt calibration speed",
    "gpiostep and ms32006 heads: the tilt rate of the seek into the stops. 0: the head's own.");

const Setting SET_HEAD_PAN_FRAME = INT("headPanFrame", 0, 0, PTZ_PICTURE_STEPS_MAX, "steps",
    "Head steps per frame across", "gpiostep head: the pan steps that turn the picture by "
    "its whole width, so a point tapped on it can be centred. 0: not known.");

const Setting SET_HEAD_TILT_FRAME = INT("headTiltFrame", 0, 0, PTZ_PICTURE_STEPS_MAX, "steps",
    "Head steps per frame down", "gpiostep head: the tilt steps that turn the picture by its "
    "whole height. 0: not known.");

// The head's travel in degrees and the lens's field of view: from them, the steps
// that turn the picture by its own width or height at the zoom it is at (fov.h).
#define NUMBER(k, d, lo, hi, u, t, h)                                                       \
    {.key = (k), .type = SETTING_NUMBER, .def = (d), .num_min = (lo), .num_max = (hi),       \
     .unit = (u),                                                                         \
     .title = (t), .help = (h)}

const Setting SET_HEAD_PAN_DEGREES = NUMBER("headPanDegrees", 0, 0, 360, "deg",
    "Head pan travel in degrees", "The angle the head pans through from one stop to the "
    "other. With the field of view, it says how far to turn to centre a point of the "
    "picture. 0: not known.");

const Setting SET_HEAD_TILT_DEGREES = NUMBER("headTiltDegrees", 0, 0, 360, "deg",
    "Head tilt travel in degrees", "The angle the head tilts through from one stop to the "
    "other. 0: not known.");

const Setting SET_LENS_FOV_H = NUMBER("lensFovH", 0, 0, 180, "deg", "Field of view across",
    "The picture's horizontal field of view at the widest zoom. 0: not known.");

const Setting SET_LENS_FOV_V = NUMBER("lensFovV", 0, 0, 180, "deg", "Field of view down",
    "The picture's vertical field of view at the widest zoom. 0: not known.");

static const ActuatorChoice lens_projections[] = {
    {"rectilinear", "Rectilinear"},
    {"equidistant", "Equidistant (strong barrel distortion)"},
};
static const ActuatorChoice *lens_projection_at(unsigned i) {
    return i < sizeof lens_projections / sizeof *lens_projections ? &lens_projections[i] : NULL;
}

const Setting SET_LENS_PROJECTION = STRING("lensProjection", "rectilinear", lens_projection_at,
    "Lens projection", "How the field of view narrows as the lens zooms in. Rectilinear: "
    "straight lines stay straight, and the tangent of the half-angle shrinks with the "
    "magnification. Equidistant: the angle itself shrinks with it. Wide lenses whose "
    "straight lines bow outwards near the edges usually fit equidistant.");

const Setting SET_HEAD_DEVICE = STRING("headDevice", "/dev/i2c-2", NULL, "Head I2C bus",
    "ms32006 head: the I2C character device the chip is on.");

const Setting SET_HEAD_ADDRESS = INT("headAddress", 0x10, 0x08, 0x77, NULL, "Head I2C address",
    "ms32006 head: the chip's 7-bit address on the bus.");

const Setting SET_HEAD_PAN_START_SPEED = INT("headPanStartSpeed", 0, 0, MS6_SPEED_MAX,
    "steps/s", "Head pan start speed", "ms32006 head: the pan rate a move starts at before "
    "it ramps up. 0: 350.");

const Setting SET_HEAD_TILT_START_SPEED = INT("headTiltStartSpeed", 0, 0, MS6_SPEED_MAX,
    "steps/s", "Head tilt start speed", "ms32006 head: the tilt rate a move starts at. A tilt "
    "motor lifting the head stalls if started too fast. 0: 350.");

const Setting SET_HEAD_RAMP_STEPS = INT("headRampSteps", 60, 0, MS6_RAMP_MAX, "steps",
    "Head ramp", "ms32006 head: the steps over which a move goes from its start speed to its "
    "speed, and back before it ends. 0 runs every move at speed.");

const Setting SET_HEAD_RESTORE = BOOL("headRestore", 1, "Restore the head's position",
    "ms32006 head: take the position the last run saved, rather than calibrate again.");

const Setting SET_HEAD_RECALIBRATE_STEPS = INT("headRecalibrateSteps", 0, 0, 10000000, "steps",
    "Head recalibration interval", "ms32006 head: calibrate an axis again once it has turned "
    "this many steps since it last was, so missed steps do not add up. 0: never.");

const Setting SET_HEAD_RECALIBRATE_IDLE_MS = INT("headRecalibrateIdleMs", 30000, 1000, 3600000,
    "ms", "Head recalibration wait", "ms32006 head: how long the head must stand still before "
    "a recalibration that is due runs.");

const Setting SET_HEAD_POSITION_FILE = STRING("headPositionFile", MS6_POS_PATH, NULL,
    "Head position file", "ms32006 head: where the counted position is kept across a restart. "
    "On tmpfs it lasts until the next boot; on flash it outlasts it.");

const Setting SET_HEAD_PRESET_FILE = STRING("headPresetFile", MS6_PRESET_PATH, NULL,
    "Head preset file", "ms32006 head: where the stored positions are kept.");

const Setting SET_HEAD_CALIBRATE_OVER = INT("headCalibrateOver", -1, -1, 100000, "steps",
    "Head calibration overrun", "ms32006 head: steps the seek runs past the travel, against "
    "the stop. -1: the head's own.");

const Setting *const settings_all[] = {
    &SET_HEAD,
    &SET_HEAD_PORT,
    &SET_HEAD_BAUD,
    &SET_PAN_INVERT,
    &SET_TILT_INVERT,
    &SET_RS485_PIN,
    &SET_PRESET_MAX,
    &SET_PRESET_MS,
    &SET_FOCUS_SEARCH_MS,
    &SET_FOCUS_MIN_RISE,
    &SET_ZOOM_OUT_SETTLE_MS,
    &SET_LENS_ZOOM_STEPS,
    &SET_LENS_FOCUS_STEPS,
    &SET_LENS_ZOOM_MAX,
    &SET_LENS_ZOOM_REVERSED,
    &SET_LENS_SWAP,
    &SET_LENS_HOME,
    &SET_LENS_SPIDEV,
    &SET_LENS_SPI_MODE,
    &SET_LENS_SPI_HZ,
    &SET_LENS_HISILICON,
    &SET_LENS_STROBE_GPIO,
    &SET_LENS_RESET_GPIO,
    &SET_LENS_IRCUT,
    &SET_LENS_IRCUT_INVERTED,
    &SET_LENS_ZOOM_UNITS,
    &SET_LENS_FOCUS_UNITS,
    &SET_LENS_ZOOM_INVERTED,
    &SET_LENS_FOCUS_INVERTED,
    &SET_LENS_FOCUS_REVERSED,
    &SET_LENS_STOP_CLEAR,
    &SET_LENS_WAIT_STREAM,
    &SET_LENS_AUTOFOCUS,
    &SET_LENS_ZOOM_OVERSHOOT,
    &SET_LENS_TRACK,
    &SET_LENS_FOCUS_BACKLASH,
    &SET_LENS_SWEEP_LAG,
    &SET_LENS_SWEEP_STEP_HZ,
    &SET_LENS_SWEEP_TURN,
    &SET_AF_ALGORITHM,
    &SET_AF_FAST,
    &SET_AF_SNAPSHOTS,
    &SET_AF_TRIGGER,
    &SET_FRAME_WIDTH,
    &SET_FRAME_HEIGHT,
    &SET_HEAD_PAN_TRAVEL,
    &SET_HEAD_TILT_TRAVEL,
    &SET_HEAD_PAN_LEFT,
    &SET_HEAD_TILT_UP,
    &SET_HEAD_PAN_SPEED,
    &SET_HEAD_TILT_SPEED,
    &SET_HEAD_CALIBRATE,
    &SET_HEAD_PAN_CALIBRATE_SPEED,
    &SET_HEAD_TILT_CALIBRATE_SPEED,
    &SET_HEAD_PAN_FRAME,
    &SET_HEAD_TILT_FRAME,
    &SET_HEAD_PAN_DEGREES,
    &SET_HEAD_TILT_DEGREES,
    &SET_LENS_FOV_H,
    &SET_LENS_FOV_V,
    &SET_LENS_PROJECTION,
    &SET_HEAD_DEVICE,
    &SET_HEAD_ADDRESS,
    &SET_HEAD_PAN_START_SPEED,
    &SET_HEAD_TILT_START_SPEED,
    &SET_HEAD_RAMP_STEPS,
    &SET_HEAD_RESTORE,
    &SET_HEAD_RECALIBRATE_STEPS,
    &SET_HEAD_RECALIBRATE_IDLE_MS,
    &SET_HEAD_CALIBRATE_OVER,
    &SET_HEAD_POSITION_FILE,
    &SET_HEAD_PRESET_FILE,
    NULL,
};
