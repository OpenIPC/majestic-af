// See settings.h. The table of the plugin's settings, and how each is read.

#include "settings.h"

#include <limits.h>
#include <pthread.h>
#include <stddef.h>

#include "act_ms41908.h"   // the MS41908 lens's defaults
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

bool setting_bool(const Setting *s) {
    return config_get_boolean("ptz", s->key);
}

// A value the owner wrote that is outside the key's range is not used, and
// that is said: once per key and value, since some keys are read on every
// retry of an open. A core that never declared the key answers 0, -1 or
// INT_MIN for it; those are not the owner's and pass in silence.
#define SETTINGS_TRACKED 64
static pthread_mutex_t warn_mu = PTHREAD_MUTEX_INITIALIZER;
static const Setting *warned_key[SETTINGS_TRACKED];
static int warned_value[SETTINGS_TRACKED];

static void warn_out_of_range(const Setting *s, int v) {
    if (v == 0 || v == -1 || v == INT_MIN) {
        return;
    }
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
    int v = config_get_int("ptz", s->key);
    int r = setting_int_of(s, v);
    if (r != v) {
        warn_out_of_range(s, v);
    }
    return r;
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

// The MS41908M lens's geometry (act_ms41908.c, ms_lens_from_config). The
// defaults are the 16x LH13 lens's, so a board that sets none is as before.
const Setting SET_LENS_ZOOM_STEPS = INT("lensZoomSteps", MS_ZOOM_MAX, 200, 20000, "steps",
    "Lens zoom travel", "MS41908 lens only: zoom microsteps from one end stop to the other.");

const Setting SET_LENS_FOCUS_STEPS = INT("lensFocusSteps", MS_FOCUS_MAX, 200, 20000, "steps",
    "Lens focus travel", "MS41908 lens only: focus microsteps from one end stop to the other.");

const Setting SET_LENS_ZOOM_MAX = INT("lensZoomMax", (int)MS_MAG_MAX, 2, 60, "x",
    "Lens zoom ratio", "MS41908 lens only: the magnification at the tele end.");

const Setting SET_LENS_ZOOM_REVERSED = BOOL("lensZoomReversed", 0, "Lens zoom reversed",
    "MS41908 lens only: the zoom motor's home stop is the wide end, not the tele end.");

const Setting SET_LENS_SWAP = BOOL("lensSwap", 0, "Lens motors swapped",
    "MS41908 lens only: zoom is on the focus motor and focus on the zoom motor.");

const Setting SET_LENS_HOME = BOOL("lensHome", 0, "Home the lens at start",
    "MS41908 lens only: drive zoom and focus into their end stops when the lens opens, then "
    "zoom back to where it was, so no position is ever a guess.");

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

const Setting SET_FRAME_WIDTH = INT("frameWidth", 0, 0, 2000, "steps", "Frame pan travel",
    "motorsd only: 1x pan travel in 10 ms steps (100 = 1 s, max 2000 so edge moves fit "
    "ptzstep; 0 disables).");

const Setting SET_FRAME_HEIGHT = INT("frameHeight", 0, 0, 2000, "steps", "Frame tilt travel",
    "motorsd only: 1x tilt travel in 10 ms steps (100 = 1 s, max 2000 so edge moves fit "
    "ptzstep; 0 disables).");

const Setting *const settings_all[] = {
    &SET_HEAD,
    &SET_HEAD_PORT,
    &SET_HEAD_BAUD,
    &SET_PAN_INVERT,
    &SET_TILT_INVERT,
    &SET_RS485_PIN,
    &SET_PRESET_MAX,
    &SET_PRESET_MS,
    &SET_LENS_ZOOM_STEPS,
    &SET_LENS_FOCUS_STEPS,
    &SET_LENS_ZOOM_MAX,
    &SET_LENS_ZOOM_REVERSED,
    &SET_LENS_SWAP,
    &SET_LENS_HOME,
    &SET_AF_ALGORITHM,
    &SET_AF_FAST,
    &SET_AF_SNAPSHOTS,
    &SET_AF_TRIGGER,
    &SET_FRAME_WIDTH,
    &SET_FRAME_HEIGHT,
    NULL,
};
