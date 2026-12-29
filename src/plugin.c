// majestic-af — out-of-core autofocus and PTZ plugin for majestic (OpenIPC).
//
// The ABI boundary (include/majestic/af_plugin_abi.h): majestic dlsym's
// af_plugin_call / af_plugin_exit here and calls them from its /autofocus,
// /zoom and /ptz handlers; this plugin resolves the core HAL seams
// (sdk_get_focus_value, sdk_set_zoom_mag, config_get_*) against the executable
// at dlopen.
//
// Everything below the ABI lives in three files: proto.c builds the wire
// frames, motion.c owns the port and is the only thing that writes to it, and
// engine.c + af2.c run the contrast search through motion.c's actuator hook.
// This file is only the adapter from the two-token command ABI to those.

#include <majestic/af.h>
#include <majestic/af_plugin_abi.h>
#include <majestic/log.h>

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "motion.h"
#include "proto.h"
#include "schema.h"

// engine.c: synchronous teardown — joins the worker + reader and closes the
// port before we return.
void af_engine_stop(void);
// engine.c: bring the motor back if a reload left this .so mapped but its
// constructor un-re-run (see af_engine_ensure). A no-op while the engine is up.
void af_engine_ensure(void);

static const char *map_trigger(int r) {
    // af_trigger: started, preempted-and-rearmed, refused because there is no
    // motor to drive, or could-not-start-one-now. `unavailable` is the same word
    // the ptz and zoom verbs answer in that state, and the WebUI already words it.
    switch (r) {
    case AF_TRIGGER_STARTED:     return "started";
    case AF_TRIGGER_RESTARTED:   return "restarted";
    case AF_TRIGGER_UNAVAILABLE: return "unavailable";
    default:                     return "busy";
    }
}

// Answers that outlive the call. The ABI promises the returned pointer stays
// valid until the next call; these two buffers are only ever written from the
// calling thread (the core's HTTP loop), which is the same thread that reads
// them back out.
static char ptz_reply[64];
static char ptz_caps[PTZ_CAPS_MAX];

// "<verb>[:<ms>[:<speed>]]" (ptz_command_parse). The verb is matched against
// the closed list in proto.c, so no request token ever reaches the wire
// unvalidated, and a field that is not a plain number in range makes the whole
// command a bad request: the core turns a NULL from here into a 400 rather than
// putting a frame on the wire with a length or a speed nobody asked for. A
// duration of 0 falls back to the configured default. The speed field is sent
// only by a core that has read `speeds=` on the capability line.
static const char *do_ptz(const char *val) {
    if (!*val) {
        return motion_describe(ptz_caps, sizeof ptz_caps);
    }
    // Not a verb of the wire's (proto.c), so it is taken before the parse,
    // which would refuse it. It takes no duration or speed.
    if (!strcmp(val, "calibrate")) {
        switch (af_ptz_calibrate()) {
        case MOTION_CALIBRATE_RUNNING:     return "calibrating";
        case MOTION_CALIBRATE_UNAVAILABLE: return "unavailable";
        default:                           return NULL;
        }
    }

    PtzCommand c;
    if (!ptz_command_parse(val, &c)) {
        return NULL;
    }
    enum PtzVerb v = c.verb;
    if (v == PTZ_STOP) {
        return af_ptz_move(PTZ_STOP, 0) ? "stopped" : "unavailable";
    }
    if (!af_ptz_move_at(v, (int)c.ms, c.speed)) {
        return "unavailable";
    }
    snprintf(ptz_reply, sizeof ptz_reply, "moving %s", ptz_verb_name(v));
    return ptz_reply;
}

const char *af_plugin_call(const char *cmd, const char *val) {
    if (!cmd || !val) {
        return NULL;
    }

    // The settings this plugin has, for the core's config schema. Answered
    // before the engine is touched: the core asks on every config reload, and
    // describing a setting must never be what starts a motor.
    if (!strcmp(cmd, "schema")) {
        static char schema[SCHEMA_MAX];
        if (!schema_write(schema, sizeof schema, actuator_choice, actuator_head_choice)) {
            // The core would keep its built-in list and every driver added
            // since would vanish from the settings page, so say why.
            log_e("settings description is over %d bytes; majestic keeps its "
                  "own list", SCHEMA_MAX);
            return NULL;
        }
        return schema;
    }

    // A pipeline rebuild reloads this plugin without unmapping it, so the
    // constructor that starts the engine does not re-run. Revive it on the first
    // call after such a reload -- the pad's /autofocus/status poll or any verb --
    // so the motor does not stay dead until a restart. No-op while it is up.
    af_engine_ensure();

    if (!strcmp(cmd, "autofocus")) {
        if (!strcmp(val, "status")) {
            return af_status();               // "idle" | "running" | "done fv=… …"
        }
        if (!strcmp(val, "run")) {
            return map_trigger(af_trigger(false));
        }
        if (!strcmp(val, "settle")) {
            return map_trigger(af_trigger(true));
        }
        if (!strcmp(val, "cancel")) {
            int r = af_cancel_pass();
            return r == 0 ? "cancelled" : r == 1 ? "idle" : "unavailable";
        }
        // The core's night mode switched, and which way: the filter follows on
        // an actuator that drives it (motion_follow_night), and the lens refocuses
        // in the new light (af_book_daynight).
        if (!strcmp(val, "daynight:day") || !strcmp(val, "daynight:night")) {
            motion_follow_night(!strcmp(val, "daynight:night"));
            return af_book_daynight();
        }
        // The mode night mode is in when it starts, and after this plugin
        // loads: not a switch, so no focus pass, but a latching filter that a
        // power cut or a kill left in the other position is set right.
        if (!strcmp(val, "daynight:day:start") || !strcmp(val, "daynight:night:start")) {
            return motion_follow_night(!strcmp(val, "daynight:night:start")) ? "set" : "none";
        }
        return NULL;
    }

    if (!strcmp(cmd, "ptz")) {
        return do_ptz(val);
    }

    // "<verb>:<steps>[:<speed>]": a relative pan/tilt move that stops by
    // itself, offered as `steps=` on the capability line where the motor can
    // count. A malformed command is NULL (the core's 400), as for "ptz".
    if (!strcmp(cmd, "ptzstep")) {
        PtzStepCommand c;
        if (!ptz_step_command_parse(val, &c)) {
            return NULL;
        }
        if (!af_ptz_step(c.verb, c.steps, c.speed)) {
            return "unavailable";
        }
        snprintf(ptz_reply, sizeof ptz_reply, "moving %s", ptz_verb_name(c.verb));
        return ptz_reply;
    }

    // "<right>:<up>[:<speed>]": the view turned by a share of the picture,
    // offered as `turn=1` where the frame is known.
    if (!strcmp(cmd, "ptzturn")) {
        PtzTurnCommand c;
        if (!ptz_turn_command_parse(val, &c)) {
            return NULL;
        }
        switch (af_ptz_turn(c.right, c.up, c.speed)) {
        case MOTION_TURN_MOVING: return "moving";
        case MOTION_TURN_THERE:  return "there";
        default:                 return "unavailable";
        }
    }

    // "": where the pan/tilt head is, offered as `position=1` on the capability
    // line where it can say: "pan=<p> tilt=<t>", -1..1 each, an axis it cannot
    // vouch for left out, "unknown" for neither. It never moves anything.
    if (!strcmp(cmd, "ptzpos")) {
        if (*val) {
            return NULL;
        }
        double pan = 0, tilt = 0;
        bool pk = false, tk = false;
        if (!af_ptz_position(&pan, &tilt, &pk, &tk)) {
            return "unknown";
        }
        int used = pk ? snprintf(ptz_reply, sizeof ptz_reply, "pan=%.4f", pan) : 0;
        if (used < 0) {
            used = 0;
        }
        if (tk) {
            snprintf(ptz_reply + used, sizeof ptz_reply - (size_t)used, "%stilt=%.4f",
                     used ? " " : "", tilt);
        }
        return ptz_reply;
    }

    // "set:<n>" | "go:<n>" | "clear:<n>": the pan/tilt motor's stored positions,
    // offered as `presets=1-<max>` on the capability line where it has them
    // (OpenIPC/majestic-af#37). A malformed command is NULL (the core's 400).
    if (!strcmp(cmd, "ptzpreset")) {
        enum PtzPresetOp op;
        int n;
        if (!ptz_preset_command_parse(val, &op, &n)) {
            return NULL;
        }
        if (!af_ptz_preset(op, n)) {
            return "unavailable";
        }
        snprintf(ptz_reply, sizeof ptz_reply, "%s %d",
                 op == PTZ_PRESET_SET ? "preset set" : op == PTZ_PRESET_GO ? "moving to preset"
                                                                         : "preset cleared", n);
        return ptz_reply;
    }

    // The original spelling of two of the ptz verbs, kept because majestic's
    // /zoom endpoint and anything driving the TCP command server still say it.
    if (!strcmp(cmd, "zoom")) {
        if (!strcmp(val, "tele")) {
            return af_ptz_move(PTZ_TELE, 0) ? "zooming" : "unavailable";
        }
        if (!strcmp(val, "wide")) {
            return af_ptz_move(PTZ_WIDE, 0) ? "zooming" : "unavailable";
        }
        if (!strcmp(val, "stop")) {
            // This used to be a lie: it answered "stopped" without writing a
            // single byte, because the pulses it was stopping ended by
            // themselves. A held button now runs the motor until told
            // otherwise, so the stop has to reach the wire.
            return af_ptz_move(PTZ_STOP, 0) ? "stopped" : "unavailable";
        }
        return NULL;
    }

    return NULL;                              // unknown command -> core reports it
}

void af_plugin_exit(void) {
    af_engine_stop();
}

// Open the port and start the magnification reader the moment the .so is
// loaded (the core dlopen's it in af_plugin_init, after config is loaded), so
// the OSD %@ token and /zoom (GET) have a value without waiting for the first
// AF, and the first pad press does not pay for the open. Torn down in
// af_plugin_exit / af_engine_stop before dlclose.
__attribute__((constructor)) static void af_plugin_load(void) {
    af_engine_start();
}
