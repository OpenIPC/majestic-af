// The description the core turns into settings-page controls. The core's
// parser refuses a malformed one outright, so the bytes are pinned here.

#include <greatest.h>

#include <stdio.h>
#include <string.h>

#include "schema.h"
#include "settings.h"
#include "majestic/log.h"

#include <limits.h>
#include <stdarg.h>

// src/actuator.c's table points at the backends; the test links the
// table, not the drivers.
const Actuator act_uart = {.name = "pelco"};
const Actuator act_anjoy = {.name = "pelco"};
Actuator act_ms41908 = {.name = "ms41908"};
const Actuator act_gpiostep = {.name = "gpiostep"};
const Actuator act_kmotor = {.name = "kmotor"};
const Actuator act_visca = {.name = "visca"};
#ifdef HAVE_ACT_MOTORSD
const Actuator act_motorsd = {.name = "motorsd"};
#endif
const Actuator act_ms32006 = {.name = "ms32006"};

// The core's config, for settings.c's readers: one key at a time.
static const char *cfg_key, *cfg_str;
static int cfg_int;
static bool cfg_bool;
const char *config_get_string(const char *path, const char *key) {
    return !strcmp(path, "ptz") && cfg_key && !strcmp(key, cfg_key) ? cfg_str : NULL;
}
int config_get_int(const char *path, const char *key) {
    return !strcmp(path, "ptz") && cfg_key && !strcmp(key, cfg_key) ? cfg_int : 0;
}
// settings.c's warnings, the last one kept.
static char last_log[256];
static int logs;
void log_log(enum LogType level, const char *file, int line, const char *func,
             const char *fmt, ...) {
    (void)level;
    (void)file;
    (void)line;
    (void)func;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(last_log, sizeof last_log, fmt, ap);
    va_end(ap);
    logs++;
}
bool config_get_boolean(const char *path, const char *key) {
    return !strcmp(path, "ptz") && cfg_key && !strcmp(key, cfg_key) && cfg_bool;
}

static const ActuatorChoice two[] = {
    {"pelco-xm", "XiongMai lens MCU (UART)"},
    {"newlens", "New \"lens\" (SPI)"},
};

static const ActuatorChoice *two_at(unsigned i) {
    return i < 2 ? &two[i] : NULL;
}

static const ActuatorChoice *none_at(unsigned i) {
    (void)i;
    return NULL;
}

TEST lists_every_choice_with_its_title(void) {
    char buf[512];
    ASSERT(schema_write(buf, sizeof buf, two_at, NULL));
    ASSERT_STR_EQ(
        "{\"properties\":{\"actuator\":{"
        "\"enum\":[\"pelco-xm\",\"newlens\"],"
        "\"x-enum-titles\":{\"pelco-xm\":\"XiongMai lens MCU (UART)\","
        "\"newlens\":\"New \\\"lens\\\" (SPI)\"}}}}",
        buf);
    PASS();
}

// Half a list would have the core offer some drivers and refuse the rest, so
// a description that does not fit is no description: the core keeps its own.
TEST a_buffer_too_small_says_nothing(void) {
    char buf[40];
    memset(buf, 'x', sizeof buf);
    ASSERT_FALSE(schema_write(buf, sizeof buf, two_at, NULL));
    ASSERT_STR_EQ("", buf);
    PASS();
}

TEST an_empty_list_is_still_an_object(void) {
    char buf[128];
    ASSERT(schema_write(buf, sizeof buf, none_at, NULL));
    ASSERT_STR_EQ(
        "{\"properties\":{\"actuator\":{\"enum\":[],\"x-enum-titles\":{}}}}",
        buf);
    PASS();
}

// The real list, from src/actuator.c, against the core's limit. The backends
// are the test's own empty ones (below): only the names and titles are read.
TEST the_real_list_fits_and_names_every_driver(void) {
    static char buf[SCHEMA_MAX];
    ASSERT(schema_write(buf, sizeof buf, actuator_choice, actuator_head_choice));
    for (unsigned i = 0; actuator_choice(i); i++) {
        char quoted[64];
        snprintf(quoted, sizeof quoted, "\"%s\"", actuator_choice(i)->name);
        ASSERT(strstr(buf, quoted) != NULL);
    }
    PASS();
}

// ptz.head is the plugin's own key, so it must carry what the core requires of
// one -- a type, a default and a title -- and its default must be a choice.
TEST the_head_key_is_a_whole_plugin_key(void) {
    static char buf[SCHEMA_MAX];
    ASSERT(schema_write(buf, sizeof buf, actuator_choice, actuator_head_choice));
    const char *h = strstr(buf, "\"head\":{");
    ASSERT(h != NULL);
    ASSERT(strstr(h, "\"type\":\"string\"") != NULL);
    ASSERT(strstr(h, "\"default\":\"none\"") != NULL);
    ASSERT(strstr(h, "\"title\":\"Pan/tilt head\"") != NULL);
    ASSERT(strstr(h, "\"enum\":[\"none\",\"pelco-d\",\"ms32006\",\"kmotor\"]") != NULL);
    ASSERT_STR_EQ("none", actuator_head_choice(0)->name);
    ASSERT(strstr(buf, "\"panInvert\":{\"type\":\"boolean\",\"default\":false,") != NULL);
    ASSERT(strstr(buf, "\"tiltInvert\":{\"type\":\"boolean\",\"default\":false,") != NULL);
    ASSERT(strstr(buf, "\"presetMax\":{\"type\":\"integer\",\"default\":32,") != NULL);
    ASSERT(strstr(buf, "\"headPort\":{\"type\":\"string\",\"default\":\"\",") != NULL);
    ASSERT(strstr(buf, "\"headBaud\":{\"type\":\"integer\",\"default\":0,") != NULL);
    ASSERT(strstr(buf, "\"rs485Pin\":{\"type\":\"integer\",\"default\":-1,"));
    ASSERT(strstr(buf, "\"presetMs\":{\"type\":\"integer\",\"default\":4000,") != NULL);
    ASSERT(strstr(buf, "\"afAlgorithm\":{\"type\":\"string\",\"default\":\"af2\",") != NULL);
    ASSERT(strstr(buf, "\"frameWidth\":{\"type\":\"integer\",\"default\":0,") != NULL);
    ASSERT(strstr(buf, "\"frameHeight\":{\"type\":\"integer\",\"default\":0,") != NULL);
    // The after-zoom focus keys: af2's and the actuator's own defaults, so a board that sets none
    // is as before. focusMinRise's unit is a literal percent sign, which a printf format must
    // escape: unescaped, glibc printed it and musl refused the whole description.
    ASSERT(strstr(buf, "\"focusSearchMs\":{\"type\":\"integer\",\"default\":4000,") != NULL);
    ASSERT(strstr(buf, "\"focusMinRise\":{\"type\":\"integer\",\"default\":0,"
                       "\"minimum\":0,\"maximum\":1000,\"x-unit\":\"%\",") != NULL);
    ASSERT(strstr(buf, "\"zoomOutSettleMs\":{\"type\":\"integer\",\"default\":0,") != NULL);
    // The object closes: the head is the last key, then properties, then the whole.
    size_t len = strlen(buf);
    ASSERT_EQ('}', buf[len - 1]);
    ASSERT_EQ('}', buf[len - 2]);
    PASS();
}

// The lens settings' defaults are printed from the backend's constants, which
// it also compares each setting with, so the bytes are pinned here.
TEST lens_defaults_are_the_backends_constants(void) {
    static char buf[SCHEMA_MAX];
    ASSERT(schema_write(buf, sizeof buf, actuator_choice, actuator_head_choice));
    ASSERT(strstr(buf, "\"lensZoomSteps\":{\"type\":\"integer\",\"default\":2610,") != NULL);
    ASSERT(strstr(buf, "\"lensFocusSteps\":{\"type\":\"integer\",\"default\":1280,") != NULL);
    ASSERT(strstr(buf, "\"lensZoomMax\":{\"type\":\"number\",\"default\":16,\"minimum\":1.1,"
                       "\"maximum\":60,") != NULL);
    PASS();
}

// ---- which head a camera gets (actuator_select_head) ---------------------

static bool pans(enum PtzVerb v) { (void)v; return true; }
static bool zooms(enum PtzVerb v) { return v == PTZ_TELE || v == PTZ_WIDE; }
static const Actuator panning_lens = {.name = "gpiostep", .has = pans};
static const Actuator zoom_lens = {.name = "ms41908", .has = zooms};

TEST no_head_unless_one_is_named(void) {
    const char *why = "unset";
    ASSERT_EQ(NULL, actuator_select_head(NULL, &zoom_lens, false, &why));
    ASSERT_EQ(NULL, why);
    ASSERT_EQ(NULL, actuator_select_head("", &zoom_lens, false, &why));
    ASSERT_EQ(NULL, actuator_select_head("none", &zoom_lens, false, &why));
    ASSERT_EQ(NULL, actuator_select_head("pelco-xm", &zoom_lens, false, &why));   // a lens wire
    ASSERT_EQ(NULL, why);   // nothing asked for, nothing to say
    PASS();
}

TEST a_pelco_d_head_beside_an_spi_lens(void) {
    const char *why = "unset";
    ASSERT_EQ(&act_uart, actuator_select_head("pelco-d", &zoom_lens, false, &why));
    ASSERT_EQ(NULL, why);
    PASS();
}

static bool on_a_tty(char *port, size_t n, int *baud, int *addr) {
    (void)port; (void)n; (void)baud; (void)addr;
    return true;
}
static const Actuator serial_lens = {.name = "visca", .has = zooms, .line = on_a_tty};

// A Xiongmai V200 head is on /dev/motor, a wire of its own: it sits beside a
// lens on any bus, serial included.
TEST a_kmotor_head_beside_a_lens(void) {
    const char *why = "unset";
    ASSERT_EQ(&act_kmotor, actuator_select_head("kmotor", &zoom_lens, false, &why));
    ASSERT_EQ(NULL, why);
    why = "unset";
    ASSERT_EQ(&act_kmotor, actuator_select_head("kmotor", &serial_lens, false, &why));
    ASSERT_EQ(NULL, why);
    PASS();
}

// One tty cannot be both the lens and the head, and a lens that pans would
// give pan two owners: both are refused, and say why.
TEST a_head_the_lens_cannot_have_is_refused_with_a_reason(void) {
    const char *why = NULL;
    ASSERT_EQ(NULL, actuator_select_head("pelco-d", &act_uart, false, &why));
    ASSERT(why != NULL);
    why = NULL;
    ASSERT_EQ(NULL, actuator_select_head("pelco-d", &panning_lens, false, &why));
    ASSERT(why != NULL);
    PASS();
}

// A serial lens (VISCA) is on ptz.port itself; a Pelco-D head there would send
// a second protocol down the lens's wire.
static bool a_line(char *port, size_t n, int *baud, int *addr) {
    (void)port; (void)n; (void)baud; (void)addr;
    return false;
}

TEST a_head_beside_a_serial_lens_is_refused(void) {
    static const Actuator serial_lens = {.name = "visca", .has = zooms, .line = a_line};
    const char *why = NULL;
    ASSERT_EQ(NULL, actuator_select_head("pelco-d", &serial_lens, false, &why));
    ASSERT(why != NULL);
    PASS();
}

// With a port of its own (ptz.headPort) the head no longer shares the serial
// lens's wire, so it is had; the other two refusals stand.
TEST a_head_on_its_own_port_beside_a_serial_lens(void) {
    static const Actuator serial_lens = {.name = "visca", .has = zooms, .line = a_line};
    const char *why = "unset";
    ASSERT_EQ(&act_uart, actuator_select_head("pelco-d", &serial_lens, true, &why));
    ASSERT_EQ(NULL, why);
    ASSERT_EQ(NULL, actuator_select_head("pelco-d", &act_uart, true, &why));
    ASSERT(why != NULL);
    why = NULL;
    ASSERT_EQ(NULL, actuator_select_head("pelco-d", &panning_lens, true, &why));
    ASSERT(why != NULL);
    PASS();
}

// headPort is the head's own only when it is not the lens's port again.
TEST the_head_port_is_its_own_unless_it_is_the_lens_port(void) {
    ASSERT_FALSE(actuator_head_own_port(NULL, "/dev/ttyAMA0"));
    ASSERT_FALSE(actuator_head_own_port("", "/dev/ttyAMA0"));
    ASSERT_FALSE(actuator_head_own_port("/dev/ttyAMA0", "/dev/ttyAMA0"));
    ASSERT_FALSE(actuator_head_own_port("/dev/ttyAMA0", ""));     // the default
    ASSERT_FALSE(actuator_head_own_port("/dev/ttyAMA0", NULL));
    ASSERT(actuator_head_own_port("/dev/ttyAMA1", "/dev/ttyAMA0"));
    ASSERT(actuator_head_own_port("tcp://10.0.0.2:4001", "/dev/ttyAMA0"));
    PASS();
}


// ---- the settings table (settings.c) -------------------------------------

// Every setting is one the core can declare: a key of its own, a title, a
// default its own reading keeps, and a line in the answer.
TEST every_setting_is_a_whole_plugin_key(void) {
    static char buf[SCHEMA_MAX];
    ASSERT(schema_write(buf, sizeof buf, actuator_choice, actuator_head_choice));
    for (unsigned i = 0; settings_all[i]; i++) {
        const Setting *s = settings_all[i];
        ASSERT(s->key && *s->key);
        ASSERT(s->title && *s->title);
        for (unsigned j = 0; j < i; j++) {
            ASSERT(strcmp(s->key, settings_all[j]->key) != 0);
        }
        char line[80];
        snprintf(line, sizeof line, "\"%s\":{\"type\":", s->key);
        ASSERTm(s->key, strstr(buf, line) != NULL);
        if (s->type == SETTING_INT) {
            ASSERT(s->min <= s->max);
            ASSERT_EQ(s->def, setting_int_of(s, s->def));
        }
        if (s->type == SETTING_NUMBER) {
            ASSERTm(s->key, s->num_min < s->num_max);
            ASSERTm(s->key, s->def >= s->num_min && s->def <= s->num_max);
        }
        if (s->type == SETTING_STRING && s->choices) {
            bool listed = false;
            for (unsigned c = 0; s->choices(c); c++) {
                listed = listed || !strcmp(s->choices(c)->name, s->def_str);
            }
            ASSERTm(s->key, listed);
        }
    }
    PASS();
}

// A core that never declared a key answers 0, -1 or INT_MIN for it, and one
// the schema should have refused can still be in the file: either reads as
// the default. A value in range is the owner's.
TEST an_integer_out_of_range_reads_as_the_default(void) {
    ASSERT_EQ(32, setting_int_of(&SET_PRESET_MAX, INT_MIN));
    ASSERT_EQ(32, setting_int_of(&SET_PRESET_MAX, 256));
    ASSERT_EQ(0, setting_int_of(&SET_PRESET_MAX, 0));
    ASSERT_EQ(4000, setting_int_of(&SET_PRESET_MS, 0));
    ASSERT_EQ(-1, setting_int_of(&SET_RS485_PIN, INT_MIN));
    ASSERT_EQ(0, setting_int_of(&SET_RS485_PIN, 0));
    // A kernel that numbers its GPIO chips from 512 has no pin under 512.
    ASSERT_EQ(560, setting_int_of(&SET_RS485_PIN, 560));
    ASSERT_EQ(0, setting_int_of(&SET_HEAD_BAUD, -1));
    ASSERT_EQ(9600, setting_int_of(&SET_HEAD_BAUD, 9600));
    PASS();
}

TEST a_missing_or_empty_string_reads_as_the_default(void) {
    ASSERT_STR_EQ("zoom_only", setting_string_of(&SET_AF_TRIGGER, NULL));
    ASSERT_STR_EQ("zoom_only", setting_string_of(&SET_AF_TRIGGER, ""));
    ASSERT_STR_EQ("ptz", setting_string_of(&SET_AF_TRIGGER, "ptz"));
    ASSERT_STR_EQ("", setting_string_of(&SET_HEAD_PORT, NULL));
    ASSERT_STR_EQ("none", setting_string_of(&SET_HEAD, NULL));
    PASS();
}

// The readers ask the core for ptz.<key>, the key the answer declared.
TEST the_readers_ask_for_the_declared_key(void) {
    cfg_key = "presetMs";
    cfg_str = "1500";
    cfg_int = 1500;
    ASSERT_EQ(1500, setting_int(&SET_PRESET_MS));
    cfg_key = "headPort";
    cfg_str = "/dev/ttyAMA1";
    ASSERT_STR_EQ("/dev/ttyAMA1", setting_string(&SET_HEAD_PORT));
    cfg_key = "lensSwap";
    cfg_str = "true";
    cfg_bool = true;
    ASSERT(setting_bool(&SET_LENS_SWAP));
    ASSERT_FALSE(setting_bool(&SET_LENS_HOME));
    cfg_key = NULL;
    ASSERT_EQ(4000, setting_int(&SET_PRESET_MS));
    PASS();
}

// A value the owner wrote outside the range is not used, and the log says so,
// once: some keys are read on every retry of an open. Whatever the value: 0 is
// as wrong for presetMs as 100500 is for frameWidth. A key majestic.yaml does not
// hold says nothing, whatever config_get_int answers for it.
TEST a_value_out_of_range_is_said_once(void) {
    logs = 0;
    cfg_key = "frameWidth";
    cfg_str = "100500";
    cfg_int = 100500;
    ASSERT_EQ(0, setting_int(&SET_FRAME_WIDTH));
    ASSERT_EQ(1, logs);
    ASSERT(strstr(last_log, "ptz.frameWidth=100500 is outside 0..100000; using 0") != NULL);
    ASSERT_EQ(0, setting_int(&SET_FRAME_WIDTH));
    ASSERT_EQ(1, logs);
    cfg_str = "200000";   // another value is said again
    cfg_int = 200000;
    ASSERT_EQ(0, setting_int(&SET_FRAME_WIDTH));
    ASSERT_EQ(2, logs);
    cfg_key = "presetMs";
    cfg_str = NULL;   // not in majestic.yaml
    cfg_int = INT_MIN;
    ASSERT_EQ(4000, setting_int(&SET_PRESET_MS));
    cfg_int = 0;
    ASSERT_EQ(4000, setting_int(&SET_PRESET_MS));
    ASSERT_EQ(2, logs);
    cfg_str = "0";   // in it, and wrong
    ASSERT_EQ(4000, setting_int(&SET_PRESET_MS));
    ASSERT_EQ(3, logs);
    ASSERT(strstr(last_log, "ptz.presetMs=0 is outside 500..30000; using 4000") != NULL);
    cfg_key = NULL;
    cfg_str = NULL;
    PASS();
}

// A number may have a fraction; one out of range or not a number at all is the
// default, and the log says so. One majestic.yaml does not hold is the default.
TEST a_number_may_have_a_fraction(void) {
    cfg_key = "lensZoomMax";
    cfg_str = "2.9";
    ASSERT_IN_RANGE(2.9f, setting_number(&SET_LENS_ZOOM_MAX), 0.0001f);
    cfg_str = "20";
    ASSERT_IN_RANGE(20.0f, setting_number(&SET_LENS_ZOOM_MAX), 0.0001f);
    cfg_str = "1.88";   // a lens of less than 2x
    ASSERT_IN_RANGE(1.88f, setting_number(&SET_LENS_ZOOM_MAX), 0.0001f);
    logs = 0;
    cfg_str = "70";
    ASSERT_IN_RANGE(16.0f, setting_number(&SET_LENS_ZOOM_MAX), 0.0001f);
    cfg_str = "x4";
    ASSERT_IN_RANGE(16.0f, setting_number(&SET_LENS_ZOOM_MAX), 0.0001f);
    ASSERT_EQ(2, logs);
    ASSERT(strstr(last_log, "ptz.lensZoomMax=x4 is not a number in 1.1..60") != NULL);
    cfg_str = "1";   // no zoom: refused where the schema refuses it
    ASSERT_IN_RANGE(16.0f, setting_number(&SET_LENS_ZOOM_MAX), 0.0001f);
    ASSERT_EQ(3, logs);
    cfg_str = NULL;
    ASSERT_IN_RANGE(16.0f, setting_number(&SET_LENS_ZOOM_MAX), 0.0001f);
    ASSERT_EQ(3, logs);
    cfg_key = NULL;
    PASS();
}

// A key majestic.yaml does not hold reads its default: the core answers it with
// false or 0, not with the default it was declared with (andrein on the E340:
// lensAutofocus and headRestore read false while unset). Held, the owner's value
// stands, false and 0 included.
TEST an_unset_key_reads_its_default(void) {
    cfg_key = NULL;
    cfg_str = NULL;
    cfg_bool = false;
    cfg_int = 0;
    for (unsigned i = 0; settings_all[i]; i++) {
        const Setting *st = settings_all[i];
        if (st->type == SETTING_BOOL)
            ASSERT_EQm(st->key, st->def != 0, setting_bool(st));
        if (st->type == SETTING_INT)
            ASSERT_EQm(st->key, st->def, setting_int(st));
    }
    ASSERT(setting_bool(&SET_LENS_AUTOFOCUS));
    ASSERT(setting_bool(&SET_HEAD_RESTORE));
    ASSERT(setting_bool(&SET_LENS_HISILICON));
    ASSERT_EQ(600, setting_int(&SET_HEAD_RAMP_STEPS));
    ASSERT_EQ(-1, setting_int(&SET_HEAD_CALIBRATE_OVER));
    cfg_key = "lensAutofocus";   // held, and false
    cfg_str = "false";
    ASSERT_FALSE(setting_bool(&SET_LENS_AUTOFOCUS));
    cfg_key = "headRampSteps";   // held, and 0
    cfg_str = "0";
    ASSERT_EQ(0, setting_int(&SET_HEAD_RAMP_STEPS));
    cfg_key = NULL;
    cfg_str = NULL;
    PASS();
}

SUITE(schema_suite) {
    RUN_TEST(the_real_list_fits_and_names_every_driver);
    RUN_TEST(lists_every_choice_with_its_title);
    RUN_TEST(a_buffer_too_small_says_nothing);
    RUN_TEST(an_empty_list_is_still_an_object);
    RUN_TEST(the_head_key_is_a_whole_plugin_key);
    RUN_TEST(lens_defaults_are_the_backends_constants);
    RUN_TEST(every_setting_is_a_whole_plugin_key);
    RUN_TEST(an_integer_out_of_range_reads_as_the_default);
    RUN_TEST(a_missing_or_empty_string_reads_as_the_default);
    RUN_TEST(the_readers_ask_for_the_declared_key);
    RUN_TEST(an_unset_key_reads_its_default);
    RUN_TEST(a_value_out_of_range_is_said_once);
    RUN_TEST(a_number_may_have_a_fraction);
    RUN_TEST(no_head_unless_one_is_named);
    RUN_TEST(a_pelco_d_head_beside_an_spi_lens);
    RUN_TEST(a_kmotor_head_beside_a_lens);
    RUN_TEST(a_head_the_lens_cannot_have_is_refused_with_a_reason);
    RUN_TEST(a_head_on_its_own_port_beside_a_serial_lens);
    RUN_TEST(the_head_port_is_its_own_unless_it_is_the_lens_port);
    RUN_TEST(a_head_beside_a_serial_lens_is_refused);
}
