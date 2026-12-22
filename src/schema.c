// See schema.h. The shape is the one /api/v1/config.schema.json serves, so
// what goes in here is what a contributor reads back out of the camera.

#include "schema.h"

#include "settings.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    char *buf;
    size_t cap, len;
    bool ok;
} Out;

// printf-checked: every key's text is a format string here, and a stray % in one (a unit) made
// musl's vsnprintf refuse the whole description while glibc printed it.
__attribute__((format(printf, 2, 3)))
static void put(Out *o, const char *fmt, ...) {
    if (!o->ok) {
        return;
    }
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(o->buf + o->len, o->cap - o->len, fmt, ap);
    va_end(ap);
    if (n < 0 || (size_t)n >= o->cap - o->len) {
        o->ok = false;
        return;
    }
    o->len += (size_t)n;
}

// A JSON string. The names are tokens and the titles are literals in
// actuator.c, but a quote in a title written there one day must not turn the
// whole description into something the core refuses.
static void put_str(Out *o, const char *s) {
    put(o, "\"");
    for (; *s; s++) {
        if (*s == '"' || *s == '\\') {
            put(o, "\\%c", *s);
        } else if ((unsigned char)*s < 0x20) {
            put(o, "\\u%04x", (unsigned char)*s);
        } else {
            put(o, "%c", *s);
        }
    }
    put(o, "\"");
}

// The "enum" and "x-enum-titles" members of one key, from its list.
static void put_choices(Out *o, const ActuatorChoice *(*choice)(unsigned i)) {
    const ActuatorChoice *c;
    put(o, "\"enum\":[");
    for (unsigned i = 0; (c = choice(i)); i++) {
        put(o, i ? "," : "");
        put_str(o, c->name);
    }
    put(o, "],\"x-enum-titles\":{");
    for (unsigned i = 0; (c = choice(i)); i++) {
        put(o, i ? "," : "");
        put_str(o, c->name);
        put(o, ":");
        put_str(o, c->title);
    }
    put(o, "}");
}

// One setting: "key":{"type":...,"default":...,...}, after the key before it.
static void put_setting(Out *o, const Setting *s) {
    put(o, ",");
    put_str(o, s->key);
    switch (s->type) {
    case SETTING_BOOL:
        put(o, ":{\"type\":\"boolean\",\"default\":%s", s->def ? "true" : "false");
        break;
    case SETTING_INT:
        put(o, ":{\"type\":\"integer\",\"default\":%d,\"minimum\":%d,\"maximum\":%d",
            s->def, s->min, s->max);
        break;
    case SETTING_NUMBER:
        put(o, ":{\"type\":\"number\",\"default\":%d,\"minimum\":%g,\"maximum\":%g",
            s->def, (double)s->num_min, (double)s->num_max);
        break;
    case SETTING_STRING:
        put(o, ":{\"type\":\"string\",\"default\":");
        put_str(o, s->def_str ? s->def_str : "");
        break;
    }
    if (s->unit) {
        put(o, ",\"x-unit\":");
        put_str(o, s->unit);
    }
    put(o, ",\"title\":");
    put_str(o, s->title);
    if (s->type == SETTING_STRING && s->choices) {
        put(o, ",");
        put_choices(o, s->choices);
    }
    if (s->help) {
        put(o, ",\"help\":");
        put_str(o, s->help);
    }
    put(o, "}");
}

bool schema_write(char *buf, size_t cap,
                  const ActuatorChoice *(*choice)(unsigned i),
                  const ActuatorChoice *(*head)(unsigned i)) {
    if (!buf || !cap) {
        return false;
    }
    Out o = {buf, cap, 0, true};

    // actuator is the core's key: only its list is ours to give.
    put(&o, "{\"properties\":{\"actuator\":{");
    put_choices(&o, choice);
    put(&o, "}");
    // The plugin's own keys (settings.c), each with what a plugin key must
    // carry: a type, a default and a title. Only with a head list: without one
    // the answer is the actuator list alone.
    for (unsigned i = 0; head && settings_all[i]; i++) {
        const Setting *s = settings_all[i];
        if (s == &SET_HEAD) {
            // ptz.head's values are the head list's, and its default the
            // first of them, "none", which is every camera with one motor.
            if (!head(0)) {
                continue;
            }
            Setting h = *s;
            h.def_str = head(0)->name;
            h.choices = head;
            put_setting(&o, &h);
        } else {
            put_setting(&o, s);
        }
    }
    put(&o, "}}");

    if (!o.ok) {
        buf[0] = '\0';
    }
    return o.ok;
}
