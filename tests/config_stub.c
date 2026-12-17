// See config_stub.h.

#include "config_stub.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "majestic/af_plugin_abi.h"
#include "settings.h"

#define CFG_MAX 64

static struct {
    char key[64];
    char value[1100];
} cfg[CFG_MAX];
static int cfg_n;

void cfg_clear(void) { cfg_n = 0; }

void cfg_set(const char *key, const char *value) {
    int i = 0;
    while (i < cfg_n && strcmp(cfg[i].key, key)) {
        i++;
    }
    if (i == CFG_MAX) {
        fprintf(stderr, "config_stub: more than %d keys\n", CFG_MAX);
        abort();
    }
    snprintf(cfg[i].key, sizeof cfg[i].key, "%s", key);
    snprintf(cfg[i].value, sizeof cfg[i].value, "%s", value);
    if (i == cfg_n) {
        cfg_n++;
    }
}

void cfg_lines(const char *text) {
    cfg_clear();
    while (text && *text) {
        const char *end = strchr(text, '\n');
        size_t n = end ? (size_t)(end - text) : strlen(text);
        char line[1200];
        snprintf(line, sizeof line, "%.*s", (int)n, text);
        char *eq = strchr(line, '=');
        if (eq) {
            *eq = 0;
            cfg_set(line, eq + 1);
        }
        text += n + (end ? 1 : 0);
    }
}

static const char *find(const char *path, const char *key) {
    if (strcmp(path, "ptz")) {
        return NULL;
    }
    for (int i = 0; i < cfg_n; i++) {
        if (!strcmp(cfg[i].key, key)) {
            return cfg[i].value;
        }
    }
    return NULL;
}

static const Setting *declared(const char *path, const char *key) {
    for (unsigned i = 0; !strcmp(path, "ptz") && settings_all[i]; i++) {
        if (!strcmp(settings_all[i]->key, key)) {
            return settings_all[i];
        }
    }
    return NULL;
}

const char *config_get_string(const char *path, const char *key) {
    const char *v = find(path, key);
    if (v) {
        return v;
    }
    const Setting *s = declared(path, key);
    return s && s->type == SETTING_STRING ? s->def_str : NULL;
}

int config_get_int(const char *path, const char *key) {
    const char *v = find(path, key);
    if (v) {
        return (int)strtol(v, NULL, 0);
    }
    const Setting *s = declared(path, key);
    return s ? s->def : 0;
}

bool config_get_boolean(const char *path, const char *key) {
    const char *v = find(path, key);
    if (v) {
        return !strcmp(v, "true") || !strcmp(v, "1");
    }
    const Setting *s = declared(path, key);
    return s && s->def;
}
