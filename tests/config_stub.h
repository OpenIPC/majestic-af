// majestic.yaml for a test: the core's config_get_* over a table the test fills.
// A key the test did not set answers what the core answers for a key the file
// does not hold: NULL, 0 and false -- not the default it was declared with.

#ifndef MAJESTIC_AF_TEST_CONFIG_STUB_H
#define MAJESTIC_AF_TEST_CONFIG_STUB_H

// Forget every key set.
void cfg_clear(void);
// ptz.<key> = value, as majestic.yaml would hold it ("true", "42", "/dev/i2c-1").
void cfg_set(const char *key, const char *value);
// cfg_clear(), then one cfg_set per "key=value" line; NULL sets nothing.
void cfg_lines(const char *text);

#endif
