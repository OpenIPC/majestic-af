// Test runner for the gpiostep suite (tests/gpiostep_test.c). It links the
// backend's logic (src/gpiostep_calc.c) -- no /dev/motorDev, no thread -- with
// the core's config stubbed (tests/config_stub.c).

#include <greatest.h>

GREATEST_MAIN_DEFS();

extern SUITE(gpiostep_suite);

int main(int argc, char **argv) {
    GREATEST_MAIN_BEGIN();
    RUN_SUITE(gpiostep_suite);
    GREATEST_MAIN_END();
}
