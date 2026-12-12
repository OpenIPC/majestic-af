// Test runner for the kmotor suite (tests/kmotor_test.c). It links only the
// backend's pure logic (src/kmotor_calc.c) -- no /dev/motor, no HAL seams -- so
// it runs natively with nothing stubbed.

#include <greatest.h>

GREATEST_MAIN_DEFS();

extern SUITE(kmotor_suite);

int main(int argc, char **argv) {
    GREATEST_MAIN_BEGIN();
    RUN_SUITE(kmotor_suite);
    GREATEST_MAIN_END();
}
