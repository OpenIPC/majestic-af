// Test runner for the ms32006 suite (tests/ms32006_test.c). It links the
// backend itself with its pure logic, and puts the register model of
// tests/ms32006_fake.c in place of the I2C device.

#include <greatest.h>

GREATEST_MAIN_DEFS();

extern SUITE(ms32006_calc_suite);
extern SUITE(ms32006_backend_suite);

int main(int argc, char **argv) {
    GREATEST_MAIN_BEGIN();
    RUN_SUITE(ms32006_calc_suite);
    RUN_SUITE(ms32006_backend_suite);
    GREATEST_MAIN_END();
}
