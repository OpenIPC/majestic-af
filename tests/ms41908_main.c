// Test runner for the ms41908 suite (tests/ms41908_test.c). It links the
// backend itself with its pure logic, and puts the register model of
// tests/ms41908_fake.c in place of the bus.

#include <greatest.h>

GREATEST_MAIN_DEFS();

extern SUITE(ms41908_calc_suite);
extern SUITE(ms41908_backend_suite);

int main(int argc, char **argv) {
    GREATEST_MAIN_BEGIN();
    RUN_SUITE(ms41908_calc_suite);
    RUN_SUITE(ms41908_backend_suite);
    GREATEST_MAIN_END();
}
