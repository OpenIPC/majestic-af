// The frame a head turns through, from its travel and the lens's field of view.

#include <greatest.h>

#include "fov.h"

GREATEST_MAIN_DEFS();

// At the widest zoom the field of view is the lens's; zoomed in, it is the
// angle whose tangent is the wide one's over the magnification -- not the wide
// angle over it, which a wide lens would make far too narrow.
TEST the_field_narrows_with_the_magnification(void) {
    ASSERT_IN_RANGE(90.0, fov_at(90.0, 1.0), 1e-9);
    ASSERT_IN_RANGE(90.0, fov_at(90.0, 0.5), 1e-9);   // below 1x is 1x
    ASSERT_IN_RANGE(90.0, fov_at(90.0, -1.0), 1e-9);  // no magnification known
    ASSERT_IN_RANGE(53.13, fov_at(90.0, 2.0), 0.01);  // 2 * atan(0.5)
    ASSERT_IN_RANGE(5.73, fov_at(90.0, 20.0), 0.01);
    ASSERT_IN_RANGE(0.0, fov_at(0.0, 2.0), 1e-9);     // not known
    PASS();
}

// The steps are the travel's share of the field of view; unknown is 0.
TEST the_steps_are_the_travels_share(void) {
    ASSERT_EQ(2000, fov_steps(7200, 360.0, 100.0));
    ASSERT_EQ(1000, fov_steps(7200, 360.0, 50.0));
    ASSERT_EQ(21, fov_steps(1240, 90.0, 1.5));       // rounded: 20.67
    ASSERT_EQ(0, fov_steps(0, 360.0, 100.0));
    ASSERT_EQ(0, fov_steps(7200, 0.0, 100.0));
    ASSERT_EQ(0, fov_steps(7200, 360.0, 0.0));
    ASSERT_EQ(0, fov_steps(7200, 1e-9, 100.0));   // no int holds it: none, not a wrapped one
    PASS();
}

SUITE(fov_suite) {
    RUN_TEST(the_field_narrows_with_the_magnification);
    RUN_TEST(the_steps_are_the_travels_share);
}

int main(int argc, char **argv) {
    GREATEST_MAIN_BEGIN();
    RUN_SUITE(fov_suite);
    GREATEST_MAIN_END();
}
