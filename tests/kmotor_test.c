// The kmotor backend's pure logic, pinned: which driver command each verb
// becomes, the speed scale, and the position arithmetic.

#include <greatest.h>

#include "act_kmotor.h"

// The driver's command codes: four direction bits, a diagonal is two of them.
TEST verbs_become_the_driver_commands(void) {
    ASSERT_EQ(1u, km_verb_cmd(PTZ_LEFT));
    ASSERT_EQ(2u, km_verb_cmd(PTZ_RIGHT));
    ASSERT_EQ(4u, km_verb_cmd(PTZ_UP));
    ASSERT_EQ(8u, km_verb_cmd(PTZ_DOWN));
    ASSERT_EQ(5u, km_verb_cmd(PTZ_UPLEFT));
    ASSERT_EQ(6u, km_verb_cmd(PTZ_UPRIGHT));
    ASSERT_EQ(9u, km_verb_cmd(PTZ_DOWNLEFT));
    ASSERT_EQ(10u, km_verb_cmd(PTZ_DOWNRIGHT));
    ASSERT_EQ(0x12u, km_verb_cmd(PTZ_STOP));
    PASS();
}

// A pan/tilt head has no lens: zoom, focus and day/night are not its verbs.
TEST lens_verbs_are_not_carried(void) {
    struct km_cmd c;
    ASSERT_EQ(0u, km_verb_cmd(PTZ_TELE));
    ASSERT_EQ(0u, km_verb_cmd(PTZ_WIDE));
    ASSERT_EQ(0u, km_verb_cmd(PTZ_NEAR));
    ASSERT_EQ(0u, km_verb_cmd(PTZ_FAR));
    ASSERT_EQ(0u, km_verb_cmd(PTZ_DAY));
    ASSERT_EQ(0u, km_verb_cmd(PTZ_NIGHT));
    ASSERT_FALSE(km_make_cmd(PTZ_TELE, 10, &c));
    PASS();
}

// 1..63 onto the driver's 0..17, ends to ends, monotonic; 0 (no speed asked)
// and anything out of range land on something the driver takes.
TEST speeds_span_the_driver_scale(void) {
    ASSERT_EQ(0u, km_speed(1));
    ASSERT_EQ(17u, km_speed(63));
    ASSERT_EQ(KM_SPEED_DEFAULT, km_speed(0));
    ASSERT_EQ(KM_SPEED_DEFAULT, km_speed(-4));
    ASSERT_EQ(17u, km_speed(200));
    uint32_t last = 0;
    for (int s = 1; s <= 63; s++) {
        uint32_t k = km_speed(s);
        ASSERT(k <= KM_SPEED_MAX);
        ASSERT(k >= last);
        last = k;
    }
    PASS();
}

// A move carries its speed on both axes; a stop carries none.
TEST a_move_carries_its_speed(void) {
    struct km_cmd c;
    ASSERT(km_make_cmd(PTZ_DOWNRIGHT, 63, &c));
    ASSERT_EQ(10u, c.c);
    ASSERT_EQ(17u, c.a[0]);
    ASSERT_EQ(17u, c.a[1]);
    ASSERT_EQ(0u, c.a[4]);
    ASSERT(km_make_cmd(PTZ_STOP, 63, &c));
    ASSERT_EQ(0x12u, c.c);
    ASSERT_EQ(0u, c.a[0]);
    ASSERT_EQ(0u, c.a[1]);
    PASS();
}

// The count runs 0 at the left or bottom end to max at the right or top.
TEST positions_are_normalised(void) {
    double p;
    ASSERT(km_norm_pos(0, 4000, &p));
    ASSERT_IN_RANGE(-1.0, p, 1e-9);
    ASSERT(km_norm_pos(2000, 4000, &p));
    ASSERT_IN_RANGE(0.0, p, 1e-9);
    ASSERT(km_norm_pos(4000, 4000, &p));
    ASSERT_IN_RANGE(1.0, p, 1e-9);
    ASSERT_FALSE(km_norm_pos(10, 0, &p));     // no travel known
    ASSERT_FALSE(km_norm_pos(4001, 4000, &p)); // not a position on it
    PASS();
}

SUITE(kmotor_suite) {
    RUN_TEST(verbs_become_the_driver_commands);
    RUN_TEST(lens_verbs_are_not_carried);
    RUN_TEST(speeds_span_the_driver_scale);
    RUN_TEST(a_move_carries_its_speed);
    RUN_TEST(positions_are_normalised);
}
