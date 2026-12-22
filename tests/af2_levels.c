/* af2's crest levels, pinned count by count. They are static in src/af2.c, so this file
 * includes it whole and is its own executable (af2_levels_test), apart from the model.
 *
 * - The raw part keeps the exact comparison each level replaced: `v >= crest_bar(top, f, 93, s)`
 *   is `v * 100 >= top * 93`, and `v < crest_fall(top, f, 85, s)` is `v * 100 < top * 85`.
 *   On a crest of 31 over 9 (af2_model's lands_on_a_crest_barely_above_the_floor) one count
 *   is the difference between landed and not.
 * - The return's target and the creep's goal were a truncated `top * 95 / 100`: crest_aim.
 * - By day the raw percentage decides; over a night pedestal the span does
 *   (OpenIPC/majestic-webui#783). */
#include "../src/af2.c"

#include <greatest.h>

TEST raw_levels_keep_the_exact_comparison(void) {
    for (unsigned top = 1; top < 3000; top++) {
        const int pct[] = {85, 90, 92, 93, 96};
        for (unsigned k = 0; k < 5; k++) {
            unsigned bar = crest_bar(top, 0, pct[k], 0);     /* floor 0: the raw part alone */
            /* the smallest v with v * 100 >= top * pct */
            ASSERT((unsigned long long)bar * 100 >= (unsigned long long)top * pct[k]);
            ASSERT(bar == 0 || (unsigned long long)(bar - 1) * 100 < (unsigned long long)top * pct[k]);
            ASSERT_EQ(bar, crest_fall(top, 0, pct[k], 0));
        }
        ASSERT_EQ(top * 95 / 100, crest_aim(top, 0, 95, 0));
    }
    PASS();
}

TEST a_low_count_crest_needs_its_last_count(void) {
    /* 93 % of 31 is 28.83: 28 is not landed, 29 is. The span (75 % of 31 - 9 over 9 = 25)
     * is under it, so the raw bar decides. */
    ASSERT_EQ(29, crest_bar(31, 9, 93, AF2_SPAN_LAND));
    /* 85 % of 31 is 26.35: 26 has fallen, 27 has not. */
    ASSERT_EQ(27, crest_fall(31, 9, 85, AF2_SPAN_FELL));
    PASS();
}

TEST the_day_curve_is_judged_as_before(void) {
    /* 3200 under 4361, the lab at 40 ms: every raw level is above its span level, by a margin
     * (the spans exactly matching 93 % and 96 % there would be 73.7 and 85.0). */
    ASSERT_EQ(4361u * 95 / 100, crest_aim(4361, 3200, 95, AF2_SPAN_GOOD));
    ASSERT_EQ(crest_bar(4361, 0, 93, 0), crest_bar(4361, 3200, 93, AF2_SPAN_LAND));
    ASSERT_EQ(crest_bar(4361, 0, 96, 0), crest_bar(4361, 3200, 96, AF2_SPAN_FLAT));
    ASSERT_EQ(crest_fall(4361, 0, 85, 0), crest_fall(4361, 3200, 85, AF2_SPAN_FELL));
    ASSERT_EQ(crest_fall(4361, 0, 92, 0), crest_fall(4361, 3200, 92, AF2_SPAN_BACK));
    PASS();
}

TEST a_night_pedestal_is_judged_by_the_span(void) {
    /* 11100 over 9300, the lab at 2 ms: 95 % of the top (10545) is 69 % of the span. */
    ASSERT_EQ(9300 + 1800 * 80 / 100, crest_aim(11100, 9300, 95, AF2_SPAN_GOOD));
    /* 85 % of 10400 is 8840, under the 9300 floor: no reading can reach it, so the span. */
    ASSERT_EQ(9300 + 1100 * 45 / 100, crest_fall(10400, 9300, 85, AF2_SPAN_FELL));
    /* 92 % of 11100 is 10212, above the floor: still the raw level. */
    ASSERT_EQ(10212, crest_fall(11100, 9300, 92, AF2_SPAN_BACK));
    PASS();
}

TEST the_rise_bar_follows_measured_jitter(void) {
    AfParams p; memset(&p, 0, sizeof p);
    S s; memset(&s, 0, sizeof s);
    s.p = &p;
    /* Not measured (a pass after a zoom): an eighth of the floor. 1170 over 9880 is not real. */
    ASSERT_FALSE(peak_is_real(&s, 9880 + 1170, 9880));
    ASSERT(peak_is_real(&s, 9880 + 1235, 9880));
    /* Measured: 30-40 counts of spread stopped, the camera at 2 ms. 4x that is under a
     * sixteenth (617), so the sixteenth: the real crest is real, a few jitters are not. */
    s.jitter = 40;
    ASSERT(peak_is_real(&s, 9880 + 1170, 9880));
    ASSERT_FALSE(peak_is_real(&s, 9880 + 4 * 40, 9880));
    /* A jittery start (the board still moving focus) never raises the bar past the eighth. */
    s.jitter = 2000;
    ASSERT_FALSE(peak_is_real(&s, 9880 + 1170, 9880));
    ASSERT(peak_is_real(&s, 9880 + 1235, 9880));
    /* The integer guard at the very bottom stands either way. */
    s.jitter = 1;
    ASSERT_FALSE(peak_is_real(&s, 9 + 7, 9));
    /* ptz.focusMinRise set: that percentage alone, whatever the jitter says. */
    s.jitter = 40;
    p.min_rise_pct = 50;
    ASSERT_FALSE(peak_is_real(&s, 9880 + 4939, 9880));
    ASSERT(peak_is_real(&s, 9880 + 4940, 9880));
    PASS();
}

SUITE(af2_levels) {
    RUN_TEST(raw_levels_keep_the_exact_comparison);
    RUN_TEST(a_low_count_crest_needs_its_last_count);
    RUN_TEST(the_day_curve_is_judged_as_before);
    RUN_TEST(a_night_pedestal_is_judged_by_the_span);
    RUN_TEST(the_rise_bar_follows_measured_jitter);
}

GREATEST_MAIN_DEFS();

int main(int argc, char **argv) {
    GREATEST_MAIN_BEGIN();
    RUN_SUITE(af2_levels);
    GREATEST_MAIN_END();
}
