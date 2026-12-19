// Unit tests for lib/controller/obstacle (range math + obstacle rule). Run with: pio test -e native
#include <unity.h>

#include "obstacle.h"

using namespace ctl;

void setUp() {}
void tearDown() {}

static ObstacleConfig cfg() { return ObstacleConfig{400, 150, 30, 100, 0}; }          // no-echo hold off
static ObstacleConfig held() { return ObstacleConfig{400, 150, 30, 100, 3000}; }      // 3 s no-echo hold

// --------------------------------------------------------------- echo to mm

void test_echo_width_converts_to_distance() {
  TEST_ASSERT_EQUAL_UINT16(1000, echo_us_to_mm(5831, 12000));  // 5831 us -> 1.000 m
  TEST_ASSERT_EQUAL_UINT16(10, echo_us_to_mm(58, 12000));      // 58 us -> 1 cm
  TEST_ASSERT_EQUAL_UINT16(1, echo_us_to_mm(6, 12000));        // a tiny pulse is a very close object, not "no echo"
}

void test_no_echo_and_too_late_are_invalid() {
  TEST_ASSERT_EQUAL_UINT16(kRangeInvalid, echo_us_to_mm(0, 12000));
  TEST_ASSERT_EQUAL_UINT16(kRangeInvalid, echo_us_to_mm(12001, 12000));
  TEST_ASSERT_EQUAL_UINT16(kRangeInvalid, echo_us_to_mm(38000, 12000));  // the sensor's own "nothing there" pulse
  TEST_ASSERT_TRUE(echo_us_to_mm(12000, 12000) != kRangeInvalid);        // exactly at the timeout is still a reading
}

// ----------------------------------------------------------------- classify

void test_far_and_no_echo_are_clear() {
  TEST_ASSERT_TRUE(classify_obstacle(1500, ObstacleState::Clear, cfg(), 0) == ObstacleState::Clear);
  TEST_ASSERT_TRUE(classify_obstacle(kRangeInvalid, ObstacleState::Clear, cfg(), 0) == ObstacleState::Clear);
}

void test_with_the_hold_off_no_echo_releases_at_once() {
  TEST_ASSERT_TRUE(classify_obstacle(kRangeInvalid, ObstacleState::Stop, cfg(), 0) == ObstacleState::Clear);
  TEST_ASSERT_TRUE(classify_obstacle(kRangeInvalid, ObstacleState::Slow, cfg(), 0) == ObstacleState::Clear);
}

void test_thresholds_from_clear() {
  TEST_ASSERT_TRUE(classify_obstacle(400, ObstacleState::Clear, cfg(), 0) == ObstacleState::Clear);
  TEST_ASSERT_TRUE(classify_obstacle(399, ObstacleState::Clear, cfg(), 0) == ObstacleState::Slow);
  TEST_ASSERT_TRUE(classify_obstacle(150, ObstacleState::Clear, cfg(), 0) == ObstacleState::Slow);
  TEST_ASSERT_TRUE(classify_obstacle(149, ObstacleState::Clear, cfg(), 0) == ObstacleState::Stop);
  TEST_ASSERT_TRUE(classify_obstacle(1, ObstacleState::Clear, cfg(), 0) == ObstacleState::Stop);
}

void test_hysteresis_keeps_slow_until_the_range_grows_past_the_margin() {
  TEST_ASSERT_TRUE(classify_obstacle(429, ObstacleState::Slow, cfg(), 0) == ObstacleState::Slow);
  TEST_ASSERT_TRUE(classify_obstacle(430, ObstacleState::Slow, cfg(), 0) == ObstacleState::Clear);
}

void test_hysteresis_keeps_stop_until_the_range_grows_past_the_margin() {
  TEST_ASSERT_TRUE(classify_obstacle(179, ObstacleState::Stop, cfg(), 0) == ObstacleState::Stop);
  TEST_ASSERT_TRUE(classify_obstacle(180, ObstacleState::Stop, cfg(), 0) == ObstacleState::Slow);  // not straight to Clear
  TEST_ASSERT_TRUE(classify_obstacle(430, ObstacleState::Stop, cfg(), 0) == ObstacleState::Clear);
}

void test_zero_config_never_limits() {
  const ObstacleConfig none{0, 0, 0, 0, 0};
  TEST_ASSERT_TRUE(classify_obstacle(0, ObstacleState::Clear, none, 0) == ObstacleState::Clear);
  TEST_ASSERT_TRUE(classify_obstacle(50, ObstacleState::Clear, none, 0) == ObstacleState::Clear);
}

// ------------------------------------------------------------ limit_forward

static void check(ObstacleState s, int16_t l_in, int16_t r_in, int16_t l_exp, int16_t r_exp) {
  int16_t l = l_in, r = r_in;
  limit_forward(s, cfg(), l, r);
  TEST_ASSERT_EQUAL_INT16(l_exp, l);
  TEST_ASSERT_EQUAL_INT16(r_exp, r);
}

void test_clear_changes_nothing() {
  check(ObstacleState::Clear, 200, 200, 200, 200);
  check(ObstacleState::Clear, -300, 300, -300, 300);
}

void test_slow_limits_straight_forward_to_100() {
  check(ObstacleState::Slow, 200, 200, 100, 100);
  check(ObstacleState::Slow, 100, 100, 100, 100);   // already within the limit
  check(ObstacleState::Slow, 60, 60, 60, 60);
}

void test_slow_keeps_the_turning_part() {
  check(ObstacleState::Slow, 100, 300, 0, 200);     // forward 200 -> 100, turn kept (difference stays 200)
  check(ObstacleState::Slow, 0, 200, 0, 200);       // pivot already at 100 mm/s forward
  check(ObstacleState::Slow, 300, 100, 200, 0);
}

void test_slow_never_touches_reverse_or_spin() {
  check(ObstacleState::Slow, -200, -200, -200, -200);
  check(ObstacleState::Slow, -100, 100, -100, 100);
}

void test_stop_blocks_forward() {
  check(ObstacleState::Stop, 200, 200, 0, 0);
  check(ObstacleState::Stop, 1, 1, 0, 0);
}

void test_stop_turns_a_forward_arc_into_a_spin() {
  check(ObstacleState::Stop, 0, 200, -100, 100);    // pivot about the left wheel moves the body forward: not allowed
  check(ObstacleState::Stop, 200, 0, 100, -100);
}

void test_stop_allows_reverse_and_spin_on_the_spot() {
  check(ObstacleState::Stop, -200, -200, -200, -200);
  check(ObstacleState::Stop, -100, 100, -100, 100);
  check(ObstacleState::Stop, 100, -100, 100, -100);
  check(ObstacleState::Stop, 0, 0, 0, 0);
}

// For every pair of speeds: after limiting, the forward part is within the limit, the turning
// part is unchanged (within 1 mm/s of integer rounding), and reverse motion is never reduced.
void test_forward_part_is_limited_and_turn_part_is_kept_for_all_speeds() {
  const ObstacleState states[] = {ObstacleState::Slow, ObstacleState::Stop};
  for (ObstacleState st : states) {
    const int forward_limit = (st == ObstacleState::Stop) ? 0 : 100;
    for (int l = -300; l <= 300; l += 25) {
      for (int r = -300; r <= 300; r += 25) {
        int16_t ol = static_cast<int16_t>(l), orr = static_cast<int16_t>(r);
        limit_forward(st, cfg(), ol, orr);
        TEST_ASSERT_TRUE((ol + orr) <= 2 * forward_limit + 1);              // forward part within the limit
        const int turn_in = r - l, turn_out = orr - ol;
        TEST_ASSERT_TRUE(turn_out - turn_in <= 1 && turn_in - turn_out <= 1);  // turning part kept
        if (l + r <= 2 * forward_limit) {                                    // nothing to limit: untouched
          TEST_ASSERT_EQUAL_INT(l, ol);
          TEST_ASSERT_EQUAL_INT(r, orr);
        }
      }
    }
  }
}

// ------------------------------------------------------------ no-echo hold

void test_stop_is_held_while_no_echo_has_lasted_less_than_3_seconds() {
  TEST_ASSERT_TRUE(classify_obstacle(kRangeInvalid, ObstacleState::Stop, held(), 0) == ObstacleState::Stop);
  TEST_ASSERT_TRUE(classify_obstacle(kRangeInvalid, ObstacleState::Stop, held(), 2999) == ObstacleState::Stop);
}

void test_stop_is_released_after_3_seconds_of_no_echo() {
  TEST_ASSERT_TRUE(classify_obstacle(kRangeInvalid, ObstacleState::Stop, held(), 3000) == ObstacleState::Clear);
  TEST_ASSERT_TRUE(classify_obstacle(kRangeInvalid, ObstacleState::Stop, held(), 60000) == ObstacleState::Clear);
}

void test_slow_is_held_the_same_way() {
  TEST_ASSERT_TRUE(classify_obstacle(kRangeInvalid, ObstacleState::Slow, held(), 2999) == ObstacleState::Slow);
  TEST_ASSERT_TRUE(classify_obstacle(kRangeInvalid, ObstacleState::Slow, held(), 3000) == ObstacleState::Clear);
}

void test_no_echo_from_clear_stays_clear_whatever_the_timer() {
  TEST_ASSERT_TRUE(classify_obstacle(kRangeInvalid, ObstacleState::Clear, held(), 0) == ObstacleState::Clear);
}

void test_a_valid_reading_is_judged_on_its_own_during_the_hold() {
  TEST_ASSERT_TRUE(classify_obstacle(100, ObstacleState::Stop, held(), 0) == ObstacleState::Stop);
  TEST_ASSERT_TRUE(classify_obstacle(300, ObstacleState::Stop, held(), 0) == ObstacleState::Slow);
  TEST_ASSERT_TRUE(classify_obstacle(1000, ObstacleState::Stop, held(), 0) == ObstacleState::Clear);  // real evidence releases
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_echo_width_converts_to_distance);
  RUN_TEST(test_no_echo_and_too_late_are_invalid);
  RUN_TEST(test_far_and_no_echo_are_clear);
  RUN_TEST(test_with_the_hold_off_no_echo_releases_at_once);
  RUN_TEST(test_thresholds_from_clear);
  RUN_TEST(test_hysteresis_keeps_slow_until_the_range_grows_past_the_margin);
  RUN_TEST(test_hysteresis_keeps_stop_until_the_range_grows_past_the_margin);
  RUN_TEST(test_zero_config_never_limits);
  RUN_TEST(test_stop_is_held_while_no_echo_has_lasted_less_than_3_seconds);
  RUN_TEST(test_stop_is_released_after_3_seconds_of_no_echo);
  RUN_TEST(test_slow_is_held_the_same_way);
  RUN_TEST(test_no_echo_from_clear_stays_clear_whatever_the_timer);
  RUN_TEST(test_a_valid_reading_is_judged_on_its_own_during_the_hold);
  RUN_TEST(test_clear_changes_nothing);
  RUN_TEST(test_slow_limits_straight_forward_to_100);
  RUN_TEST(test_slow_keeps_the_turning_part);
  RUN_TEST(test_slow_never_touches_reverse_or_spin);
  RUN_TEST(test_stop_blocks_forward);
  RUN_TEST(test_stop_turns_a_forward_arc_into_a_spin);
  RUN_TEST(test_stop_allows_reverse_and_spin_on_the_spot);
  RUN_TEST(test_forward_part_is_limited_and_turn_part_is_kept_for_all_speeds);
  return UNITY_END();
}
