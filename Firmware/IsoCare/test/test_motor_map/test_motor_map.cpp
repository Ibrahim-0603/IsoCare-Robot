// Unit tests for lib/controller/motor_map (speed -> duty, ramp, pin mapping). Run with: pio test -e native
#include <unity.h>

#include "motor_map.h"

using namespace ctl;

void setUp() {}
void tearDown() {}

// 300 mm/s = duty 650, a wheel starts to turn at 250, ramp 34 per cycle, 10-bit PWM.
static MotorConfig cfg(uint8_t trim = 100) { return MotorConfig{300, 250, 650, 34, trim, 1023}; }

// ----------------------------------------------------------------- speed_to_duty

void test_zero_speed_is_zero_duty() {
  TEST_ASSERT_EQUAL_INT16(0, speed_to_duty(0, cfg()));
}

void test_full_speed_gets_max_duty_and_a_crawl_gets_about_min_duty() {
  TEST_ASSERT_EQUAL_INT16(650, speed_to_duty(300, cfg()));
  TEST_ASSERT_EQUAL_INT16(251, speed_to_duty(1, cfg()));      // 250 + 400/300 = 251.3: any speed above 0 turns the wheel
}

void test_the_middle_is_the_middle() {
  TEST_ASSERT_EQUAL_INT16(450, speed_to_duty(150, cfg()));    // 250 + 400 x 0.5
  TEST_ASSERT_EQUAL_INT16(383, speed_to_duty(100, cfg()));    // 250 + 400 / 3 = 383.3
}

void test_reverse_is_the_same_with_a_minus_sign() {
  TEST_ASSERT_EQUAL_INT16(-650, speed_to_duty(-300, cfg()));
  TEST_ASSERT_EQUAL_INT16(-450, speed_to_duty(-150, cfg()));
}

void test_speeds_above_the_cap_are_limited() {
  TEST_ASSERT_EQUAL_INT16(650, speed_to_duty(900, cfg()));
  TEST_ASSERT_EQUAL_INT16(-650, speed_to_duty(-32768, cfg()));
}

void test_duty_never_decreases_when_the_speed_increases() {
  int16_t last = 0;
  for (int v = 1; v <= 300; ++v) {
    const int16_t d = speed_to_duty(static_cast<int16_t>(v), cfg());
    TEST_ASSERT_TRUE(d >= last);
    TEST_ASSERT_TRUE(d >= 250 && d <= 650);
    last = d;
  }
}

void test_trim_scales_one_motor() {
  TEST_ASSERT_EQUAL_INT16(585, speed_to_duty(300, cfg(90)));   // 650 x 0.90
  TEST_ASSERT_EQUAL_INT16(-585, speed_to_duty(-300, cfg(90)));
}

void test_trim_above_100_is_limited_to_full_scale() {
  MotorConfig c = cfg(200);
  TEST_ASSERT_EQUAL_INT16(1023, speed_to_duty(300, c));       // 1300 would not fit the PWM
}

void test_no_speed_cap_configured_means_no_duty() {
  MotorConfig c = cfg();
  c.max_speed_mmps = 0;
  TEST_ASSERT_EQUAL_INT16(0, speed_to_duty(100, c));
}

// --------------------------------------------------------------------- ramp_duty

void test_standing_start_jumps_to_min_duty_then_climbs_by_the_step() {
  MotorConfig c = cfg();
  int16_t d = 0;
  d = ramp_duty(d, 650, c); TEST_ASSERT_EQUAL_INT16(250, d);
  d = ramp_duty(d, 650, c); TEST_ASSERT_EQUAL_INT16(284, d);
  d = ramp_duty(d, 650, c); TEST_ASSERT_EQUAL_INT16(318, d);
}

void test_the_ramp_arrives_exactly_at_the_target_and_stays() {
  MotorConfig c = cfg();
  int16_t d = 0;
  int cycles = 0;
  while (d != 650 && cycles < 100) { d = ramp_duty(d, 650, c); ++cycles; }
  TEST_ASSERT_EQUAL_INT16(650, d);
  TEST_ASSERT_EQUAL_INT(13, cycles);                          // 250, then 11 steps of 34 to 624, then the last 26
  TEST_ASSERT_EQUAL_INT16(650, ramp_duty(d, 650, c));
}

void test_a_target_below_min_duty_is_reached_without_overshoot() {
  TEST_ASSERT_EQUAL_INT16(225, ramp_duty(0, 225, cfg()));
}

void test_stopping_is_immediate() {
  TEST_ASSERT_EQUAL_INT16(0, ramp_duty(650, 0, cfg()));
  TEST_ASSERT_EQUAL_INT16(0, ramp_duty(-650, 0, cfg()));
}

void test_slowing_down_is_immediate() {
  TEST_ASSERT_EQUAL_INT16(300, ramp_duty(650, 300, cfg()));
  TEST_ASSERT_EQUAL_INT16(-300, ramp_duty(-650, -300, cfg()));
}

void test_reversing_goes_through_zero() {
  MotorConfig c = cfg();
  int16_t d = ramp_duty(500, -500, c);
  TEST_ASSERT_EQUAL_INT16(0, d);                              // one cycle stopped...
  d = ramp_duty(d, -500, c);
  TEST_ASSERT_EQUAL_INT16(-250, d);                           // ...then the other way, starting at min duty
  d = ramp_duty(-500, 500, c);
  TEST_ASSERT_EQUAL_INT16(0, d);
}

void test_a_ramp_step_of_zero_means_no_limit() {
  MotorConfig c = cfg();
  c.ramp_step = 0;
  TEST_ASSERT_EQUAL_INT16(650, ramp_duty(0, 650, c));
}

void test_the_ramp_works_the_same_in_reverse() {
  MotorConfig c = cfg();
  int16_t d = 0;
  d = ramp_duty(d, -650, c); TEST_ASSERT_EQUAL_INT16(-250, d);
  d = ramp_duty(d, -650, c); TEST_ASSERT_EQUAL_INT16(-284, d);
}

// ------------------------------------------------------------------- to_pin_duty

void test_forward_drives_the_forward_input() {
  const PinDuty p = to_pin_duty(400, false);
  TEST_ASSERT_EQUAL_UINT16(400, p.forward);
  TEST_ASSERT_EQUAL_UINT16(0, p.reverse);
}

void test_reverse_drives_the_reverse_input() {
  const PinDuty p = to_pin_duty(-400, false);
  TEST_ASSERT_EQUAL_UINT16(0, p.forward);
  TEST_ASSERT_EQUAL_UINT16(400, p.reverse);
}

void test_zero_duty_has_both_inputs_low() {
  const PinDuty p = to_pin_duty(0, false);
  TEST_ASSERT_EQUAL_UINT16(0, p.forward);
  TEST_ASSERT_EQUAL_UINT16(0, p.reverse);
  const PinDuty q = to_pin_duty(0, true);
  TEST_ASSERT_EQUAL_UINT16(0, q.forward);
  TEST_ASSERT_EQUAL_UINT16(0, q.reverse);
}

void test_invert_swaps_the_two_inputs() {
  const PinDuty p = to_pin_duty(400, true);
  TEST_ASSERT_EQUAL_UINT16(0, p.forward);
  TEST_ASSERT_EQUAL_UINT16(400, p.reverse);
  const PinDuty q = to_pin_duty(-400, true);
  TEST_ASSERT_EQUAL_UINT16(400, q.forward);
  TEST_ASSERT_EQUAL_UINT16(0, q.reverse);
}

void test_both_inputs_are_never_driven_at_once() {
  for (int d = -1023; d <= 1023; d += 7) {
    for (int inv = 0; inv < 2; ++inv) {
      const PinDuty p = to_pin_duty(static_cast<int16_t>(d), inv != 0);
      TEST_ASSERT_TRUE(p.forward == 0 || p.reverse == 0);
    }
  }
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_zero_speed_is_zero_duty);
  RUN_TEST(test_full_speed_gets_max_duty_and_a_crawl_gets_about_min_duty);
  RUN_TEST(test_the_middle_is_the_middle);
  RUN_TEST(test_reverse_is_the_same_with_a_minus_sign);
  RUN_TEST(test_speeds_above_the_cap_are_limited);
  RUN_TEST(test_duty_never_decreases_when_the_speed_increases);
  RUN_TEST(test_trim_scales_one_motor);
  RUN_TEST(test_trim_above_100_is_limited_to_full_scale);
  RUN_TEST(test_no_speed_cap_configured_means_no_duty);
  RUN_TEST(test_standing_start_jumps_to_min_duty_then_climbs_by_the_step);
  RUN_TEST(test_the_ramp_arrives_exactly_at_the_target_and_stays);
  RUN_TEST(test_a_target_below_min_duty_is_reached_without_overshoot);
  RUN_TEST(test_stopping_is_immediate);
  RUN_TEST(test_slowing_down_is_immediate);
  RUN_TEST(test_reversing_goes_through_zero);
  RUN_TEST(test_a_ramp_step_of_zero_means_no_limit);
  RUN_TEST(test_the_ramp_works_the_same_in_reverse);
  RUN_TEST(test_forward_drives_the_forward_input);
  RUN_TEST(test_reverse_drives_the_reverse_input);
  RUN_TEST(test_zero_duty_has_both_inputs_low);
  RUN_TEST(test_invert_swaps_the_two_inputs);
  RUN_TEST(test_both_inputs_are_never_driven_at_once);
  return UNITY_END();
}
