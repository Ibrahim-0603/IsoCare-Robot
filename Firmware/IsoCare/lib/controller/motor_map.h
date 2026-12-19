// motor_map.h - from a wheel speed (mm/s) to PWM duty on the two L298N inputs of one motor.
//
// Pure logic, no Arduino headers, so it runs in the native unit tests.
//
// This is OPEN LOOP: no encoder is read, so the speed -> duty table is a feed-forward guess
// that has to be tuned on the real robot (see the TODO(calibrate) values in config.h).
// When the encoders arrive, a speed loop can sit in front of speed_to_duty().
//
// One motor uses two L298N inputs: PWM on the "forward" input and the other input LOW drives
// forward, the other way round drives in reverse. With both inputs LOW (and the ENA/ENB
// jumpers on) the L298N brakes, which is what we want at zero.
#pragma once
#include <stdint.h>

namespace ctl {

struct MotorConfig {
  int16_t max_speed_mmps;  // the speed that maps to max_duty (the overall speed cap)
  uint16_t min_duty;       // duty at which the motor just starts to turn under load; any speed > 0 gets at least this
  uint16_t max_duty;       // duty for max_speed_mmps
  uint16_t ramp_step;      // how much the duty may rise per control cycle (0 = no limit)
  uint8_t trim_pct;        // this motor's duty scale in percent (100 = none); evens out two unequal motors
  uint16_t full_duty;      // the PWM full scale, e.g. 1023 for 10 bits: nothing is ever sent above it
};

// Signed duty for a wheel speed: 0 for 0, otherwise min_duty..max_duty in the direction of the sign,
// then scaled by trim_pct and limited to full_duty. Speeds above max_speed_mmps are limited to it.
int16_t speed_to_duty(int16_t mmps, const MotorConfig& cfg);

// One step of the acceleration limit: the duty to use now when the wanted duty is `target`.
//   * stopping is never delayed (target 0 gives 0)
//   * slowing down is never delayed
//   * a change of direction goes through zero first: the motor is stopped for one cycle
//   * speeding up is limited to ramp_step per cycle; from standstill it starts at min_duty
int16_t ramp_duty(int16_t current, int16_t target, const MotorConfig& cfg);

// The two input duties for a signed duty. `invert` swaps forward and reverse, for a motor
// that was wired the other way round.
struct PinDuty {
  uint16_t forward;   // PWM duty for the "forward" input
  uint16_t reverse;   // PWM duty for the "reverse" input
};
PinDuty to_pin_duty(int16_t duty, bool invert);

}  // namespace ctl
