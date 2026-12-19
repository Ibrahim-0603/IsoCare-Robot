// motor.h - the two L298N channels: PWM on the four IN pins (ENA/ENB jumpers stay on).
//
//   * set_speeds() is called by the control task every cycle with the speeds the controller
//     decided on (after the watchdog and the obstacle rule). It maps them to duty (open loop),
//     applies the acceleration limit and writes the PWM.
//   * failsafe_check() is called by ANOTHER task (the sensors task). If set_speeds() has not been
//     called for MOTOR_FAILSAFE_MS (the control task hung or died), it switches the motors off, so
//     a software crash can never leave the wheels running on their last duty.
#pragma once
#include <stdint.h>

namespace motor {

// Attach the PWM to the four IN pins, all at duty 0 (brake). Returns false if the PWM could not
// be set up; the pins are then left as plain LOW outputs and the motors stay off.
bool begin();

// Control task: wheel speeds in mm/s, positive = forward.
void set_speeds(int16_t left_mmps, int16_t right_mmps, uint32_t now_ms);

// Another task: switch the motors off if set_speeds() has gone silent.
void failsafe_check(uint32_t now_ms);

}  // namespace motor
