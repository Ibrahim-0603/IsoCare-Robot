// pins.h - single source of truth for ESP32 GPIO assignments.
//
// Source: esp32_pinmap.md v0.1 (Nov 17, 2026), with TWO changes:
//   1. TRIG_R / ECHO_R are swapped (TRIG_R = 12, ECHO_R = 5) so that the echo
//      line is not on GPIO 12, the flash-voltage boot-strapping pin.
//   2. (Dec 18) GPIO 32 is now PULSE_SIG, the HW-827 pulse sensor signal (it was
//      BATT_SENSE). Battery voltage is read by an INA219 on the I2C bus instead,
//      and the MAX30102 / MAX30205 are no longer used.
//
// This file must match the wiring. If a pin moves, change this file,
// esp32_pinmap.md and the wiring in the same commit.
//
// Never use: GPIO 1, 3 (USB serial = the protocol link), 6 to 11 (flash),
// 0 (boot strapping), 15 (strapping, boot log). GPIO 2 is free for a status LED.
#pragma once
#include <stdint.h>

namespace pins {

// --- Wheel encoders (GPIO 34/35/36/39 are input-only, no internal pull-ups) ---
constexpr uint8_t ENC_L_A = 34;
constexpr uint8_t ENC_L_B = 35;
constexpr uint8_t ENC_R_A = 36;
constexpr uint8_t ENC_R_B = 39;

// --- L298N inputs (ENA/ENB jumpers on; PWM goes on the IN pins) ---
// 10 kOhm pulldown on each so the motors stay off while the ESP32 resets.
constexpr uint8_t MOT_L_IN1 = 25;  // left forward
constexpr uint8_t MOT_L_IN2 = 26;  // left reverse
constexpr uint8_t MOT_R_IN3 = 27;  // right forward
constexpr uint8_t MOT_R_IN4 = 13;  // right reverse

// --- Drawer servos (50 Hz PWM; drawer 3 is a spare if only 2 drawers) ---
constexpr uint8_t SERVO_1 = 18;
constexpr uint8_t SERVO_2 = 19;
constexpr uint8_t SERVO_3 = 23;

// --- I2C bus: MPU6050 (0x68), INA219 (0x40), MLX90614 (0x5A) ---
constexpr uint8_t I2C_SDA = 21;
constexpr uint8_t I2C_SCL = 22;

// --- HC-SR04 ultrasonics (ECHO through a 1k / 2k divider to 3.3 V) ---
constexpr uint8_t TRIG_F = 4;
constexpr uint8_t ECHO_F = 17;
constexpr uint8_t TRIG_L = 14;  // pulses at boot, harmless for a trigger
constexpr uint8_t ECHO_L = 16;
constexpr uint8_t TRIG_R = 12;  // CHANGED from pin map (was ECHO_R)
constexpr uint8_t ECHO_R = 5;   // CHANGED from pin map (was TRIG_R)

// --- Safety and vitals ---
constexpr uint8_t ESTOP_SENSE = 33;  // E-stop NO contact to GND, internal pull-up; low = pressed
constexpr uint8_t PULSE_SIG = 32;    // HW-827 pulse sensor S pin, ADC1 channel 4; power it from 3V3, never 5 V

// ---------------------------------------------------------------------------
// Compile-time check: no two functions may share a GPIO.
// ---------------------------------------------------------------------------
namespace detail {

constexpr uint8_t ALL[] = {
    ENC_L_A, ENC_L_B, ENC_R_A, ENC_R_B,
    MOT_L_IN1, MOT_L_IN2, MOT_R_IN3, MOT_R_IN4,
    SERVO_1, SERVO_2, SERVO_3,
    I2C_SDA, I2C_SCL,
    TRIG_F, ECHO_F, TRIG_L, ECHO_L, TRIG_R, ECHO_R,
    ESTOP_SENSE, PULSE_SIG,
};

constexpr unsigned COUNT = sizeof(ALL) / sizeof(ALL[0]);

constexpr bool all_unique() {
  for (unsigned i = 0; i < COUNT; ++i)
    for (unsigned j = i + 1; j < COUNT; ++j)
      if (ALL[i] == ALL[j]) return false;
  return true;
}

}  // namespace detail

static_assert(detail::COUNT == 21, "pins.h: expected 21 assigned pins (update this if the map changes)");
static_assert(detail::all_unique(), "pins.h: two functions share the same GPIO");

}  // namespace pins
