#include "motor.h"

#include <Arduino.h>

#include "config.h"
#include "motor_map.h"
#include "pins.h"

static_assert(cfg::MOTOR_MIN_DUTY <= cfg::MOTOR_MAX_DUTY, "motor min duty must not exceed max duty");
static_assert(cfg::MOTOR_MAX_DUTY < (1u << cfg::MOTOR_PWM_BITS), "motor max duty must fit the PWM resolution");

namespace motor {
namespace {

struct Channel {
  uint8_t pin_forward;
  uint8_t pin_reverse;
  bool invert;
  ctl::MotorConfig map;
  int16_t duty;   // what is on the pins right now (after the ramp), signed
};

ctl::MotorConfig make_map(uint8_t trim_pct) {
  ctl::MotorConfig m{};
  m.max_speed_mmps = cfg::MAX_WHEEL_SPEED_MMPS;
  m.min_duty = cfg::MOTOR_MIN_DUTY;
  m.max_duty = cfg::MOTOR_MAX_DUTY;
  m.ramp_step = cfg::MOTOR_RAMP_STEP;
  m.trim_pct = trim_pct;
  m.full_duty = (1u << cfg::MOTOR_PWM_BITS) - 1u;
  return m;
}

Channel g_left = {pins::MOT_L_IN1, pins::MOT_L_IN2, cfg::MOTOR_LEFT_INVERT, make_map(cfg::MOTOR_TRIM_LEFT_PCT), 0};
Channel g_right = {pins::MOT_R_IN3, pins::MOT_R_IN4, cfg::MOTOR_RIGHT_INVERT, make_map(cfg::MOTOR_TRIM_RIGHT_PCT), 0};

bool g_ready = false;                  // the PWM is attached; until then nothing is ever written
volatile uint32_t g_last_set_ms = 0;   // written by the control task, read by the failsafe
volatile bool g_failsafe_tripped = false;

void write_channel(const Channel& c) {
  const ctl::PinDuty d = ctl::to_pin_duty(c.duty, c.invert);
  ledcWrite(c.pin_forward, d.forward);
  ledcWrite(c.pin_reverse, d.reverse);
}

void run_channel(Channel& c, int16_t mmps) {
  const int16_t target = ctl::speed_to_duty(mmps, c.map);
  c.duty = ctl::ramp_duty(c.duty, target, c.map);
  write_channel(c);
}

}  // namespace

bool begin() {
  const uint8_t pin_list[] = {g_left.pin_forward, g_left.pin_reverse, g_right.pin_forward, g_right.pin_reverse};
  bool ok = true;
  for (uint8_t p : pin_list) {
    digitalWrite(p, LOW);
    ok = ledcAttach(p, cfg::MOTOR_PWM_HZ, cfg::MOTOR_PWM_BITS) && ok;
    if (ok) ledcWrite(p, 0);
  }
  if (!ok) {
    // Could not set up the PWM: keep the pins as plain LOW outputs. The motors stay off.
    for (uint8_t p : pin_list) {
      pinMode(p, OUTPUT);
      digitalWrite(p, LOW);
    }
    return false;
  }
  g_last_set_ms = millis();
  g_ready = true;
  return true;
}

void set_speeds(int16_t left_mmps, int16_t right_mmps, uint32_t now_ms) {
  if (!g_ready) return;
  if (g_failsafe_tripped) {   // the failsafe switched the motors off: start again from standstill
    g_left.duty = 0;
    g_right.duty = 0;
    g_failsafe_tripped = false;
  }
  g_last_set_ms = now_ms;
  run_channel(g_left, left_mmps);
  run_channel(g_right, right_mmps);
}

void failsafe_check(uint32_t now_ms) {
  if (!g_ready || g_failsafe_tripped) return;
  if (static_cast<uint32_t>(now_ms - g_last_set_ms) < cfg::MOTOR_FAILSAFE_MS) return;
  // Only the PWM pins are touched here: the control task's own state is reset by set_speeds().
  const uint8_t pin_list[] = {g_left.pin_forward, g_left.pin_reverse, g_right.pin_forward, g_right.pin_reverse};
  for (uint8_t p : pin_list) ledcWrite(p, 0);
  g_failsafe_tripped = true;
}

}  // namespace motor
