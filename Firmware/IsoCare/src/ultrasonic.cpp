#include "ultrasonic.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_timer.h>

#include "config.h"
#include "pins.h"

namespace ultra {
namespace {

constexpr uint8_t kCount = 3;  // order everywhere: front, left, right
constexpr uint8_t kTrigPin[kCount] = {pins::TRIG_F, pins::TRIG_L, pins::TRIG_R};
constexpr uint8_t kEchoPin[kCount] = {pins::ECHO_F, pins::ECHO_L, pins::ECHO_R};
constexpr uint32_t kSlotUs = cfg::ULTRASONIC_SLOT_MS * 1000u;

// Written by the echo interrupt, read by poll(). Every access outside the interrupt is
// inside the critical section, so poll() never sees a half-updated capture.
struct Capture {
  uint8_t echo_pin;
  volatile int64_t rise_us;  // when the echo went high
  volatile uint32_t width_us;  // how long it stayed high
  volatile bool high;        // we have seen the rising edge
  volatile bool done;        // a complete pulse is waiting in width_us
};

Capture g_cap[kCount];
portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

ctl::Ranges g_latest = {ctl::kRangeInvalid, ctl::kRangeInvalid, ctl::kRangeInvalid};
uint8_t g_current = kCount - 1;  // the first slot starts with sensor 0
bool g_waiting = false;          // a trigger was sent and the answer is not in yet
uint32_t g_slot_start_us = 0;
uint32_t g_trigger_us = 0;

void IRAM_ATTR on_echo_edge(void* arg) {
  Capture* c = static_cast<Capture*>(arg);
  const int64_t now = esp_timer_get_time();
  portENTER_CRITICAL_ISR(&g_mux);
  if (gpio_get_level(static_cast<gpio_num_t>(c->echo_pin)) != 0) {
    c->rise_us = now;
    c->high = true;
  } else if (c->high) {
    c->width_us = static_cast<uint32_t>(now - c->rise_us);
    c->high = false;
    c->done = true;
  }
  portEXIT_CRITICAL_ISR(&g_mux);
}

void set_latest(uint8_t index, uint16_t mm) {
  if (index == 0) g_latest.front_mm = mm;
  else if (index == 1) g_latest.left_mm = mm;
  else g_latest.right_mm = mm;
}

}  // namespace

void begin() {
  for (uint8_t i = 0; i < kCount; ++i) {
    pinMode(kTrigPin[i], OUTPUT);
    digitalWrite(kTrigPin[i], LOW);
    pinMode(kEchoPin[i], INPUT);
    g_cap[i].echo_pin = kEchoPin[i];
    g_cap[i].rise_us = 0;
    g_cap[i].width_us = 0;
    g_cap[i].high = false;
    g_cap[i].done = false;
    attachInterruptArg(kEchoPin[i], on_echo_edge, &g_cap[i], CHANGE);
  }
  g_slot_start_us = micros() - kSlotUs;  // the first slot is due right away
}

bool poll(uint32_t now_us, ctl::Ranges& out) {
  if (!g_waiting) {
    if (static_cast<uint32_t>(now_us - g_slot_start_us) < kSlotUs) return false;

    // Start the next sensor's slot: forget any old capture, then send the trigger pulse.
    g_current = static_cast<uint8_t>((g_current + 1) % kCount);
    g_slot_start_us = now_us;
    portENTER_CRITICAL(&g_mux);
    g_cap[g_current].high = false;
    g_cap[g_current].done = false;
    portEXIT_CRITICAL(&g_mux);
    digitalWrite(kTrigPin[g_current], HIGH);
    delayMicroseconds(cfg::ULTRASONIC_TRIGGER_US);   // the only short wait in this file
    digitalWrite(kTrigPin[g_current], LOW);
    g_trigger_us = micros();
    g_waiting = true;
    return false;
  }

  bool done = false;
  uint32_t width_us = 0;
  portENTER_CRITICAL(&g_mux);
  if (g_cap[g_current].done) {
    done = true;
    width_us = g_cap[g_current].width_us;
    g_cap[g_current].done = false;
  }
  portEXIT_CRITICAL(&g_mux);

  if (done) {
    set_latest(g_current, ctl::echo_us_to_mm(width_us, cfg::ECHO_TIMEOUT_US));
  } else if (static_cast<uint32_t>(now_us - g_trigger_us) >= cfg::ECHO_TIMEOUT_US) {
    set_latest(g_current, ctl::kRangeInvalid);   // nothing heard in time: no echo
  } else {
    return false;
  }
  g_waiting = false;
  out = g_latest;
  return true;
}

}  // namespace ultra
