#include "vitals_sensors.h"

#include <Arduino.h>
#include <Wire.h>

#include "config.h"
#include "pins.h"
#include "pulse_detector.h"

namespace vitals {
namespace {

constexpr uint8_t kMlxObjectTemp1 = 0x07;   // RAM address of the object temperature (To1)

ctl::PulseConfig make_pulse_config() {
  ctl::PulseConfig c{};
  c.min_amplitude = cfg::PULSE_MIN_AMPLITUDE;
  c.max_amplitude = cfg::PULSE_MAX_AMPLITUDE;
  c.min_ibi_ms = cfg::PULSE_MIN_IBI_MS;
  c.max_ibi_ms = cfg::PULSE_MAX_IBI_MS;
  c.ibis_needed = cfg::PULSE_IBIS_NEEDED;
  c.lost_beat_ms = cfg::PULSE_LOST_BEAT_MS;
  c.max_spread_pct = cfg::PULSE_MAX_SPREAD_PCT;
  return c;
}

ctl::PulseDetector g_pulse(make_pulse_config());

bool g_temp_ok = true;           // "answering" until it fails; the controller also checks for silence
bool g_temp_valid = false;
int16_t g_temp_cdeg = 0;
uint8_t g_temp_fails = 0;

uint32_t g_next_pulse_ms = 0;
uint32_t g_next_temp_ms = 0;
uint32_t g_next_publish_ms = 0;

bool reached(uint32_t now, uint32_t t) { return static_cast<int32_t>(now - t) >= 0; }

// Read the MLX90614 object temperature. The sensor sends the low byte, the high byte, then an
// SMBus checksum over the whole exchange (address, command, address + read bit, data).
// Returns false if the sensor does not answer or the checksum is wrong.
bool read_mlx(int16_t& cdeg, bool& valid) {
  const uint8_t addr = cfg::ADDR_MLX90614;
  Wire.beginTransmission(addr);
  Wire.write(kMlxObjectTemp1);
  if (Wire.endTransmission(false) != 0) return false;
  const uint8_t got = Wire.requestFrom(addr, static_cast<uint8_t>(3), static_cast<uint8_t>(true));
  if (got != 3) {
    while (Wire.available()) Wire.read();
    return false;
  }
  const uint8_t lo = static_cast<uint8_t>(Wire.read());
  const uint8_t hi = static_cast<uint8_t>(Wire.read());
  const uint8_t pec = static_cast<uint8_t>(Wire.read());
  const uint8_t check[5] = {static_cast<uint8_t>(addr << 1), kMlxObjectTemp1, static_cast<uint8_t>((addr << 1) | 1u), lo, hi};
  if (ctl::smbus_pec(check, sizeof(check)) != pec) return false;
  cdeg = ctl::mlx_raw_to_cdeg(static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8) | lo), valid);
  return true;
}

}  // namespace

void begin() {
  analogReadResolution(12);                                  // 0..4095
  analogSetPinAttenuation(pins::PULSE_SIG, ADC_11db);        // the full 0..3.3 V range
  pinMode(pins::PULSE_SIG, INPUT);

  const uint32_t now = millis();
  g_next_pulse_ms = now;
  g_next_temp_ms = now + cfg::TEMP_SAMPLE_MS / 2;            // keep it out of the way of the pulse samples
  g_next_publish_ms = now + cfg::VITALS_PUBLISH_MS;
}

bool poll(uint32_t now_ms, ctl::VitalsReadings& out) {
  if (reached(now_ms, g_next_pulse_ms)) {
    g_next_pulse_ms += cfg::PULSE_SAMPLE_MS;
    if (reached(now_ms, g_next_pulse_ms)) g_next_pulse_ms = now_ms + cfg::PULSE_SAMPLE_MS;   // fell behind
    g_pulse.add_sample(static_cast<uint16_t>(analogRead(pins::PULSE_SIG)), now_ms);
  }

  if (reached(now_ms, g_next_temp_ms)) {
    g_next_temp_ms += cfg::TEMP_SAMPLE_MS;
    if (reached(now_ms, g_next_temp_ms)) g_next_temp_ms = now_ms + cfg::TEMP_SAMPLE_MS;
    int16_t cdeg = 0;
    bool valid = false;
    if (read_mlx(cdeg, valid)) {
      g_temp_fails = 0;
      g_temp_ok = true;
      g_temp_valid = valid;
      g_temp_cdeg = valid ? cdeg : 0;
    } else if (++g_temp_fails >= cfg::TEMP_FAIL_LIMIT) {
      g_temp_fails = cfg::TEMP_FAIL_LIMIT;
      g_temp_ok = false;
      g_temp_valid = false;
      g_temp_cdeg = 0;
    }
  }

  if (!reached(now_ms, g_next_publish_ms)) return false;
  g_next_publish_ms = now_ms + cfg::VITALS_PUBLISH_MS;

  const ctl::PulseResult p = g_pulse.result();
  out.finger = p.finger;
  out.hr_valid = p.hr_valid;
  out.bpm = p.bpm;
  out.temp_valid = g_temp_valid;
  out.temp_cdeg = g_temp_cdeg;
  out.temp_sensor_ok = g_temp_ok;
  return true;
}

}  // namespace vitals
