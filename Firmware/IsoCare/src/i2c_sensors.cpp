#include "i2c_sensors.h"

#include <Arduino.h>
#include <Wire.h>

#include "config.h"
#include "pins.h"

namespace i2c {
namespace {

// MPU6050 registers (same settings as the bench sketch 02_mpu6050_raw).
constexpr uint8_t kMpuSmplrtDiv = 0x19;
constexpr uint8_t kMpuConfig = 0x1A;
constexpr uint8_t kMpuGyroConfig = 0x1B;
constexpr uint8_t kMpuGyroZoutH = 0x47;
constexpr uint8_t kMpuPwrMgmt1 = 0x6B;
constexpr uint8_t kMpuWhoAmI = 0x75;
constexpr uint8_t kMpuWakePllXGyro = 0x01;   // wake up, clock from the X-gyro PLL
constexpr uint8_t kMpuRange500Dps = 0x08;    // +/-500 deg/s = 65.5 LSB per deg/s
constexpr uint8_t kMpuDlpf42Hz = 0x03;       // low-pass about 42 Hz
constexpr uint8_t kMpuRate100Hz = 9;         // 1 kHz / (1 + 9) with the filter on

constexpr uint8_t kInaBusVoltage = 0x02;

ctl::I2cReadings g_r = {0, 0, true, 0};   // the newest values; gyro_ok starts true (see Controller)
bool g_mpu_ready = false;
uint8_t g_gyro_fails = 0;
uint8_t g_batt_fails = 0;
uint32_t g_next_gyro_ms = 0;
uint32_t g_next_batt_ms = 0;
uint32_t g_next_retry_ms = 0;

bool reached(uint32_t now, uint32_t t) { return static_cast<int32_t>(now - t) >= 0; }

bool write_reg(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool read_regs(uint8_t addr, uint8_t reg, uint8_t* data, uint8_t length) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  const uint8_t got = Wire.requestFrom(addr, length, static_cast<uint8_t>(true));
  if (got != length) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i = 0; i < length; ++i) data[i] = static_cast<uint8_t>(Wire.read());
  return true;
}

bool mpu_init() {
  uint8_t who = 0;
  if (!read_regs(cfg::ADDR_MPU6050, kMpuWhoAmI, &who, 1)) return false;
  // 0x68 is the real chip; 0x70 and 0x72 are common clones that behave the same.
  if (who != 0x68 && who != 0x70 && who != 0x72) return false;
  return write_reg(cfg::ADDR_MPU6050, kMpuPwrMgmt1, kMpuWakePllXGyro) &&
         write_reg(cfg::ADDR_MPU6050, kMpuGyroConfig, kMpuRange500Dps) &&
         write_reg(cfg::ADDR_MPU6050, kMpuConfig, kMpuDlpf42Hz) &&
         write_reg(cfg::ADDR_MPU6050, kMpuSmplrtDiv, kMpuRate100Hz);
}

bool read_gyro_z(int16_t& raw) {
  uint8_t b[2];
  if (!read_regs(cfg::ADDR_MPU6050, kMpuGyroZoutH, b, 2)) return false;
  raw = static_cast<int16_t>((static_cast<uint16_t>(b[0]) << 8) | b[1]);
  return true;
}

bool read_battery_mv(uint16_t& mv) {
  uint8_t b[2];
  if (!read_regs(cfg::ADDR_INA219, kInaBusVoltage, b, 2)) return false;
  bool valid = false;
  mv = ctl::ina219_bus_to_mv(static_cast<uint16_t>((static_cast<uint16_t>(b[0]) << 8) | b[1]), valid);
  return valid;
}

}  // namespace

void begin() {
  Wire.begin(pins::I2C_SDA, pins::I2C_SCL);
  Wire.setClock(cfg::I2C_CLOCK_HZ);
  Wire.setTimeOut(cfg::I2C_TIMEOUT_MS);

  g_mpu_ready = mpu_init();
  if (!g_mpu_ready) g_r.gyro_ok = false;   // not answering at start-up: say so at once

  const uint32_t now = millis();
  g_next_gyro_ms = now;
  g_next_batt_ms = now + cfg::GYRO_SAMPLE_MS / 2;   // keep the two reads out of the same millisecond
  g_next_retry_ms = now + cfg::I2C_RETRY_MS;
}

bool poll(uint32_t now_ms, ctl::I2cReadings& out) {
  bool changed = false;

  if (reached(now_ms, g_next_gyro_ms)) {
    g_next_gyro_ms += cfg::GYRO_SAMPLE_MS;
    if (reached(now_ms, g_next_gyro_ms)) g_next_gyro_ms = now_ms + cfg::GYRO_SAMPLE_MS;  // fell behind

    if (g_mpu_ready) {
      int16_t raw = 0;
      if (read_gyro_z(raw)) {
        g_r.gyro_raw_cdps = ctl::mpu_raw_to_cdps(raw);
        ++g_r.gyro_seq;
        g_r.gyro_ok = true;
        g_gyro_fails = 0;
        changed = true;
      } else if (++g_gyro_fails >= cfg::I2C_FAIL_LIMIT) {
        g_mpu_ready = false;                // stop reading, start retrying the set-up
        g_next_retry_ms = now_ms + cfg::I2C_RETRY_MS;
        if (g_r.gyro_ok) changed = true;
        g_r.gyro_ok = false;
      }
    } else if (reached(now_ms, g_next_retry_ms)) {
      g_next_retry_ms = now_ms + cfg::I2C_RETRY_MS;
      g_mpu_ready = mpu_init();             // gyro_ok turns true again with the first good sample
      g_gyro_fails = 0;
    }
  }

  if (reached(now_ms, g_next_batt_ms)) {
    g_next_batt_ms += cfg::BATTERY_SAMPLE_MS;
    if (reached(now_ms, g_next_batt_ms)) g_next_batt_ms = now_ms + cfg::BATTERY_SAMPLE_MS;

    uint16_t mv = 0;
    if (read_battery_mv(mv)) {
      g_batt_fails = 0;
      if (mv != g_r.battery_mv) changed = true;
      g_r.battery_mv = mv;
    } else if (++g_batt_fails >= 3) {         // 3 misses in a row = about 0.3 s: no valid reading
      g_batt_fails = 3;
      if (g_r.battery_mv != 0) changed = true;
      g_r.battery_mv = 0;
    }
  }

  if (!changed) return false;
  out = g_r;
  return true;
}

}  // namespace i2c
