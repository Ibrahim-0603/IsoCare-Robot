#include "i2c_readings.h"

namespace ctl {

int16_t mpu_raw_to_cdps(int16_t raw) {
  // cdps = raw / 65.5 * 100 = raw * 200 / 131, rounded to nearest.
  const int32_t scaled = static_cast<int32_t>(raw) * 200;
  int32_t cdps = (scaled + (scaled >= 0 ? 65 : -65)) / 131;
  if (cdps > 32767) cdps = 32767;
  if (cdps < -32767) cdps = -32767;
  return static_cast<int16_t>(cdps);
}

int16_t mlx_raw_to_cdeg(uint16_t raw, bool& valid) {
  valid = false;
  if ((raw & 0x8000u) != 0) return 0;                          // the sensor's own error flag
  const int32_t cdeg = static_cast<int32_t>(raw) * 2 - 27315;  // raw x 0.02 K x 100, minus 273.15 K
  if (cdeg < -4000 || cdeg > 12000) return 0;                  // not a temperature this robot can see
  valid = true;
  return static_cast<int16_t>(cdeg);
}

uint8_t smbus_pec(const uint8_t* data, uint8_t n) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < n; ++i) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = static_cast<uint8_t>((crc & 0x80u) ? ((crc << 1) ^ 0x07u) : (crc << 1));
    }
  }
  return crc;
}

uint16_t ina219_bus_to_mv(uint16_t reg, bool& valid) {
  valid = (reg & 0x0001u) == 0;
  if (!valid) return 0;
  return static_cast<uint16_t>((reg >> 3) * 4u);
}

}  // namespace ctl
