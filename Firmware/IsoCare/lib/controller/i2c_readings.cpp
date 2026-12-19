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

uint16_t ina219_bus_to_mv(uint16_t reg, bool& valid) {
  valid = (reg & 0x0001u) == 0;
  if (!valid) return 0;
  return static_cast<uint16_t>((reg >> 3) * 4u);
}

}  // namespace ctl
