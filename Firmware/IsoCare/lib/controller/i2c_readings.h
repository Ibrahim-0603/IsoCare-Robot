// i2c_readings.h - what the I2C sensors hand to the control task, and the unit conversions.
//
// Pure logic, no Arduino headers, so it runs in the native unit tests.
//
// The sensors task reads the MPU6050 (gyro) and the INA219 (battery voltage) and publishes the
// newest values in this plain struct, through a queue that keeps only the latest one.
// The gyro rate is handed over RAW (bias not removed): the controller owns the bias, because it
// owns the calibration (boot, Recalibrate command, GYRO_CAL flag).
#pragma once
#include <stdint.h>

namespace ctl {

struct I2cReadings {
  int16_t gyro_raw_cdps;  // MPU6050 z rate in 0.01 deg/s, counter-clockwise positive, NOT bias-corrected
  uint32_t gyro_seq;      // counts up with every new gyro sample, so a sample is used only once
  bool gyro_ok;           // false while the MPU6050 is not answering
  uint16_t battery_mv;    // INA219 bus voltage in mV, 0 = no valid reading
};

// What the vitals sensors hand to the control task (heart rate from the HW-827, forehead
// temperature from the MLX90614), through the same kind of latest-value queue.
struct VitalsReadings {
  bool finger;           // a pulse-sized signal is on the pulse sensor
  bool hr_valid;         // bpm can be used
  uint8_t bpm;           // heart rate, 0 unless hr_valid
  bool temp_valid;       // temp_cdeg can be used (the sensor answered with a plausible value)
  int16_t temp_cdeg;     // forehead temperature in 0.01 deg C, 0 unless temp_valid
  bool temp_sensor_ok;   // the MLX90614 is answering on the I2C bus
};

// MLX90614 object-temperature register (0x07) to 0.01 deg C. The sensor reports kelvin in 0.02 K steps;
// bit 15 is its error flag. `valid` is false for the error flag or a value outside -40..120 deg C.
int16_t mlx_raw_to_cdeg(uint16_t raw, bool& valid);

// SMBus packet error code (CRC-8, polynomial 0x07) over `n` bytes, as the MLX90614 appends to a read.
uint8_t smbus_pec(const uint8_t* data, uint8_t n);

// MPU6050 raw z-gyro value to 0.01 deg/s. The sensor runs at +/-500 deg/s: 65.5 LSB per deg/s.
// Rounded, and limited to the range of the int16 the protocol carries (+/-327 deg/s).
int16_t mpu_raw_to_cdps(int16_t raw);

// INA219 bus-voltage register to millivolts: bits 15..3 hold the voltage in 4 mV steps,
// bit 0 is the math-overflow flag. `valid` is false when the overflow flag is set.
uint16_t ina219_bus_to_mv(uint16_t reg, bool& valid);

}  // namespace ctl
