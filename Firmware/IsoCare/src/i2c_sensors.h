// i2c_sensors.h - the I2C sensors the sensors task owns: MPU6050 (gyro z) and INA219 (battery).
//
//   * The MPU6050 runs at 100 Hz internally; poll() reads its z-gyro register every
//     GYRO_SAMPLE_MS and publishes the RAW rate (bias is the controller's job).
//   * The INA219 bus voltage is read every BATTERY_SAMPLE_MS. Only the voltage is used:
//     the shunt current register needs a calibration value and is not read.
//   * A sensor that fails I2C_FAIL_LIMIT reads in a row is reported as not answering (the gyro
//     as gyro_ok = false, the battery as 0 mV). A silent MPU6050 is set up again every
//     I2C_RETRY_MS, so it comes back by itself if it was only a loose wire or a brown-out.
//
// Nothing here blocks except the I2C transactions themselves (well under 1 ms each).
#pragma once
#include <stdint.h>

#include "i2c_readings.h"

namespace i2c {

// Start the bus and set up the MPU6050. Call it from the sensors task.
void begin();

// Call often (about every millisecond). Returns true when there is something new to hand over
// (a new gyro sample, a changed battery value, or a change in whether the gyro is answering).
bool poll(uint32_t now_ms, ctl::I2cReadings& out);

}  // namespace i2c
