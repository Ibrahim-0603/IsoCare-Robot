// vitals_sensors.h - the vitals sensors the sensors task owns:
//   * HW-827 pulse sensor (analog, GPIO PULSE_SIG): sampled at 200 Hz, heart rate by PulseDetector
//   * MLX90614 forehead thermometer (I2C): read at 4 Hz with the SMBus checksum verified
//
// Both run all the time and the newest values go to the control task every VITALS_PUBLISH_MS.
// The controller decides what to report: only while a MEASURE_CMD start is active.
// (Running the pulse detector all the time means a heart rate is ready quickly when a
// measurement starts with the finger already on the sensor.)
//
// The I2C bus is set up by i2c::begin(), so call this one after it.
#pragma once
#include <stdint.h>

#include "i2c_readings.h"

namespace vitals {

void begin();

// Call often (about every millisecond). Returns true when a fresh set of readings is ready.
bool poll(uint32_t now_ms, ctl::VitalsReadings& out);

}  // namespace vitals
