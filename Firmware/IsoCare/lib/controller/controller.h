// controller.h - the control task's decision logic, in the SKELETON phase.
//
// What it does today:
//   * keeps the latest wheel command and enforces the drive watchdog
//   * answers SYSTEM_CMD (with the ACK status that depends on its state)
//   * produces FAKE encoder ticks, integrated from the commanded speed
//   * runs the vitals measurement (MEASURE_CMD start / stop) and sends VITALS at 1 Hz while it is on
//   * reports the REAL gyro rate (bias removed here, see gyro calibration) and the battery voltage
//     handed over by the sensors task
//   * reports the REAL ultrasonic ranges handed over by the sensors task, and applies the
//     obstacle rule (slow / stop forward motion) to the wheel speeds
//   * decides WHEN to emit SENSOR_DATA (50 Hz) and STATUS (on change + 2 Hz)
//
// As real drivers arrive, the fake parts are replaced one at a time. The watchdog,
// the command handling and the emission schedule stay as they are.
//
// Pure logic, no Arduino headers. Time is passed in (uptime in milliseconds), so tests
// can drive it deterministically, including across the 32-bit millisecond wrap.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "dispatcher.h"
#include "frame.h"
#include "i2c_readings.h"
#include "message.h"
#include "obstacle.h"

namespace ctl {

// One finished wire frame, ready to be written to the link.
struct TxFrame {
  uint8_t len;
  uint8_t bytes[proto::MAX_FRAME];
};

// A small fixed-size list of frames produced by one controller call.
struct TxBatch {
  static constexpr size_t kMax = 6;
  TxFrame frames[kMax];
  size_t count = 0;

  template <typename Msg>
  bool add(const Msg& msg) {
    if (count >= kMax) return false;
    const size_t n = proto::build_message_frame(msg, frames[count].bytes, sizeof(frames[count].bytes));
    if (n == 0) return false;
    frames[count].len = static_cast<uint8_t>(n);
    ++count;
    return true;
  }
  void clear() { count = 0; }
};

struct ControllerConfig {
  int16_t max_wheel_mmps;     // commands are clamped to +/- this
  uint32_t watchdog_ms;       // no valid DRIVE_CMD for this long -> motors stop
  uint32_t sensor_period_ms;  // SENSOR_DATA period (20 = 50 Hz)
  uint32_t status_period_ms;  // STATUS repeat period (500 = 2 Hz)
  uint32_t gyro_cal_ms;       // how long a gyro recalibration takes
  float ticks_per_mm;         // fake encoder scale
  uint16_t fake_range_mm;     // what the ranges read until the first real set arrives
  ObstacleConfig obstacle;    // slow / stop distances, hysteresis, slowed speed, no-echo hold
  uint32_t range_stale_ms;    // no new ranges for this long = sensors silent: stop + RANGE_FAULT (0 = check off)
  bool gyro_cal_at_boot;      // start a gyro calibration at power-up (robot must be still for gyro_cal_ms)
  uint16_t gyro_cal_min_samples;      // fewer samples than this: the calibration ends without a new bias
  uint16_t gyro_cal_max_spread_cdps;  // samples spread wider than this: the robot moved, start over
  uint32_t i2c_stale_ms;      // no new I2C readings for this long: IMU_FAULT, battery unknown (0 = check off)
  uint32_t vitals_period_ms;  // VITALS interval while measuring (1000 = 1 Hz)
  uint32_t vitals_stale_ms;   // no new vitals readings for this long while measuring: VITALS_FAULT (0 = check off)
};

class Controller {
 public:
  Controller(const ControllerConfig& cfg, uint32_t boot_ms);

  // Apply one event. May add an ACK to `out`.
  void apply(const Event& ev, uint32_t now_ms, TxBatch& out);

  // Run one control cycle (called every ~10 ms). May add SENSOR_DATA and/or STATUS to `out`.
  void step(uint32_t now_ms, TxBatch& out);

  // Store the latest ultrasonic distances (the control task calls this when the sensors
  // task has handed over a new set). The controller keeps them until the next set.
  void set_ranges(const Ranges& r, uint32_t now_ms) {
    ranges_ = r;
    last_range_ms_ = now_ms;
  }

  // True after a SoftReset was acknowledged: the glue code should reboot the chip.
  bool reboot_requested() const { return reboot_; }

  uint16_t flags() const;                       // the STATUS flags right now
  int16_t left_cmd_mmps() const { return left_cmd_; }
  int16_t right_cmd_mmps() const { return right_cmd_; }

  // The wheel speeds the motors should really run at after the watchdog and the obstacle rule.
  // This is what the motor driver will follow (the *_cmd_mmps above are only what was asked).
  int16_t left_out_mmps() const { return left_out_; }
  int16_t right_out_mmps() const { return right_out_; }
  ObstacleState obstacle() const { return obst_; }
  // True while the sensors task has been silent for too long (forward motion is blocked).
  bool range_fault() const { return range_fault_; }

  // Store the latest I2C readings (gyro rate, battery voltage) from the sensors task.
  void set_i2c(const I2cReadings& r, uint32_t now_ms) {
    i2c_ = r;
    last_i2c_ms_ = now_ms;
  }
  bool imu_fault() const { return imu_fault_; }

  // Store the latest vitals readings (heart rate, forehead temperature) from the sensors task.
  void set_vitals(const VitalsReadings& r, uint32_t now_ms) {
    vitals_ = r;
    last_vitals_ms_ = now_ms;
  }
  bool measuring() const { return measuring_; }
  bool vitals_fault() const { return vitals_fault_; }
  int32_t gyro_bias_cdps() const { return gyro_bias_cdps_; }

 private:
  void apply_system(proto::SystemCommand cmd, uint32_t now_ms, TxBatch& out);
  void apply_measure(const proto::MeasureCmd& cmd, uint32_t now_ms, TxBatch& out);
  proto::Vitals make_vitals(bool stale) const;
  void start_gyro_cal(uint32_t now_ms);
  void update_gyro_cal(uint32_t now_ms);

  ControllerConfig c_;
  int16_t left_cmd_;
  int16_t right_cmd_;
  uint32_t last_drive_ms_;
  bool watchdog_;
  double left_acc_;    // fake ticks, kept as a double so rounding never loses distance
  double right_acc_;
  uint32_t last_step_ms_;
  uint32_t next_sensor_ms_;
  uint32_t next_status_ms_;
  uint16_t last_status_flags_;
  bool status_sent_;
  bool gyro_cal_;
  uint32_t gyro_cal_end_ms_;
  bool reboot_;
  Ranges ranges_;
  uint32_t last_range_ms_;      // when the last set of ranges arrived (or boot)
  bool range_fault_;            // the sensors task has been silent for range_stale_ms
  bool no_echo_active_;         // the front has been reporting no echo since no_echo_since_ms_
  uint32_t no_echo_since_ms_;
  ObstacleState obst_;
  int16_t left_out_;
  int16_t right_out_;
  I2cReadings i2c_;
  uint32_t last_i2c_ms_;        // when the last I2C readings arrived (or boot)
  bool imu_fault_;              // gyro not answering, or the I2C readings stopped arriving
  int32_t gyro_bias_cdps_;      // subtracted from the raw gyro rate
  int64_t cal_sum_;             // calibration in progress: sum of raw samples,
  uint32_t cal_n_;              //   their count,
  int16_t cal_min_, cal_max_;   //   and their extremes
  uint32_t cal_last_seq_;       //   last gyro sample already counted
  VitalsReadings vitals_;
  uint32_t last_vitals_ms_;     // when the last vitals readings arrived (or boot)
  bool measuring_;              // a MEASURE_CMD start is active
  uint8_t measure_mask_;        // sensor_mask::* of the active measurement
  uint32_t next_vitals_ms_;     // when the next VITALS frame is due
  bool vitals_fault_;           // measuring, but a requested sensor does not answer
};

}  // namespace ctl
