#include "controller.h"

#include <math.h>

namespace ctl {

namespace {

// True once `now` has reached `deadline`, correct even when the 32-bit millisecond
// counter wraps around (about every 49 days; the tests force it to happen).
inline bool reached(uint32_t now, uint32_t deadline) {
  return static_cast<int32_t>(now - deadline) >= 0;
}

inline int16_t clamp_speed(int16_t v, int16_t limit) {
  if (v > limit) return limit;
  if (v < -limit) return static_cast<int16_t>(-limit);
  return v;
}

}  // namespace

Controller::Controller(const ControllerConfig& cfg, uint32_t boot_ms)
    : c_(cfg),
      left_cmd_(0),
      right_cmd_(0),
      last_drive_ms_(boot_ms),  // the watchdog counts from boot: no heartbeat yet is worth reporting
      watchdog_(false),
      left_acc_(0.0),
      right_acc_(0.0),
      last_step_ms_(boot_ms),
      next_sensor_ms_(boot_ms),  // first step emits immediately
      next_status_ms_(boot_ms),
      last_status_flags_(0),
      status_sent_(false),
      gyro_cal_(false),
      gyro_cal_end_ms_(0),
      reboot_(false),
      ranges_{cfg.fake_range_mm, cfg.fake_range_mm, cfg.fake_range_mm},
      last_range_ms_(boot_ms),  // like the watchdog: silence counts from boot
      range_fault_(false),
      no_echo_active_(false),
      no_echo_since_ms_(0),
      obst_(ObstacleState::Clear),
      left_out_(0),
      right_out_(0),
      i2c_{0, 0, true, 0},      // "gyro ok" until told otherwise, so boot does not flash IMU_FAULT
      last_i2c_ms_(boot_ms),    // like the watchdog: silence counts from boot
      imu_fault_(false),
      gyro_bias_cdps_(0),
      cal_sum_(0),
      cal_n_(0),
      cal_min_(0),
      cal_max_(0),
      cal_last_seq_(0),
      vitals_{false, false, 0, false, 0, true},   // "sensor ok" until told otherwise, like the gyro
      last_vitals_ms_(boot_ms),
      measuring_(false),
      measure_mask_(0),
      next_vitals_ms_(0),
      vitals_fault_(false) {
  if (c_.gyro_cal_at_boot) start_gyro_cal(boot_ms);
}

uint16_t Controller::flags() const {
  uint16_t f = 0;
  if (watchdog_) f |= proto::status_flag::kWatchdog;
  if (gyro_cal_) f |= proto::status_flag::kGyroCal;
  if (obst_ == ObstacleState::Slow) f |= proto::status_flag::kObstSlow;
  if (obst_ == ObstacleState::Stop) f |= proto::status_flag::kObstStop;
  if (range_fault_) f |= proto::status_flag::kRangeFault;
  if (imu_fault_) f |= proto::status_flag::kImuFault;
  if (vitals_fault_) f |= proto::status_flag::kVitalsFault;
  return f;
}

void Controller::apply(const Event& ev, uint32_t now_ms, TxBatch& out) {
  switch (ev.kind) {
    case Event::Kind::Drive:
      left_cmd_ = clamp_speed(ev.drive.left_mmps, c_.max_wheel_mmps);
      right_cmd_ = clamp_speed(ev.drive.right_mmps, c_.max_wheel_mmps);
      last_drive_ms_ = now_ms;
      watchdog_ = false;  // "the next valid DRIVE_CMD clears it"
      break;

    case Event::Kind::LinkLost:
      // The transport dropped: stop now instead of waiting out the watchdog.
      // protocol.md has no separate flag for this, so it shows as WATCHDOG.
      left_cmd_ = 0;
      right_cmd_ = 0;
      watchdog_ = true;
      break;

    case Event::Kind::System:
      apply_system(ev.system.command, now_ms, out);
      break;

    case Event::Kind::Measure:
      apply_measure(ev.measure, now_ms, out);
      break;

    case Event::Kind::None:
      break;
  }
}

// MEASURE_CMD: start or stop the vitals measurement. Always ACKed.
//   * stop is always OK
//   * start with an empty mask is BadPayload: there is nothing to measure
//   * start while already measuring just changes the mask; the 1 Hz schedule goes on
// A requested sensor that is not answering is not a refusal: the measurement runs, VITALS_FAULT
// is set and the VITALS frames simply carry no valid value for it.
void Controller::apply_measure(const proto::MeasureCmd& cmd, uint32_t now_ms, TxBatch& out) {
  proto::AckStatus status = proto::AckStatus::Ok;
  if (cmd.action == proto::MeasureAction::Stop) {
    measuring_ = false;
  } else if (cmd.sensor_mask == 0) {
    status = proto::AckStatus::BadPayload;
  } else {
    if (!measuring_) next_vitals_ms_ = now_ms;   // the first VITALS goes out at once
    measuring_ = true;
    measure_mask_ = cmd.sensor_mask;
  }
  out.add(proto::Ack{static_cast<uint8_t>(proto::MsgType::MeasureCmd), status});
}

// One VITALS sample from the latest readings. Only what was asked for (the mask) and what is
// valid is flagged; SpO2 and the contact temperature are never valid on this robot.
proto::Vitals Controller::make_vitals(bool stale) const {
  proto::Vitals v{};
  if (stale) return v;   // the sensors task is silent: nothing here can be trusted
  if ((measure_mask_ & proto::sensor_mask::kHeartRate) != 0) {
    if (vitals_.finger) v.flags |= proto::vitals_flag::kFingerDetected;
    if (vitals_.finger && vitals_.hr_valid) {
      v.flags |= proto::vitals_flag::kHrValid;
      v.heart_rate_bpm = vitals_.bpm;
    }
  }
  if ((measure_mask_ & proto::sensor_mask::kIrTemp) != 0 && vitals_.temp_sensor_ok && vitals_.temp_valid) {
    v.flags |= proto::vitals_flag::kIrTempValid;
    v.temp_ir_cdeg = vitals_.temp_cdeg;
  }
  return v;
}

void Controller::apply_system(proto::SystemCommand cmd, uint32_t now_ms, TxBatch& out) {
  proto::AckStatus status = proto::AckStatus::Ok;
  switch (cmd) {
    case proto::SystemCommand::RecalibrateGyro:
      if (gyro_cal_) {
        status = proto::AckStatus::Busy;  // already running
      } else {
        start_gyro_cal(now_ms);
      }
      break;
    case proto::SystemCommand::ClearFault:
      break;  // nothing latches yet; becomes real with the E-stop latch
    case proto::SystemCommand::SoftReset:
      reboot_ = true;  // the glue code reboots after the ACK has been sent
      break;
  }
  out.add(proto::Ack{static_cast<uint8_t>(proto::MsgType::SystemCmd), status});
}

void Controller::step(uint32_t now_ms, TxBatch& out) {
  const uint32_t dt_ms = now_ms - last_step_ms_;
  last_step_ms_ = now_ms;

  // Watchdog: no valid DRIVE_CMD for watchdog_ms -> motors stop.
  if (!watchdog_ && static_cast<uint32_t>(now_ms - last_drive_ms_) >= c_.watchdog_ms) {
    watchdog_ = true;
  }

  // I2C sensors: the gyro is faulty when it does not answer, or when no I2C readings arrive at all.
  // The gyro calibration runs on the raw samples (see update_gyro_cal).
  const bool i2c_stale =
      c_.i2c_stale_ms != 0 && static_cast<uint32_t>(now_ms - last_i2c_ms_) >= c_.i2c_stale_ms;
  imu_fault_ = i2c_stale || !i2c_.gyro_ok;
  update_gyro_cal(now_ms);

  // Vitals: a requested sensor that does not answer, or a silent sensors task, is VITALS_FAULT.
  const bool vitals_stale =
      c_.vitals_stale_ms != 0 && static_cast<uint32_t>(now_ms - last_vitals_ms_) >= c_.vitals_stale_ms;
  vitals_fault_ = measuring_ && (vitals_stale || ((measure_mask_ & proto::sensor_mask::kIrTemp) != 0 &&
                                                  !vitals_.temp_sensor_ok));

  // Sensors silent: no new ranges for range_stale_ms. The last reading is trusted until then;
  // after that the robot cannot see, so forward motion is blocked and RANGE_FAULT is set.
  // The fault is live, not latched: it clears by itself when new ranges arrive.
  range_fault_ = c_.range_stale_ms != 0 && static_cast<uint32_t>(now_ms - last_range_ms_) >= c_.range_stale_ms;

  if (range_fault_) {
    no_echo_active_ = false;  // the no-echo wait starts over once readings come back
  } else {
    // How long has the front been reporting "no echo" in a row?
    if (ranges_.front_mm != kRangeInvalid) {
      no_echo_active_ = false;
    } else if (!no_echo_active_) {
      no_echo_active_ = true;
      no_echo_since_ms_ = now_ms;
    }
    const uint32_t no_echo_ms = no_echo_active_ ? static_cast<uint32_t>(now_ms - no_echo_since_ms_) : 0;
    obst_ = classify_obstacle(ranges_.front_mm, obst_, c_.obstacle, no_echo_ms);
  }

  // The speeds the wheels would really turn at: zero while the watchdog holds, then
  // limited by the obstacle rule (only forward motion is limited, see obstacle.h).
  int16_t left = watchdog_ ? 0 : left_cmd_;
  int16_t right = watchdog_ ? 0 : right_cmd_;
  limit_forward(range_fault_ ? ObstacleState::Stop : obst_, c_.obstacle, left, right);
  left_out_ = left;
  right_out_ = right;

  // FAKE motion: integrate speed into ticks. Replaced by real encoder counts later.
  const double dt_s = dt_ms / 1000.0;
  left_acc_ += left * static_cast<double>(c_.ticks_per_mm) * dt_s;
  right_acc_ += right * static_cast<double>(c_.ticks_per_mm) * dt_s;

  if (reached(now_ms, next_sensor_ms_)) {
    proto::SensorData m{};
    m.left_ticks = static_cast<int32_t>(lround(left_acc_));
    m.right_ticks = static_cast<int32_t>(lround(right_acc_));
    m.t_ms = now_ms;

    // Real gyro: raw rate minus the calibrated bias. While the IMU is faulty the rate is 0 and
    // IMU_FAULT is set, so the Pi falls back to the wheel difference for heading.
    int32_t gyro = 0;
    if (!imu_fault_) gyro = static_cast<int32_t>(i2c_.gyro_raw_cdps) - gyro_bias_cdps_;
    if (gyro > 32767) gyro = 32767;
    if (gyro < -32768) gyro = -32768;
    m.gyro_z_cdps = static_cast<int16_t>(gyro);

    // Silent sensors: do not pass the old distances on as if they were current.
    m.range_front_mm = range_fault_ ? kRangeInvalid : ranges_.front_mm;
    m.range_left_mm = range_fault_ ? kRangeInvalid : ranges_.left_mm;
    m.range_right_mm = range_fault_ ? kRangeInvalid : ranges_.right_mm;
    out.add(m);

    next_sensor_ms_ += c_.sensor_period_ms;
    if (reached(now_ms, next_sensor_ms_)) {
      next_sensor_ms_ = now_ms + c_.sensor_period_ms;  // fell behind: do not burst to catch up
    }
  }

  // VITALS: 1 Hz while measuring, the first one as soon as the measurement starts.
  if (measuring_ && reached(now_ms, next_vitals_ms_)) {
    out.add(make_vitals(vitals_stale));
    next_vitals_ms_ = now_ms + c_.vitals_period_ms;
  }

  // STATUS: immediately on any change, plus every status_period_ms.
  const uint16_t f = flags();
  if (!status_sent_ || f != last_status_flags_ || reached(now_ms, next_status_ms_)) {
    out.add(proto::Status{f, i2c_stale ? static_cast<uint16_t>(0) : i2c_.battery_mv});  // 0 = no valid reading
    status_sent_ = true;
    last_status_flags_ = f;
    next_status_ms_ = now_ms + c_.status_period_ms;
  }
}

// Start a gyro calibration: forget any samples gathered so far and begin a new window.
void Controller::start_gyro_cal(uint32_t now_ms) {
  gyro_cal_ = true;
  gyro_cal_end_ms_ = now_ms + c_.gyro_cal_ms;
  cal_sum_ = 0;
  cal_n_ = 0;
  cal_min_ = INT16_MAX;
  cal_max_ = INT16_MIN;
  cal_last_seq_ = i2c_.gyro_seq;  // samples from before this moment do not count
}

// While calibrating, average every new raw gyro sample once. At the end of the window:
//   * too few samples (the gyro is missing or silent): finish without a new bias
//   * samples too spread out (the robot was moving): start the window again, GYRO_CAL stays set
//   * otherwise: the average is the new bias
void Controller::update_gyro_cal(uint32_t now_ms) {
  if (!gyro_cal_) return;

  if (!imu_fault_ && i2c_.gyro_seq != cal_last_seq_) {
    cal_last_seq_ = i2c_.gyro_seq;
    cal_sum_ += i2c_.gyro_raw_cdps;
    ++cal_n_;
    if (i2c_.gyro_raw_cdps < cal_min_) cal_min_ = i2c_.gyro_raw_cdps;
    if (i2c_.gyro_raw_cdps > cal_max_) cal_max_ = i2c_.gyro_raw_cdps;
  }
  if (!reached(now_ms, gyro_cal_end_ms_)) return;

  if (cal_n_ < c_.gyro_cal_min_samples) {
    gyro_cal_ = false;
    return;
  }
  if (static_cast<int32_t>(cal_max_) - cal_min_ > c_.gyro_cal_max_spread_cdps) {
    start_gyro_cal(now_ms);
    return;
  }
  const int64_t n = static_cast<int64_t>(cal_n_);
  gyro_bias_cdps_ = static_cast<int32_t>((cal_sum_ >= 0 ? cal_sum_ + n / 2 : cal_sum_ - n / 2) / n);
  gyro_cal_ = false;
}

}  // namespace ctl
