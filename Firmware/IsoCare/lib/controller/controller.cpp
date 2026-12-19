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

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadPerSecToCentiDegPerSec = 180.0 / kPi * 100.0;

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
      right_out_(0) {}

uint16_t Controller::flags() const {
  uint16_t f = 0;
  if (watchdog_) f |= proto::status_flag::kWatchdog;
  if (gyro_cal_) f |= proto::status_flag::kGyroCal;
  if (obst_ == ObstacleState::Slow) f |= proto::status_flag::kObstSlow;
  if (obst_ == ObstacleState::Stop) f |= proto::status_flag::kObstStop;
  if (range_fault_) f |= proto::status_flag::kRangeFault;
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

    case Event::Kind::None:
      break;
  }
}

void Controller::apply_system(proto::SystemCommand cmd, uint32_t now_ms, TxBatch& out) {
  proto::AckStatus status = proto::AckStatus::Ok;
  switch (cmd) {
    case proto::SystemCommand::RecalibrateGyro:
      if (gyro_cal_) {
        status = proto::AckStatus::Busy;  // already running
      } else {
        gyro_cal_ = true;
        gyro_cal_end_ms_ = now_ms + c_.gyro_cal_ms;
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
  if (gyro_cal_ && reached(now_ms, gyro_cal_end_ms_)) gyro_cal_ = false;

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

    // FAKE gyro: yaw rate from the wheel difference. Positive = counter-clockwise,
    // so the right wheel running faster than the left gives a positive rate.
    double gyro = 0.0;
    if (c_.wheelbase_mm > 0.0f) {
      gyro = (right - left) / static_cast<double>(c_.wheelbase_mm) * kRadPerSecToCentiDegPerSec;
    }
    if (gyro > 32767.0) gyro = 32767.0;
    if (gyro < -32768.0) gyro = -32768.0;
    m.gyro_z_cdps = static_cast<int16_t>(lround(gyro));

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

  // STATUS: immediately on any change, plus every status_period_ms.
  const uint16_t f = flags();
  if (!status_sent_ || f != last_status_flags_ || reached(now_ms, next_status_ms_)) {
    out.add(proto::Status{f, 0});  // battery_mv 0 = "no voltage sensing yet"
    status_sent_ = true;
    last_status_flags_ = f;
    next_status_ms_ = now_ms + c_.status_period_ms;
  }
}

}  // namespace ctl
