// controller.h - the control task's decision logic, in the SKELETON phase.
//
// What it does today:
//   * keeps the latest wheel command and enforces the drive watchdog
//   * answers SYSTEM_CMD (with the ACK status that depends on its state)
//   * produces FAKE sensor data: ticks integrated from the commanded speed, a gyro
//     rate derived from the wheel difference, and a fixed "clear" range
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
#include "message.h"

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
  float wheelbase_mm;         // for the fake gyro rate
  uint16_t fake_range_mm;     // what all three fake ultrasonics report
};

class Controller {
 public:
  Controller(const ControllerConfig& cfg, uint32_t boot_ms);

  // Apply one event. May add an ACK to `out`.
  void apply(const Event& ev, uint32_t now_ms, TxBatch& out);

  // Run one control cycle (called every ~10 ms). May add SENSOR_DATA and/or STATUS to `out`.
  void step(uint32_t now_ms, TxBatch& out);

  // True after a SoftReset was acknowledged: the glue code should reboot the chip.
  bool reboot_requested() const { return reboot_; }

  uint16_t flags() const;                       // the STATUS flags right now
  int16_t left_cmd_mmps() const { return left_cmd_; }
  int16_t right_cmd_mmps() const { return right_cmd_; }

 private:
  void apply_system(proto::SystemCommand cmd, uint32_t now_ms, TxBatch& out);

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
};

}  // namespace ctl
