// Unit tests for lib/control (dispatcher + controller). Run on the PC with: pio test -e native
#include <string.h>
#include <unity.h>

#include "controller.h"
#include "dispatcher.h"
#include "frame.h"
#include "message.h"

using namespace ctl;
using proto::AckStatus;
namespace sf = proto::status_flag;

void setUp() {}
void tearDown() {}

// ------------------------------------------------------------------ helpers

static proto::Frame make_frame(uint8_t type, const uint8_t* payload, uint8_t len) {
  proto::Frame f{};
  f.type = type;
  f.len = len;
  if (len) memcpy(f.payload, payload, len);
  return f;
}

static ControllerConfig test_config() {
  ControllerConfig c{};
  c.max_wheel_mmps = 300;
  c.watchdog_ms = 500;
  c.sensor_period_ms = 20;
  c.status_period_ms = 500;
  c.gyro_cal_ms = 2000;
  c.ticks_per_mm = 10.0f;
  c.fake_range_mm = 1500;
  c.obstacle = ObstacleConfig{400, 150, 30, 100, 0};   // no-echo hold off by default; see real_config()
  c.gyro_cal_at_boot = false;            // off by default; see imu_config()
  c.gyro_cal_min_samples = 20;
  c.gyro_cal_max_spread_cdps = 300;
  c.i2c_stale_ms = 0;                    // off by default; see imu_config()
  c.vitals_period_ms = 1000;
  c.vitals_stale_ms = 0;                 // off by default; see vitals_config()
  return c;
}

static Event drive(int16_t l, int16_t r) {
  Event e{};
  e.kind = Event::Kind::Drive;
  e.drive = proto::DriveCmd{l, r};
  return e;
}
static Event system_cmd(proto::SystemCommand c) {
  Event e{};
  e.kind = Event::Kind::System;
  e.system = proto::SystemCmd{c};
  return e;
}
static Event measure_cmd(proto::MeasureAction a, uint8_t mask) {
  Event e{};
  e.kind = Event::Kind::Measure;
  e.measure = proto::MeasureCmd{a, mask};
  return e;
}
static Event link_lost() {
  Event e{};
  e.kind = Event::Kind::LinkLost;
  return e;
}

// Drives a Controller like the control task does, and records what it sends.
struct Harness {
  Controller ctl;
  uint32_t now;
  int sensor_count = 0, status_count = 0, ack_count = 0, vitals_count = 0;
  proto::Vitals last_vitals{};
  proto::SensorData last_sensor{};
  proto::Status last_status{};
  proto::Ack last_ack{};

  explicit Harness(uint32_t boot, const ControllerConfig& c = test_config()) : ctl(c, boot), now(boot) {}

  void consume(const TxBatch& b) {
    for (size_t i = 0; i < b.count; ++i) {
      const TxFrame& f = b.frames[i];
      const uint8_t type = f.bytes[1], len = f.bytes[2];
      const uint8_t* payload = f.bytes + 3;
      if (type == static_cast<uint8_t>(proto::MsgType::SensorData)) {
        TEST_ASSERT_TRUE(proto::decode(payload, len, last_sensor) == AckStatus::Ok);
        ++sensor_count;
      } else if (type == static_cast<uint8_t>(proto::MsgType::Status)) {
        TEST_ASSERT_TRUE(proto::decode(payload, len, last_status) == AckStatus::Ok);
        ++status_count;
      } else if (type == static_cast<uint8_t>(proto::MsgType::Vitals)) {
        TEST_ASSERT_TRUE(proto::decode(payload, len, last_vitals) == AckStatus::Ok);
        ++vitals_count;
      } else if (type == static_cast<uint8_t>(proto::MsgType::Ack)) {
        TEST_ASSERT_TRUE(proto::decode(payload, len, last_ack) == AckStatus::Ok);
        ++ack_count;
      } else {
        TEST_FAIL_MESSAGE("controller produced an unexpected frame type");
      }
      // Every frame the controller makes must be a valid wire frame.
      proto::Parser p;
      bool got = false;
      for (size_t k = 0; k < f.len; ++k) got = p.feed(f.bytes[k], 0) || got;
      TEST_ASSERT_TRUE(got);
    }
  }

  void send(const Event& e) {
    TxBatch b;
    ctl.apply(e, now, b);
    consume(b);
  }
  void step() {
    TxBatch b;
    ctl.step(now, b);
    consume(b);
  }
  // Steps every 10 ms for `ms` milliseconds. If heartbeat, resends a drive command every 50 ms.
  void run(uint32_t ms, bool heartbeat = false, int16_t l = 0, int16_t r = 0) {
    for (uint32_t t = 0; t < ms; t += 10) {
      if (heartbeat && t % 50 == 0) send(drive(l, r));
      step();
      now += 10;
    }
  }
  // Vitals readings as the sensors task would hand them over (every 200 ms).
  VitalsReadings vit{false, false, 0, false, 0, true};
  void run_vitals(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 10) {
      if (t % 200 == 0) ctl.set_vitals(vit, now);
      step();
      now += 10;
    }
  }
  // I2C readings as the sensors task would hand them over (one new gyro sample every 10 ms).
  I2cReadings i2c{0, 0, true, 0};
  // Steps every 10 ms for `ms`: each step publishes a new raw gyro sample, alternating between
  // `raw_a` and `raw_b` (the same value twice = a steady rate), and re-sends the heartbeat every 50 ms.
  void run_i2c(uint32_t ms, int16_t raw_a, int16_t raw_b, bool heartbeat = true, int16_t l = 0, int16_t r = 0) {
    for (uint32_t t = 0; t < ms; t += 10) {
      i2c.gyro_raw_cdps = ((t / 10) % 2 == 0) ? raw_a : raw_b;
      ++i2c.gyro_seq;
      ctl.set_i2c(i2c, now);
      if (heartbeat && t % 50 == 0) send(drive(l, r));
      step();
      now += 10;
    }
  }
  // Like run(), and the sensors task also hands over `ranges` every 50 ms (the real one does it every ~15 ms).
  void run_with_ranges(uint32_t ms, const Ranges& ranges, bool heartbeat = false, int16_t l = 0, int16_t r = 0) {
    for (uint32_t t = 0; t < ms; t += 10) {
      if (t % 50 == 0) ctl.set_ranges(ranges, now);
      if (heartbeat && t % 50 == 0) send(drive(l, r));
      step();
      now += 10;
    }
  }
};

// Gyro tests: stale-I2C check on (0.5 s), calibration at boot as chosen.
static ControllerConfig imu_config(bool cal_at_boot) {
  ControllerConfig c = test_config();
  c.gyro_cal_at_boot = cal_at_boot;
  c.i2c_stale_ms = 500;
  return c;
}

// Vitals tests: a silent sensors task is a fault after 1 s.
static ControllerConfig vitals_config() {
  ControllerConfig c = test_config();
  c.vitals_stale_ms = 1000;
  return c;
}

namespace vf = proto::vitals_flag;
namespace sm = proto::sensor_mask;

// The real timing: no-echo hold 3 s, silent sensors 2 s.
static ControllerConfig real_config() {
  ControllerConfig c = test_config();
  c.obstacle.no_echo_release_ms = 3000;
  c.range_stale_ms = 2000;
  return c;
}

// --------------------------------------------------------------- dispatcher

void test_dispatch_valid_drive_gives_event_and_no_ack() {
  const uint8_t payload[] = {0x00, 0xC8, 0xFF, 0x38};  // 200, -200
  Dispatch d = dispatch(make_frame(0x01, payload, 4));
  TEST_ASSERT_TRUE(d.event.kind == Event::Kind::Drive);
  TEST_ASSERT_EQUAL_INT16(200, d.event.drive.left_mmps);
  TEST_ASSERT_EQUAL_INT16(-200, d.event.drive.right_mmps);
  TEST_ASSERT_FALSE(d.reply);  // DRIVE_CMD is never ACKed
}

void test_dispatch_malformed_drive_is_dropped_silently() {
  const uint8_t payload[] = {0x00, 0xC8, 0x00};  // 3 bytes instead of 4
  Dispatch d = dispatch(make_frame(0x01, payload, 3));
  TEST_ASSERT_TRUE(d.event.kind == Event::Kind::None);
  TEST_ASSERT_FALSE(d.reply);
}

void test_dispatch_valid_system_cmd_gives_event() {
  const uint8_t payload[] = {0x02};
  Dispatch d = dispatch(make_frame(0x04, payload, 1));
  TEST_ASSERT_TRUE(d.event.kind == Event::Kind::System);
  TEST_ASSERT_TRUE(d.event.system.command == proto::SystemCommand::ClearFault);
  TEST_ASSERT_FALSE(d.reply);  // the controller makes this ACK, it knows the state
}

void test_dispatch_bad_system_cmd_gets_bad_payload_ack() {
  const uint8_t payload[] = {0x09};
  Dispatch d = dispatch(make_frame(0x04, payload, 1));
  TEST_ASSERT_TRUE(d.event.kind == Event::Kind::None);
  TEST_ASSERT_TRUE(d.reply);
  TEST_ASSERT_EQUAL_UINT8(0x04, d.ack.acked_type);
  TEST_ASSERT_TRUE(d.ack.status == AckStatus::BadPayload);

  d = dispatch(make_frame(0x04, nullptr, 0));  // empty payload
  TEST_ASSERT_TRUE(d.reply && d.ack.status == AckStatus::BadPayload);
}

void test_dispatch_valid_measure_cmd_gives_event() {
  const uint8_t payload[] = {0x01, 0x03};   // start, heart rate + IR temperature
  Dispatch d = dispatch(make_frame(0x03, payload, 2));
  TEST_ASSERT_FALSE(d.reply);                 // the ACK comes from the controller
  TEST_ASSERT_TRUE(d.event.kind == Event::Kind::Measure);
  TEST_ASSERT_TRUE(d.event.measure.action == proto::MeasureAction::Start);
  TEST_ASSERT_EQUAL_UINT8(0x03, d.event.measure.sensor_mask);
}

void test_dispatch_bad_measure_cmd_gets_bad_payload_ack() {
  const uint8_t bad_action[] = {0x02, 0x01};
  Dispatch d = dispatch(make_frame(0x03, bad_action, 2));
  TEST_ASSERT_TRUE(d.event.kind == Event::Kind::None);
  TEST_ASSERT_TRUE(d.reply);
  TEST_ASSERT_EQUAL_UINT8(0x03, d.ack.acked_type);
  TEST_ASSERT_TRUE(d.ack.status == AckStatus::BadPayload);

  const uint8_t bad_mask[] = {0x01, 0x08};
  d = dispatch(make_frame(0x03, bad_mask, 2));
  TEST_ASSERT_TRUE(d.reply && d.ack.status == AckStatus::BadPayload);

  const uint8_t short_payload[] = {0x01};
  d = dispatch(make_frame(0x03, short_payload, 1));
  TEST_ASSERT_TRUE(d.reply && d.ack.status == AckStatus::BadPayload);
}

void test_dispatch_unknown_and_unimplemented_types_get_unknown_type_ack() {
  const uint8_t payload[] = {0x00, 0x00, 0x00};
  const uint8_t types[] = {0x00, 0x02, 0x05, 0x7F, 0x81, 0x82, 0xFF};  // 0x02: drawer, slice 2b
  for (uint8_t t : types) {
    Dispatch d = dispatch(make_frame(t, payload, 3));
    TEST_ASSERT_TRUE_MESSAGE(d.reply, "must reply");
    TEST_ASSERT_TRUE(d.event.kind == Event::Kind::None);
    TEST_ASSERT_EQUAL_UINT8(t, d.ack.acked_type);
    TEST_ASSERT_TRUE(d.ack.status == AckStatus::UnknownType);
  }
}

// --------------------------------------------------------------- controller

void test_first_step_announces_itself() {
  Harness h(5000);
  h.step();
  TEST_ASSERT_EQUAL_INT(1, h.sensor_count);
  TEST_ASSERT_EQUAL_INT(1, h.status_count);
  TEST_ASSERT_EQUAL_UINT32(5000, h.last_sensor.t_ms);
}

void test_sensor_data_is_50_hz() {
  Harness h(1000);
  h.run(1000);
  TEST_ASSERT_EQUAL_INT(50, h.sensor_count);
}

void test_sensor_cadence_survives_millisecond_wrap() {
  Harness h(0xFFFFFF00u);  // the 32-bit counter wraps 256 ms into the run
  h.run(1000, true, 100, 100);
  TEST_ASSERT_EQUAL_INT(50, h.sensor_count);
  TEST_ASSERT_EQUAL_INT(0, h.last_status.flags & sf::kWatchdog);  // heartbeat kept the watchdog quiet
}

void test_late_step_does_not_burst() {
  Harness h(0);
  h.step();                 // t = 0
  h.now = 300;              // the task stalled for 300 ms
  const int before = h.sensor_count;
  h.step();
  TEST_ASSERT_EQUAL_INT(before + 1, h.sensor_count);  // one frame, not fifteen
  h.now = 310;
  h.step();
  TEST_ASSERT_EQUAL_INT(before + 1, h.sensor_count);  // and the schedule restarted from now
  h.now = 320;
  h.step();
  TEST_ASSERT_EQUAL_INT(before + 2, h.sensor_count);
}

void test_ticks_follow_commanded_speed() {
  Harness h(0);
  h.run(1000, true, 200, 200);
  // 200 mm/s * 10 ticks/mm = 2000 ticks/s, sampled at the last frame's own timestamp.
  TEST_ASSERT_INT32_WITHIN(2, 2 * static_cast<int32_t>(h.last_sensor.t_ms), h.last_sensor.left_ticks);
  TEST_ASSERT_INT32_WITHIN(2, 2 * static_cast<int32_t>(h.last_sensor.t_ms), h.last_sensor.right_ticks);
  TEST_ASSERT_TRUE(h.last_sensor.left_ticks > 1800);
}

void test_reverse_gives_negative_ticks_and_speed_is_clamped() {
  Harness h(0);
  h.run(1000, true, -1000, 1000);  // far above the 300 mm/s cap
  TEST_ASSERT_INT32_WITHIN(3, -3 * static_cast<int32_t>(h.last_sensor.t_ms), h.last_sensor.left_ticks);
  TEST_ASSERT_INT32_WITHIN(3, 3 * static_cast<int32_t>(h.last_sensor.t_ms), h.last_sensor.right_ticks);
  TEST_ASSERT_EQUAL_INT16(-300, h.ctl.left_cmd_mmps());
  TEST_ASSERT_EQUAL_INT16(300, h.ctl.right_cmd_mmps());
}

void test_watchdog_stops_motors_after_500_ms_and_reports_immediately() {
  Harness h(0);
  h.run(100);                       // t = 0..90, no commands yet
  h.send(drive(200, 200));          // t = 100
  h.run(500);                       // steps at 100..590, leaving now = 600
  TEST_ASSERT_EQUAL_INT(0, h.ctl.flags() & sf::kWatchdog);
  const int32_t moving = h.last_sensor.left_ticks;
  TEST_ASSERT_TRUE(moving > 0);
  const int statuses_before = h.status_count;

  h.step();                         // t = 600: exactly 500 ms since the command
  TEST_ASSERT_TRUE(h.ctl.flags() & sf::kWatchdog);
  TEST_ASSERT_EQUAL_INT(statuses_before + 1, h.status_count);  // sent on change, not at the next 2 Hz tick
  TEST_ASSERT_TRUE(h.last_status.flags & sf::kWatchdog);

  h.now += 10;
  h.run(200);                       // stopped: ticks no longer grow
  const int32_t frozen = h.last_sensor.left_ticks;
  h.run(200);
  TEST_ASSERT_EQUAL_INT32(frozen, h.last_sensor.left_ticks);
}

void test_watchdog_not_tripped_just_before_500_ms() {
  Harness h(0);
  h.send(drive(100, 100));          // t = 0
  h.now = 499;
  h.step();
  TEST_ASSERT_EQUAL_INT(0, h.ctl.flags() & sf::kWatchdog);
  h.now = 500;
  h.step();
  TEST_ASSERT_TRUE(h.ctl.flags() & sf::kWatchdog);
}

void test_next_valid_drive_clears_watchdog_and_motion_resumes() {
  Harness h(0);
  h.send(drive(200, 200));
  h.run(700);                       // watchdog trips at 500
  TEST_ASSERT_TRUE(h.ctl.flags() & sf::kWatchdog);
  const int32_t stopped = h.last_sensor.left_ticks;

  h.send(drive(200, 200));          // t = 700
  h.step();
  TEST_ASSERT_EQUAL_INT(0, h.ctl.flags() & sf::kWatchdog);
  TEST_ASSERT_EQUAL_INT(0, h.last_status.flags & sf::kWatchdog);  // STATUS reflects the clear
  h.now += 10;
  h.run(100, true, 200, 200);
  TEST_ASSERT_TRUE(h.last_sensor.left_ticks > stopped);
}

void test_watchdog_runs_from_boot_when_no_command_ever_arrives() {
  Harness h(1000);
  h.run(500);                       // steps at 1000..1490, leaving now = 1500
  TEST_ASSERT_EQUAL_INT(0, h.ctl.flags() & sf::kWatchdog);
  h.step();                         // 1500: exactly 500 ms after boot
  TEST_ASSERT_TRUE(h.ctl.flags() & sf::kWatchdog);
}

void test_link_lost_stops_motors_at_once() {
  Harness h(0);
  h.run(200, true, 200, 200);
  TEST_ASSERT_EQUAL_INT(0, h.ctl.flags() & sf::kWatchdog);
  h.send(link_lost());              // well inside the 500 ms window
  h.step();
  TEST_ASSERT_TRUE(h.ctl.flags() & sf::kWatchdog);
  TEST_ASSERT_EQUAL_INT16(0, h.ctl.left_cmd_mmps());
  const int32_t frozen = h.last_sensor.left_ticks;
  h.now += 10;
  h.run(100);
  TEST_ASSERT_EQUAL_INT32(frozen, h.last_sensor.left_ticks);
}

void test_fake_ranges_report_the_configured_distance() {
  Harness h(0);
  h.step();
  TEST_ASSERT_EQUAL_UINT16(1500, h.last_sensor.range_front_mm);
  TEST_ASSERT_EQUAL_UINT16(1500, h.last_sensor.range_left_mm);
  TEST_ASSERT_EQUAL_UINT16(1500, h.last_sensor.range_right_mm);
}

void test_status_repeats_at_2_hz_when_nothing_changes() {
  Harness h(0);
  h.run(2000, true, 100, 100);      // heartbeat: no flag ever changes
  TEST_ASSERT_EQUAL_INT(4, h.status_count);  // t = 0, 500, 1000, 1500
  TEST_ASSERT_EQUAL_UINT16(0, h.last_status.battery_mv);
}

void test_gyro_recalibration_flow() {
  Harness h(0);
  h.send(system_cmd(proto::SystemCommand::RecalibrateGyro));
  TEST_ASSERT_EQUAL_INT(1, h.ack_count);
  TEST_ASSERT_EQUAL_UINT8(0x04, h.last_ack.acked_type);
  TEST_ASSERT_TRUE(h.last_ack.status == AckStatus::Ok);

  h.run(100, true, 0, 0);
  TEST_ASSERT_TRUE(h.last_status.flags & sf::kGyroCal);     // STATUS shows GYRO_CAL while running

  h.send(system_cmd(proto::SystemCommand::RecalibrateGyro));  // asked again while running
  TEST_ASSERT_TRUE(h.last_ack.status == AckStatus::Busy);

  h.run(2000, true, 0, 0);                                    // well past the 2 s
  TEST_ASSERT_EQUAL_INT(0, h.last_status.flags & sf::kGyroCal);

  h.send(system_cmd(proto::SystemCommand::RecalibrateGyro));
  TEST_ASSERT_TRUE(h.last_ack.status == AckStatus::Ok);       // free again
}

void test_clear_fault_and_soft_reset() {
  Harness h(0);
  h.send(system_cmd(proto::SystemCommand::ClearFault));
  TEST_ASSERT_TRUE(h.last_ack.status == AckStatus::Ok);
  TEST_ASSERT_FALSE(h.ctl.reboot_requested());

  h.send(system_cmd(proto::SystemCommand::SoftReset));
  TEST_ASSERT_TRUE(h.last_ack.status == AckStatus::Ok);       // ACK first...
  TEST_ASSERT_TRUE(h.ctl.reboot_requested());                 // ...then the glue reboots
}

void test_events_with_kind_none_do_nothing() {
  Harness h(0);
  Event e{};
  e.kind = Event::Kind::None;
  h.send(e);
  TEST_ASSERT_EQUAL_INT(0, h.ack_count);
}

// ----------------------------------------------------------- obstacle rule

static Ranges front_at(uint16_t mm) { return Ranges{mm, 1500, 1500}; }

void test_real_ranges_replace_the_initial_ones() {
  Harness h(0);
  h.ctl.set_ranges(Ranges{300, 700, kRangeInvalid}, h.now);
  h.step();
  TEST_ASSERT_EQUAL_UINT16(300, h.last_sensor.range_front_mm);
  TEST_ASSERT_EQUAL_UINT16(700, h.last_sensor.range_left_mm);
  TEST_ASSERT_EQUAL_UINT16(kRangeInvalid, h.last_sensor.range_right_mm);
}

void test_slow_zone_limits_forward_speed_and_sets_the_flag() {
  Harness h(0);
  h.ctl.set_ranges(front_at(300), h.now);
  h.run(1000, true, 200, 200);
  TEST_ASSERT_BITS_HIGH(sf::kObstSlow, h.last_status.flags);
  TEST_ASSERT_BITS_LOW(sf::kObstStop, h.last_status.flags);
  TEST_ASSERT_EQUAL_INT16(100, h.ctl.left_out_mmps());
  TEST_ASSERT_EQUAL_INT16(100, h.ctl.right_out_mmps());
  TEST_ASSERT_EQUAL_INT16(200, h.ctl.left_cmd_mmps());                 // what was asked is untouched
  TEST_ASSERT_INT_WITHIN(20, 1000, h.last_sensor.left_ticks);          // 100 mm/s x 10 ticks/mm x 1 s, not 2000
}

void test_stop_zone_blocks_forward_and_sets_the_flag_at_once() {
  Harness h(0);
  h.step();
  const int before = h.status_count;
  h.ctl.set_ranges(front_at(100), h.now);
  h.now += 10;
  h.step();
  TEST_ASSERT_EQUAL_INT(before + 1, h.status_count);                   // STATUS goes out on the change
  TEST_ASSERT_BITS_HIGH(sf::kObstStop, h.last_status.flags);

  h.run(500, true, 200, 200);
  TEST_ASSERT_EQUAL_INT16(0, h.ctl.left_out_mmps());
  TEST_ASSERT_EQUAL_INT16(0, h.ctl.right_out_mmps());
  TEST_ASSERT_EQUAL_INT32(0, h.last_sensor.left_ticks);
  TEST_ASSERT_EQUAL_INT32(0, h.last_sensor.right_ticks);
}

void test_stop_zone_still_allows_reverse_and_turning_on_the_spot() {
  Harness h(0);
  h.ctl.set_ranges(front_at(100), h.now);
  h.run(500, true, -200, -200);                                        // reverse
  TEST_ASSERT_TRUE(h.last_sensor.left_ticks < -900);
  Harness t(0);
  t.ctl.set_ranges(front_at(100), t.now);
  t.run(500, true, -100, 100);                                         // spin on the spot
  TEST_ASSERT_EQUAL_INT16(-100, t.ctl.left_out_mmps());
  TEST_ASSERT_EQUAL_INT16(100, t.ctl.right_out_mmps());
}

void test_a_stop_survives_a_no_echo_dropout_and_is_released_after_3_seconds() {
  Harness h(0, real_config());
  h.run_with_ranges(200, front_at(100), true, 200, 200);
  TEST_ASSERT_BITS_HIGH(sf::kObstStop, h.last_status.flags);

  const Ranges none{kRangeInvalid, 1500, 1500};
  h.run_with_ranges(2900, none, true, 200, 200);                       // 2.9 s of no echo: still held
  TEST_ASSERT_BITS_HIGH(sf::kObstStop, h.last_status.flags);
  TEST_ASSERT_EQUAL_INT16(0, h.ctl.left_out_mmps());
  TEST_ASSERT_BITS_LOW(sf::kRangeFault, h.last_status.flags);          // the sensors are alive, just hearing nothing

  h.run_with_ranges(200, none, true, 200, 200);                        // past 3 s: released
  TEST_ASSERT_BITS_LOW(sf::kObstStop | sf::kObstSlow, h.last_status.flags);
  TEST_ASSERT_EQUAL_INT16(200, h.ctl.left_out_mmps());
  TEST_ASSERT_EQUAL_INT16(200, h.ctl.right_out_mmps());
}

void test_a_real_reading_in_the_middle_restarts_the_no_echo_wait() {
  Harness h(0, real_config());
  h.run_with_ranges(200, front_at(100), true, 200, 200);
  const Ranges none{kRangeInvalid, 1500, 1500};
  h.run_with_ranges(2000, none, true, 200, 200);
  h.run_with_ranges(50, front_at(100), true, 200, 200);                // the wall is seen again
  h.run_with_ranges(2900, none, true, 200, 200);                       // a fresh 2.9 s of no echo
  TEST_ASSERT_BITS_HIGH(sf::kObstStop, h.last_status.flags);
  h.run_with_ranges(200, none, true, 200, 200);
  TEST_ASSERT_BITS_LOW(sf::kObstStop, h.last_status.flags);
}

void test_no_echo_while_clear_changes_nothing() {
  Harness h(0, real_config());
  h.run_with_ranges(500, Ranges{kRangeInvalid, kRangeInvalid, kRangeInvalid}, true, 200, 200);
  TEST_ASSERT_BITS_LOW(sf::kObstStop | sf::kObstSlow | sf::kRangeFault, h.last_status.flags);
  TEST_ASSERT_EQUAL_INT16(200, h.ctl.left_out_mmps());
}

// ------------------------------------------------- silent sensors task

void test_silent_sensors_keep_the_last_reading_for_2_seconds() {
  Harness h(0, real_config());
  h.run_with_ranges(100, front_at(1500), true, 200, 200);              // one last set of ranges at t = 0
  h.run(1800, true, 200, 200);                                         // then silence, up to 1.9 s
  TEST_ASSERT_BITS_LOW(sf::kRangeFault, h.last_status.flags);
  TEST_ASSERT_EQUAL_INT16(200, h.ctl.left_out_mmps());                 // still driving on the last reading
  TEST_ASSERT_EQUAL_UINT16(1500, h.last_sensor.range_front_mm);
  TEST_ASSERT_FALSE(h.ctl.range_fault());
}

void test_silent_sensors_for_2_seconds_block_forward_and_flag_the_fault() {
  Harness h(0, real_config());
  h.run_with_ranges(100, front_at(1500), true, 200, 200);
  const int before = h.status_count;
  h.run(2000, true, 200, 200);                                         // silence reaches 2 s
  TEST_ASSERT_TRUE(h.ctl.range_fault());
  TEST_ASSERT_BITS_HIGH(sf::kRangeFault, h.last_status.flags);
  TEST_ASSERT_TRUE(h.status_count > before);
  TEST_ASSERT_EQUAL_INT16(0, h.ctl.left_out_mmps());                   // forward blocked
  TEST_ASSERT_EQUAL_INT16(0, h.ctl.right_out_mmps());
  TEST_ASSERT_EQUAL_UINT16(kRangeInvalid, h.last_sensor.range_front_mm);   // old distances are not passed on as current
  TEST_ASSERT_EQUAL_UINT16(kRangeInvalid, h.last_sensor.range_left_mm);
}

void test_silent_sensors_still_allow_reverse_and_turning() {
  Harness h(0, real_config());
  h.run(2100, true, -200, -200);
  TEST_ASSERT_TRUE(h.ctl.range_fault());
  TEST_ASSERT_EQUAL_INT16(-200, h.ctl.left_out_mmps());
  Harness t(0, real_config());
  t.run(2100, true, -100, 100);
  TEST_ASSERT_EQUAL_INT16(-100, t.ctl.left_out_mmps());
  TEST_ASSERT_EQUAL_INT16(100, t.ctl.right_out_mmps());
}

void test_sensors_that_never_start_fault_2_seconds_after_boot() {
  Harness h(0, real_config());
  h.run(1900, true, 200, 200);
  TEST_ASSERT_FALSE(h.ctl.range_fault());
  h.run(200, true, 200, 200);
  TEST_ASSERT_TRUE(h.ctl.range_fault());
}

void test_the_fault_clears_when_ranges_come_back() {
  Harness h(0, real_config());
  h.run(2100, true, 200, 200);
  TEST_ASSERT_TRUE(h.ctl.range_fault());
  h.run_with_ranges(100, front_at(1500), true, 200, 200);
  TEST_ASSERT_FALSE(h.ctl.range_fault());
  TEST_ASSERT_BITS_LOW(sf::kRangeFault, h.last_status.flags);
  TEST_ASSERT_EQUAL_INT16(200, h.ctl.left_out_mmps());
  TEST_ASSERT_EQUAL_UINT16(1500, h.last_sensor.range_front_mm);
}

void test_no_echo_wait_restarts_after_a_sensor_fault() {
  Harness h(0, real_config());
  h.run_with_ranges(200, front_at(100), true, 200, 200);               // Stop
  h.run(2100, true, 200, 200);                                         // sensors go silent: fault, Stop frozen
  TEST_ASSERT_TRUE(h.ctl.range_fault());
  const Ranges none{kRangeInvalid, 1500, 1500};
  h.run_with_ranges(100, none, true, 200, 200);                        // they come back, hearing nothing
  TEST_ASSERT_FALSE(h.ctl.range_fault());
  TEST_ASSERT_BITS_HIGH(sf::kObstStop, h.last_status.flags);           // the 3 s wait starts now, not earlier
  h.run_with_ranges(3000, none, true, 200, 200);
  TEST_ASSERT_BITS_LOW(sf::kObstStop, h.last_status.flags);
}

void test_side_ranges_do_not_limit_the_robot_yet() {
  Harness h(0);
  h.ctl.set_ranges(Ranges{1500, 50, 50}, h.now);
  h.run(200, true, 200, 200);
  TEST_ASSERT_BITS_LOW(sf::kObstStop | sf::kObstSlow, h.last_status.flags);
  TEST_ASSERT_EQUAL_INT16(200, h.ctl.left_out_mmps());
}

void test_watchdog_still_stops_motors_in_the_clear() {
  Harness h(0);
  h.ctl.set_ranges(front_at(1500), h.now);
  h.run(100, true, 200, 200);
  h.run(700, false);                                                   // heartbeat stops
  TEST_ASSERT_EQUAL_INT16(0, h.ctl.left_out_mmps());
  TEST_ASSERT_BITS_HIGH(sf::kWatchdog, h.last_status.flags);
}

// ------------------------------------------------- gyro, IMU fault, battery

void test_gyro_rate_passes_through_when_there_is_no_bias() {
  Harness h(0, imu_config(false));
  h.run_i2c(100, 1234, 1234);
  TEST_ASSERT_EQUAL_INT16(1234, h.last_sensor.gyro_z_cdps);
  TEST_ASSERT_EQUAL_INT32(0, h.ctl.gyro_bias_cdps());
}

void test_gyro_calibration_runs_at_boot_when_switched_on() {
  Harness h(0, imu_config(true));
  h.step();
  TEST_ASSERT_BITS_HIGH(sf::kGyroCal, h.last_status.flags);            // GYRO_CAL from the first STATUS on
  h.run_i2c(1000, 30, 30);
  TEST_ASSERT_BITS_HIGH(sf::kGyroCal, h.ctl.flags());
  h.run_i2c(1100, 30, 30);                                             // past 2 s
  TEST_ASSERT_BITS_LOW(sf::kGyroCal, h.ctl.flags());
  TEST_ASSERT_EQUAL_INT32(30, h.ctl.gyro_bias_cdps());
}

void test_no_calibration_at_boot_when_switched_off() {
  Harness h(0, imu_config(false));
  h.run_i2c(100, 30, 30);
  TEST_ASSERT_BITS_LOW(sf::kGyroCal, h.ctl.flags());
}

void test_gyro_output_has_the_bias_taken_off() {
  Harness h(0, imu_config(true));
  h.run_i2c(2100, 30, 30);                                             // bias 30
  h.run_i2c(100, 130, 130);
  TEST_ASSERT_EQUAL_INT16(100, h.last_sensor.gyro_z_cdps);
  h.run_i2c(100, 30, 30);
  TEST_ASSERT_EQUAL_INT16(0, h.last_sensor.gyro_z_cdps);
  h.run_i2c(100, -70, -70);
  TEST_ASSERT_EQUAL_INT16(-100, h.last_sensor.gyro_z_cdps);
}

void test_bias_is_the_average_of_a_noisy_window() {
  Harness h(0, imu_config(true));
  h.run_i2c(2100, 20, 40);
  TEST_ASSERT_EQUAL_INT32(30, h.ctl.gyro_bias_cdps());
}

void test_negative_bias_is_rounded_and_removed() {
  Harness h(0, imu_config(true));
  h.run_i2c(2100, -45, -45);
  TEST_ASSERT_EQUAL_INT32(-45, h.ctl.gyro_bias_cdps());
  h.run_i2c(100, 0, 0);
  TEST_ASSERT_EQUAL_INT16(45, h.last_sensor.gyro_z_cdps);
}

void test_a_moving_robot_makes_the_calibration_start_over() {
  Harness h(0, imu_config(true));
  h.run_i2c(2000, -500, 500);                                          // shaking for the whole first window
  h.run_i2c(1000, 30, 30);                                             // quiet from the restart on
  TEST_ASSERT_BITS_HIGH(sf::kGyroCal, h.ctl.flags());                  // still calibrating: no bias accepted
  TEST_ASSERT_EQUAL_INT32(0, h.ctl.gyro_bias_cdps());
  h.run_i2c(1100, 30, 30);                                             // a full quiet window now
  TEST_ASSERT_BITS_LOW(sf::kGyroCal, h.ctl.flags());
  TEST_ASSERT_EQUAL_INT32(30, h.ctl.gyro_bias_cdps());
}

void test_a_missing_gyro_ends_the_calibration_without_a_bias() {
  Harness h(0, imu_config(true));
  h.run(2100, true, 0, 0);                                             // no I2C readings at all
  TEST_ASSERT_BITS_LOW(sf::kGyroCal, h.ctl.flags());
  TEST_ASSERT_EQUAL_INT32(0, h.ctl.gyro_bias_cdps());
  TEST_ASSERT_BITS_HIGH(sf::kImuFault, h.ctl.flags());
}

void test_samples_from_a_faulty_gyro_do_not_count_for_the_bias() {
  Harness h(0, imu_config(true));
  h.i2c.gyro_ok = false;
  h.run_i2c(2100, 999, 999);
  TEST_ASSERT_EQUAL_INT32(0, h.ctl.gyro_bias_cdps());
  TEST_ASSERT_BITS_LOW(sf::kGyroCal, h.ctl.flags());
}

void test_recalibrate_command_measures_a_new_bias() {
  Harness h(0, imu_config(false));
  h.run_i2c(100, 50, 50);
  h.send(system_cmd(proto::SystemCommand::RecalibrateGyro));
  TEST_ASSERT_TRUE(h.last_ack.status == AckStatus::Ok);
  h.run_i2c(100, 70, 70);
  TEST_ASSERT_BITS_HIGH(sf::kGyroCal, h.ctl.flags());
  h.run_i2c(2000, 70, 70);
  TEST_ASSERT_BITS_LOW(sf::kGyroCal, h.ctl.flags());
  TEST_ASSERT_EQUAL_INT32(70, h.ctl.gyro_bias_cdps());
  TEST_ASSERT_EQUAL_INT16(0, h.last_sensor.gyro_z_cdps);
}

void test_gyro_not_answering_sets_imu_fault_and_zero_rate() {
  Harness h(0, imu_config(false));
  h.run_i2c(100, 500, 500);
  TEST_ASSERT_BITS_LOW(sf::kImuFault, h.last_status.flags);
  const int before = h.status_count;
  h.i2c.gyro_ok = false;
  h.run_i2c(30, 500, 500);
  TEST_ASSERT_TRUE(h.ctl.imu_fault());
  TEST_ASSERT_BITS_HIGH(sf::kImuFault, h.last_status.flags);
  TEST_ASSERT_TRUE(h.status_count > before);                           // STATUS goes out at once
  TEST_ASSERT_EQUAL_INT16(0, h.last_sensor.gyro_z_cdps);
  h.i2c.gyro_ok = true;
  h.run_i2c(30, 500, 500);
  TEST_ASSERT_FALSE(h.ctl.imu_fault());
  TEST_ASSERT_EQUAL_INT16(500, h.last_sensor.gyro_z_cdps);
}

void test_no_i2c_readings_for_500_ms_is_an_imu_fault() {
  Harness h(0, imu_config(false));
  h.run_i2c(100, 100, 100);
  h.run(490, true, 0, 0);                                              // last reading at 90 ms; silent until 580 ms = 490 ms
  TEST_ASSERT_FALSE(h.ctl.imu_fault());
  h.run(20, true, 0, 0);                                               // 590 ms = 500 ms of silence
  TEST_ASSERT_TRUE(h.ctl.imu_fault());
  TEST_ASSERT_EQUAL_INT16(0, h.last_sensor.gyro_z_cdps);
  h.run_i2c(30, 100, 100);
  TEST_ASSERT_FALSE(h.ctl.imu_fault());
}

void test_imu_fault_does_not_stop_the_robot() {
  Harness h(0, imu_config(false));
  h.i2c.gyro_ok = false;
  h.run_i2c(100, 0, 0, true, 200, 200);
  TEST_ASSERT_TRUE(h.ctl.imu_fault());
  TEST_ASSERT_EQUAL_INT16(200, h.ctl.left_out_mmps());                 // the Pi falls back to the wheels for heading
}

void test_battery_voltage_goes_into_status() {
  Harness h(0, imu_config(false));
  h.i2c.battery_mv = 12340;
  h.run_i2c(600, 0, 0);                                                // a STATUS repeat happens within 500 ms
  TEST_ASSERT_EQUAL_UINT16(12340, h.last_status.battery_mv);
  h.i2c.battery_mv = 11900;
  h.run_i2c(600, 0, 0);
  TEST_ASSERT_EQUAL_UINT16(11900, h.last_status.battery_mv);
}

void test_battery_is_zero_when_there_is_no_reading_or_the_readings_stop() {
  Harness h(0, imu_config(false));
  h.run(600, true, 0, 0);
  TEST_ASSERT_EQUAL_UINT16(0, h.last_status.battery_mv);               // nothing received yet
  h.i2c.battery_mv = 12340;
  h.run_i2c(100, 0, 0);
  h.run(700, true, 0, 0);                                              // the I2C readings stop
  TEST_ASSERT_EQUAL_UINT16(0, h.last_status.battery_mv);
}

// ----------------------------------------------------------------- vitals

void test_measure_start_is_acked_and_vitals_start_at_once() {
  Harness h(0, vitals_config());
  h.send(measure_cmd(proto::MeasureAction::Start, sm::kHeartRate | sm::kIrTemp));
  TEST_ASSERT_EQUAL_UINT8(0x03, h.last_ack.acked_type);
  TEST_ASSERT_TRUE(h.last_ack.status == AckStatus::Ok);
  TEST_ASSERT_TRUE(h.ctl.measuring());
  h.step();
  TEST_ASSERT_EQUAL_INT(1, h.vitals_count);                            // the first VITALS needs no waiting
}

void test_vitals_come_once_a_second_while_measuring() {
  Harness h(0, vitals_config());
  h.send(measure_cmd(proto::MeasureAction::Start, sm::kHeartRate));
  h.run_vitals(3100);                                                  // t = 0, 1000, 2000, 3000
  TEST_ASSERT_EQUAL_INT(4, h.vitals_count);
}

void test_no_vitals_when_not_measuring() {
  Harness h(0, vitals_config());
  h.vit = VitalsReadings{true, true, 72, true, 3640, true};
  h.run_vitals(3100);
  TEST_ASSERT_EQUAL_INT(0, h.vitals_count);
  TEST_ASSERT_FALSE(h.ctl.measuring());
}

void test_measure_stop_is_acked_and_ends_the_vitals() {
  Harness h(0, vitals_config());
  h.send(measure_cmd(proto::MeasureAction::Start, sm::kHeartRate));
  h.run_vitals(1100);
  const int before = h.vitals_count;
  h.send(measure_cmd(proto::MeasureAction::Stop, 0));
  TEST_ASSERT_TRUE(h.last_ack.status == AckStatus::Ok);
  TEST_ASSERT_FALSE(h.ctl.measuring());
  h.run_vitals(3000);
  TEST_ASSERT_EQUAL_INT(before, h.vitals_count);
}

void test_stop_without_a_measurement_is_fine() {
  Harness h(0, vitals_config());
  h.send(measure_cmd(proto::MeasureAction::Stop, 0));
  TEST_ASSERT_TRUE(h.last_ack.status == AckStatus::Ok);
}

void test_start_with_an_empty_mask_is_refused_as_bad_payload() {
  Harness h(0, vitals_config());
  h.send(measure_cmd(proto::MeasureAction::Start, 0));
  TEST_ASSERT_EQUAL_UINT8(0x03, h.last_ack.acked_type);
  TEST_ASSERT_TRUE(h.last_ack.status == AckStatus::BadPayload);
  TEST_ASSERT_FALSE(h.ctl.measuring());
}

void test_vitals_carry_heart_rate_and_temperature_with_their_flags() {
  Harness h(0, vitals_config());
  h.vit = VitalsReadings{true, true, 72, true, 3640, true};
  h.send(measure_cmd(proto::MeasureAction::Start, sm::kHeartRate | sm::kIrTemp));
  h.run_vitals(100);
  TEST_ASSERT_EQUAL_UINT8(vf::kHrValid | vf::kIrTempValid | vf::kFingerDetected, h.last_vitals.flags);
  TEST_ASSERT_EQUAL_UINT8(72, h.last_vitals.heart_rate_bpm);
  TEST_ASSERT_EQUAL_INT16(3640, h.last_vitals.temp_ir_cdeg);
  TEST_ASSERT_EQUAL_UINT8(0, h.last_vitals.spo2_percent);              // no SpO2 sensor: never valid
  TEST_ASSERT_EQUAL_INT16(0, h.last_vitals.temp_contact_cdeg);
  TEST_ASSERT_EQUAL_UINT8(0, h.last_vitals.flags & (vf::kSpo2Valid | vf::kContactTempValid));
}

void test_only_the_requested_sensors_are_reported() {
  Harness h(0, vitals_config());
  h.vit = VitalsReadings{true, true, 72, true, 3640, true};
  h.send(measure_cmd(proto::MeasureAction::Start, sm::kHeartRate));
  h.run_vitals(100);
  TEST_ASSERT_EQUAL_UINT8(vf::kHrValid | vf::kFingerDetected, h.last_vitals.flags);
  TEST_ASSERT_EQUAL_INT16(0, h.last_vitals.temp_ir_cdeg);

  Harness t(0, vitals_config());
  t.vit = VitalsReadings{true, true, 72, true, 3640, true};
  t.send(measure_cmd(proto::MeasureAction::Start, sm::kIrTemp));
  t.run_vitals(100);
  TEST_ASSERT_EQUAL_UINT8(vf::kIrTempValid, t.last_vitals.flags);
  TEST_ASSERT_EQUAL_UINT8(0, t.last_vitals.heart_rate_bpm);
}

void test_the_unfitted_contact_temperature_sensor_gives_nothing() {
  Harness h(0, vitals_config());
  h.vit = VitalsReadings{true, true, 72, true, 3640, true};
  h.send(measure_cmd(proto::MeasureAction::Start, sm::kContactTemp));
  h.run_vitals(100);
  TEST_ASSERT_EQUAL_UINT8(0, h.last_vitals.flags);
  TEST_ASSERT_BITS_LOW(sf::kVitalsFault, h.ctl.flags());              // asking for it is not a fault
}

void test_finger_without_a_heart_rate_is_only_a_finger() {
  Harness h(0, vitals_config());
  h.vit = VitalsReadings{true, false, 0, true, 3500, true};
  h.send(measure_cmd(proto::MeasureAction::Start, sm::kHeartRate));
  h.run_vitals(100);
  TEST_ASSERT_EQUAL_UINT8(vf::kFingerDetected, h.last_vitals.flags);
  TEST_ASSERT_EQUAL_UINT8(0, h.last_vitals.heart_rate_bpm);
}

void test_a_heart_rate_without_a_finger_is_not_passed_on() {
  Harness h(0, vitals_config());
  h.vit = VitalsReadings{false, true, 72, false, 0, true};
  h.send(measure_cmd(proto::MeasureAction::Start, sm::kHeartRate));
  h.run_vitals(100);
  TEST_ASSERT_EQUAL_UINT8(0, h.last_vitals.flags);
  TEST_ASSERT_EQUAL_UINT8(0, h.last_vitals.heart_rate_bpm);
}

void test_an_implausible_temperature_is_not_flagged_valid() {
  Harness h(0, vitals_config());
  h.vit = VitalsReadings{false, false, 0, false, 0, true};            // the sensor answered, the value was rejected
  h.send(measure_cmd(proto::MeasureAction::Start, sm::kIrTemp));
  h.run_vitals(100);
  TEST_ASSERT_EQUAL_UINT8(0, h.last_vitals.flags);
  TEST_ASSERT_BITS_LOW(sf::kVitalsFault, h.ctl.flags());              // an odd reading is not a dead sensor
}

void test_a_temperature_sensor_that_does_not_answer_is_a_vitals_fault() {
  Harness h(0, vitals_config());
  h.vit = VitalsReadings{true, true, 72, false, 0, false};
  h.send(measure_cmd(proto::MeasureAction::Start, sm::kHeartRate | sm::kIrTemp));
  const int before = h.status_count;
  h.run_vitals(100);
  TEST_ASSERT_TRUE(h.ctl.vitals_fault());
  TEST_ASSERT_BITS_HIGH(sf::kVitalsFault, h.last_status.flags);
  TEST_ASSERT_TRUE(h.status_count > before);                           // STATUS goes out at once
  TEST_ASSERT_EQUAL_UINT8(vf::kHrValid | vf::kFingerDetected, h.last_vitals.flags);   // the heart rate still works
  h.vit.temp_sensor_ok = true;
  h.vit.temp_valid = true;
  h.vit.temp_cdeg = 3600;
  h.run_vitals(400);
  TEST_ASSERT_FALSE(h.ctl.vitals_fault());
  TEST_ASSERT_BITS_LOW(sf::kVitalsFault, h.last_status.flags);
}

void test_a_dead_temperature_sensor_is_not_a_fault_when_only_heart_rate_is_measured() {
  Harness h(0, vitals_config());
  h.vit = VitalsReadings{true, true, 72, false, 0, false};
  h.send(measure_cmd(proto::MeasureAction::Start, sm::kHeartRate));
  h.run_vitals(500);
  TEST_ASSERT_FALSE(h.ctl.vitals_fault());
}

void test_no_vitals_fault_while_not_measuring() {
  Harness h(0, vitals_config());
  h.vit = VitalsReadings{false, false, 0, false, 0, false};
  h.run_vitals(1500);
  TEST_ASSERT_FALSE(h.ctl.vitals_fault());
}

void test_a_silent_sensors_task_is_a_vitals_fault_with_nothing_valid() {
  Harness h(0, vitals_config());
  h.vit = VitalsReadings{true, true, 72, true, 3640, true};
  h.send(measure_cmd(proto::MeasureAction::Start, sm::kHeartRate | sm::kIrTemp));
  h.run_vitals(500);
  TEST_ASSERT_EQUAL_UINT8(vf::kHrValid | vf::kIrTempValid | vf::kFingerDetected, h.last_vitals.flags);
  h.run(1600, false);                                                  // the readings stop (last at 0.4 s); stale from 1.4 s; the VITALS at 2.0 s shows it
  TEST_ASSERT_TRUE(h.ctl.vitals_fault());
  TEST_ASSERT_EQUAL_UINT8(0, h.last_vitals.flags);                     // old values are not repeated as if they were current
  h.run_vitals(1000);                                                  // readings are back; the next VITALS (3.0 s) carries them
  TEST_ASSERT_FALSE(h.ctl.vitals_fault());
  TEST_ASSERT_EQUAL_UINT8(vf::kHrValid | vf::kIrTempValid | vf::kFingerDetected, h.last_vitals.flags);
}

void test_a_second_start_changes_the_mask_but_keeps_the_schedule() {
  Harness h(0, vitals_config());
  h.vit = VitalsReadings{true, true, 72, true, 3640, true};
  h.send(measure_cmd(proto::MeasureAction::Start, sm::kHeartRate));
  h.run_vitals(500);
  TEST_ASSERT_EQUAL_INT(1, h.vitals_count);
  h.send(measure_cmd(proto::MeasureAction::Start, sm::kHeartRate | sm::kIrTemp));
  TEST_ASSERT_TRUE(h.last_ack.status == AckStatus::Ok);
  h.run_vitals(400);                                                   // 0.9 s since the first VITALS: nothing yet
  TEST_ASSERT_EQUAL_INT(1, h.vitals_count);
  h.run_vitals(200);                                                   // 1.1 s: the next one, now with temperature
  TEST_ASSERT_EQUAL_INT(2, h.vitals_count);
  TEST_ASSERT_BITS_HIGH(vf::kIrTempValid, h.last_vitals.flags);
}

void test_measuring_does_not_disturb_driving_or_the_obstacle_rule() {
  Harness h(0, vitals_config());
  h.vit = VitalsReadings{true, true, 72, true, 3640, true};
  h.send(measure_cmd(proto::MeasureAction::Start, sm::kHeartRate | sm::kIrTemp));
  h.run(500, true, 200, 200);
  TEST_ASSERT_EQUAL_INT16(200, h.ctl.left_out_mmps());
  TEST_ASSERT_TRUE(h.sensor_count >= 25);                              // SENSOR_DATA stays at 50 Hz
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_dispatch_valid_drive_gives_event_and_no_ack);
  RUN_TEST(test_dispatch_malformed_drive_is_dropped_silently);
  RUN_TEST(test_dispatch_valid_system_cmd_gives_event);
  RUN_TEST(test_dispatch_bad_system_cmd_gets_bad_payload_ack);
  RUN_TEST(test_dispatch_valid_measure_cmd_gives_event);
  RUN_TEST(test_dispatch_bad_measure_cmd_gets_bad_payload_ack);
  RUN_TEST(test_dispatch_unknown_and_unimplemented_types_get_unknown_type_ack);
  RUN_TEST(test_first_step_announces_itself);
  RUN_TEST(test_sensor_data_is_50_hz);
  RUN_TEST(test_sensor_cadence_survives_millisecond_wrap);
  RUN_TEST(test_late_step_does_not_burst);
  RUN_TEST(test_ticks_follow_commanded_speed);
  RUN_TEST(test_reverse_gives_negative_ticks_and_speed_is_clamped);
  RUN_TEST(test_watchdog_stops_motors_after_500_ms_and_reports_immediately);
  RUN_TEST(test_watchdog_not_tripped_just_before_500_ms);
  RUN_TEST(test_next_valid_drive_clears_watchdog_and_motion_resumes);
  RUN_TEST(test_watchdog_runs_from_boot_when_no_command_ever_arrives);
  RUN_TEST(test_link_lost_stops_motors_at_once);
  RUN_TEST(test_fake_ranges_report_the_configured_distance);
  RUN_TEST(test_status_repeats_at_2_hz_when_nothing_changes);
  RUN_TEST(test_gyro_recalibration_flow);
  RUN_TEST(test_clear_fault_and_soft_reset);
  RUN_TEST(test_events_with_kind_none_do_nothing);
  RUN_TEST(test_measure_start_is_acked_and_vitals_start_at_once);
  RUN_TEST(test_vitals_come_once_a_second_while_measuring);
  RUN_TEST(test_no_vitals_when_not_measuring);
  RUN_TEST(test_measure_stop_is_acked_and_ends_the_vitals);
  RUN_TEST(test_stop_without_a_measurement_is_fine);
  RUN_TEST(test_start_with_an_empty_mask_is_refused_as_bad_payload);
  RUN_TEST(test_vitals_carry_heart_rate_and_temperature_with_their_flags);
  RUN_TEST(test_only_the_requested_sensors_are_reported);
  RUN_TEST(test_the_unfitted_contact_temperature_sensor_gives_nothing);
  RUN_TEST(test_finger_without_a_heart_rate_is_only_a_finger);
  RUN_TEST(test_a_heart_rate_without_a_finger_is_not_passed_on);
  RUN_TEST(test_an_implausible_temperature_is_not_flagged_valid);
  RUN_TEST(test_a_temperature_sensor_that_does_not_answer_is_a_vitals_fault);
  RUN_TEST(test_a_dead_temperature_sensor_is_not_a_fault_when_only_heart_rate_is_measured);
  RUN_TEST(test_no_vitals_fault_while_not_measuring);
  RUN_TEST(test_a_silent_sensors_task_is_a_vitals_fault_with_nothing_valid);
  RUN_TEST(test_a_second_start_changes_the_mask_but_keeps_the_schedule);
  RUN_TEST(test_measuring_does_not_disturb_driving_or_the_obstacle_rule);
  RUN_TEST(test_gyro_rate_passes_through_when_there_is_no_bias);
  RUN_TEST(test_gyro_calibration_runs_at_boot_when_switched_on);
  RUN_TEST(test_no_calibration_at_boot_when_switched_off);
  RUN_TEST(test_gyro_output_has_the_bias_taken_off);
  RUN_TEST(test_bias_is_the_average_of_a_noisy_window);
  RUN_TEST(test_negative_bias_is_rounded_and_removed);
  RUN_TEST(test_a_moving_robot_makes_the_calibration_start_over);
  RUN_TEST(test_a_missing_gyro_ends_the_calibration_without_a_bias);
  RUN_TEST(test_samples_from_a_faulty_gyro_do_not_count_for_the_bias);
  RUN_TEST(test_recalibrate_command_measures_a_new_bias);
  RUN_TEST(test_gyro_not_answering_sets_imu_fault_and_zero_rate);
  RUN_TEST(test_no_i2c_readings_for_500_ms_is_an_imu_fault);
  RUN_TEST(test_imu_fault_does_not_stop_the_robot);
  RUN_TEST(test_battery_voltage_goes_into_status);
  RUN_TEST(test_battery_is_zero_when_there_is_no_reading_or_the_readings_stop);
  RUN_TEST(test_real_ranges_replace_the_initial_ones);
  RUN_TEST(test_slow_zone_limits_forward_speed_and_sets_the_flag);
  RUN_TEST(test_stop_zone_blocks_forward_and_sets_the_flag_at_once);
  RUN_TEST(test_stop_zone_still_allows_reverse_and_turning_on_the_spot);
  RUN_TEST(test_a_stop_survives_a_no_echo_dropout_and_is_released_after_3_seconds);
  RUN_TEST(test_a_real_reading_in_the_middle_restarts_the_no_echo_wait);
  RUN_TEST(test_no_echo_while_clear_changes_nothing);
  RUN_TEST(test_silent_sensors_keep_the_last_reading_for_2_seconds);
  RUN_TEST(test_silent_sensors_for_2_seconds_block_forward_and_flag_the_fault);
  RUN_TEST(test_silent_sensors_still_allow_reverse_and_turning);
  RUN_TEST(test_sensors_that_never_start_fault_2_seconds_after_boot);
  RUN_TEST(test_the_fault_clears_when_ranges_come_back);
  RUN_TEST(test_no_echo_wait_restarts_after_a_sensor_fault);
  RUN_TEST(test_side_ranges_do_not_limit_the_robot_yet);
  RUN_TEST(test_watchdog_still_stops_motors_in_the_clear);
  return UNITY_END();
}
