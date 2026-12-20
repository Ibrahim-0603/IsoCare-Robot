// IsoCare ESP32 firmware - SKELETON phase.
//
// Speaks the real protocol but sends FAKE sensor data, so the ROS bridge can be pointed at
// this board instead of fake_esp32.py. Real drivers replace the fake parts one at a time.
//
// Three tasks, all pinned to core 1 (WiFi lives on core 0):
//   control (priority 3, fixed 100 Hz)  owns the Controller: watchdog, commands, data; drives the motors
//   comms   (priority 2, about 500 Hz)  owns the link: reads bytes, parses, writes frames
//   sensors (priority 1, about 1 kHz)   owns the sensor drivers (ultrasonics, MPU6050, INA219, pulse sensor, MLX90614) and
//                                       the motor failsafe (a second pair of eyes on the control task)
//
// Data between them moves ONLY through three queues:
//   g_cmd_q    comms   -> control   ctl::Event    (a drive or system command, or "link lost")
//   g_tx_q     anything -> comms    ctl::TxFrame  (a finished wire frame to send)
//   g_range_q  sensors -> control   ctl::Ranges   (length 1: only the LATEST ranges are kept)
//   g_i2c_q    sensors -> control   ctl::I2cReadings (length 1: only the LATEST gyro / battery values)
//   g_vitals_q sensors -> control   ctl::VitalsReadings (length 1: only the LATEST heart rate / temperature)
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <type_traits>

#include "config.h"
#include "controller.h"
#include "debug_log.h"
#include "dispatcher.h"
#include "frame.h"
#include "link.h"
#include "message.h"
#include "pins.h"
#include "i2c_sensors.h"
#include "motor.h"
#include "ultrasonic.h"
#include "vitals_sensors.h"

// Queues copy items byte for byte, so the item types must be plain data.
static_assert(std::is_trivially_copyable<ctl::Event>::value, "Event must be copyable through a queue");
static_assert(std::is_trivially_copyable<ctl::TxFrame>::value, "TxFrame must be copyable through a queue");
static_assert(std::is_trivially_copyable<ctl::Ranges>::value, "Ranges must be copyable through a queue");
static_assert(std::is_trivially_copyable<ctl::I2cReadings>::value, "I2cReadings must be copyable through a queue");
static_assert(std::is_trivially_copyable<ctl::VitalsReadings>::value, "VitalsReadings must be copyable through a queue");

namespace {

QueueHandle_t g_cmd_q = nullptr;
QueueHandle_t g_tx_q = nullptr;
QueueHandle_t g_range_q = nullptr;
QueueHandle_t g_i2c_q = nullptr;
QueueHandle_t g_vitals_q = nullptr;

ctl::ControllerConfig make_controller_config() {
  ctl::ControllerConfig c{};
  c.max_wheel_mmps = cfg::MAX_WHEEL_SPEED_MMPS;
  c.watchdog_ms = cfg::DRIVE_WATCHDOG_MS;
  c.sensor_period_ms = cfg::SENSOR_DATA_PERIOD_MS;
  c.status_period_ms = cfg::STATUS_PERIOD_MS;
  c.gyro_cal_ms = cfg::GYRO_CAL_MS;
  c.ticks_per_mm = cfg::ENC_COUNTS_PER_WHEEL_REV / (3.14159265f * cfg::WHEEL_DIAMETER_MM);
  c.fake_range_mm = cfg::RANGE_INVALID_MM;   // until the first real reading: "no echo" (= clear)
  c.obstacle = {cfg::OBST_SLOW_MM, cfg::OBST_STOP_MM, cfg::OBST_HYST_MM, cfg::SLOW_FORWARD_MMPS,
                cfg::OBST_NO_ECHO_RELEASE_MS};
  c.range_stale_ms = cfg::RANGE_STALE_MS;
  c.gyro_cal_at_boot = cfg::GYRO_CAL_AT_BOOT;
  c.gyro_cal_min_samples = cfg::GYRO_CAL_MIN_SAMPLES;
  c.gyro_cal_max_spread_cdps = cfg::GYRO_CAL_MAX_SPREAD_CDPS;
  c.i2c_stale_ms = cfg::I2C_STALE_MS;
  c.vitals_period_ms = cfg::VITALS_PERIOD_MS;
  c.vitals_stale_ms = cfg::VITALS_STALE_MS;
  return c;
}

// Put every frame of a batch on the transmit queue. A full queue drops the newest frame:
// SENSOR_DATA and STATUS are periodic, and the Pi resends an unanswered command.
void queue_batch(const ctl::TxBatch& batch) {
  for (size_t i = 0; i < batch.count; ++i) {
    xQueueSend(g_tx_q, &batch.frames[i], 0);
  }
}

// ---------------------------------------------------------------------------
// control task: fixed 100 Hz
// ---------------------------------------------------------------------------
void control_task(void*) {
  ctl::Controller controller(make_controller_config(), millis());
  TickType_t last_wake = xTaskGetTickCount();
  uint32_t next_log = millis() + 5000;

  for (;;) {
    const uint32_t now = millis();

    // 1. Apply whatever comms handed over. Each event gets its own batch so a burst
    //    of commands can never overflow it.
    ctl::Event ev;
    while (xQueueReceive(g_cmd_q, &ev, 0) == pdTRUE) {
      ctl::TxBatch out;
      controller.apply(ev, now, out);
      queue_batch(out);
    }

    // 1b. The newest ultrasonic ranges, if the sensors task has published a new set.
    ctl::Ranges ranges;
    if (xQueueReceive(g_range_q, &ranges, 0) == pdTRUE) controller.set_ranges(ranges, now);
    ctl::I2cReadings i2c_readings;
    if (xQueueReceive(g_i2c_q, &i2c_readings, 0) == pdTRUE) controller.set_i2c(i2c_readings, now);
    ctl::VitalsReadings vitals_readings;
    if (xQueueReceive(g_vitals_q, &vitals_readings, 0) == pdTRUE) controller.set_vitals(vitals_readings, now);

    // 2. One control cycle.
    ctl::TxBatch out;
    controller.step(now, out);
    queue_batch(out);

    // 2b. The wheel speeds the controller settled on (watchdog and obstacle rule applied) go to the motors.
    motor::set_speeds(controller.left_out_mmps(), controller.right_out_mmps(), now);

    // 3. A SoftReset was acknowledged: let the ACK leave, then reboot.
    if (controller.reboot_requested()) {
      for (int i = 0; i < 40 && uxQueueMessagesWaiting(g_tx_q) > 0; ++i) {
        vTaskDelay(pdMS_TO_TICKS(5));
      }
      vTaskDelay(pdMS_TO_TICKS(100));
      ESP.restart();
    }

    if (static_cast<int32_t>(now - next_log) >= 0) {
      DBG("control: stack high-water %u bytes, flags 0x%02X\n",
          static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)), controller.flags());
      next_log = now + 5000;
    }

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(cfg::CONTROL_PERIOD_MS));
  }
}

// ---------------------------------------------------------------------------
// sensors task: owns the sensor drivers
// ---------------------------------------------------------------------------
void sensors_task(void*) {
  ultra::begin();   // here, so the echo interrupts are attached from this task
  i2c::begin();
  vitals::begin();   // after i2c::begin(): the MLX90614 is on that bus
  ctl::Ranges ranges;
  ctl::I2cReadings i2c_readings;
  ctl::VitalsReadings vitals_readings;
  for (;;) {
    // A finished echo (or a timeout) replaces whatever ranges were waiting in the queue.
    if (ultra::poll(micros(), ranges)) xQueueOverwrite(g_range_q, &ranges);
    // A new gyro sample or battery reading replaces whatever I2C readings were waiting.
    if (i2c::poll(millis(), i2c_readings)) xQueueOverwrite(g_i2c_q, &i2c_readings);
    // Fresh pulse-sensor / thermometer readings replace whatever vitals readings were waiting.
    if (vitals::poll(millis(), vitals_readings)) xQueueOverwrite(g_vitals_q, &vitals_readings);
    // If the control task ever hangs, the motors must not keep running on their last duty.
    motor::failsafe_check(millis());
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

// ---------------------------------------------------------------------------
// comms task: owns the link
// ---------------------------------------------------------------------------
void handle_frame(const proto::Frame& frame) {
  const ctl::Dispatch d = ctl::dispatch(frame);
  if (d.reply) {
    ctl::TxBatch batch;
    batch.add(d.ack);
    queue_batch(batch);
  }
  if (d.event.kind != ctl::Event::Kind::None) {
    xQueueSend(g_cmd_q, &d.event, 0);
  }
}

void send_link_lost() {
  ctl::Event ev{};
  ev.kind = ctl::Event::Kind::LinkLost;
  xQueueSend(g_cmd_q, &ev, 0);
}

void comms_task(void*) {
  Link& link = transport();
  proto::Parser parser(cfg::FRAME_INTERBYTE_TIMEOUT_MS);
  bool was_connected = link.connected();
  uint8_t rx[128];
  uint32_t next_log = millis() + 5000;

  for (;;) {
    link.service();
    const bool connected = link.connected();

    if (was_connected && !connected) {
      send_link_lost();   // stop the motors now, do not wait for the 0.5 s watchdog
      parser.reset();
      DBG("comms: link lost\n");
    } else if (!was_connected && connected) {
      parser.reset();     // start clean: nothing left over from the last connection
      DBG("comms: link up\n");
    }
    was_connected = connected;

    // Receive.
    if (connected) {
      const size_t n = link.read(rx, sizeof(rx));
      for (size_t i = 0; i < n; ++i) {
        if (parser.feed(rx[i], millis())) {
          handle_frame(parser.frame());
          while (parser.poll()) handle_frame(parser.frame());   // frames found by a resync
        }
      }
    }

    // Transmit. With nobody connected the frames are dropped, so stale data
    // never builds up and then bursts out when someone connects.
    ctl::TxFrame f;
    while (xQueueReceive(g_tx_q, &f, 0) == pdTRUE) {
      if (connected) link.write(f.bytes, f.len);
    }

    const uint32_t now = millis();
    if (static_cast<int32_t>(now - next_log) >= 0) {
      [[maybe_unused]] const proto::ParserStats& s = parser.stats();   // only used by DBG in the WiFi build
      DBG("comms: stack high-water %u bytes, frames %u, bad_chk %u, bad_len %u, timeouts %u\n",
          static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)), static_cast<unsigned>(s.frames_ok),
          static_cast<unsigned>(s.bad_checksum), static_cast<unsigned>(s.bad_length),
          static_cast<unsigned>(s.timeouts));
      next_log = now + 5000;
    }

    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

}  // namespace

void setup() {
  // First thing, before anything can go wrong: hold the L298N inputs low so the
  // motors stay off. (The 10 kOhm pulldowns do the same while the chip is resetting.)
  const uint8_t motor_pins[] = {pins::MOT_L_IN1, pins::MOT_L_IN2, pins::MOT_R_IN3, pins::MOT_R_IN4};
  for (uint8_t p : motor_pins) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }

#ifdef LINK_WIFI
  Serial.begin(cfg::UART_BAUD);   // human-readable logs only; the protocol is on TCP
#endif
  transport().begin();            // in the USB build this starts the protocol UART

  if (!motor::begin()) DBG("motor: PWM setup failed, the motors stay off\n");

  g_cmd_q = xQueueCreate(cfg::CMD_QUEUE_LEN, sizeof(ctl::Event));
  g_tx_q = xQueueCreate(cfg::TX_QUEUE_LEN, sizeof(ctl::TxFrame));
  g_range_q = xQueueCreate(cfg::RANGE_QUEUE_LEN, sizeof(ctl::Ranges));
  g_i2c_q = xQueueCreate(cfg::I2C_QUEUE_LEN, sizeof(ctl::I2cReadings));
  g_vitals_q = xQueueCreate(cfg::VITALS_QUEUE_LEN, sizeof(ctl::VitalsReadings));

  xTaskCreatePinnedToCore(control_task, "control", cfg::TASK_STACK_BYTES, nullptr, cfg::PRIO_CONTROL,
                          nullptr, 1);
  xTaskCreatePinnedToCore(comms_task, "comms", cfg::TASK_STACK_BYTES, nullptr, cfg::PRIO_COMMS, nullptr, 1);
  xTaskCreatePinnedToCore(sensors_task, "sensors", cfg::TASK_STACK_BYTES, nullptr, cfg::PRIO_SENSORS, nullptr, 1);
}

// The Arduino loop task has nothing to do; the two tasks above run everything.
void loop() { vTaskDelete(nullptr); }
