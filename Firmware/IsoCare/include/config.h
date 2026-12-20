// config.h - every tunable number in one place. Units are in the names.
//
// Values from protocol.md (v0.1) are marked [protocol]. Values we can only learn
// from the real hardware are marked TODO(calibrate): they are STARTING GUESSES,
// not measurements. Search for "TODO(calibrate)" to list what is still unmeasured.
//
// Deliberately NOT here yet: PID gains. They depend on the units of the PID
// output, which we fix when we design the speed loop.
#pragma once
#include <stdint.h>

namespace cfg {

// --- Serial link to the laptop (UART0 on GPIO 1/3, via the board's USB bridge) ---
constexpr uint32_t UART_BAUD = 115200;          // [protocol]
constexpr uint16_t UART_RX_BUFFER_BYTES = 1024; // headroom if the comms task is briefly delayed

// --- Network (WiFi build only): the ESP32 listens, ROS connects out to it ---
constexpr uint16_t TCP_PORT = 5000;              // the serial_bridge connects to <robot ip>:5000

// --- Timing ---
constexpr uint32_t CONTROL_PERIOD_MS = 10;       // 100 Hz control loop
constexpr uint32_t SENSOR_DATA_PERIOD_MS = 20;   // 50 Hz SENSOR_DATA        [protocol]
constexpr uint32_t STATUS_PERIOD_MS = 500;       // 2 Hz STATUS (+ on change) [protocol]
constexpr uint32_t DRAWER_STATUS_PERIOD_MS = 1000;  // 1 Hz (+ on change)    [protocol]
constexpr uint32_t VITALS_PERIOD_MS = 1000;      // 1 Hz while measuring      [protocol]
constexpr uint32_t DRIVE_WATCHDOG_MS = 500;      // no DRIVE_CMD for this long -> motors stop [protocol]
constexpr uint32_t FRAME_INTERBYTE_TIMEOUT_MS = 50;  // drop a partial frame  [protocol]

// --- Safety thresholds (forward motion only; see protocol.md section 7) ---
constexpr uint16_t OBST_SLOW_MM = 400;           // within 40 cm: limit forward speed  [protocol]
constexpr uint16_t OBST_STOP_MM = 150;           // within 15 cm: block forward motion [protocol]
constexpr int16_t SLOW_FORWARD_MMPS = 100;       // forward speed limit when slowed    [protocol]
constexpr uint16_t OBST_HYST_MM = 30;            // range must grow this much past a threshold to relax a state
constexpr uint32_t OBST_NO_ECHO_RELEASE_MS = 3000;  // no echo this long in a row before Slow / Stop is released
constexpr uint32_t RANGE_STALE_MS = 2000;        // sensors task silent this long: stop forward + RANGE_FAULT
constexpr int16_t MAX_WHEEL_SPEED_MMPS = 300;    // overall speed cap (0.3 m/s)

// --- Drive geometry and encoders ---
constexpr float WHEEL_DIAMETER_MM = 100.0f;      // TODO(calibrate): planned size, measure the real wheel
constexpr float ENC_COUNTS_PER_WHEEL_REV = 2000.0f;  // TODO(calibrate): unknown until the motor arrives
                                                 // (count at 4x quadrature, measured at the wheel output)

// --- Motor PWM (L298N) ---
constexpr uint32_t MOTOR_PWM_HZ = 5000;          // TODO(calibrate): the L298N dislikes 20 kHz; compare heat/linearity
constexpr uint8_t MOTOR_PWM_BITS = 10;           // 0..1023
// Open-loop speed -> duty (no encoders yet). All of these need tuning on the real robot.
constexpr uint16_t MOTOR_MIN_DUTY = 250;         // TODO(calibrate): duty at which a wheel just starts to turn on the floor
constexpr uint16_t MOTOR_MAX_DUTY = 650;         // TODO(calibrate): duty that gives MAX_WHEEL_SPEED_MMPS
constexpr uint16_t MOTOR_RAMP_STEP = 34;         // duty rise per 10 ms control cycle: 0 to full in about 0.3 s
constexpr uint8_t MOTOR_TRIM_LEFT_PCT = 100;     // TODO(calibrate): scale one side down if the robot drifts to that side
constexpr uint8_t MOTOR_TRIM_RIGHT_PCT = 100;
constexpr bool MOTOR_LEFT_INVERT = false;        // set true if "forward" turns that wheel backwards (wiring)
constexpr bool MOTOR_RIGHT_INVERT = false;
constexpr uint32_t MOTOR_FAILSAFE_MS = 200;      // control task silent this long: another task switches the motors off

// --- Servos / drawers ---
constexpr uint8_t DRAWER_COUNT = 3;              // set to 2 if only two drawers are built
constexpr uint32_t SERVO_PWM_HZ = 50;
constexpr uint8_t SERVO_PWM_BITS = 14;
constexpr uint16_t SERVO_MIN_US = 500;           // TODO(calibrate): pulse width at 0 degrees
constexpr uint16_t SERVO_MAX_US = 2400;          // TODO(calibrate): pulse width at 180 degrees
constexpr uint8_t SERVO_LOCKED_DEG[DRAWER_COUNT] = {0, 0, 0};    // TODO(calibrate): per linkage
constexpr uint8_t SERVO_OPEN_DEG[DRAWER_COUNT] = {90, 90, 90};   // TODO(calibrate): per linkage
constexpr uint32_t SERVO_TRAVEL_MS = 1500;       // TODO(calibrate): time we assume a move takes (no limit switches)

// --- Ultrasonics ---
constexpr uint32_t ECHO_TIMEOUT_US = 12000;      // about 2 m round trip; no echo by then = no valid reading
constexpr uint32_t ULTRASONIC_SLOT_MS = 15;      // one sensor per slot, sequentially, so they never overlap
                                                 // (3 sensors x 15 ms = about 22 Hz each)
constexpr uint32_t ULTRASONIC_TRIGGER_US = 10;   // HC-SR04 trigger pulse width
constexpr uint16_t RANGE_INVALID_MM = 0xFFFF;    // [protocol]

// --- I2C ---
constexpr uint32_t I2C_CLOCK_HZ = 100000;        // start at 100 kHz
constexpr uint16_t I2C_TIMEOUT_MS = 20;          // a hung device must not stall the bus forever
constexpr uint8_t ADDR_MPU6050 = 0x68;           // AD0 tied to GND
constexpr uint8_t ADDR_INA219 = 0x40;            // battery voltage (A0, A1 to GND). MAX30102 / MAX30205 are not used
constexpr uint8_t ADDR_MLX90614 = 0x5A;

// --- I2C sensors task timing ---
constexpr uint32_t GYRO_SAMPLE_MS = 10;          // MPU6050 read at 100 Hz (its own output rate)
constexpr uint32_t BATTERY_SAMPLE_MS = 100;      // INA219 read at 10 Hz
constexpr uint8_t I2C_FAIL_LIMIT = 5;            // this many failed reads in a row: sensor "not answering"
constexpr uint32_t I2C_RETRY_MS = 500;           // while the MPU6050 is not answering, try to set it up again this often
constexpr uint32_t I2C_STALE_MS = 500;           // no I2C readings at all for this long: IMU_FAULT

// --- Vitals: pulse sensor (HW-827, analog) and forehead temperature (MLX90614) ---
constexpr uint32_t VITALS_STALE_MS = 1000;       // no vitals readings for this long while measuring: VITALS_FAULT
constexpr uint32_t VITALS_PUBLISH_MS = 200;      // the sensors task hands over fresh vitals readings this often
constexpr uint32_t PULSE_SAMPLE_MS = 5;          // pulse sensor ADC sampling: 200 Hz
constexpr uint32_t TEMP_SAMPLE_MS = 250;         // MLX90614 read: 4 Hz
constexpr uint8_t TEMP_FAIL_LIMIT = 3;           // this many failed reads in a row: temperature sensor "not answering"
constexpr uint16_t PULSE_MIN_AMPLITUDE = 100;    // TODO(calibrate): peak-to-peak ADC counts (12-bit) below which there is no finger
constexpr uint16_t PULSE_MAX_AMPLITUDE = 3500;   // above this it cannot be a pulse (clipping, loose wire)
constexpr uint16_t PULSE_MIN_IBI_MS = 300;       // 200 bpm
constexpr uint16_t PULSE_MAX_IBI_MS = 1500;      // 40 bpm
constexpr uint8_t PULSE_IBIS_NEEDED = 4;         // beat-to-beat intervals in a row before a heart rate is reported
constexpr uint16_t PULSE_LOST_BEAT_MS = 3000;    // no beat this long: start over
constexpr uint8_t PULSE_MAX_SPREAD_PCT = 30;     // intervals that disagree more than this are noise, not a pulse

// --- Gyro calibration ---
constexpr uint32_t GYRO_CAL_MS = 2000;           // protocol.md: robot stationary for about 2 s
constexpr bool GYRO_CAL_AT_BOOT = true;          // THE SWITCH: calibrate at every power-up (robot must be still for the
                                                 // first 2 s). Set false to calibrate only on the Recalibrate command.
constexpr uint16_t GYRO_CAL_MIN_SAMPLES = 20;    // fewer samples in the window (2 s = about 200): no new bias
constexpr uint16_t GYRO_CAL_MAX_SPREAD_CDPS = 300;  // TODO(calibrate): spread above 3 deg/s means the robot moved

// --- Queues between the tasks ---
constexpr uint8_t CMD_QUEUE_LEN = 8;             // comms -> control: events
constexpr uint8_t TX_QUEUE_LEN = 16;             // control/comms -> comms: frames to send
constexpr uint8_t RANGE_QUEUE_LEN = 1;           // sensors -> control: ONLY the latest ranges (overwrite)
constexpr uint8_t I2C_QUEUE_LEN = 1;             // sensors -> control: ONLY the latest I2C readings (overwrite)
constexpr uint8_t VITALS_QUEUE_LEN = 1;          // sensors -> control: ONLY the latest vitals readings (overwrite)

// --- FreeRTOS tasks (stack sizes are in bytes on ESP32) ---
constexpr uint32_t TASK_STACK_BYTES = 4096;      // TODO(calibrate): check high-water marks during bring-up
constexpr uint8_t PRIO_CONTROL = 3;              // highest: fixed-rate loop
constexpr uint8_t PRIO_COMMS = 2;
constexpr uint8_t PRIO_SENSORS = 1;              // lowest: slow, may block

}  // namespace cfg
