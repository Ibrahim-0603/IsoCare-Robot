// message.h - typed messages on top of the frame layer (protocol.md sections 4 and 5).
//
// Slice 1 (the drive path): DRIVE_CMD, SYSTEM_CMD, ACK, SENSOR_DATA, STATUS.
// Slice 2a (the vitals path): MEASURE_CMD, VITALS.
// Slice 2b (later): DRAWER_CMD, DRAWER_STATUS.
//
// Rules this layer follows:
//  * One plain struct per message, units in the field names. Nothing outside this
//    layer touches raw payload bytes.
//  * encode() writes ONLY the payload. build_message_frame() adds SYNC/TYPE/LEN/CHK.
//  * decode() checks the exact payload length and the allowed values, and returns an
//    AckStatus: Ok, or BadPayload. The comms task can put that straight into an ACK.
//  * The byte layouts mirror isocare_serial/codec.py exactly; golden frames generated
//    from that file are checked in the unit tests.
//
// Pure C++, no Arduino headers, no dynamic memory.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "frame.h"

namespace proto {

// Message type IDs: 0x01..0x7F Pi -> ESP32, 0x80..0xFF ESP32 -> Pi.
enum class MsgType : uint8_t {
  DriveCmd = 0x01,
  DrawerCmd = 0x02,
  MeasureCmd = 0x03,
  SystemCmd = 0x04,
  Ack = 0x81,
  SensorData = 0x82,
  Vitals = 0x83,
  DrawerStatus = 0x84,
  Status = 0x85,
};

enum class AckStatus : uint8_t {
  Ok = 0x00,
  BadPayload = 0x01,
  UnknownType = 0x02,
  RefusedSafety = 0x03,
  Busy = 0x04,
};

enum class MeasureAction : uint8_t {
  Stop = 0,
  Start = 1,
};

enum class SystemCommand : uint8_t {
  RecalibrateGyro = 0x01,
  ClearFault = 0x02,
  SoftReset = 0x03,
};

// MEASURE_CMD sensor_mask bits (protocol.md section 4, 0x03). On this robot bit 0 is the pulse
// sensor (HW-827, heart rate only, it replaced the MAX30102) and bit 2 has no sensor behind it.
namespace sensor_mask {
constexpr uint8_t kHeartRate = 1u << 0;
constexpr uint8_t kIrTemp = 1u << 1;       // MLX90614
constexpr uint8_t kContactTemp = 1u << 2;  // MAX30205: not fitted, the bit is accepted and ignored
constexpr uint8_t kDefinedMask = 0x07;
}  // namespace sensor_mask

// VITALS flag bits (protocol.md section 5, 0x83).
namespace vitals_flag {
constexpr uint8_t kHrValid = 1u << 0;
constexpr uint8_t kSpo2Valid = 1u << 1;         // never set on this robot: no SpO2 sensor
constexpr uint8_t kIrTempValid = 1u << 2;
constexpr uint8_t kContactTempValid = 1u << 3;  // never set on this robot: no MAX30205
constexpr uint8_t kFingerDetected = 1u << 4;
constexpr uint8_t kDefinedMask = 0x1F;
}  // namespace vitals_flag

// SENSOR_DATA range value meaning "no valid reading".
constexpr uint16_t NO_RANGE = 0xFFFF;

// STATUS flag bits (protocol.md section 5, 0x85). Bits 8..15 are reserved: sent as 0.
namespace status_flag {
constexpr uint16_t kEstop = 1u << 0;
constexpr uint16_t kWatchdog = 1u << 1;
constexpr uint16_t kObstSlow = 1u << 2;
constexpr uint16_t kObstStop = 1u << 3;
constexpr uint16_t kImuFault = 1u << 4;
constexpr uint16_t kVitalsFault = 1u << 5;
constexpr uint16_t kRangeFault = 1u << 6;
constexpr uint16_t kGyroCal = 1u << 7;
constexpr uint16_t kDefinedMask = 0x00FF;  // everything that is not reserved
}  // namespace status_flag

// --------------------------------------------------------------------------
// Messages
// --------------------------------------------------------------------------

// Pi -> ESP32 (0x01). Wheel speeds in mm/s, positive = wheel rolls forward. LEN 4.
struct DriveCmd {
  static constexpr MsgType kType = MsgType::DriveCmd;
  static constexpr size_t kPayloadLen = 4;
  int16_t left_mmps;
  int16_t right_mmps;
};

// Pi -> ESP32 (0x03). Start or stop the vitals measurement on the chosen sensors. LEN 2.
struct MeasureCmd {
  static constexpr MsgType kType = MsgType::MeasureCmd;
  static constexpr size_t kPayloadLen = 2;
  MeasureAction action;
  uint8_t sensor_mask;  // sensor_mask::*
};

// Pi -> ESP32 (0x04). LEN 1.
struct SystemCmd {
  static constexpr MsgType kType = MsgType::SystemCmd;
  static constexpr size_t kPayloadLen = 1;
  SystemCommand command;
};

// ESP32 -> Pi (0x81). Reply to an ACKed command (0x02, 0x03, 0x04). LEN 2.
struct Ack {
  static constexpr MsgType kType = MsgType::Ack;
  static constexpr size_t kPayloadLen = 2;
  uint8_t acked_type;  // the TYPE of the command being answered
  AckStatus status;
};

// ESP32 -> Pi (0x82). Raw navigation data at 50 Hz. LEN 20.
// Ticks are cumulative since boot. t_ms is the ESP32 uptime when the sample was taken.
// gyro_z is in 0.01 deg/s, positive = counter-clockwise. A range of NO_RANGE (0xFFFF)
// means "no valid reading"; otherwise it is millimetres.
struct SensorData {
  static constexpr MsgType kType = MsgType::SensorData;
  static constexpr size_t kPayloadLen = 20;
  int32_t left_ticks;
  int32_t right_ticks;
  uint32_t t_ms;
  int16_t gyro_z_cdps;
  uint16_t range_front_mm;
  uint16_t range_left_mm;
  uint16_t range_right_mm;
};

// ESP32 -> Pi (0x83). One vitals sample, 1 Hz while measuring. LEN 7.
// A value is only usable if its valid flag (vitals_flag::*) is set; 0 in a field never means
// "measured zero". Temperatures are in 0.01 deg C. encode() clears the undefined flag bits.
struct Vitals {
  static constexpr MsgType kType = MsgType::Vitals;
  static constexpr size_t kPayloadLen = 7;
  uint8_t flags;
  uint8_t heart_rate_bpm;
  uint8_t spo2_percent;
  int16_t temp_ir_cdeg;
  int16_t temp_contact_cdeg;
};

// ESP32 -> Pi (0x85). Fault and safety flags (status_flag::*) plus battery voltage in
// mV (0 if no voltage sensing). LEN 4. encode() clears the reserved flag bits.
struct Status {
  static constexpr MsgType kType = MsgType::Status;
  static constexpr size_t kPayloadLen = 4;
  uint16_t flags;
  uint16_t battery_mv;
};

// --------------------------------------------------------------------------
// encode: write the payload into `out`. Returns the payload length, or 0 if `cap`
// is too small (or `out` is null). decode: returns Ok, or BadPayload if the length
// is not exact or a value is not allowed. On BadPayload `out` is left untouched.
// --------------------------------------------------------------------------

size_t encode(const DriveCmd& m, uint8_t* out, size_t cap);
size_t encode(const MeasureCmd& m, uint8_t* out, size_t cap);
size_t encode(const SystemCmd& m, uint8_t* out, size_t cap);
size_t encode(const Ack& m, uint8_t* out, size_t cap);
size_t encode(const SensorData& m, uint8_t* out, size_t cap);
size_t encode(const Vitals& m, uint8_t* out, size_t cap);
size_t encode(const Status& m, uint8_t* out, size_t cap);

AckStatus decode(const uint8_t* payload, size_t len, DriveCmd& out);
AckStatus decode(const uint8_t* payload, size_t len, MeasureCmd& out);
AckStatus decode(const uint8_t* payload, size_t len, SystemCmd& out);
AckStatus decode(const uint8_t* payload, size_t len, Ack& out);
AckStatus decode(const uint8_t* payload, size_t len, SensorData& out);
AckStatus decode(const uint8_t* payload, size_t len, Vitals& out);
AckStatus decode(const uint8_t* payload, size_t len, Status& out);

// True for the TYPEs the Pi may send to the ESP32 (0x01..0x04). A frame with a valid
// checksum but any other TYPE is answered with ACK status UnknownType (protocol rule 6).
inline bool is_command_type(uint8_t type) { return type >= 0x01 && type <= 0x04; }

// Encode a message and wrap it into a complete wire frame. Returns the frame length,
// or 0 if the buffer is too small.
template <typename Msg>
size_t build_message_frame(const Msg& msg, uint8_t* out, size_t cap) {
  uint8_t payload[MAX_PAYLOAD];
  const size_t n = encode(msg, payload, sizeof(payload));
  if (n == 0) return 0;
  return build_frame(static_cast<uint8_t>(Msg::kType), payload, static_cast<uint8_t>(n), out, cap);
}

}  // namespace proto
