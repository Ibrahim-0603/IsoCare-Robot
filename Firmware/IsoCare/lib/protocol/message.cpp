#include "message.h"

#include "wire.h"

namespace proto {

namespace {
// True if a payload of the exact expected length can be read from `p`.
inline bool exact(const uint8_t* p, size_t len, size_t expected) {
  return p != nullptr && len == expected;
}
// True if `out` can take `need` payload bytes.
inline bool room(const uint8_t* out, size_t cap, size_t need) { return out != nullptr && cap >= need; }
}  // namespace

// ---------------------------------------------------------------- DriveCmd

size_t encode(const DriveCmd& m, uint8_t* out, size_t cap) {
  if (!room(out, cap, DriveCmd::kPayloadLen)) return 0;
  put_i16(out + 0, m.left_mmps);
  put_i16(out + 2, m.right_mmps);
  return DriveCmd::kPayloadLen;
}

AckStatus decode(const uint8_t* p, size_t len, DriveCmd& out) {
  if (!exact(p, len, DriveCmd::kPayloadLen)) return AckStatus::BadPayload;
  out.left_mmps = get_i16(p + 0);
  out.right_mmps = get_i16(p + 2);
  return AckStatus::Ok;
}

// -------------------------------------------------------------- MeasureCmd

size_t encode(const MeasureCmd& m, uint8_t* out, size_t cap) {
  if (!room(out, cap, MeasureCmd::kPayloadLen)) return 0;
  out[0] = static_cast<uint8_t>(m.action);
  out[1] = m.sensor_mask;
  return MeasureCmd::kPayloadLen;
}

AckStatus decode(const uint8_t* p, size_t len, MeasureCmd& out) {
  if (!exact(p, len, MeasureCmd::kPayloadLen)) return AckStatus::BadPayload;
  if (p[0] > static_cast<uint8_t>(MeasureAction::Start)) return AckStatus::BadPayload;  // action is 0 or 1
  if ((p[1] & ~sensor_mask::kDefinedMask) != 0) return AckStatus::BadPayload;           // mask has 3 bits
  out.action = static_cast<MeasureAction>(p[0]);
  out.sensor_mask = p[1];
  return AckStatus::Ok;
}

// --------------------------------------------------------------- SystemCmd

size_t encode(const SystemCmd& m, uint8_t* out, size_t cap) {
  if (!room(out, cap, SystemCmd::kPayloadLen)) return 0;
  out[0] = static_cast<uint8_t>(m.command);
  return SystemCmd::kPayloadLen;
}

AckStatus decode(const uint8_t* p, size_t len, SystemCmd& out) {
  if (!exact(p, len, SystemCmd::kPayloadLen)) return AckStatus::BadPayload;
  const uint8_t value = p[0];
  if (value < static_cast<uint8_t>(SystemCommand::RecalibrateGyro) ||
      value > static_cast<uint8_t>(SystemCommand::SoftReset)) {
    return AckStatus::BadPayload;  // unknown command value
  }
  out.command = static_cast<SystemCommand>(value);
  return AckStatus::Ok;
}

// --------------------------------------------------------------------- Ack

size_t encode(const Ack& m, uint8_t* out, size_t cap) {
  if (!room(out, cap, Ack::kPayloadLen)) return 0;
  out[0] = m.acked_type;
  out[1] = static_cast<uint8_t>(m.status);
  return Ack::kPayloadLen;
}

AckStatus decode(const uint8_t* p, size_t len, Ack& out) {
  if (!exact(p, len, Ack::kPayloadLen)) return AckStatus::BadPayload;
  if (p[1] > static_cast<uint8_t>(AckStatus::Busy)) return AckStatus::BadPayload;  // not a known status
  out.acked_type = p[0];
  out.status = static_cast<AckStatus>(p[1]);
  return AckStatus::Ok;
}

// -------------------------------------------------------------- SensorData

size_t encode(const SensorData& m, uint8_t* out, size_t cap) {
  if (!room(out, cap, SensorData::kPayloadLen)) return 0;
  put_i32(out + 0, m.left_ticks);
  put_i32(out + 4, m.right_ticks);
  put_u32(out + 8, m.t_ms);
  put_i16(out + 12, m.gyro_z_cdps);
  put_u16(out + 14, m.range_front_mm);
  put_u16(out + 16, m.range_left_mm);
  put_u16(out + 18, m.range_right_mm);
  return SensorData::kPayloadLen;
}

AckStatus decode(const uint8_t* p, size_t len, SensorData& out) {
  if (!exact(p, len, SensorData::kPayloadLen)) return AckStatus::BadPayload;
  out.left_ticks = get_i32(p + 0);
  out.right_ticks = get_i32(p + 4);
  out.t_ms = get_u32(p + 8);
  out.gyro_z_cdps = get_i16(p + 12);
  out.range_front_mm = get_u16(p + 14);
  out.range_left_mm = get_u16(p + 16);
  out.range_right_mm = get_u16(p + 18);
  return AckStatus::Ok;
}

// ------------------------------------------------------------------ Vitals

size_t encode(const Vitals& m, uint8_t* out, size_t cap) {
  if (!room(out, cap, Vitals::kPayloadLen)) return 0;
  out[0] = static_cast<uint8_t>(m.flags & vitals_flag::kDefinedMask);  // undefined bits go out as 0
  out[1] = m.heart_rate_bpm;
  out[2] = m.spo2_percent;
  put_i16(out + 3, m.temp_ir_cdeg);
  put_i16(out + 5, m.temp_contact_cdeg);
  return Vitals::kPayloadLen;
}

AckStatus decode(const uint8_t* p, size_t len, Vitals& out) {
  if (!exact(p, len, Vitals::kPayloadLen)) return AckStatus::BadPayload;
  out.flags = p[0];
  out.heart_rate_bpm = p[1];
  out.spo2_percent = p[2];
  out.temp_ir_cdeg = get_i16(p + 3);
  out.temp_contact_cdeg = get_i16(p + 5);
  return AckStatus::Ok;
}

// ------------------------------------------------------------------ Status

size_t encode(const Status& m, uint8_t* out, size_t cap) {
  if (!room(out, cap, Status::kPayloadLen)) return 0;
  put_u16(out + 0, static_cast<uint16_t>(m.flags & status_flag::kDefinedMask));  // reserved bits go out as 0
  put_u16(out + 2, m.battery_mv);
  return Status::kPayloadLen;
}

AckStatus decode(const uint8_t* p, size_t len, Status& out) {
  if (!exact(p, len, Status::kPayloadLen)) return AckStatus::BadPayload;
  out.flags = get_u16(p + 0);
  out.battery_mv = get_u16(p + 2);
  return AckStatus::Ok;
}

}  // namespace proto
