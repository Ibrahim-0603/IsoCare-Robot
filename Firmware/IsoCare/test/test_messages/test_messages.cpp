// Unit tests for lib/protocol/wire.h and message.{h,cpp}. Run on the PC with: pio test -e native
//
// The golden frames in golden_frames.h were produced by the Python codec
// (tools/gen_golden.py), so passing here means the C++ and the ROS side agree byte for byte.
#include <string.h>
#include <unity.h>

#include "golden_frames.h"
#include "message.h"
#include "wire.h"

using namespace proto;

#define COUNT_OF(a) (sizeof(a) / sizeof((a)[0]))

void setUp() {}
void tearDown() {}

static bool is_ok(AckStatus s) { return s == AckStatus::Ok; }

// ------------------------------------------------------------------ wire.h

void test_wire_put_big_endian() {
  uint8_t b[4];
  put_u16(b, 0x1234);
  TEST_ASSERT_EQUAL_HEX8(0x12, b[0]);
  TEST_ASSERT_EQUAL_HEX8(0x34, b[1]);
  put_u32(b, 0xDEADBEEFu);
  const uint8_t want[] = {0xDE, 0xAD, 0xBE, 0xEF};
  TEST_ASSERT_EQUAL_UINT8_ARRAY(want, b, 4);
}

void test_wire_signed_is_twos_complement() {
  uint8_t b[4];
  put_i16(b, -2);
  TEST_ASSERT_EQUAL_HEX8(0xFF, b[0]);
  TEST_ASSERT_EQUAL_HEX8(0xFE, b[1]);
  put_i32(b, INT32_MIN);
  const uint8_t want[] = {0x80, 0x00, 0x00, 0x00};
  TEST_ASSERT_EQUAL_UINT8_ARRAY(want, b, 4);
}

void test_wire_get_inverts_put() {
  uint8_t b[4];
  const int16_t i16s[] = {0, 1, -1, 32767, -32768, 200, -200};
  for (int16_t v : i16s) { put_i16(b, v); TEST_ASSERT_EQUAL_INT16(v, get_i16(b)); }
  const int32_t i32s[] = {0, 1, -1, INT32_MAX, INT32_MIN, 123456, -123456};
  for (int32_t v : i32s) { put_i32(b, v); TEST_ASSERT_EQUAL_INT32(v, get_i32(b)); }
  const uint32_t u32s[] = {0u, 1u, 0xFFFFFFFFu, 0x01020304u};
  for (uint32_t v : u32s) { put_u32(b, v); TEST_ASSERT_EQUAL_UINT32(v, get_u32(b)); }
  const uint16_t u16s[] = {0, 1, 0xFFFF, 0x0102};
  for (uint16_t v : u16s) { put_u16(b, v); TEST_ASSERT_EQUAL_UINT16(v, get_u16(b)); }
}

// ----------------------------------------------- golden frames, per message

void test_drive_matches_golden() {
  for (size_t i = 0; i < COUNT_OF(GOLDEN_DRIVE); ++i) {
    const GoldenDrive& g = GOLDEN_DRIVE[i];
    uint8_t out[MAX_FRAME];
    const size_t n = build_message_frame(DriveCmd{g.left_mmps, g.right_mmps}, out, sizeof(out));
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(sizeof(g.frame), n, g.name);
    TEST_ASSERT_EQUAL_UINT8_ARRAY_MESSAGE(g.frame, out, n, g.name);

    DriveCmd d{};
    TEST_ASSERT_TRUE_MESSAGE(is_ok(decode(g.frame + 3, g.frame[2], d)), g.name);
    TEST_ASSERT_EQUAL_INT16_MESSAGE(g.left_mmps, d.left_mmps, g.name);
    TEST_ASSERT_EQUAL_INT16_MESSAGE(g.right_mmps, d.right_mmps, g.name);
  }
}

void test_system_matches_golden() {
  for (size_t i = 0; i < COUNT_OF(GOLDEN_SYSTEM); ++i) {
    const GoldenSystem& g = GOLDEN_SYSTEM[i];
    uint8_t out[MAX_FRAME];
    const size_t n =
        build_message_frame(SystemCmd{static_cast<SystemCommand>(g.command)}, out, sizeof(out));
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(sizeof(g.frame), n, g.name);
    TEST_ASSERT_EQUAL_UINT8_ARRAY_MESSAGE(g.frame, out, n, g.name);

    SystemCmd d{};
    TEST_ASSERT_TRUE_MESSAGE(is_ok(decode(g.frame + 3, g.frame[2], d)), g.name);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(g.command, static_cast<uint8_t>(d.command), g.name);
  }
}

void test_ack_matches_golden() {
  for (size_t i = 0; i < COUNT_OF(GOLDEN_ACK); ++i) {
    const GoldenAck& g = GOLDEN_ACK[i];
    uint8_t out[MAX_FRAME];
    const size_t n =
        build_message_frame(Ack{g.acked_type, static_cast<AckStatus>(g.status)}, out, sizeof(out));
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(sizeof(g.frame), n, g.name);
    TEST_ASSERT_EQUAL_UINT8_ARRAY_MESSAGE(g.frame, out, n, g.name);

    Ack d{};
    TEST_ASSERT_TRUE_MESSAGE(is_ok(decode(g.frame + 3, g.frame[2], d)), g.name);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(g.acked_type, d.acked_type, g.name);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(g.status, static_cast<uint8_t>(d.status), g.name);
  }
}

void test_sensor_data_matches_golden() {
  for (size_t i = 0; i < COUNT_OF(GOLDEN_SENSOR); ++i) {
    const GoldenSensor& g = GOLDEN_SENSOR[i];
    uint8_t out[MAX_FRAME];
    const SensorData m{g.left_ticks, g.right_ticks, g.t_ms, g.gyro_z_cdps,
                       g.front_mm,   g.left_mm,     g.right_mm};
    const size_t n = build_message_frame(m, out, sizeof(out));
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(sizeof(g.frame), n, g.name);
    TEST_ASSERT_EQUAL_UINT8_ARRAY_MESSAGE(g.frame, out, n, g.name);

    SensorData d{};
    TEST_ASSERT_TRUE_MESSAGE(is_ok(decode(g.frame + 3, g.frame[2], d)), g.name);
    TEST_ASSERT_EQUAL_INT32_MESSAGE(g.left_ticks, d.left_ticks, g.name);
    TEST_ASSERT_EQUAL_INT32_MESSAGE(g.right_ticks, d.right_ticks, g.name);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(g.t_ms, d.t_ms, g.name);
    TEST_ASSERT_EQUAL_INT16_MESSAGE(g.gyro_z_cdps, d.gyro_z_cdps, g.name);
    TEST_ASSERT_EQUAL_UINT16_MESSAGE(g.front_mm, d.range_front_mm, g.name);
    TEST_ASSERT_EQUAL_UINT16_MESSAGE(g.left_mm, d.range_left_mm, g.name);
    TEST_ASSERT_EQUAL_UINT16_MESSAGE(g.right_mm, d.range_right_mm, g.name);
  }
}

void test_status_matches_golden() {
  for (size_t i = 0; i < COUNT_OF(GOLDEN_STATUS); ++i) {
    const GoldenStatus& g = GOLDEN_STATUS[i];
    uint8_t out[MAX_FRAME];
    const size_t n = build_message_frame(Status{g.flags, g.battery_mv}, out, sizeof(out));
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(sizeof(g.frame), n, g.name);
    TEST_ASSERT_EQUAL_UINT8_ARRAY_MESSAGE(g.frame, out, n, g.name);

    Status d{};
    TEST_ASSERT_TRUE_MESSAGE(is_ok(decode(g.frame + 3, g.frame[2], d)), g.name);
    TEST_ASSERT_EQUAL_UINT16_MESSAGE(g.flags, d.flags, g.name);
    TEST_ASSERT_EQUAL_UINT16_MESSAGE(g.battery_mv, d.battery_mv, g.name);
  }
}

void test_measure_matches_golden() {
  for (size_t i = 0; i < COUNT_OF(GOLDEN_MEASURE); ++i) {
    const GoldenMeasure& g = GOLDEN_MEASURE[i];
    uint8_t out[MAX_FRAME];
    const size_t n = build_message_frame(MeasureCmd{static_cast<MeasureAction>(g.action), g.sensor_mask}, out, sizeof(out));
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(sizeof(g.frame), n, g.name);
    TEST_ASSERT_EQUAL_UINT8_ARRAY_MESSAGE(g.frame, out, n, g.name);

    MeasureCmd d{};
    TEST_ASSERT_TRUE_MESSAGE(is_ok(decode(g.frame + 3, g.frame[2], d)), g.name);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(g.action, static_cast<uint8_t>(d.action), g.name);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(g.sensor_mask, d.sensor_mask, g.name);
  }
}

void test_vitals_matches_golden() {
  for (size_t i = 0; i < COUNT_OF(GOLDEN_VITALS); ++i) {
    const GoldenVitals& g = GOLDEN_VITALS[i];
    uint8_t out[MAX_FRAME];
    const size_t n = build_message_frame(Vitals{g.flags, g.hr, g.spo2, g.temp_ir, g.temp_contact}, out, sizeof(out));
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(sizeof(g.frame), n, g.name);
    TEST_ASSERT_EQUAL_UINT8_ARRAY_MESSAGE(g.frame, out, n, g.name);

    Vitals d{};
    TEST_ASSERT_TRUE_MESSAGE(is_ok(decode(g.frame + 3, g.frame[2], d)), g.name);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(g.flags, d.flags, g.name);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(g.hr, d.heart_rate_bpm, g.name);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(g.spo2, d.spo2_percent, g.name);
    TEST_ASSERT_EQUAL_INT16_MESSAGE(g.temp_ir, d.temp_ir_cdeg, g.name);
    TEST_ASSERT_EQUAL_INT16_MESSAGE(g.temp_contact, d.temp_contact_cdeg, g.name);
  }
}

// The three vectors printed in protocol.md section 9 that belong to this slice.
void test_protocol_md_vectors() {
  uint8_t out[MAX_FRAME];
  const uint8_t drive[] = {0xAA, 0x01, 0x04, 0x00, 0xC8, 0x00, 0xC8, 0x05};
  size_t n = build_message_frame(DriveCmd{200, 200}, out, sizeof(out));
  TEST_ASSERT_EQUAL_UINT32(sizeof(drive), n);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(drive, out, n);

  const uint8_t ack[] = {0xAA, 0x81, 0x02, 0x02, 0x00, 0x81};
  n = build_message_frame(Ack{0x02, AckStatus::Ok}, out, sizeof(out));
  TEST_ASSERT_EQUAL_UINT32(sizeof(ack), n);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(ack, out, n);
}

// -------------------------------------------------------- rejecting bad input

// A payload one byte short, one byte long, or empty must be refused for every message.
template <typename Msg>
static void expect_length_checked(const char* name) {
  uint8_t payload[MAX_PAYLOAD] = {0};
  payload[0] = 1;  // keep value fields plausible (SystemCmd, Ack status)
  Msg m{};
  const size_t good = Msg::kPayloadLen;
  TEST_ASSERT_TRUE_MESSAGE(is_ok(decode(payload, good, m)), name);
  TEST_ASSERT_TRUE_MESSAGE(decode(payload, good - 1, m) == AckStatus::BadPayload, name);
  TEST_ASSERT_TRUE_MESSAGE(decode(payload, good + 1, m) == AckStatus::BadPayload, name);
  TEST_ASSERT_TRUE_MESSAGE(decode(payload, 0, m) == AckStatus::BadPayload, name);
  TEST_ASSERT_TRUE_MESSAGE(decode(nullptr, good, m) == AckStatus::BadPayload, name);
}

void test_decode_checks_exact_length() {
  expect_length_checked<DriveCmd>("DriveCmd");
  expect_length_checked<MeasureCmd>("MeasureCmd");
  expect_length_checked<SystemCmd>("SystemCmd");
  expect_length_checked<Ack>("Ack");
  expect_length_checked<SensorData>("SensorData");
  expect_length_checked<Vitals>("Vitals");
  expect_length_checked<Status>("Status");
}

void test_system_cmd_rejects_unknown_values() {
  SystemCmd m{};
  const uint8_t bad[] = {0x00, 0x04, 0x7F, 0xFF};
  for (uint8_t v : bad) TEST_ASSERT_TRUE(decode(&v, 1, m) == AckStatus::BadPayload);
  const uint8_t good[] = {0x01, 0x02, 0x03};
  for (uint8_t v : good) TEST_ASSERT_TRUE(is_ok(decode(&v, 1, m)));
}

void test_measure_cmd_rejects_unknown_action_and_mask_bits() {
  MeasureCmd m{};
  const uint8_t bad_action[] = {0x02, 0x01};
  TEST_ASSERT_TRUE(decode(bad_action, 2, m) == AckStatus::BadPayload);
  const uint8_t bad_action2[] = {0xFF, 0x01};
  TEST_ASSERT_TRUE(decode(bad_action2, 2, m) == AckStatus::BadPayload);
  const uint8_t bad_mask[] = {0x01, 0x08};     // bit 3 does not exist
  TEST_ASSERT_TRUE(decode(bad_mask, 2, m) == AckStatus::BadPayload);
  const uint8_t bad_mask2[] = {0x01, 0xF1};
  TEST_ASSERT_TRUE(decode(bad_mask2, 2, m) == AckStatus::BadPayload);
  const uint8_t good[][2] = {{0x00, 0x00}, {0x01, 0x07}, {0x01, 0x01}, {0x00, 0x04}};
  for (const auto& g : good) TEST_ASSERT_TRUE(is_ok(decode(g, 2, m)));
}

void test_vitals_undefined_flag_bits_are_sent_as_zero() {
  uint8_t out[16];
  TEST_ASSERT_EQUAL_UINT32(7, encode(Vitals{0xFF, 1, 2, 3, 4}, out, sizeof(out)));
  TEST_ASSERT_EQUAL_UINT8(0x1F, out[0]);
}

void test_ack_rejects_unknown_status() {
  Ack m{0x55, AckStatus::Busy};
  const uint8_t bad[] = {0x02, 0x05};  // status 5 does not exist
  TEST_ASSERT_TRUE(decode(bad, 2, m) == AckStatus::BadPayload);
  TEST_ASSERT_EQUAL_UINT8(0x55, m.acked_type);                      // untouched on failure
  TEST_ASSERT_TRUE(m.status == AckStatus::Busy);
}

void test_failed_decode_leaves_output_untouched() {
  DriveCmd m{111, -222};
  const uint8_t shortp[] = {0x00, 0xC8, 0x00};
  TEST_ASSERT_TRUE(decode(shortp, sizeof(shortp), m) == AckStatus::BadPayload);
  TEST_ASSERT_EQUAL_INT16(111, m.left_mmps);
  TEST_ASSERT_EQUAL_INT16(-222, m.right_mmps);
}

void test_status_reserved_bits_are_sent_as_zero() {
  uint8_t out[8];
  TEST_ASSERT_EQUAL_UINT32(4, encode(Status{0xFFFF, 1000}, out, sizeof(out)));
  TEST_ASSERT_EQUAL_HEX8(0x00, out[0]);   // bits 8..15 cleared
  TEST_ASSERT_EQUAL_HEX8(0xFF, out[1]);   // bits 0..7 kept
}

void test_encode_refuses_small_buffers() {
  uint8_t out[24];
  TEST_ASSERT_EQUAL_UINT32(0, encode(DriveCmd{1, 2}, out, 3));
  TEST_ASSERT_EQUAL_UINT32(0, encode(SystemCmd{SystemCommand::ClearFault}, out, 0));
  TEST_ASSERT_EQUAL_UINT32(0, encode(Ack{2, AckStatus::Ok}, out, 1));
  TEST_ASSERT_EQUAL_UINT32(0, encode(SensorData{}, out, 19));
  TEST_ASSERT_EQUAL_UINT32(0, encode(Status{}, out, 3));
  TEST_ASSERT_EQUAL_UINT32(0, encode(DriveCmd{1, 2}, nullptr, 8));
  TEST_ASSERT_EQUAL_UINT32(20, encode(SensorData{}, out, 20));          // exactly enough
  TEST_ASSERT_EQUAL_UINT32(0, build_message_frame(SensorData{}, out, 23));  // frame needs 24
  TEST_ASSERT_EQUAL_UINT32(24, build_message_frame(SensorData{}, out, 24));
}

void test_command_type_check() {
  for (int t = 0x01; t <= 0x04; ++t) TEST_ASSERT_TRUE(is_command_type(static_cast<uint8_t>(t)));
  const uint8_t not_commands[] = {0x00, 0x05, 0x7F, 0x81, 0x82, 0x85, 0xFF};
  for (uint8_t t : not_commands) TEST_ASSERT_FALSE(is_command_type(t));
}

// ------------------------------------------- the whole wire path, end to end

// Frame bytes -> Parser -> decode: what the comms task will actually do.
template <typename Msg>
static bool via_parser(const uint8_t* frame, size_t n, Msg& out) {
  Parser p;
  bool got = false;
  for (size_t i = 0; i < n; ++i) got = p.feed(frame[i], 0) || got;
  if (!got || p.frame().type != static_cast<uint8_t>(Msg::kType)) return false;
  return is_ok(decode(p.frame().payload, p.frame().len, out));
}

void test_measure_and_vitals_survive_the_parser() {
  for (size_t i = 0; i < COUNT_OF(GOLDEN_MEASURE); ++i) {
    MeasureCmd d{};
    TEST_ASSERT_TRUE_MESSAGE(via_parser(GOLDEN_MEASURE[i].frame, sizeof(GOLDEN_MEASURE[i].frame), d), GOLDEN_MEASURE[i].name);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(GOLDEN_MEASURE[i].sensor_mask, d.sensor_mask, GOLDEN_MEASURE[i].name);
  }
  for (size_t i = 0; i < COUNT_OF(GOLDEN_VITALS); ++i) {
    Vitals d{};
    TEST_ASSERT_TRUE_MESSAGE(via_parser(GOLDEN_VITALS[i].frame, sizeof(GOLDEN_VITALS[i].frame), d), GOLDEN_VITALS[i].name);
    TEST_ASSERT_EQUAL_INT16_MESSAGE(GOLDEN_VITALS[i].temp_ir, d.temp_ir_cdeg, GOLDEN_VITALS[i].name);
  }
}

void test_golden_frames_survive_the_parser() {
  for (size_t i = 0; i < COUNT_OF(GOLDEN_DRIVE); ++i) {
    DriveCmd d{};
    TEST_ASSERT_TRUE_MESSAGE(via_parser(GOLDEN_DRIVE[i].frame, sizeof(GOLDEN_DRIVE[i].frame), d),
                             GOLDEN_DRIVE[i].name);
    TEST_ASSERT_EQUAL_INT16_MESSAGE(GOLDEN_DRIVE[i].left_mmps, d.left_mmps, GOLDEN_DRIVE[i].name);
  }
  for (size_t i = 0; i < COUNT_OF(GOLDEN_SYSTEM); ++i) {
    SystemCmd d{};
    TEST_ASSERT_TRUE_MESSAGE(via_parser(GOLDEN_SYSTEM[i].frame, sizeof(GOLDEN_SYSTEM[i].frame), d),
                             GOLDEN_SYSTEM[i].name);
  }
  for (size_t i = 0; i < COUNT_OF(GOLDEN_ACK); ++i) {
    Ack d{};
    TEST_ASSERT_TRUE_MESSAGE(via_parser(GOLDEN_ACK[i].frame, sizeof(GOLDEN_ACK[i].frame), d),
                             GOLDEN_ACK[i].name);
  }
  for (size_t i = 0; i < COUNT_OF(GOLDEN_SENSOR); ++i) {
    SensorData d{};
    TEST_ASSERT_TRUE_MESSAGE(via_parser(GOLDEN_SENSOR[i].frame, sizeof(GOLDEN_SENSOR[i].frame), d),
                             GOLDEN_SENSOR[i].name);
    TEST_ASSERT_EQUAL_INT32_MESSAGE(GOLDEN_SENSOR[i].left_ticks, d.left_ticks, GOLDEN_SENSOR[i].name);
  }
  for (size_t i = 0; i < COUNT_OF(GOLDEN_STATUS); ++i) {
    Status d{};
    TEST_ASSERT_TRUE_MESSAGE(via_parser(GOLDEN_STATUS[i].frame, sizeof(GOLDEN_STATUS[i].frame), d),
                             GOLDEN_STATUS[i].name);
    TEST_ASSERT_EQUAL_UINT16_MESSAGE(GOLDEN_STATUS[i].battery_mv, d.battery_mv, GOLDEN_STATUS[i].name);
  }
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_wire_put_big_endian);
  RUN_TEST(test_wire_signed_is_twos_complement);
  RUN_TEST(test_wire_get_inverts_put);
  RUN_TEST(test_drive_matches_golden);
  RUN_TEST(test_system_matches_golden);
  RUN_TEST(test_ack_matches_golden);
  RUN_TEST(test_sensor_data_matches_golden);
  RUN_TEST(test_status_matches_golden);
  RUN_TEST(test_measure_matches_golden);
  RUN_TEST(test_vitals_matches_golden);
  RUN_TEST(test_protocol_md_vectors);
  RUN_TEST(test_decode_checks_exact_length);
  RUN_TEST(test_system_cmd_rejects_unknown_values);
  RUN_TEST(test_measure_cmd_rejects_unknown_action_and_mask_bits);
  RUN_TEST(test_vitals_undefined_flag_bits_are_sent_as_zero);
  RUN_TEST(test_ack_rejects_unknown_status);
  RUN_TEST(test_failed_decode_leaves_output_untouched);
  RUN_TEST(test_status_reserved_bits_are_sent_as_zero);
  RUN_TEST(test_encode_refuses_small_buffers);
  RUN_TEST(test_command_type_check);
  RUN_TEST(test_golden_frames_survive_the_parser);
  RUN_TEST(test_measure_and_vitals_survive_the_parser);
  return UNITY_END();
}
