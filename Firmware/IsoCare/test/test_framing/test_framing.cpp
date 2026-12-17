// Unit tests for lib/protocol/frame.{h,cpp}. Run on the PC with:  pio test -e native
#include <string.h>
#include <unity.h>

#include "frame.h"

using proto::Frame;
using proto::Parser;

// protocol.md section 9 test vectors.
static const uint8_t DRIVE_VEC[] = {0xAA, 0x01, 0x04, 0x00, 0xC8, 0x00, 0xC8, 0x05};
static const uint8_t DRAWER_VEC[] = {0xAA, 0x02, 0x03, 0x01, 0x01, 0x1E, 0x1F};
static const uint8_t ACK_VEC[] = {0xAA, 0x81, 0x02, 0x02, 0x00, 0x81};

// Collects every frame a parser delivers (draining with poll() like the comms task does).
struct Collector {
  static const int kMax = 64;
  Frame frames[kMax];
  int count = 0;
  void add(const Frame& f) {
    if (count < kMax) frames[count] = f;
    ++count;
  }
};

static void feed_bytes(Parser& p, const uint8_t* data, size_t n, uint32_t now, Collector& c) {
  for (size_t i = 0; i < n; ++i) {
    if (p.feed(data[i], now)) {
      c.add(p.frame());
      while (p.poll()) c.add(p.frame());
    }
  }
}

void setUp() {}
void tearDown() {}

// ---------------------------------------------------------------- building

void test_build_drive_cmd_vector() {
  const uint8_t payload[] = {0x00, 0xC8, 0x00, 0xC8};
  uint8_t out[proto::MAX_FRAME];
  size_t n = proto::build_frame(0x01, payload, 4, out, sizeof(out));
  TEST_ASSERT_EQUAL_UINT32(sizeof(DRIVE_VEC), n);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(DRIVE_VEC, out, n);
}

void test_build_drawer_cmd_vector() {
  const uint8_t payload[] = {0x01, 0x01, 0x1E};
  uint8_t out[proto::MAX_FRAME];
  size_t n = proto::build_frame(0x02, payload, 3, out, sizeof(out));
  TEST_ASSERT_EQUAL_UINT32(sizeof(DRAWER_VEC), n);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(DRAWER_VEC, out, n);
}

void test_build_ack_vector() {
  const uint8_t payload[] = {0x02, 0x00};
  uint8_t out[proto::MAX_FRAME];
  size_t n = proto::build_frame(0x81, payload, 2, out, sizeof(out));
  TEST_ASSERT_EQUAL_UINT32(sizeof(ACK_VEC), n);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(ACK_VEC, out, n);
}

void test_build_empty_payload() {
  uint8_t out[proto::MAX_FRAME];
  size_t n = proto::build_frame(0x7E, nullptr, 0, out, sizeof(out));
  const uint8_t expected[] = {0xAA, 0x7E, 0x00, 0x7E};
  TEST_ASSERT_EQUAL_UINT32(4, n);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, out, 4);
}

void test_build_rejects_bad_arguments() {
  uint8_t payload[33] = {0};
  uint8_t out[proto::MAX_FRAME];
  TEST_ASSERT_EQUAL_UINT32(0, proto::build_frame(0x01, payload, 33, out, sizeof(out)));  // LEN 33
  TEST_ASSERT_EQUAL_UINT32(0, proto::build_frame(0x01, payload, 4, out, 7));             // buffer too small
  TEST_ASSERT_EQUAL_UINT32(8, proto::build_frame(0x01, payload, 4, out, 8));             // exactly enough
}

// ----------------------------------------------------------------- parsing

static void expect_single_frame(const uint8_t* vec, size_t n, uint8_t type, const uint8_t* payload,
                                uint8_t len) {
  Parser p;
  Collector c;
  feed_bytes(p, vec, n, 0, c);
  TEST_ASSERT_EQUAL_INT(1, c.count);
  TEST_ASSERT_EQUAL_UINT8(type, c.frames[0].type);
  TEST_ASSERT_EQUAL_UINT8(len, c.frames[0].len);
  if (len > 0) TEST_ASSERT_EQUAL_UINT8_ARRAY(payload, c.frames[0].payload, len);  // Unity rejects len 0
  TEST_ASSERT_EQUAL_UINT32(1, p.stats().frames_ok);
  TEST_ASSERT_EQUAL_UINT32(0, p.stats().bad_checksum);
}

void test_parse_vectors() {
  const uint8_t drive[] = {0x00, 0xC8, 0x00, 0xC8};
  const uint8_t drawer[] = {0x01, 0x01, 0x1E};
  const uint8_t ack[] = {0x02, 0x00};
  expect_single_frame(DRIVE_VEC, sizeof(DRIVE_VEC), 0x01, drive, 4);
  expect_single_frame(DRAWER_VEC, sizeof(DRAWER_VEC), 0x02, drawer, 3);
  expect_single_frame(ACK_VEC, sizeof(ACK_VEC), 0x81, ack, 2);
}

void test_parse_empty_payload() {
  const uint8_t vec[] = {0xAA, 0x7E, 0x00, 0x7E};
  expect_single_frame(vec, sizeof(vec), 0x7E, nullptr, 0);
}

void test_parse_max_payload_with_sync_bytes_inside() {
  uint8_t payload[proto::MAX_PAYLOAD];
  for (int i = 0; i < proto::MAX_PAYLOAD; ++i) payload[i] = (i % 3 == 0) ? 0xAA : (uint8_t)i;
  uint8_t out[proto::MAX_FRAME];
  size_t n = proto::build_frame(0x42, payload, proto::MAX_PAYLOAD, out, sizeof(out));
  TEST_ASSERT_EQUAL_UINT32(proto::MAX_FRAME, n);
  expect_single_frame(out, n, 0x42, payload, proto::MAX_PAYLOAD);
}

void test_parse_payload_of_all_sync_bytes() {
  const uint8_t payload[] = {0xAA, 0xAA, 0x00};
  uint8_t out[proto::MAX_FRAME];
  size_t n = proto::build_frame(0x02, payload, 3, out, sizeof(out));
  expect_single_frame(out, n, 0x02, payload, 3);
}

void test_parse_back_to_back_frames() {
  uint8_t stream[64];
  size_t n = 0;
  for (int rep = 0; rep < 2; ++rep) {
    memcpy(stream + n, DRIVE_VEC, sizeof(DRIVE_VEC)); n += sizeof(DRIVE_VEC);
    memcpy(stream + n, DRAWER_VEC, sizeof(DRAWER_VEC)); n += sizeof(DRAWER_VEC);
    memcpy(stream + n, ACK_VEC, sizeof(ACK_VEC)); n += sizeof(ACK_VEC);
  }
  Parser p;
  Collector c;
  feed_bytes(p, stream, n, 0, c);
  TEST_ASSERT_EQUAL_INT(6, c.count);
  TEST_ASSERT_EQUAL_UINT8(0x01, c.frames[0].type);
  TEST_ASSERT_EQUAL_UINT8(0x02, c.frames[1].type);
  TEST_ASSERT_EQUAL_UINT8(0x81, c.frames[2].type);
  TEST_ASSERT_EQUAL_UINT8(0x81, c.frames[5].type);
  TEST_ASSERT_EQUAL_UINT32(0, p.stats().bad_checksum);
}

// ------------------------------------------------------------ bad input

void test_bad_checksum_gives_no_frame_then_recovers() {
  uint8_t bad[sizeof(DRAWER_VEC)];
  memcpy(bad, DRAWER_VEC, sizeof(bad));
  bad[sizeof(bad) - 1] ^= 0x01;  // corrupt the checksum

  Parser p;
  Collector c;
  feed_bytes(p, bad, sizeof(bad), 0, c);
  TEST_ASSERT_EQUAL_INT(0, c.count);
  TEST_ASSERT_EQUAL_UINT32(1, p.stats().bad_checksum);

  feed_bytes(p, DRAWER_VEC, sizeof(DRAWER_VEC), 0, c);  // the next good frame still parses
  TEST_ASSERT_EQUAL_INT(1, c.count);
  TEST_ASSERT_EQUAL_UINT8(0x02, c.frames[0].type);
}

void test_stray_sync_before_real_frame_is_recovered() {
  uint8_t stream[1 + sizeof(DRAWER_VEC)];
  stream[0] = 0xAA;  // a stray sync byte
  memcpy(stream + 1, DRAWER_VEC, sizeof(DRAWER_VEC));
  Parser p;
  Collector c;
  feed_bytes(p, stream, sizeof(stream), 0, c);
  TEST_ASSERT_EQUAL_INT(1, c.count);
  TEST_ASSERT_EQUAL_UINT8(0x02, c.frames[0].type);
  TEST_ASSERT_EQUAL_UINT8(0x1E, c.frames[0].payload[2]);
}

void test_stray_header_swallowing_a_real_frame_is_recovered() {
  // "AA 10 05" claims a 5-byte payload, so the candidate swallows the whole ACK frame
  // that follows and fails its checksum on the last byte. The rescan must then find the ACK.
  uint8_t stream[3 + sizeof(ACK_VEC)] = {0xAA, 0x10, 0x05};
  memcpy(stream + 3, ACK_VEC, sizeof(ACK_VEC));
  Parser p;
  Collector c;
  feed_bytes(p, stream, sizeof(stream), 0, c);
  TEST_ASSERT_EQUAL_INT(1, c.count);
  TEST_ASSERT_EQUAL_UINT8(0x81, c.frames[0].type);
  TEST_ASSERT_EQUAL_UINT32(1, p.stats().bad_checksum);
}

void test_len_33_is_rejected_and_rescanned() {
  uint8_t stream[3 + sizeof(ACK_VEC)] = {0xAA, 0x01, 33};  // LEN = 33 is corrupt
  memcpy(stream + 3, ACK_VEC, sizeof(ACK_VEC));
  Parser p;
  Collector c;
  feed_bytes(p, stream, sizeof(stream), 0, c);
  TEST_ASSERT_EQUAL_INT(1, c.count);
  TEST_ASSERT_EQUAL_UINT8(0x81, c.frames[0].type);
  TEST_ASSERT_EQUAL_UINT32(1, p.stats().bad_length);
}

void test_rescan_can_yield_several_frames_via_poll() {
  // A stray "AA 7F 20" claims 32 payload bytes. Those 32 bytes are really 8 small frames.
  // When the stray candidate fails its checksum on the 36th byte, the rescan finds all 8.
  uint8_t stream[36];
  stream[0] = 0xAA; stream[1] = 0x7F; stream[2] = 0x20;
  for (int k = 0; k < 8; ++k) {
    stream[3 + 4 * k] = 0xAA; stream[4 + 4 * k] = 0x05; stream[5 + 4 * k] = 0x00; stream[6 + 4 * k] = 0x05;
  }
  stream[35] = proto::checksum(&stream[1], 34) ^ 0x55;  // deliberately wrong checksum

  Parser p;
  for (int i = 0; i < 35; ++i) TEST_ASSERT_FALSE(p.feed(stream[i], 0));
  TEST_ASSERT_TRUE(p.feed(stream[35], 0));  // first frame
  int frames = 1;
  while (p.poll()) ++frames;
  TEST_ASSERT_EQUAL_INT(8, frames);
  TEST_ASSERT_EQUAL_UINT8(0x05, p.frame().type);
  TEST_ASSERT_EQUAL_UINT32(1, p.stats().bad_checksum);
}

// --------------------------------------------------------------- timeout

void test_partial_frame_dropped_after_timeout() {
  Parser p;
  Collector c;
  feed_bytes(p, DRAWER_VEC, 4, 100, c);                  // first four bytes at t = 100 ms
  feed_bytes(p, DRAWER_VEC + 4, 3, 300, c);              // the rest 200 ms later
  TEST_ASSERT_EQUAL_INT(0, c.count);                     // abandoned, not stitched together
  TEST_ASSERT_EQUAL_UINT32(1, p.stats().timeouts);
}

void test_gap_shorter_than_timeout_is_fine() {
  Parser p;
  Collector c;
  feed_bytes(p, DRAWER_VEC, 4, 100, c);
  feed_bytes(p, DRAWER_VEC + 4, 3, 110, c);              // only 10 ms later
  TEST_ASSERT_EQUAL_INT(1, c.count);
  TEST_ASSERT_EQUAL_UINT32(0, p.stats().timeouts);
}

void test_timeout_survives_millisecond_counter_wrap() {
  Parser p;
  Collector c;
  feed_bytes(p, DRAWER_VEC, 4, 0xFFFFFFF0u, c);          // just before the 32-bit wrap
  feed_bytes(p, DRAWER_VEC + 4, 3, 0x00000005u, c);      // 21 ms later, after the wrap
  TEST_ASSERT_EQUAL_INT(1, c.count);
  TEST_ASSERT_EQUAL_UINT32(0, p.stats().timeouts);
}

// ------------------------------------------------------------------ fuzz

static uint32_t lcg_state = 12345;
static uint8_t lcg_byte() {
  lcg_state = lcg_state * 1664525u + 1013904223u;
  return (uint8_t)(lcg_state >> 24);
}

void test_garbage_never_breaks_the_parser() {
  Parser p;
  Collector c;
  uint32_t now = 0;
  for (int i = 0; i < 20000; ++i) {
    ++now;  // 1 ms per byte, so the timeout never fires
    p.feed(lcg_byte(), now);
    TEST_ASSERT_TRUE(p.buffered() <= 2 * proto::MAX_FRAME);
  }
  // After garbage, valid frames get through (the first few may be absorbed while a
  // garbage candidate finishes; protocol traffic is continuous, so that is expected).
  int acks = 0;
  for (int rep = 0; rep < 30; ++rep) {
    Collector one;
    feed_bytes(p, ACK_VEC, sizeof(ACK_VEC), ++now, one);
    for (int k = 0; k < one.count && k < Collector::kMax; ++k)
      if (one.frames[k].type == 0x81 && one.frames[k].len == 2 && one.frames[k].payload[0] == 0x02 &&
          one.frames[k].payload[1] == 0x00)
        ++acks;
  }
  TEST_ASSERT_TRUE_MESSAGE(acks >= 20, "valid frames should be recovered after garbage");
}

void test_valid_stream_with_random_corruption_never_emits_a_corrupt_frame() {
  // Flip one random byte in each frame; any frame that IS delivered must carry the
  // exact original payload (a corrupted payload must never get through as valid).
  Parser p;
  uint32_t now = 0;
  int delivered = 0, corrupt_delivered = 0;
  for (int rep = 0; rep < 2000; ++rep) {
    uint8_t f[sizeof(DRIVE_VEC)];
    memcpy(f, DRIVE_VEC, sizeof(f));
    f[lcg_byte() % sizeof(f)] ^= (uint8_t)(1 + lcg_byte() % 255);
    for (size_t i = 0; i < sizeof(f); ++i) {
      ++now;
      if (p.feed(f[i], now)) {
        do {
          ++delivered;
          const Frame& fr = p.frame();
          bool same = fr.type == 0x01 && fr.len == 4 && fr.payload[0] == 0x00 && fr.payload[1] == 0xC8 &&
                      fr.payload[2] == 0x00 && fr.payload[3] == 0xC8;
          if (!same) ++corrupt_delivered;
        } while (p.poll());
      }
    }
  }
  // A single flipped byte is always caught by an XOR checksum, so nothing corrupt gets through
  // as long as the stream is not mis-framed by the flip. We assert the strong property directly.
  TEST_ASSERT_EQUAL_INT(0, corrupt_delivered);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_build_drive_cmd_vector);
  RUN_TEST(test_build_drawer_cmd_vector);
  RUN_TEST(test_build_ack_vector);
  RUN_TEST(test_build_empty_payload);
  RUN_TEST(test_build_rejects_bad_arguments);
  RUN_TEST(test_parse_vectors);
  RUN_TEST(test_parse_empty_payload);
  RUN_TEST(test_parse_max_payload_with_sync_bytes_inside);
  RUN_TEST(test_parse_payload_of_all_sync_bytes);
  RUN_TEST(test_parse_back_to_back_frames);
  RUN_TEST(test_bad_checksum_gives_no_frame_then_recovers);
  RUN_TEST(test_stray_sync_before_real_frame_is_recovered);
  RUN_TEST(test_stray_header_swallowing_a_real_frame_is_recovered);
  RUN_TEST(test_len_33_is_rejected_and_rescanned);
  RUN_TEST(test_rescan_can_yield_several_frames_via_poll);
  RUN_TEST(test_partial_frame_dropped_after_timeout);
  RUN_TEST(test_gap_shorter_than_timeout_is_fine);
  RUN_TEST(test_timeout_survives_millisecond_counter_wrap);
  RUN_TEST(test_garbage_never_breaks_the_parser);
  RUN_TEST(test_valid_stream_with_random_corruption_never_emits_a_corrupt_frame);
  return UNITY_END();
}
