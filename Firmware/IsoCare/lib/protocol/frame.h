// frame.h - serial frame layer for the IsoCare protocol (protocol.md section 2).
//
//   | SYNC 0xAA | TYPE | LEN | PAYLOAD (LEN bytes, 0..32) | CHK |
//
// CHK = XOR of TYPE, LEN and every payload byte (SYNC is NOT included).
// Total frame size = LEN + 4 bytes.
//
// This layer knows nothing about what a TYPE means. It only turns a byte stream
// into valid frames and a payload into a byte stream.
//
// Pure C++: no Arduino or ESP32 headers and no dynamic memory, so the same file
// is unit-tested on the PC and runs on the ESP32.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace proto {

constexpr uint8_t SYNC = 0xAA;
constexpr uint8_t MAX_PAYLOAD = 32;
constexpr size_t FRAME_OVERHEAD = 4;                         // SYNC + TYPE + LEN + CHK
constexpr size_t MAX_FRAME = MAX_PAYLOAD + FRAME_OVERHEAD;   // 36 bytes
constexpr uint32_t DEFAULT_INTERBYTE_TIMEOUT_MS = 50;        // protocol.md rule 5

// XOR of `len` bytes. To checksum a frame, pass a pointer to TYPE and len = LEN + 2.
uint8_t checksum(const uint8_t* data, size_t len);

// Writes a complete frame into `out`. Returns the number of bytes written
// (LEN + 4), or 0 if `len` > MAX_PAYLOAD or `out_cap` is too small.
// `payload` may be nullptr when len == 0.
size_t build_frame(uint8_t type, const uint8_t* payload, uint8_t len,
                   uint8_t* out, size_t out_cap);

// A received frame that passed the checksum.
struct Frame {
  uint8_t type;
  uint8_t len;
  uint8_t payload[MAX_PAYLOAD];
};

// Counters for bring-up: they tell you whether the wire is clean.
struct ParserStats {
  uint32_t frames_ok;       // valid frames delivered
  uint32_t bad_checksum;    // candidate frames rejected by the checksum
  uint32_t bad_length;      // candidate frames rejected because LEN > 32
  uint32_t timeouts;        // partial frames dropped by the inter-byte timeout
  uint32_t bytes_discarded; // bytes thrown away (before a sync byte, or a failed sync byte)
};

// Byte-by-byte parser.
//
// Usage (comms task):
//     if (parser.feed(byte, millis())) {
//       handle(parser.frame());
//       while (parser.poll()) handle(parser.frame());   // drain frames found by a resync
//     }
//
// Why poll(): when a candidate frame fails, the parser rescans the bytes it
// already holds (protocol.md rule 4), and that rescan can find more than one
// complete frame at once. feed() returns the first; poll() returns the rest.
class Parser {
 public:
  explicit Parser(uint32_t interbyte_timeout_ms = DEFAULT_INTERBYTE_TIMEOUT_MS);

  // Feed one received byte, with the current time in milliseconds.
  // Returns true if a complete valid frame is now available via frame().
  bool feed(uint8_t byte, uint32_t now_ms);

  // Look for another complete frame among bytes already held. No new byte.
  bool poll();

  // The most recent frame returned by feed() or poll(). Valid until the next call.
  const Frame& frame() const { return frame_; }

  const ParserStats& stats() const { return stats_; }
  size_t buffered() const { return len_; }   // bytes currently held (for tests)
  void reset();                              // forget everything, keep the counters

 private:
  static constexpr size_t kCapacity = 2 * MAX_FRAME;

  bool scan();                  // search buf_ for the first complete valid frame
  void drop_front(size_t n);    // remove n bytes from the front of buf_

  uint8_t buf_[kCapacity];
  size_t len_;
  uint32_t last_byte_ms_;
  uint32_t timeout_ms_;
  Frame frame_;
  ParserStats stats_;
};

}  // namespace proto
