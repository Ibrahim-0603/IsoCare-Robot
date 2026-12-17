#include "frame.h"

#include <string.h>

namespace proto {

uint8_t checksum(const uint8_t* data, size_t len) {
  uint8_t x = 0;
  for (size_t i = 0; i < len; ++i) x ^= data[i];
  return x;
}

size_t build_frame(uint8_t type, const uint8_t* payload, uint8_t len,
                   uint8_t* out, size_t out_cap) {
  if (len > MAX_PAYLOAD) return 0;
  const size_t total = static_cast<size_t>(len) + FRAME_OVERHEAD;
  if (out == nullptr || out_cap < total) return 0;

  out[0] = SYNC;
  out[1] = type;
  out[2] = len;
  if (len > 0) memcpy(&out[3], payload, len);
  out[total - 1] = checksum(&out[1], static_cast<size_t>(len) + 2);  // TYPE, LEN, payload
  return total;
}

Parser::Parser(uint32_t interbyte_timeout_ms)
    : len_(0), last_byte_ms_(0), timeout_ms_(interbyte_timeout_ms), frame_(), stats_() {
  reset();
}

void Parser::reset() {
  len_ = 0;
  frame_ = Frame();
}

void Parser::drop_front(size_t n) {
  if (n >= len_) {
    len_ = 0;
    return;
  }
  memmove(buf_, buf_ + n, len_ - n);
  len_ -= n;
}

bool Parser::feed(uint8_t byte, uint32_t now_ms) {
  // Rule 5: a partial frame that stalls for too long is abandoned. The unsigned
  // subtraction is correct even when the millisecond counter wraps around.
  if (len_ > 0 && static_cast<uint32_t>(now_ms - last_byte_ms_) > timeout_ms_) {
    ++stats_.timeouts;
    len_ = 0;
  }
  last_byte_ms_ = now_ms;

  // Only reachable if the caller never drains with poll(): drop the oldest byte.
  if (len_ == kCapacity) {
    ++stats_.bytes_discarded;
    drop_front(1);
  }
  buf_[len_++] = byte;
  return scan();
}

bool Parser::poll() { return scan(); }

// Looks at the held bytes (buf_[0..len_)) and either delivers the first complete
// valid frame, or decides more bytes are needed. A failed candidate costs only
// its first (sync) byte, then the search restarts from the next byte, because
// 0xAA can legitimately appear inside a payload (protocol.md rule 4).
bool Parser::scan() {
  for (;;) {
    // 1. Throw away everything before the next sync byte.
    size_t skip = 0;
    while (skip < len_ && buf_[skip] != SYNC) ++skip;
    if (skip > 0) {
      stats_.bytes_discarded += skip;
      drop_front(skip);
    }

    // 2. Need SYNC, TYPE and LEN before anything can be judged.
    if (len_ < 3) return false;

    // 3. LEN above 32 means a corrupt candidate: drop the sync byte and rescan.
    const uint8_t payload_len = buf_[2];
    if (payload_len > MAX_PAYLOAD) {
      ++stats_.bad_length;
      ++stats_.bytes_discarded;
      drop_front(1);
      continue;
    }

    // 4. Wait for the whole candidate.
    const size_t total = static_cast<size_t>(payload_len) + FRAME_OVERHEAD;
    if (len_ < total) return false;

    // 5. Checksum covers TYPE, LEN and the payload.
    if (checksum(&buf_[1], static_cast<size_t>(payload_len) + 2) != buf_[total - 1]) {
      ++stats_.bad_checksum;
      ++stats_.bytes_discarded;
      drop_front(1);
      continue;
    }

    // 6. A valid frame. Keep any bytes after it for the next call.
    frame_.type = buf_[1];
    frame_.len = payload_len;
    if (payload_len > 0) memcpy(frame_.payload, &buf_[3], payload_len);
    drop_front(total);
    ++stats_.frames_ok;
    return true;
  }
}

}  // namespace proto
