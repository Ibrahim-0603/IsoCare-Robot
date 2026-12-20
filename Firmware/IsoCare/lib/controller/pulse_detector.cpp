#include "pulse_detector.h"

namespace ctl {

namespace {
constexpr uint32_t kBlockMs = 1600;    // longer than the slowest beat interval (1.5 s), so a block always holds a beat
constexpr uint16_t kRailLow = 4;       // a sample this low or lower is stuck at the bottom rail
constexpr uint16_t kRailHigh = 4090;   // ... and this high or higher at the top rail
constexpr uint8_t kMaxRailSamples = 5; // more than this in two blocks: saturated, not a pulse
constexpr uint32_t kQuietMinMs = 150;  // after a beat, ignore the signal this long (before an interval is known)
}  // namespace

PulseDetector::PulseDetector(const PulseConfig& cfg) : c_(cfg) { reset(); }

void PulseDetector::reset() {
  started_ = false;
  now_ms_ = 0;
  filt_ = 0.0f;
  block_start_ms_ = 0;
  cur_min_ = cur_max_ = 0.0f;
  prev_amp_ = 0.0f;
  cur_rail_ = prev_rail_ = 0;
  finger_ = false;
  thresh_ = peak_ = trough_ = 2048.0f;
  pulse_high_ = false;
  have_beat_ = false;
  last_beat_ms_ = 0;
  last_ibi_ms_ = 0;
  ibi_count_ = 0;
  ibi_next_ = 0;
  for (uint8_t i = 0; i < kMaxIbis; ++i) ibi_[i] = 0;
}

void PulseDetector::restart_beats(float threshold) {
  thresh_ = peak_ = trough_ = threshold;
  pulse_high_ = false;
  have_beat_ = false;
  last_ibi_ms_ = 0;
  ibi_count_ = 0;
  ibi_next_ = 0;
}

void PulseDetector::push_ibi(uint32_t ibi_ms) {
  ibi_[ibi_next_] = ibi_ms;
  ibi_next_ = static_cast<uint8_t>((ibi_next_ + 1) % kMaxIbis);
  if (ibi_count_ < kMaxIbis) ++ibi_count_;
  last_ibi_ms_ = ibi_ms;
}

void PulseDetector::add_sample(uint16_t raw, uint32_t now_ms) {
  if (!started_) {
    started_ = true;
    filt_ = raw;
    block_start_ms_ = now_ms;
    cur_min_ = cur_max_ = filt_;
  }
  now_ms_ = now_ms;
  filt_ += (static_cast<float>(raw) - filt_) * 0.25f;   // low-pass, about 8 Hz at 200 samples/s

  // ---- finger: the size of the signal over the last one to two seconds
  if (static_cast<uint32_t>(now_ms - block_start_ms_) >= kBlockMs) {
    prev_amp_ = cur_max_ - cur_min_;
    prev_rail_ = cur_rail_;
    cur_min_ = cur_max_ = filt_;
    cur_rail_ = 0;
    block_start_ms_ = now_ms;
  }
  if (filt_ < cur_min_) cur_min_ = filt_;
  if (filt_ > cur_max_) cur_max_ = filt_;
  if (raw <= kRailLow || raw >= kRailHigh) {
    if (cur_rail_ < 255) ++cur_rail_;
  }

  const float cur_amp = cur_max_ - cur_min_;
  const float amp = cur_amp > prev_amp_ ? cur_amp : prev_amp_;
  const bool finger_now = amp >= c_.min_amplitude && amp <= c_.max_amplitude &&
                          (cur_rail_ + prev_rail_) <= kMaxRailSamples;

  if (finger_now && !finger_) {
    finger_ = true;
    restart_beats((cur_min_ + cur_max_) * 0.5f);   // start with the threshold in the middle of what we see
  } else if (!finger_now && finger_) {
    finger_ = false;
    restart_beats((cur_min_ + cur_max_) * 0.5f);
  }
  if (!finger_) return;

  // ---- beats: the signal rising through an adaptive threshold
  const uint32_t since_beat = have_beat_ ? static_cast<uint32_t>(now_ms - last_beat_ms_) : 0xFFFFFFFFu;
  const uint32_t quiet = last_ibi_ms_ != 0 ? last_ibi_ms_ * 3 / 5 : kQuietMinMs;   // skip the dicrotic notch

  if (filt_ < thresh_ && since_beat > quiet) {
    if (filt_ < trough_) trough_ = filt_;
  }
  if (filt_ > thresh_ && filt_ > peak_) peak_ = filt_;

  if (!pulse_high_ && filt_ > thresh_ && since_beat > c_.min_ibi_ms) {
    pulse_high_ = true;
    if (have_beat_) {
      if (since_beat <= c_.max_ibi_ms) {
        push_ibi(since_beat);
      } else {
        ibi_count_ = 0;       // too long since the last beat: the intervals so far mean nothing
        ibi_next_ = 0;
        last_ibi_ms_ = 0;
      }
    }
    last_beat_ms_ = now_ms;
    have_beat_ = true;
  }

  if (pulse_high_ && filt_ < thresh_) {
    pulse_high_ = false;
    const float swing = peak_ - trough_;
    if (swing > 0.0f) thresh_ = trough_ + swing * 0.5f;
    peak_ = trough_ = thresh_;
  }

  if (have_beat_ && static_cast<uint32_t>(now_ms - last_beat_ms_) > c_.lost_beat_ms) {
    restart_beats((cur_min_ + cur_max_) * 0.5f);
  }
}

PulseResult PulseDetector::result() const {
  PulseResult r{finger_, false, 0};
  if (!finger_ || ibi_count_ < c_.ibis_needed || ibi_count_ == 0) return r;

  uint32_t sum = 0, lo = 0xFFFFFFFFu, hi = 0;
  for (uint8_t i = 0; i < ibi_count_; ++i) {
    sum += ibi_[i];
    if (ibi_[i] < lo) lo = ibi_[i];
    if (ibi_[i] > hi) hi = ibi_[i];
  }
  const uint32_t mean = sum / ibi_count_;
  if (mean == 0) return r;
  // Beats have stopped coming (the finger came off, or the signal is lost): the old average is stale.
  if (have_beat_ && static_cast<uint32_t>(now_ms_ - last_beat_ms_) > mean * 2 + 300) return r;
  if ((hi - lo) * 100u > mean * c_.max_spread_pct) return r;   // the intervals disagree: noise, not a pulse

  const uint32_t bpm = (60000u + mean / 2) / mean;
  if (bpm < 20 || bpm > 255) return r;
  r.hr_valid = true;
  r.bpm = static_cast<uint8_t>(bpm);
  return r;
}

}  // namespace ctl
