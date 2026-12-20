// pulse_detector.h - heart rate from the raw signal of the HW-827 pulse sensor.
//
// Pure logic, no Arduino headers, so it runs in the native unit tests with synthetic signals.
//
// The sensor gives an analog voltage that rises and falls with every pulse. The sensors task
// reads it with the 12-bit ADC at a fixed rate (200 Hz) and feeds every sample to add_sample().
//
// How it works:
//   * A light low-pass filter takes the ADC noise off.
//   * "Finger": the peak-to-peak swing of the signal over the last 1 to 2 s must be big enough to
//     be a pulse, but not so big (or pinned at a rail) that it cannot be one. A flat line means no
//     finger; so does a signal stuck at 0 or 4095. This is judged over a 1.6 to 3.2 s window (it
//     must hold a whole beat even at 40 bpm), so "finger removed" shows up after a few seconds;
//     the heart rate itself is dropped sooner, as soon as beats stop arriving.
//   * Beats: an adaptive threshold half way between the recent peak and trough. A beat is the
//     signal rising through it, no sooner than min_ibi_ms after the last one. Between beats the
//     threshold follows the signal size, so it copes with strong and weak signals and slow drift.
//   * Heart rate: the average of the last few beat-to-beat intervals, valid only when there are
//     enough of them and they agree with each other (an irregular signal is noise, not a pulse).
//
// There is no SpO2: this sensor has a single light channel.
#pragma once
#include <stdint.h>

namespace ctl {

struct PulseConfig {
  uint16_t min_amplitude;    // peak-to-peak ADC counts below which there is no finger
  uint16_t max_amplitude;    // peak-to-peak ADC counts above which it cannot be a pulse
  uint16_t min_ibi_ms;       // shortest beat-to-beat interval accepted (300 ms = 200 bpm)
  uint16_t max_ibi_ms;       // longest interval accepted (1500 ms = 40 bpm)
  uint8_t ibis_needed;       // intervals in a row needed before a heart rate is reported
  uint16_t lost_beat_ms;     // no beat for this long: start over
  uint8_t max_spread_pct;    // longest minus shortest interval, in percent of their average
};

struct PulseResult {
  bool finger;    // a pulse-sized signal is present
  bool hr_valid;  // `bpm` can be used
  uint8_t bpm;    // 0 unless hr_valid
};

class PulseDetector {
 public:
  explicit PulseDetector(const PulseConfig& cfg);

  // One ADC sample (0..4095). Call at a steady rate; `now_ms` is the sample time.
  void add_sample(uint16_t raw, uint32_t now_ms);

  PulseResult result() const;

  // Forget everything (a new measurement is starting).
  void reset();

 private:
  static constexpr uint8_t kMaxIbis = 5;   // intervals kept for the average

  void restart_beats(float threshold);
  void push_ibi(uint32_t ibi_ms);

  PulseConfig c_;

  bool started_;
  uint32_t now_ms_;            // time of the newest sample
  float filt_;                 // the filtered signal

  // Block statistics for finger detection: 1.6 s blocks, judged over the current and the last one.
  uint32_t block_start_ms_;
  float cur_min_, cur_max_;
  float prev_amp_;
  uint8_t cur_rail_, prev_rail_;   // samples stuck at a rail, in the current / last block
  bool finger_;

  // Beat detection.
  float thresh_, peak_, trough_;
  bool pulse_high_;
  bool have_beat_;
  uint32_t last_beat_ms_;
  uint32_t last_ibi_ms_;
  uint32_t ibi_[kMaxIbis];
  uint8_t ibi_count_;          // how many of ibi_ are filled (0..kMaxIbis)
  uint8_t ibi_next_;           // ring position
};

}  // namespace ctl
