// Unit tests for lib/controller/pulse_detector, driven by synthetic pulse signals.
// Run with: pio test -e native
#include <math.h>
#include <stdlib.h>
#include <unity.h>

#include <vector>

#include "pulse_detector.h"

using namespace ctl;

void setUp() {}
void tearDown() {}

static PulseConfig config() {
  PulseConfig c{};
  c.min_amplitude = 100;
  c.max_amplitude = 3500;
  c.min_ibi_ms = 300;
  c.max_ibi_ms = 1500;
  c.ibis_needed = 4;
  c.lost_beat_ms = 3000;
  c.max_spread_pct = 30;
  return c;
}

// ---- a synthetic sensor: one pulse shape per beat time, plus a base level and ADC noise ------

static uint32_t g_rng = 12345;
static int noise(int amplitude) {   // uniform in [-amplitude, +amplitude], repeatable
  g_rng = g_rng * 1664525u + 1013904223u;
  return amplitude == 0 ? 0 : static_cast<int>((g_rng >> 8) % (2 * amplitude + 1)) - amplitude;
}

// One beat: a sharp systolic peak, then a smaller bump (the dicrotic wave).
static double beat_shape(double dt_s) {
  if (dt_s < 0.0 || dt_s > 0.8) return 0.0;
  const double a = (dt_s - 0.10) / 0.045;
  const double b = (dt_s - 0.38) / 0.07;
  return exp(-a * a) + 0.30 * exp(-b * b);
}

struct Sensor {
  PulseDetector det;
  uint32_t now_ms = 0;
  std::vector<double> beats_s;   // beat start times, seconds
  Sensor() : det(config()) {}

  // Run for `ms`, with beats at `bpm` (regular), the given peak-to-peak size, base level and noise.
  void run_regular(double bpm, uint32_t ms, int amp, int base, int noise_amp, double wander = 0.0) {
    const double period = 60.0 / bpm;
    for (uint32_t t = 0; t < ms; t += 5) {
      const double ts = now_ms / 1000.0;
      // the beat that started most recently, and the one before it (its tail can still be showing)
      const double k = floor(ts / period);
      double v = beat_shape(ts - k * period) + beat_shape(ts - (k - 1) * period);
      double raw = base + amp * v + wander * sin(2.0 * M_PI * 0.1 * ts) + noise(noise_amp);
      if (raw < 0) raw = 0;
      if (raw > 4095) raw = 4095;
      det.add_sample(static_cast<uint16_t>(raw), now_ms);
      now_ms += 5;
    }
  }

  // Run with beats at the given intervals (ms), repeated, to make an irregular rhythm.
  void run_intervals(const std::vector<int>& intervals_ms, uint32_t ms, int amp, int base, int noise_amp) {
    // build the beat times covering [now, now+ms]
    std::vector<double> beats;
    double t = now_ms / 1000.0 - 1.0;
    size_t i = 0;
    while (t < (now_ms + ms) / 1000.0 + 1.0) {
      beats.push_back(t);
      t += intervals_ms[i++ % intervals_ms.size()] / 1000.0;
    }
    for (uint32_t u = 0; u < ms; u += 5) {
      const double ts = now_ms / 1000.0;
      double v = 0.0;
      for (double b : beats) v += beat_shape(ts - b);
      double raw = base + amp * v + noise(noise_amp);
      if (raw < 0) raw = 0;
      if (raw > 4095) raw = 4095;
      det.add_sample(static_cast<uint16_t>(raw), now_ms);
      now_ms += 5;
    }
  }

  void run_flat(uint32_t ms, int level, int noise_amp) {
    for (uint32_t t = 0; t < ms; t += 5) {
      double raw = level + noise(noise_amp);
      if (raw < 0) raw = 0;
      if (raw > 4095) raw = 4095;
      det.add_sample(static_cast<uint16_t>(raw), now_ms);
      now_ms += 5;
    }
  }
};

// ------------------------------------------------------------------ heart rate

void test_regular_pulses_give_the_right_heart_rate() {
  const double rates[] = {50, 60, 72, 90, 100, 120, 140};
  for (double bpm : rates) {
    Sensor s;
    s.run_regular(bpm, 14000, 300, 2000, 15);
    const PulseResult r = s.det.result();
    TEST_ASSERT_TRUE_MESSAGE(r.finger, "finger");
    TEST_ASSERT_TRUE_MESSAGE(r.hr_valid, "hr_valid");
    TEST_ASSERT_INT_WITHIN_MESSAGE(2, static_cast<int>(bpm), r.bpm, "bpm");
  }
}

void test_a_weak_signal_still_works() {
  Sensor s;
  s.run_regular(72, 14000, 150, 2000, 8);
  const PulseResult r = s.det.result();
  TEST_ASSERT_TRUE(r.hr_valid);
  TEST_ASSERT_INT_WITHIN(2, 72, r.bpm);
}

void test_a_strong_signal_still_works() {
  Sensor s;
  s.run_regular(72, 14000, 1500, 2000, 20);
  const PulseResult r = s.det.result();
  TEST_ASSERT_TRUE(r.hr_valid);
  TEST_ASSERT_INT_WITHIN(2, 72, r.bpm);
}

void test_noise_on_the_adc_is_tolerated() {
  Sensor s;
  s.run_regular(75, 16000, 300, 2000, 30);
  const PulseResult r = s.det.result();
  TEST_ASSERT_TRUE(r.hr_valid);
  TEST_ASSERT_INT_WITHIN(3, 75, r.bpm);
}

void test_slow_baseline_drift_is_tolerated() {
  Sensor s;
  s.run_regular(72, 18000, 300, 2000, 15, 100.0);   // the level wanders by +/-100 counts at 0.1 Hz
  const PulseResult r = s.det.result();
  TEST_ASSERT_TRUE(r.hr_valid);
  TEST_ASSERT_INT_WITHIN(3, 72, r.bpm);
}

void test_no_heart_rate_in_the_first_seconds() {
  Sensor s;
  s.run_regular(72, 1500, 300, 2000, 15);
  TEST_ASSERT_FALSE(s.det.result().hr_valid);          // needs several beats before it commits to a number
}

void test_a_heart_rate_appears_within_ten_seconds() {
  Sensor s;
  s.run_regular(72, 10000, 300, 2000, 15);
  TEST_ASSERT_TRUE(s.det.result().hr_valid);
}

// ---------------------------------------------------------------------- finger

void test_flat_signal_means_no_finger() {
  Sensor s;
  s.run_flat(5000, 2000, 20);
  const PulseResult r = s.det.result();
  TEST_ASSERT_FALSE(r.finger);
  TEST_ASSERT_FALSE(r.hr_valid);
  TEST_ASSERT_EQUAL_UINT8(0, r.bpm);
}

void test_a_signal_too_small_to_be_a_pulse_means_no_finger() {
  Sensor s;
  s.run_regular(72, 8000, 30, 2000, 5);
  TEST_ASSERT_FALSE(s.det.result().finger);
  TEST_ASSERT_FALSE(s.det.result().hr_valid);
}

void test_signal_pinned_at_a_rail_means_no_finger() {
  Sensor hi;
  hi.run_flat(4000, 4095, 0);
  TEST_ASSERT_FALSE(hi.det.result().finger);
  Sensor lo;
  lo.run_flat(4000, 0, 0);
  TEST_ASSERT_FALSE(lo.det.result().finger);
}

void test_a_clipping_signal_is_not_a_pulse() {
  Sensor s;
  s.run_regular(72, 8000, 6000, 2000, 10);              // far too big: it hits both rails
  TEST_ASSERT_FALSE(s.det.result().hr_valid);
}

void test_a_signal_clipping_at_the_top_rail_is_not_trusted() {
  Sensor s;
  s.run_regular(72, 10000, 500, 3950, 10);              // size is believable, but every beat is flattened at 4095
  TEST_ASSERT_FALSE(s.det.result().finger);
  TEST_ASSERT_FALSE(s.det.result().hr_valid);
}

void test_taking_the_finger_off_ends_the_reading() {
  Sensor s;
  s.run_regular(72, 14000, 300, 2000, 15);
  TEST_ASSERT_TRUE(s.det.result().hr_valid);
  s.run_flat(2500, 2000, 15);                          // the heart rate goes first: beats stopped arriving
  TEST_ASSERT_FALSE(s.det.result().hr_valid);
  TEST_ASSERT_EQUAL_UINT8(0, s.det.result().bpm);
  s.run_flat(1500, 2000, 15);                          // the finger flag follows once the window has cleared
  TEST_ASSERT_FALSE(s.det.result().finger);
  TEST_ASSERT_FALSE(s.det.result().hr_valid);
}

void test_putting_the_finger_on_later_works() {
  Sensor s;
  s.run_flat(4000, 2000, 15);
  TEST_ASSERT_FALSE(s.det.result().finger);
  s.run_regular(80, 12000, 300, 2000, 15);
  TEST_ASSERT_TRUE(s.det.result().hr_valid);
  TEST_ASSERT_INT_WITHIN(2, 80, s.det.result().bpm);
}

// ------------------------------------------------------------ irregular and reset

void test_an_irregular_rhythm_is_not_reported_as_a_heart_rate() {
  Sensor s;
  s.run_intervals({600, 1200, 700, 1100, 650, 1250}, 20000, 300, 2000, 15);
  TEST_ASSERT_FALSE(s.det.result().hr_valid);
}

void test_normal_variation_between_beats_is_accepted() {
  Sensor s;
  s.run_intervals({800, 830, 790, 850, 810, 780}, 16000, 300, 2000, 15);   // about 74 bpm, a few percent apart
  TEST_ASSERT_TRUE(s.det.result().hr_valid);
  TEST_ASSERT_INT_WITHIN(3, 74, s.det.result().bpm);
}

void test_reset_forgets_the_reading() {
  Sensor s;
  s.run_regular(72, 14000, 300, 2000, 15);
  TEST_ASSERT_TRUE(s.det.result().hr_valid);
  s.det.reset();
  TEST_ASSERT_FALSE(s.det.result().finger);
  TEST_ASSERT_FALSE(s.det.result().hr_valid);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_regular_pulses_give_the_right_heart_rate);
  RUN_TEST(test_a_weak_signal_still_works);
  RUN_TEST(test_a_strong_signal_still_works);
  RUN_TEST(test_noise_on_the_adc_is_tolerated);
  RUN_TEST(test_slow_baseline_drift_is_tolerated);
  RUN_TEST(test_no_heart_rate_in_the_first_seconds);
  RUN_TEST(test_a_heart_rate_appears_within_ten_seconds);
  RUN_TEST(test_flat_signal_means_no_finger);
  RUN_TEST(test_a_signal_too_small_to_be_a_pulse_means_no_finger);
  RUN_TEST(test_signal_pinned_at_a_rail_means_no_finger);
  RUN_TEST(test_a_clipping_signal_is_not_a_pulse);
  RUN_TEST(test_a_signal_clipping_at_the_top_rail_is_not_trusted);
  RUN_TEST(test_taking_the_finger_off_ends_the_reading);
  RUN_TEST(test_putting_the_finger_on_later_works);
  RUN_TEST(test_an_irregular_rhythm_is_not_reported_as_a_heart_rate);
  RUN_TEST(test_normal_variation_between_beats_is_accepted);
  RUN_TEST(test_reset_forgets_the_reading);
  return UNITY_END();
}
