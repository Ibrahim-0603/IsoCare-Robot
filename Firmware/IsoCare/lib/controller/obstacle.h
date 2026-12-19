// obstacle.h - ultrasonic range math and the obstacle rule from protocol.md section 7.
//
// Pure logic, no Arduino headers, so it runs in the native unit tests.
//
// The rule (only the FRONT sensor counts for now):
//   within the slow distance  (40 cm): forward speed is limited to a fixed value
//   within the stop distance  (15 cm): forward motion is blocked
// Turning on the spot and reversing are never limited, so the robot can always turn away.
// "No echo" (0xFFFF) means open space, so it counts as CLEAR, but not at once: a sensor also
// drops echoes on angled or soft surfaces. While the state is Slow or Stop, the front sensor
// must report no echo continuously for `no_echo_release_ms` before the state is released.
// Any valid reading ends that wait and is judged on its own.
#pragma once
#include <stdint.h>

namespace ctl {

constexpr uint16_t kRangeInvalid = 0xFFFF;  // no echo / no valid reading (protocol.md)

// The latest distance from each ultrasonic. Plain data: it travels through a FreeRTOS queue.
struct Ranges {
  uint16_t front_mm;
  uint16_t left_mm;
  uint16_t right_mm;
};

enum class ObstacleState : uint8_t { Clear = 0, Slow = 1, Stop = 2 };

struct ObstacleConfig {
  uint16_t slow_mm;       // closer than this: Slow
  uint16_t stop_mm;       // closer than this: Stop
  uint16_t hyst_mm;       // to LEAVE a state the range must grow this much past its threshold
  int16_t slow_fwd_mmps;  // forward speed limit while Slow
  uint32_t no_echo_release_ms;  // continuous no-echo time before Slow / Stop is released (0 = at once)
};

// Echo pulse width (microseconds) to distance in millimetres. Returns kRangeInvalid for no
// echo (0) or an echo later than `timeout_us`. Sound: 343 m/s, and the pulse is there and back.
uint16_t echo_us_to_mm(uint32_t echo_us, uint32_t timeout_us);

// The obstacle state for one front reading. `prev` provides the hysteresis: once Slow or
// Stop, the reading must rise `hyst_mm` past the threshold before the state relaxes, so a
// reading hovering at the boundary does not flicker the flags.
// `no_echo_ms` is how long the front has reported no echo in a row (0 if it has a reading).
ObstacleState classify_obstacle(uint16_t front_mm, ObstacleState prev, const ObstacleConfig& cfg,
                                uint32_t no_echo_ms);

// Limit a pair of wheel speeds (mm/s, positive = forward) for the obstacle state.
// The speeds are split into a forward part (average) and a turning part (difference); only the
// forward part is limited, the turning part is kept. Reverse is never touched.
void limit_forward(ObstacleState state, const ObstacleConfig& cfg, int16_t& left_mmps, int16_t& right_mmps);

}  // namespace ctl
