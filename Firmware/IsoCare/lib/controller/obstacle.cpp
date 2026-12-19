#include "obstacle.h"

namespace ctl {

uint16_t echo_us_to_mm(uint32_t echo_us, uint32_t timeout_us) {
  if (echo_us == 0 || echo_us > timeout_us) return kRangeInvalid;
  // mm = us * 343 m/s / 2, rounded: 343 m/s is 0.343 mm per microsecond.
  const uint32_t mm = (echo_us * 343u + 1000u) / 2000u;
  return mm >= kRangeInvalid ? kRangeInvalid : static_cast<uint16_t>(mm);
}

ObstacleState classify_obstacle(uint16_t front_mm, ObstacleState prev, const ObstacleConfig& cfg,
                                uint32_t no_echo_ms) {
  if (front_mm == kRangeInvalid) {
    // No echo = clear (decided Dec 18), but only after it has lasted: a single dropout must
    // not release a Stop in front of a wall the sensor happens to miss.
    if (prev != ObstacleState::Clear && no_echo_ms < cfg.no_echo_release_ms) return prev;
    return ObstacleState::Clear;
  }

  const uint32_t stop_limit = static_cast<uint32_t>(cfg.stop_mm) + (prev == ObstacleState::Stop ? cfg.hyst_mm : 0u);
  const uint32_t slow_limit =
      static_cast<uint32_t>(cfg.slow_mm) + (prev != ObstacleState::Clear ? cfg.hyst_mm : 0u);

  if (front_mm < stop_limit) return ObstacleState::Stop;
  if (front_mm < slow_limit) return ObstacleState::Slow;
  return ObstacleState::Clear;
}

void limit_forward(ObstacleState state, const ObstacleConfig& cfg, int16_t& left_mmps, int16_t& right_mmps) {
  // sum = 2 x forward speed, diff = 2 x turning speed (positive = counter-clockwise).
  const int32_t sum = static_cast<int32_t>(left_mmps) + right_mmps;
  const int32_t diff = static_cast<int32_t>(right_mmps) - left_mmps;

  int32_t new_sum = sum;
  if (state == ObstacleState::Stop) {
    if (new_sum > 0) new_sum = 0;
  } else if (state == ObstacleState::Slow) {
    const int32_t max_sum = 2 * static_cast<int32_t>(cfg.slow_fwd_mmps);
    if (new_sum > max_sum) new_sum = max_sum;
  }
  if (new_sum == sum) return;  // nothing to limit: leave the speeds exactly as commanded

  left_mmps = static_cast<int16_t>((new_sum - diff) / 2);
  right_mmps = static_cast<int16_t>((new_sum + diff) / 2);
}

}  // namespace ctl
