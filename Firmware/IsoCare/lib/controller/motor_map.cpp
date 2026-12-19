#include "motor_map.h"

namespace ctl {
namespace {

int32_t abs32(int32_t v) { return v < 0 ? -v : v; }

}  // namespace

int16_t speed_to_duty(int16_t mmps, const MotorConfig& cfg) {
  if (mmps == 0 || cfg.max_speed_mmps <= 0) return 0;

  int32_t speed = abs32(mmps);
  if (speed > cfg.max_speed_mmps) speed = cfg.max_speed_mmps;

  // min_duty at the lowest speeds, max_duty at max_speed_mmps, a straight line in between.
  const int32_t span = static_cast<int32_t>(cfg.max_duty) - cfg.min_duty;
  int32_t duty = cfg.min_duty + (span * speed + cfg.max_speed_mmps / 2) / cfg.max_speed_mmps;

  duty = (duty * cfg.trim_pct + 50) / 100;
  if (duty > cfg.full_duty) duty = cfg.full_duty;
  return static_cast<int16_t>(mmps < 0 ? -duty : duty);
}

int16_t ramp_duty(int16_t current, int16_t target, const MotorConfig& cfg) {
  if (target == 0) return 0;                                            // stopping is immediate
  if (current != 0 && ((current < 0) != (target < 0))) return 0;        // reversing: stop first

  const int32_t cur = abs32(current);
  const int32_t want = abs32(target);
  if (want <= cur) return target;                                       // slowing down is immediate
  if (cfg.ramp_step == 0) return target;                                // no limit configured

  int32_t next = (cur == 0) ? cfg.min_duty : cur + cfg.ramp_step;       // from standstill: start at min_duty
  if (next > want) next = want;
  return static_cast<int16_t>(target < 0 ? -next : next);
}

PinDuty to_pin_duty(int16_t duty, bool invert) {
  const uint16_t mag = static_cast<uint16_t>(abs32(duty));
  const bool forward = (duty > 0) != invert;
  if (duty == 0) return PinDuty{0, 0};
  return forward ? PinDuty{mag, 0} : PinDuty{0, mag};
}

}  // namespace ctl
