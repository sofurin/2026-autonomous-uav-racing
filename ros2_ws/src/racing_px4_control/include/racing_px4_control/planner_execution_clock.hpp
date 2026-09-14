#pragma once
#include <algorithm>
#include <cmath>
#include <optional>

namespace racing_px4_control {
struct PlannerClockStep { double advance_s,scale,scale_rate_s; };
// Integrate a linear scale ramp exactly, including a constant-speed tail when
// the requested scale is reached within this command interval.
inline std::optional<PlannerClockStep> planner_clock_step(
  double dt,double previous,double desired,double maximum_rate,bool emergency_hold)
{
  if(!std::isfinite(dt) || dt<0. || dt>.2 || !std::isfinite(previous) ||
      previous<0. || previous>1. || !std::isfinite(desired) || desired<0. || desired>1. ||
      !std::isfinite(maximum_rate) || maximum_rate<=0.) return std::nullopt;
  if(emergency_hold) return PlannerClockStep{0.,0.,0.};
  if(dt==0. || previous==desired) return PlannerClockStep{dt*previous,previous,0.};
  const double rate=std::copysign(maximum_rate,desired-previous);
  const double ramp_time=std::min(dt,std::abs(desired-previous)/maximum_rate);
  const double next=std::clamp(previous+rate*ramp_time,0.,1.);
  return PlannerClockStep{.5*(previous+next)*ramp_time+next*(dt-ramp_time),
    next,ramp_time<dt ? 0.:rate};
}
}
