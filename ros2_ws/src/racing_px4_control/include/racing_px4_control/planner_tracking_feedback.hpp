#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
namespace racing_px4_control {
struct PlannerTrackingFeedback {
  double along_error_m{0.}, transverse_error_m{0.}, clock_error_m{0.};
  std::array<double,3> velocity{}, acceleration{};
};
// Keep the original spherical soft budgets, but express their remaining
// capacity along the gate direction. Cross-track feedback runs independently.
inline double planner_progress_scale(double along, double transverse, double full, double stop) {
  if(along<=0.) return 1.;
  const double remaining_full=std::sqrt(std::max(0.,full*full-transverse*transverse));
  const double remaining_stop=std::sqrt(std::max(0.,stop*stop-transverse*transverse));
  if(remaining_stop<=remaining_full) return 0.;
  return std::clamp((remaining_stop-along)/(remaining_stop-remaining_full),0.,1.);
}
// Experimental execution feedback; these are not derivatives of the nominal spline.
inline std::optional<PlannerTrackingFeedback> planner_tracking_feedback(
  const std::array<double,3>& error, const std::array<double,3>& direction,
  const std::array<double,3>& previous_velocity, double dt, double gain,
  double velocity_limit, double acceleration_limit)
{
  const auto norm=[](const std::array<double,3>& v) {return std::hypot(v[0],v[1],v[2]);};
  const auto finite=[](const std::array<double,3>& v) {
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
  };
  if (!finite(error) || !finite(direction) || !finite(previous_velocity) ||
      !std::isfinite(dt) || dt<0. || dt>.2 || !std::isfinite(gain) || gain<=0. ||
      !std::isfinite(velocity_limit) || velocity_limit<=0. ||
      !std::isfinite(acceleration_limit) || acceleration_limit<=0. ||
      norm(direction)<1e-6 || !std::isfinite(norm(direction)) ||
      norm(previous_velocity)>velocity_limit+1e-9) return std::nullopt;
  PlannerTrackingFeedback result;
  std::array<double,3> axis{}, transverse{}, desired{}, change{};
  for(int k=0;k<3;++k) {
    axis[k]=direction[k]/norm(direction);
    result.along_error_m+=error[k]*axis[k];
  }
  // An aircraft ahead of its reference needs the reference to catch up.
  result.clock_error_m=std::max(0.,result.along_error_m);
  for(int k=0;k<3;++k) {
    transverse[k]=error[k]-result.along_error_m*axis[k];
    desired[k]=gain*transverse[k];
  }
  result.transverse_error_m=norm(transverse);
  if (!finite(desired) || !std::isfinite(norm(desired))) return std::nullopt;
  const double scale=std::min(1.,velocity_limit/std::max(1e-12,norm(desired)));
  for(int k=0;k<3;++k) change[k]=scale*desired[k]-previous_velocity[k];
  // Keep the previous vector across gate changes; projecting it immediately
  // onto a new plane would introduce a velocity discontinuity.
  const double fraction=std::min(1.,acceleration_limit*dt/std::max(1e-12,norm(change)));
  for(int k=0;k<3;++k) {
    result.velocity[k]=previous_velocity[k]+fraction*change[k];
    result.acceleration[k]=dt>0. ? fraction*change[k]/dt : 0.;
  }
  return result;
}
}
