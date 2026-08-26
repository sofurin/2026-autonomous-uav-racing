#include "racing_planning/quintic_segment.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace racing_planning
{

QuinticSegment::QuinticSegment(
  const TrajectoryState & start, const TrajectoryState & finish,
  const double duration_s)
: duration_s_(duration_s)
{
  if (!std::isfinite(duration_s_) || duration_s_ <= 0.0) {
    throw std::invalid_argument("quintic segment duration must be finite and positive");
  }

  const double t2 = duration_s_ * duration_s_;
  const double t3 = t2 * duration_s_;
  const double t4 = t3 * duration_s_;
  const double t5 = t4 * duration_s_;
  for (std::size_t axis = 0; axis < coefficients_.size(); ++axis) {
    const double delta_position = finish.position[axis] - start.position[axis];
    const double start_velocity = start.velocity[axis];
    const double finish_velocity = finish.velocity[axis];
    const double start_acceleration = start.acceleration[axis];
    const double finish_acceleration = finish.acceleration[axis];
    coefficients_[axis] = {
      start.position[axis],
      start_velocity,
      0.5 * start_acceleration,
      (20.0 * delta_position -
      (12.0 * start_velocity + 8.0 * finish_velocity) * duration_s_ -
      (3.0 * start_acceleration - finish_acceleration) * t2) / (2.0 * t3),
      (-30.0 * delta_position +
      (16.0 * start_velocity + 14.0 * finish_velocity) * duration_s_ +
      (3.0 * start_acceleration - 2.0 * finish_acceleration) * t2) / (2.0 * t4),
      (12.0 * delta_position -
      6.0 * (start_velocity + finish_velocity) * duration_s_ -
      (start_acceleration - finish_acceleration) * t2) / (2.0 * t5)};
  }
}

TrajectoryState QuinticSegment::sample(const double time_s) const
{
  const double t = std::clamp(time_s, 0.0, duration_s_);
  TrajectoryState state{};
  for (std::size_t axis = 0; axis < coefficients_.size(); ++axis) {
    const auto & c = coefficients_[axis];
    state.position[axis] =
      c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * (c[4] + t * c[5]))));
    state.velocity[axis] =
      c[1] + t * (2.0 * c[2] + t * (3.0 * c[3] + t * (4.0 * c[4] + t * 5.0 * c[5])));
    state.acceleration[axis] =
      2.0 * c[2] + t * (6.0 * c[3] + t * (12.0 * c[4] + t * 20.0 * c[5]));
  }
  return state;
}

double QuinticSegment::duration() const
{
  return duration_s_;
}

}  // namespace racing_planning
