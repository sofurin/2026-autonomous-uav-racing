#include "racing_planning/quintic_segment.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace racing_planning
{

namespace
{

double vector_norm(const std::array<double, 3> & vector)
{
  return std::sqrt(
    vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]);
}

}  // namespace

double constrained_quintic_duration(
  const TrajectoryState & start, const TrajectoryState & finish,
  const double initial_duration_s, const double max_speed_m_s,
  const double max_acceleration_m_s2)
{
  if (!std::isfinite(initial_duration_s) || initial_duration_s <= 0.0 ||
    !std::isfinite(max_speed_m_s) || max_speed_m_s <= 0.0 ||
    !std::isfinite(max_acceleration_m_s2) || max_acceleration_m_s2 <= 0.0)
  {
    throw std::invalid_argument("quintic trajectory limits must be finite and positive");
  }
  if (vector_norm(start.velocity) > max_speed_m_s ||
    vector_norm(finish.velocity) > max_speed_m_s ||
    vector_norm(start.acceleration) > max_acceleration_m_s2 ||
    vector_norm(finish.acceleration) > max_acceleration_m_s2)
  {
    throw std::invalid_argument("quintic boundary state exceeds trajectory limits");
  }

  constexpr std::size_t sample_count = 1000U;
  constexpr std::size_t maximum_iterations = 64U;
  double duration_s = initial_duration_s;
  for (std::size_t iteration = 0; iteration < maximum_iterations; ++iteration) {
    const QuinticSegment segment{start, finish, duration_s};
    double peak_speed = 0.0;
    double peak_acceleration = 0.0;
    for (std::size_t index = 0; index <= sample_count; ++index) {
      const auto state = segment.sample(
        duration_s * static_cast<double>(index) / static_cast<double>(sample_count));
      peak_speed = std::max(peak_speed, vector_norm(state.velocity));
      peak_acceleration = std::max(
        peak_acceleration, vector_norm(state.acceleration));
    }
    if (peak_speed <= max_speed_m_s &&
      peak_acceleration <= max_acceleration_m_s2)
    {
      return duration_s;
    }

    const double speed_scale = peak_speed / max_speed_m_s;
    const double acceleration_scale = std::sqrt(
      peak_acceleration / max_acceleration_m_s2);
    duration_s *= 1.02 * std::max({1.05, speed_scale, acceleration_scale});
    if (!std::isfinite(duration_s) || duration_s > 60.0) {
      break;
    }
  }
  throw std::runtime_error("could not satisfy quintic trajectory limits");
}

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
