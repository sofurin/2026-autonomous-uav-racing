#include "racing_planning/quintic_segment.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace racing_planning
{

namespace
{

constexpr std::size_t kPolynomialDegree = 5U;
constexpr std::size_t kControlPointCount = kPolynomialDegree + 1U;

struct Interval
{
  double lower{0.0};
  double upper{0.0};
};

double vector_norm(const std::array<double, 3> & vector)
{
  return std::hypot(vector[0], vector[1], vector[2]);
}

bool finite_vector(const std::array<double, 3> & vector)
{
  return std::all_of(
    vector.begin(), vector.end(),
    [](const double value) {return std::isfinite(value);});
}

bool finite_state(const TrajectoryState & state)
{
  return finite_vector(state.position) && finite_vector(state.velocity) &&
         finite_vector(state.acceleration);
}

double next_down(const double value)
{
  if (!std::isfinite(value)) {
    throw std::overflow_error("quintic interval arithmetic overflowed");
  }
  return std::nextafter(value, -std::numeric_limits<double>::infinity());
}

double next_up(const double value)
{
  if (!std::isfinite(value)) {
    throw std::overflow_error("quintic interval arithmetic overflowed");
  }
  return std::nextafter(value, std::numeric_limits<double>::infinity());
}

double conservative_vector_norm(const std::array<double, 3> & vector)
{
  if (!finite_vector(vector)) {
    throw std::overflow_error("quintic vector norm is non-finite");
  }
  double scale = 0.0;
  for (const double component : vector) {
    scale = std::max(scale, std::abs(component));
  }
  if (scale == 0.0) {
    return 0.0;
  }

  // Build an outward-rounded upper interval for the scaled sum of squares.
  // std::hypot is accurate but is not itself an outward-rounded proof bound.
  double scaled_square_sum_upper = 0.0;
  for (const double component : vector) {
    const double magnitude = std::abs(component);
    if (magnitude == 0.0) {
      continue;
    }
    const double ratio_upper = magnitude == scale ?
      1.0 : next_up(magnitude / scale);
    const double square_upper = next_up(ratio_upper * ratio_upper);
    scaled_square_sum_upper = next_up(
      scaled_square_sum_upper + square_upper);
  }
  const double scaled_norm_upper = next_up(
    std::sqrt(scaled_square_sum_upper));
  const double norm_upper = scale * scaled_norm_upper;
  if (!std::isfinite(norm_upper)) {
    throw std::overflow_error("quintic vector norm overflowed");
  }
  return next_up(norm_upper);
}

bool is_exact_zero(const Interval & interval)
{
  return interval.lower == 0.0 && interval.upper == 0.0;
}

Interval multiply_interval_by_point(
  const Interval & value, const double point)
{
  if (is_exact_zero(value) || point == 0.0) {
    return {};
  }
  const double first = value.lower * point;
  const double second = value.upper * point;
  if (!std::isfinite(first) || !std::isfinite(second)) {
    throw std::overflow_error("quintic projection interval overflowed");
  }
  return {
    next_down(std::min(first, second)),
    next_up(std::max(first, second))};
}

Interval add_intervals(const Interval & left, const Interval & right)
{
  if (is_exact_zero(left)) {
    return right;
  }
  if (is_exact_zero(right)) {
    return left;
  }
  return {
    next_down(left.lower + right.lower),
    next_up(left.upper + right.upper)};
}

Interval subtract_intervals(const Interval & left, const Interval & right)
{
  if (is_exact_zero(right)) {
    return left;
  }
  if (left.lower == left.upper && right.lower == right.upper &&
    left.lower == right.lower)
  {
    return {};
  }
  return {
    next_down(left.lower - right.upper),
    next_up(left.upper - right.lower)};
}

Interval scale_by_positive(const Interval & value, const double scale)
{
  if (is_exact_zero(value)) {
    return {};
  }
  if (!std::isfinite(scale) || scale <= 0.0) {
    throw std::overflow_error("quintic derivative scale is invalid");
  }

  const double scale_lower = std::max(0.0, next_down(scale));
  const double scale_upper = next_up(scale);
  const std::array<double, 4> products{{
    value.lower * scale_lower,
    value.lower * scale_upper,
    value.upper * scale_lower,
    value.upper * scale_upper}};
  if (!std::all_of(
      products.begin(), products.end(),
      [](const double product) {return std::isfinite(product);}))
  {
    throw std::overflow_error("quintic derivative interval overflowed");
  }
  const auto extrema = std::minmax_element(products.begin(), products.end());
  return {next_down(*extrema.first), next_up(*extrema.second)};
}

double narrow_finite(const long double value)
{
  const long double maximum =
    static_cast<long double>(std::numeric_limits<double>::max());
  if (!std::isfinite(value) || std::abs(value) > maximum) {
    throw std::overflow_error("quintic Bernstein control point overflowed");
  }
  const double narrowed = static_cast<double>(value);
  if (!std::isfinite(narrowed)) {
    throw std::overflow_error("quintic Bernstein control point overflowed");
  }
  return narrowed;
}

bool boundary_component_matches(
  const long double represented, const double requested)
{
  const long double scale = std::max(
    1.0L, std::abs(static_cast<long double>(requested)));
  const long double tolerance =
    512.0L * static_cast<long double>(std::numeric_limits<double>::epsilon()) *
    scale;
  return std::abs(represented - static_cast<long double>(requested)) <= tolerance;
}

std::array<double, kControlPointCount> derivative_control_points(
  const std::array<double, kControlPointCount> & position_controls,
  const std::size_t derivative_order, const double duration_s)
{
  std::array<long double, kControlPointCount> differences{};
  for (std::size_t index = 0U; index < differences.size(); ++index) {
    differences[index] = static_cast<long double>(position_controls[index]);
  }

  std::size_t control_count = differences.size();
  long double scale = 1.0L;
  for (std::size_t order = 0U; order < derivative_order; ++order) {
    for (std::size_t index = 0U; index + 1U < control_count; ++index) {
      differences[index] = differences[index + 1U] - differences[index];
    }
    --control_count;
    scale *= static_cast<long double>(kPolynomialDegree - order) /
      static_cast<long double>(duration_s);
  }

  std::array<double, kControlPointCount> result{};
  for (std::size_t index = 0U; index < control_count; ++index) {
    result[index] = narrow_finite(scale * differences[index]);
  }
  return result;
}

double evaluate_bernstein(
  const std::array<double, kControlPointCount> & controls,
  const std::size_t control_count, const double normalized_time)
{
  if (normalized_time <= 0.0) {
    return controls[0];
  }
  if (normalized_time >= 1.0) {
    return controls[control_count - 1U];
  }

  std::array<long double, kControlPointCount> work{};
  for (std::size_t index = 0U; index < control_count; ++index) {
    work[index] = static_cast<long double>(controls[index]);
  }
  const long double u = static_cast<long double>(normalized_time);
  for (std::size_t remaining = control_count; remaining > 1U; --remaining) {
    for (std::size_t index = 0U; index + 1U < remaining; ++index) {
      const long double lower = std::min(work[index], work[index + 1U]);
      const long double upper = std::max(work[index], work[index + 1U]);
      const long double interpolated =
        (1.0L - u) * work[index] + u * work[index + 1U];
      work[index] = std::clamp(interpolated, lower, upper);
    }
  }
  return narrow_finite(work[0]);
}

bool duration_satisfies_limits(
  const TrajectoryState & start, const TrajectoryState & finish,
  const double duration_s, const double max_speed_m_s,
  const double max_acceleration_m_s2)
{
  try {
    const QuinticSegment segment{start, finish, duration_s};
    return segment.conservative_derivative_norm_bound(1U) <= max_speed_m_s &&
           segment.conservative_derivative_norm_bound(2U) <=
           max_acceleration_m_s2;
  } catch (const std::overflow_error &) {
    return false;
  }
}

}  // namespace

DurationSearchResult search_constrained_quintic_duration(
  const TrajectoryState & start, const TrajectoryState & finish,
  const double initial_duration_s, const double max_speed_m_s,
  const double max_acceleration_m_s2)
{
  constexpr double maximum_search_duration_s = 60.0;
  constexpr double duration_growth = 1.005;
  constexpr std::size_t maximum_evaluations = 4096U;
  constexpr std::size_t refinement_iterations = 48U;

  if (!finite_state(start) || !finite_state(finish) ||
    !std::isfinite(initial_duration_s) || initial_duration_s <= 0.0 ||
    initial_duration_s < kMinimumQuinticDurationS ||
    !std::isfinite(max_speed_m_s) || max_speed_m_s <= 0.0 ||
    !std::isfinite(max_acceleration_m_s2) || max_acceleration_m_s2 <= 0.0)
  {
    throw std::invalid_argument("quintic trajectory limits must be finite and positive");
  }
  if (conservative_vector_norm(start.velocity) > max_speed_m_s ||
    conservative_vector_norm(finish.velocity) > max_speed_m_s ||
    conservative_vector_norm(start.acceleration) > max_acceleration_m_s2 ||
    conservative_vector_norm(finish.acceleration) > max_acceleration_m_s2)
  {
    throw std::invalid_argument("quintic boundary state exceeds trajectory limits");
  }

  std::array<double, 3> displacement{};
  for (std::size_t axis = 0U; axis < displacement.size(); ++axis) {
    displacement[axis] = finish.position[axis] - start.position[axis];
  }
  const double distance_m = vector_norm(displacement);
  if (!std::isfinite(distance_m)) {
    throw std::invalid_argument("quintic boundary displacement overflowed");
  }
  double duration_s = std::max(
    initial_duration_s, std::nextafter(
      distance_m / max_speed_m_s,
      std::numeric_limits<double>::infinity()));
  if (!std::isfinite(duration_s)) {
    return {};
  }
  if (duration_s > maximum_search_duration_s) {
    if (duration_satisfies_limits(
        start, finish, duration_s, max_speed_m_s,
        max_acceleration_m_s2))
    {
      return {DurationSearchStatus::CandidateFound, duration_s, 1U};
    }
    return {DurationSearchStatus::NoCandidateWithinBudget, 0.0, 1U};
  }

  double previous_duration_s = duration_s;
  bool has_previous_infeasible_duration = false;
  std::size_t evaluations = 0U;
  for (std::size_t evaluation = 0U; evaluation < maximum_evaluations; ++evaluation) {
    ++evaluations;
    if (duration_satisfies_limits(
        start, finish, duration_s, max_speed_m_s, max_acceleration_m_s2))
    {
      if (!has_previous_infeasible_duration) {
        return {
          DurationSearchStatus::CandidateFound, duration_s, evaluations};
      }
      double lower_s = previous_duration_s;
      double upper_s = duration_s;
      for (std::size_t refinement = 0U; refinement < refinement_iterations;
        ++refinement)
      {
        const double middle_s = lower_s + 0.5 * (upper_s - lower_s);
        ++evaluations;
        if (duration_satisfies_limits(
            start, finish, middle_s, max_speed_m_s, max_acceleration_m_s2))
        {
          upper_s = middle_s;
        } else {
          lower_s = middle_s;
        }
      }
      return {DurationSearchStatus::CandidateFound, upper_s, evaluations};
    }

    has_previous_infeasible_duration = true;
    previous_duration_s = duration_s;
    if (duration_s >= maximum_search_duration_s) {
      break;
    }
    const double next_duration_s = std::min(
      maximum_search_duration_s, duration_s * duration_growth);
    if (next_duration_s <= duration_s) {
      break;
    }
    duration_s = next_duration_s;
  }
  return {
    DurationSearchStatus::NoCandidateWithinBudget, 0.0, evaluations};
}

double constrained_quintic_duration(
  const TrajectoryState & start, const TrajectoryState & finish,
  const double initial_duration_s, const double max_speed_m_s,
  const double max_acceleration_m_s2)
{
  const auto result = search_constrained_quintic_duration(
    start, finish, initial_duration_s, max_speed_m_s,
    max_acceleration_m_s2);
  if (result.status == DurationSearchStatus::CandidateFound) {
    return result.duration_s;
  }
  throw std::runtime_error(
          "bounded quintic duration search found no candidate; feasibility is unknown");
}

QuinticSegment::QuinticSegment(
  const TrajectoryState & start, const TrajectoryState & finish,
  const double duration_s)
: duration_s_(duration_s)
{
  if (!std::isfinite(duration_s_) ||
    duration_s_ < kMinimumQuinticDurationS)
  {
    throw std::invalid_argument(
            "quintic segment duration is below the supported minimum");
  }
  if (!finite_state(start) || !finite_state(finish)) {
    throw std::invalid_argument("quintic boundary states must be finite");
  }

  const long double duration = static_cast<long double>(duration_s_);
  const long double duration_squared = duration * duration;
  for (std::size_t axis = 0U; axis < control_points_.size(); ++axis) {
    const long double start_position =
      static_cast<long double>(start.position[axis]);
    const long double finish_position =
      static_cast<long double>(finish.position[axis]);
    const long double start_velocity =
      static_cast<long double>(start.velocity[axis]);
    const long double finish_velocity =
      static_cast<long double>(finish.velocity[axis]);
    const long double start_acceleration =
      static_cast<long double>(start.acceleration[axis]);
    const long double finish_acceleration =
      static_cast<long double>(finish.acceleration[axis]);

    control_points_[axis] = {
      narrow_finite(start_position),
      narrow_finite(start_position + start_velocity * duration / 5.0L),
      narrow_finite(
        start_position + 2.0L * start_velocity * duration / 5.0L +
        start_acceleration * duration_squared / 20.0L),
      narrow_finite(
        finish_position - 2.0L * finish_velocity * duration / 5.0L +
        finish_acceleration * duration_squared / 20.0L),
      narrow_finite(finish_position - finish_velocity * duration / 5.0L),
      narrow_finite(finish_position)};

    const auto & controls = control_points_[axis];
    const long double represented_start_velocity =
      5.0L * (static_cast<long double>(controls[1]) - controls[0]) / duration;
    const long double represented_finish_velocity =
      5.0L * (static_cast<long double>(controls[5]) - controls[4]) / duration;
    const long double represented_start_acceleration =
      20.0L * (static_cast<long double>(controls[2]) - 2.0L * controls[1] +
      controls[0]) / duration_squared;
    const long double represented_finish_acceleration =
      20.0L * (static_cast<long double>(controls[5]) - 2.0L * controls[4] +
      controls[3]) / duration_squared;
    if (!boundary_component_matches(
        represented_start_velocity, start.velocity[axis]) ||
      !boundary_component_matches(
        represented_finish_velocity, finish.velocity[axis]) ||
      !boundary_component_matches(
        represented_start_acceleration, start.acceleration[axis]) ||
      !boundary_component_matches(
        represented_finish_acceleration, finish.acceleration[axis]))
    {
      throw std::overflow_error(
              "quintic boundary state is not representable at this scale");
    }
  }
}

TrajectoryState QuinticSegment::sample(const double time_s) const
{
  if (!std::isfinite(time_s)) {
    throw std::invalid_argument("quintic sample time must be finite");
  }
  const double clamped_time_s = std::clamp(time_s, 0.0, duration_s_);
  const double normalized_time =
    clamped_time_s >= duration_s_ ? 1.0 : clamped_time_s / duration_s_;

  TrajectoryState state{};
  for (std::size_t axis = 0U; axis < control_points_.size(); ++axis) {
    const auto velocity_controls = derivative_control_points(
      control_points_[axis], 1U, duration_s_);
    const auto acceleration_controls = derivative_control_points(
      control_points_[axis], 2U, duration_s_);
    state.position[axis] = evaluate_bernstein(
      control_points_[axis], kControlPointCount, normalized_time);
    state.velocity[axis] = evaluate_bernstein(
      velocity_controls, kControlPointCount - 1U, normalized_time);
    state.acceleration[axis] = evaluate_bernstein(
      acceleration_controls, kControlPointCount - 2U, normalized_time);
  }
  return state;
}

double QuinticSegment::duration() const
{
  return duration_s_;
}

ScalarBounds QuinticSegment::projected_derivative_bounds(
  const std::array<double, 3> & direction,
  const std::size_t derivative_order) const
{
  if (!finite_vector(direction) || derivative_order > kPolynomialDegree) {
    throw std::invalid_argument(
            "quintic proof direction must be finite and derivative order at most five");
  }

  std::array<std::array<Interval, kControlPointCount>, 3> component_controls{};
  for (std::size_t axis = 0U; axis < control_points_.size(); ++axis) {
    for (std::size_t control = 0U; control < kControlPointCount; ++control) {
      component_controls[axis][control] = {
        control_points_[axis][control], control_points_[axis][control]};
    }
  }

  std::size_t control_count = kControlPointCount;
  for (std::size_t order = 0U; order < derivative_order; ++order) {
    const double derivative_scale =
      static_cast<double>(kPolynomialDegree - order) / duration_s_;
    for (auto & axis_controls : component_controls) {
      for (std::size_t index = 0U; index + 1U < control_count; ++index) {
        axis_controls[index] = scale_by_positive(
          subtract_intervals(axis_controls[index + 1U], axis_controls[index]),
          derivative_scale);
      }
    }
    --control_count;
  }

  double minimum = std::numeric_limits<double>::infinity();
  double maximum = -std::numeric_limits<double>::infinity();
  for (std::size_t control = 0U; control < control_count; ++control) {
    Interval projection{};
    for (std::size_t axis = 0U; axis < component_controls.size(); ++axis) {
      projection = add_intervals(
        projection,
        multiply_interval_by_point(
          component_controls[axis][control], direction[axis]));
    }
    minimum = std::min(minimum, projection.lower);
    maximum = std::max(maximum, projection.upper);
  }
  if (!std::isfinite(minimum) || !std::isfinite(maximum)) {
    throw std::overflow_error("quintic derivative bounds overflowed");
  }
  return {minimum, maximum};
}

double QuinticSegment::conservative_derivative_norm_bound(
  const std::size_t derivative_order) const
{
  std::array<double, 3> maximum_components{};
  for (std::size_t axis = 0U; axis < maximum_components.size(); ++axis) {
    std::array<double, 3> direction{};
    direction[axis] = 1.0;
    const auto bounds = projected_derivative_bounds(direction, derivative_order);
    maximum_components[axis] = std::max(
      std::abs(bounds.minimum), std::abs(bounds.maximum));
  }
  return conservative_vector_norm(maximum_components);
}

bool QuinticSegment::is_contained_in_convex_corridor(
  const std::vector<ConvexHalfSpace> & half_spaces,
  const double clearance_m) const
{
  if (!std::isfinite(clearance_m) || clearance_m < 0.0 || half_spaces.empty()) {
    throw std::invalid_argument(
            "convex corridor must be nonempty with finite nonnegative clearance");
  }
  for (const auto & half_space : half_spaces) {
    if (!finite_vector(half_space.normal) ||
      !std::isfinite(half_space.maximum_projection_m))
    {
      throw std::invalid_argument("convex corridor half-space is invalid");
    }
    const double normal_norm_upper = conservative_vector_norm(half_space.normal);
    if (normal_norm_upper == 0.0) {
      throw std::invalid_argument("convex corridor half-space is invalid");
    }

    const auto bounds = projected_derivative_bounds(half_space.normal, 0U);
    double swept_maximum = bounds.maximum;
    if (clearance_m > 0.0) {
      const double clearance_projection = clearance_m * normal_norm_upper;
      if (!std::isfinite(clearance_projection)) {
        throw std::overflow_error("convex corridor clearance overflowed");
      }
      const double clearance_upper = next_up(clearance_projection);
      swept_maximum = add_intervals(
        {swept_maximum, swept_maximum},
        {clearance_upper, clearance_upper}).upper;
    }
    if (swept_maximum > half_space.maximum_projection_m) {
      return false;
    }
  }
  return true;
}

}  // namespace racing_planning
