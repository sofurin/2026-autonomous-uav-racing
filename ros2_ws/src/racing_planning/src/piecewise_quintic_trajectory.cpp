#include "racing_planning/piecewise_quintic_trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace racing_planning
{
namespace
{

constexpr std::size_t kPolynomialDegree = 5U;
constexpr std::size_t kControlPointCount = kPolynomialDegree + 1U;

bool finite_vector(const std::array<double, 3> & vector)
{
  return std::all_of(
    vector.begin(), vector.end(),
    [](const double value) {return std::isfinite(value);});
}

bool finite_knot(const QuinticKnot & knot)
{
  return finite_vector(knot.translation.position) &&
         finite_vector(knot.translation.velocity) &&
         finite_vector(knot.translation.acceleration) &&
         std::isfinite(knot.yaw.unwrapped_yaw_rad) &&
         std::isfinite(knot.yaw.yaw_rate_rad_s) &&
         std::isfinite(knot.yaw.yaw_acceleration_rad_s2);
}

bool narrow_finite(const long double value, double & result)
{
  const auto maximum =
    static_cast<long double>(std::numeric_limits<double>::max());
  if (!std::isfinite(value) || std::abs(value) > maximum) {
    return false;
  }
  result = static_cast<double>(value);
  return std::isfinite(result);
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

bool derivative_controls_are_finite(
  const std::array<double, kControlPointCount> & controls,
  const double duration_s)
{
  std::array<long double, kControlPointCount> differences{};
  for (std::size_t index = 0U; index < differences.size(); ++index) {
    differences[index] = static_cast<long double>(controls[index]);
  }

  std::size_t control_count = differences.size();
  long double scale = 1.0L;
  for (std::size_t order = 0U; order < kPolynomialDegree; ++order) {
    for (std::size_t index = 0U; index + 1U < control_count; ++index) {
      differences[index] = differences[index + 1U] - differences[index];
    }
    --control_count;
    scale *= static_cast<long double>(kPolynomialDegree - order) /
      static_cast<long double>(duration_s);
    for (std::size_t index = 0U; index < control_count; ++index) {
      double narrowed = 0.0;
      if (!narrow_finite(scale * differences[index], narrowed)) {
        return false;
      }
    }
  }
  return true;
}

bool make_scalar_controls(
  const double start_value, const double start_rate,
  const double start_acceleration, const double finish_value,
  const double finish_rate, const double finish_acceleration,
  const double duration_s,
  std::array<double, kControlPointCount> & controls)
{
  const long double duration = static_cast<long double>(duration_s);
  const long double duration_squared = duration * duration;
  const long double start = static_cast<long double>(start_value);
  const long double finish = static_cast<long double>(finish_value);
  const long double start_velocity = static_cast<long double>(start_rate);
  const long double finish_velocity = static_cast<long double>(finish_rate);
  const long double start_acc = static_cast<long double>(start_acceleration);
  const long double finish_acc = static_cast<long double>(finish_acceleration);
  const std::array<long double, kControlPointCount> exact_controls{{
    start,
    start + start_velocity * duration / 5.0L,
    start + 2.0L * start_velocity * duration / 5.0L +
    start_acc * duration_squared / 20.0L,
    finish - 2.0L * finish_velocity * duration / 5.0L +
    finish_acc * duration_squared / 20.0L,
    finish - finish_velocity * duration / 5.0L,
    finish}};
  for (std::size_t index = 0U; index < controls.size(); ++index) {
    if (!narrow_finite(exact_controls[index], controls[index])) {
      return false;
    }
  }

  const long double represented_start_rate =
    5.0L * (static_cast<long double>(controls[1]) - controls[0]) / duration;
  const long double represented_finish_rate =
    5.0L * (static_cast<long double>(controls[5]) - controls[4]) / duration;
  const long double represented_start_acceleration =
    20.0L * (static_cast<long double>(controls[2]) - 2.0L * controls[1] +
    controls[0]) / duration_squared;
  const long double represented_finish_acceleration =
    20.0L * (static_cast<long double>(controls[5]) - 2.0L * controls[4] +
    controls[3]) / duration_squared;
  return boundary_component_matches(represented_start_rate, start_rate) &&
         boundary_component_matches(represented_finish_rate, finish_rate) &&
         boundary_component_matches(
           represented_start_acceleration, start_acceleration) &&
         boundary_component_matches(
           represented_finish_acceleration, finish_acceleration) &&
         derivative_controls_are_finite(controls, duration_s);
}

std::array<double, kControlPointCount> derivative_controls(
  const std::array<double, kControlPointCount> & controls,
  const std::size_t derivative_order, const double duration_s)
{
  std::array<long double, kControlPointCount> differences{};
  for (std::size_t index = 0U; index < differences.size(); ++index) {
    differences[index] = static_cast<long double>(controls[index]);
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
    result[index] = static_cast<double>(scale * differences[index]);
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
      work[index] = (1.0L - u) * work[index] + u * work[index + 1U];
    }
  }
  return static_cast<double>(work[0]);
}

CanonicalTrajectoryBuildResult failure(
  const CanonicalTrajectoryBuildStatus status)
{
  return {status, std::nullopt};
}

}  // namespace

CanonicalPiecewiseTrajectory::CanonicalPiecewiseTrajectory(
  std::vector<QuinticKnot> knots,
  std::vector<QuinticPieceCoefficients> pieces,
  const double total_duration_s)
: knots_(std::move(knots)),
  pieces_(std::move(pieces)),
  total_duration_s_(total_duration_s) {}

CanonicalTrajectoryBuildResult CanonicalPiecewiseTrajectory::create(
  const std::vector<QuinticKnot> & knots,
  const std::vector<double> & piece_durations_s,
  const CanonicalTrajectoryBuildLimits limits)
{
  if (knots.empty() || piece_durations_s.empty() ||
    knots.size() - 1U != piece_durations_s.size() ||
    limits.maximum_piece_count == 0U ||
    !std::isfinite(limits.maximum_total_duration_s) ||
    limits.maximum_total_duration_s < kMinimumQuinticDurationS)
  {
    return failure(CanonicalTrajectoryBuildStatus::InvalidInput);
  }
  if (piece_durations_s.size() > limits.maximum_piece_count) {
    return failure(CanonicalTrajectoryBuildStatus::ResourceLimit);
  }
  if (!std::all_of(knots.begin(), knots.end(), finite_knot)) {
    return failure(CanonicalTrajectoryBuildStatus::InvalidInput);
  }

  long double total_duration = 0.0L;
  for (const double duration_s : piece_durations_s) {
    if (!std::isfinite(duration_s) ||
      duration_s < kMinimumQuinticDurationS)
    {
      return failure(CanonicalTrajectoryBuildStatus::InvalidInput);
    }
    total_duration += static_cast<long double>(duration_s);
    if (!std::isfinite(total_duration)) {
      return failure(
        CanonicalTrajectoryBuildStatus::NumericallyUnrepresentable);
    }
  }
  if (total_duration >
    static_cast<long double>(limits.maximum_total_duration_s))
  {
    return failure(CanonicalTrajectoryBuildStatus::ResourceLimit);
  }

  std::vector<QuinticPieceCoefficients> pieces{};
  pieces.reserve(piece_durations_s.size());
  double start_time_s = 0.0;
  for (std::size_t piece_index = 0U;
    piece_index < piece_durations_s.size(); ++piece_index)
  {
    QuinticPieceCoefficients piece{};
    piece.start_time_s = start_time_s;
    piece.end_time_s =
      piece.start_time_s + piece_durations_s[piece_index];
    if (!std::isfinite(piece.end_time_s) ||
      piece.end_time_s <= piece.start_time_s)
    {
      return failure(
        CanonicalTrajectoryBuildStatus::NumericallyUnrepresentable);
    }
    if (piece.end_time_s > limits.maximum_total_duration_s) {
      return failure(CanonicalTrajectoryBuildStatus::ResourceLimit);
    }
    // Coefficients use the duration that the binary global clock can actually
    // represent. The explicit end time is also the next piece's exact start,
    // so no one-ULP gap or overlap is hidden by the sampler.
    piece.duration_s = piece.end_time_s - piece.start_time_s;
    if (!std::isfinite(piece.duration_s) ||
      piece.duration_s < kMinimumQuinticDurationS)
    {
      return failure(
        CanonicalTrajectoryBuildStatus::NumericallyUnrepresentable);
    }
    const auto & start = knots[piece_index];
    const auto & finish = knots[piece_index + 1U];
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
      if (!make_scalar_controls(
          start.translation.position[axis],
          start.translation.velocity[axis],
          start.translation.acceleration[axis],
          finish.translation.position[axis],
          finish.translation.velocity[axis],
          finish.translation.acceleration[axis], piece.duration_s,
          piece.position_bernstein_m[axis]))
      {
        return failure(
          CanonicalTrajectoryBuildStatus::NumericallyUnrepresentable);
      }
    }
    if (!make_scalar_controls(
        start.yaw.unwrapped_yaw_rad, start.yaw.yaw_rate_rad_s,
        start.yaw.yaw_acceleration_rad_s2,
        finish.yaw.unwrapped_yaw_rad, finish.yaw.yaw_rate_rad_s,
        finish.yaw.yaw_acceleration_rad_s2, piece.duration_s,
        piece.yaw_bernstein_rad))
    {
      return failure(
        CanonicalTrajectoryBuildStatus::NumericallyUnrepresentable);
    }
    pieces.push_back(piece);
    start_time_s = piece.end_time_s;
  }

  CanonicalPiecewiseTrajectory trajectory{
    knots, std::move(pieces), start_time_s};
  return {
    CanonicalTrajectoryBuildStatus::Ready,
    std::optional<CanonicalPiecewiseTrajectory>{std::move(trajectory)}};
}

double CanonicalPiecewiseTrajectory::duration_s() const noexcept
{
  return total_duration_s_;
}

std::size_t CanonicalPiecewiseTrajectory::piece_count() const noexcept
{
  return pieces_.size();
}

const QuinticPieceCoefficients & CanonicalPiecewiseTrajectory::piece(
  const std::size_t index) const
{
  return pieces_.at(index);
}

const QuinticKnot & CanonicalPiecewiseTrajectory::start_knot() const noexcept
{
  return knots_.front();
}

const QuinticKnot & CanonicalPiecewiseTrajectory::terminal_knot() const noexcept
{
  return knots_.back();
}

QuinticKnot CanonicalPiecewiseTrajectory::realized_start_knot() const noexcept
{
  const auto sample = sample_at(0.0);
  return {sample->translation, sample->yaw};
}

QuinticKnot CanonicalPiecewiseTrajectory::realized_terminal_knot() const noexcept
{
  const auto sample = sample_at(total_duration_s_);
  return {sample->translation, sample->yaw};
}

std::optional<CanonicalTrajectorySample>
CanonicalPiecewiseTrajectory::sample_at(const double local_time_s) const noexcept
{
  if (!std::isfinite(local_time_s) || local_time_s < 0.0 ||
    local_time_s > total_duration_s_)
  {
    return std::nullopt;
  }

  const auto upper = std::upper_bound(
    pieces_.begin(), pieces_.end(), local_time_s,
    [](const double time_s, const QuinticPieceCoefficients & piece) {
      return time_s < piece.start_time_s;
    });
  const std::size_t piece_index = upper == pieces_.begin() ? 0U :
    static_cast<std::size_t>(std::distance(pieces_.begin(), upper) - 1);
  const auto & piece = pieces_[piece_index];
  if (local_time_s < piece.start_time_s ||
    local_time_s > piece.end_time_s)
  {
    return std::nullopt;
  }
  const double normalized_time =
    local_time_s == piece.start_time_s ? 0.0 :
    (local_time_s == piece.end_time_s ? 1.0 :
    (local_time_s - piece.start_time_s) / piece.duration_s);
  if (!std::isfinite(normalized_time) ||
    normalized_time < 0.0 || normalized_time > 1.0)
  {
    return std::nullopt;
  }

  CanonicalTrajectorySample sample{};
  for (std::size_t axis = 0U; axis < 3U; ++axis) {
    const auto velocity = derivative_controls(
      piece.position_bernstein_m[axis], 1U, piece.duration_s);
    const auto acceleration = derivative_controls(
      piece.position_bernstein_m[axis], 2U, piece.duration_s);
    sample.translation.position[axis] = evaluate_bernstein(
      piece.position_bernstein_m[axis], 6U, normalized_time);
    sample.translation.velocity[axis] = evaluate_bernstein(
      velocity, 5U, normalized_time);
    sample.translation.acceleration[axis] = evaluate_bernstein(
      acceleration, 4U, normalized_time);
  }
  const auto yaw_rate = derivative_controls(
    piece.yaw_bernstein_rad, 1U, piece.duration_s);
  const auto yaw_acceleration = derivative_controls(
    piece.yaw_bernstein_rad, 2U, piece.duration_s);
  sample.yaw.unwrapped_yaw_rad = evaluate_bernstein(
    piece.yaw_bernstein_rad, 6U, normalized_time);
  sample.yaw.yaw_rate_rad_s = evaluate_bernstein(
    yaw_rate, 5U, normalized_time);
  sample.yaw.yaw_acceleration_rad_s2 = evaluate_bernstein(
    yaw_acceleration, 4U, normalized_time);
  return sample;
}

}  // namespace racing_planning
