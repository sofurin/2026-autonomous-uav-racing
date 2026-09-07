#include "racing_planning/minimum_jerk_candidate.hpp"

#include "detail/canonical_trajectory_assembler.hpp"
#include "gcopter_minco_e0444f6/minco_s3nu.hpp"

#include <Eigen/Core>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace racing_planning
{
namespace
{

constexpr std::size_t kPolynomialDegree = 5U;
constexpr std::size_t kControlPointCount = kPolynomialDegree + 1U;
constexpr std::size_t kHardMaximumMinimumJerkPieceCount = 32U;
constexpr long double kMaximumRepresentedDurationRatio = 32.0L;
constexpr long double kResidualToleranceMultiplier = 65536.0L;

using PinnedMincoS3Nu = third_party::gcopter_e0444f6::MincoS3Nu;

struct BinaryClock
{
  std::vector<double> start_times_s{};
  std::vector<double> end_times_s{};
  std::vector<double> durations_s{};
  double total_duration_s{0.0};
};

struct PowerEvaluation
{
  long double value{0.0L};
  long double absolute_term_sum{0.0L};
  bool finite{false};
};

MinimumJerkCandidateBuildResult failure(
  const MinimumJerkCandidateBuildStatus status)
{
  return {status, std::nullopt};
}

bool finite_vector(const std::array<double, 3> & values)
{
  return std::all_of(
    values.begin(), values.end(),
    [](const double value) {return std::isfinite(value);});
}

bool finite_yaw(const YawState & yaw)
{
  return std::isfinite(yaw.unwrapped_yaw_rad) &&
         std::isfinite(yaw.yaw_rate_rad_s) &&
         std::isfinite(yaw.yaw_acceleration_rad_s2);
}

bool finite_knot(const QuinticKnot & knot)
{
  return finite_vector(knot.translation.position) &&
         finite_vector(knot.translation.velocity) &&
         finite_vector(knot.translation.acceleration) &&
         finite_yaw(knot.yaw);
}

bool narrow_finite(const long double value, double & narrowed)
{
  const long double maximum =
    static_cast<long double>(std::numeric_limits<double>::max());
  if (!std::isfinite(value) || std::abs(value) > maximum) {
    return false;
  }
  narrowed = static_cast<double>(value);
  return std::isfinite(narrowed);
}

std::optional<BinaryClock> make_binary_clock(
  const std::vector<double> & requested_durations_s,
  const CanonicalTrajectoryBuildLimits & limits,
  MinimumJerkCandidateBuildStatus & failure_status)
{
  BinaryClock clock{};
  clock.start_times_s.reserve(requested_durations_s.size());
  clock.end_times_s.reserve(requested_durations_s.size());
  clock.durations_s.reserve(requested_durations_s.size());

  long double requested_total = 0.0L;
  double start_time_s = 0.0;
  for (const double requested_duration_s : requested_durations_s) {
    if (!std::isfinite(requested_duration_s) ||
      requested_duration_s < kMinimumQuinticDurationS)
    {
      failure_status = MinimumJerkCandidateBuildStatus::InvalidRequest;
      return std::nullopt;
    }
    requested_total += static_cast<long double>(requested_duration_s);
    if (!std::isfinite(requested_total)) {
      failure_status =
        MinimumJerkCandidateBuildStatus::NumericalAdaptationFailure;
      return std::nullopt;
    }
    if (requested_total >
      static_cast<long double>(limits.maximum_total_duration_s))
    {
      failure_status = MinimumJerkCandidateBuildStatus::ResourceLimit;
      return std::nullopt;
    }

    const double end_time_s = start_time_s + requested_duration_s;
    if (!std::isfinite(end_time_s) || end_time_s <= start_time_s) {
      failure_status =
        MinimumJerkCandidateBuildStatus::NumericalAdaptationFailure;
      return std::nullopt;
    }
    if (end_time_s > limits.maximum_total_duration_s) {
      failure_status = MinimumJerkCandidateBuildStatus::ResourceLimit;
      return std::nullopt;
    }
    const double represented_duration_s = end_time_s - start_time_s;
    if (!std::isfinite(represented_duration_s) ||
      represented_duration_s < kMinimumQuinticDurationS)
    {
      failure_status =
        MinimumJerkCandidateBuildStatus::NumericalAdaptationFailure;
      return std::nullopt;
    }

    clock.start_times_s.push_back(start_time_s);
    clock.end_times_s.push_back(end_time_s);
    clock.durations_s.push_back(represented_duration_s);
    start_time_s = end_time_s;
  }
  clock.total_duration_s = start_time_s;
  return clock;
}

std::optional<Eigen::Matrix3d> scaled_pva_matrix(
  const QuinticKnot & knot, const double time_reference_s)
{
  Eigen::Matrix3d matrix{};
  for (Eigen::Index axis = 0; axis < 3; ++axis) {
    const auto index = static_cast<std::size_t>(axis);
    matrix(axis, 0) = knot.translation.position[index];
    if (!narrow_finite(
        static_cast<long double>(knot.translation.velocity[index]) *
        static_cast<long double>(time_reference_s), matrix(axis, 1)) ||
      !narrow_finite(
        static_cast<long double>(knot.translation.acceleration[index]) *
        static_cast<long double>(time_reference_s) *
        static_cast<long double>(time_reference_s), matrix(axis, 2)))
    {
      return std::nullopt;
    }
  }
  return matrix;
}

PowerEvaluation evaluate_power_derivative(
  const Eigen::MatrixX3d & coefficients,
  const std::size_t piece_index,
  const std::size_t axis,
  const std::size_t derivative_order,
  const double local_time_s)
{
  PowerEvaluation result{};
  if (derivative_order > kPolynomialDegree) {
    return result;
  }

  const long double time = static_cast<long double>(local_time_s);
  for (std::size_t power = derivative_order;
    power <= kPolynomialDegree; ++power)
  {
    long double derivative_factor = 1.0L;
    for (std::size_t factor = 0U; factor < derivative_order; ++factor) {
      derivative_factor *= static_cast<long double>(power - factor);
    }
    long double time_power = 1.0L;
    for (std::size_t exponent = 0U;
      exponent < power - derivative_order; ++exponent)
    {
      time_power *= time;
    }
    const long double term =
      static_cast<long double>(coefficients(
      static_cast<Eigen::Index>(6U * piece_index + power),
      static_cast<Eigen::Index>(axis))) *
      derivative_factor * time_power;
    result.value += term;
    result.absolute_term_sum += std::abs(term);
  }
  result.finite = std::isfinite(result.value) &&
    std::isfinite(result.absolute_term_sum);
  return result;
}

bool residual_matches(
  const PowerEvaluation & left,
  const PowerEvaluation & right)
{
  if (!left.finite || !right.finite) {
    return false;
  }
  const long double scale = std::max({
      1.0L, left.absolute_term_sum, right.absolute_term_sum,
      std::abs(left.value), std::abs(right.value)});
  const long double tolerance =
    kResidualToleranceMultiplier *
    static_cast<long double>(std::numeric_limits<double>::epsilon()) * scale;
  return std::abs(left.value - right.value) <= tolerance;
}

PowerEvaluation expected_value(const double value)
{
  const long double promoted = static_cast<long double>(value);
  return {promoted, std::abs(promoted), std::isfinite(value)};
}

PowerEvaluation evaluate_physical_power_derivative(
  const Eigen::MatrixX3d & coefficients,
  const std::size_t piece_index,
  const std::size_t axis,
  const std::size_t derivative_order,
  const double local_scaled_time,
  const double time_reference_s)
{
  auto result = evaluate_power_derivative(
    coefficients, piece_index, axis, derivative_order, local_scaled_time);
  long double physical_scale = 1.0L;
  for (std::size_t order = 0U; order < derivative_order; ++order) {
    physical_scale /= static_cast<long double>(time_reference_s);
  }
  result.value *= physical_scale;
  result.absolute_term_sum *= std::abs(physical_scale);
  result.finite = result.finite && std::isfinite(result.value) &&
    std::isfinite(result.absolute_term_sum);
  return result;
}

bool solver_constraints_match(
  const MinimumJerkCandidateRequest & request,
  const std::vector<double> & scaled_durations,
  const double time_reference_s,
  const Eigen::MatrixX3d & coefficients)
{
  const std::size_t piece_count = scaled_durations.size();
  if (coefficients.rows() != static_cast<Eigen::Index>(6U * piece_count) ||
    coefficients.cols() != 3 || !coefficients.allFinite())
  {
    return false;
  }

  const std::array<const std::array<double, 3> *, 3> head_components{{
      &request.start.translation.position,
      &request.start.translation.velocity,
      &request.start.translation.acceleration}};
  const std::array<const std::array<double, 3> *, 3> tail_components{{
      &request.terminal.translation.position,
      &request.terminal.translation.velocity,
      &request.terminal.translation.acceleration}};
  for (std::size_t axis = 0U; axis < 3U; ++axis) {
    for (std::size_t order = 0U; order <= 2U; ++order) {
      if (!residual_matches(
          evaluate_physical_power_derivative(
            coefficients, 0U, axis, order, 0.0, time_reference_s),
          expected_value((*head_components[order])[axis])) ||
        !residual_matches(
          evaluate_physical_power_derivative(
            coefficients, piece_count - 1U, axis, order,
            scaled_durations.back(), time_reference_s),
          expected_value((*tail_components[order])[axis])))
      {
        return false;
      }
    }

    for (std::size_t join = 0U; join + 1U < piece_count; ++join) {
      const auto waypoint =
        expected_value(request.interior_positions_m[join][axis]);
      if (!residual_matches(
          evaluate_physical_power_derivative(
            coefficients, join, axis, 0U, scaled_durations[join],
            time_reference_s),
          waypoint) ||
        !residual_matches(
          evaluate_physical_power_derivative(
            coefficients, join + 1U, axis, 0U, 0.0,
            time_reference_s), waypoint))
      {
        return false;
      }
      for (std::size_t order = 0U; order <= 4U; ++order) {
        if (!residual_matches(
            evaluate_physical_power_derivative(
              coefficients, join, axis, order, scaled_durations[join],
              time_reference_s),
            evaluate_physical_power_derivative(
              coefficients, join + 1U, axis, order, 0.0,
              time_reference_s)))
        {
          return false;
        }
      }
    }
  }
  return true;
}

bool power_to_normalized_bernstein(
  const Eigen::MatrixX3d & coefficients,
  const std::size_t piece_index,
  const std::size_t axis,
  const double scaled_duration,
  std::array<double, kControlPointCount> & controls)
{
  constexpr std::array<long double, 6> degree_binomials{{
      1.0L, 5.0L, 10.0L, 10.0L, 5.0L, 1.0L}};
  constexpr std::array<std::array<long double, 6>, 6> binomials{{
      {{1.0L, 0.0L, 0.0L, 0.0L, 0.0L, 0.0L}},
      {{1.0L, 1.0L, 0.0L, 0.0L, 0.0L, 0.0L}},
      {{1.0L, 2.0L, 1.0L, 0.0L, 0.0L, 0.0L}},
      {{1.0L, 3.0L, 3.0L, 1.0L, 0.0L, 0.0L}},
      {{1.0L, 4.0L, 6.0L, 4.0L, 1.0L, 0.0L}},
      {{1.0L, 5.0L, 10.0L, 10.0L, 5.0L, 1.0L}}}};

  std::array<long double, 6> normalized_power{};
  long double duration_power = 1.0L;
  for (std::size_t power = 0U; power <= kPolynomialDegree; ++power) {
    normalized_power[power] =
      static_cast<long double>(coefficients(
      static_cast<Eigen::Index>(6U * piece_index + power),
      static_cast<Eigen::Index>(axis))) * duration_power;
    if (!std::isfinite(normalized_power[power])) {
      return false;
    }
    duration_power *= static_cast<long double>(scaled_duration);
  }

  for (std::size_t control = 0U;
    control < kControlPointCount; ++control)
  {
    long double value = 0.0L;
    for (std::size_t power = 0U; power <= control; ++power) {
      value += normalized_power[power] *
        binomials[control][power] / degree_binomials[power];
    }
    if (!narrow_finite(value, controls[control])) {
      return false;
    }
  }
  return true;
}

bool make_yaw_controls(
  const YawState & start,
  const YawState & finish,
  const double duration_s,
  std::array<double, kControlPointCount> & controls)
{
  const long double duration = static_cast<long double>(duration_s);
  const long double duration_squared = duration * duration;
  const long double start_yaw =
    static_cast<long double>(start.unwrapped_yaw_rad);
  const long double finish_yaw =
    static_cast<long double>(finish.unwrapped_yaw_rad);
  const long double start_rate =
    static_cast<long double>(start.yaw_rate_rad_s);
  const long double finish_rate =
    static_cast<long double>(finish.yaw_rate_rad_s);
  const long double start_acceleration =
    static_cast<long double>(start.yaw_acceleration_rad_s2);
  const long double finish_acceleration =
    static_cast<long double>(finish.yaw_acceleration_rad_s2);
  const std::array<long double, 6> values{{
      start_yaw,
      start_yaw + start_rate * duration / 5.0L,
      start_yaw + 2.0L * start_rate * duration / 5.0L +
      start_acceleration * duration_squared / 20.0L,
      finish_yaw - 2.0L * finish_rate * duration / 5.0L +
      finish_acceleration * duration_squared / 20.0L,
      finish_yaw - finish_rate * duration / 5.0L,
      finish_yaw}};
  for (std::size_t index = 0U; index < controls.size(); ++index) {
    if (!narrow_finite(values[index], controls[index])) {
      return false;
    }
  }
  return true;
}

long double bernstein_endpoint_derivative(
  const std::array<double, 6> & controls,
  const std::size_t derivative_order,
  const double duration_s,
  const bool at_end)
{
  std::array<long double, 6> work{};
  for (std::size_t index = 0U; index < controls.size(); ++index) {
    work[index] = static_cast<long double>(controls[index]);
  }
  std::size_t count = work.size();
  long double scale = 1.0L;
  for (std::size_t order = 0U; order < derivative_order; ++order) {
    for (std::size_t index = 0U; index + 1U < count; ++index) {
      work[index] = work[index + 1U] - work[index];
    }
    --count;
    scale *= static_cast<long double>(5U - order) /
      static_cast<long double>(duration_s);
  }
  return scale * work[at_end ? count - 1U : 0U];
}

bool approximately_equal(const long double left, const long double right)
{
  if (!std::isfinite(left) || !std::isfinite(right)) {
    return false;
  }
  const long double scale = std::max({1.0L, std::abs(left), std::abs(right)});
  return std::abs(left - right) <=
         kResidualToleranceMultiplier *
         static_cast<long double>(std::numeric_limits<double>::epsilon()) *
         scale;
}

bool canonical_projection_is_sane(
  const CanonicalPiecewiseTrajectory & trajectory,
  const MinimumJerkCandidateRequest & request)
{
  const auto realized_start = trajectory.realized_start_knot();
  const auto realized_terminal = trajectory.realized_terminal_knot();
  const std::array<const QuinticKnot *, 2> realized{{
      &realized_start, &realized_terminal}};
  const std::array<const QuinticKnot *, 2> requested{{
      &request.start, &request.terminal}};
  for (std::size_t endpoint = 0U; endpoint < realized.size(); ++endpoint) {
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
      if (!approximately_equal(
          realized[endpoint]->translation.position[axis],
          requested[endpoint]->translation.position[axis]) ||
        !approximately_equal(
          realized[endpoint]->translation.velocity[axis],
          requested[endpoint]->translation.velocity[axis]) ||
        !approximately_equal(
          realized[endpoint]->translation.acceleration[axis],
          requested[endpoint]->translation.acceleration[axis]))
      {
        return false;
      }
    }
    if (!approximately_equal(
        realized[endpoint]->yaw.unwrapped_yaw_rad,
        requested[endpoint]->yaw.unwrapped_yaw_rad) ||
      !approximately_equal(
        realized[endpoint]->yaw.yaw_rate_rad_s,
        requested[endpoint]->yaw.yaw_rate_rad_s) ||
      !approximately_equal(
        realized[endpoint]->yaw.yaw_acceleration_rad_s2,
        requested[endpoint]->yaw.yaw_acceleration_rad_s2))
    {
      return false;
    }
  }

  for (std::size_t join = 0U; join + 1U < trajectory.piece_count(); ++join) {
    const auto & left = trajectory.piece(join);
    const auto & right = trajectory.piece(join + 1U);
    const auto sample = trajectory.sample_at(right.start_time_s);
    if (!sample.has_value()) {
      return false;
    }
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
      if (!approximately_equal(
          sample->translation.position[axis],
          request.interior_positions_m[join][axis]))
      {
        return false;
      }
      for (std::size_t order = 0U; order <= 4U; ++order) {
        if (!approximately_equal(
            bernstein_endpoint_derivative(
              left.position_bernstein_m[axis], order,
              left.duration_s, true),
            bernstein_endpoint_derivative(
              right.position_bernstein_m[axis], order,
              right.duration_s, false)))
        {
          return false;
        }
      }
    }
    for (std::size_t order = 0U; order <= 2U; ++order) {
      if (!approximately_equal(
          bernstein_endpoint_derivative(
            left.yaw_bernstein_rad, order, left.duration_s, true),
          bernstein_endpoint_derivative(
            right.yaw_bernstein_rad, order, right.duration_s, false)))
      {
        return false;
      }
    }
  }
  return true;
}

std::vector<QuinticKnot> make_metadata_knots(
  const MinimumJerkCandidateRequest & request,
  const Eigen::MatrixX3d & coefficients,
  const double time_reference_s)
{
  std::vector<QuinticKnot> knots{};
  knots.reserve(request.piece_durations_s.size() + 1U);
  knots.push_back(request.start);
  for (std::size_t join = 0U;
    join < request.interior_positions_m.size(); ++join)
  {
    QuinticKnot knot{};
    knot.translation.position = request.interior_positions_m[join];
    const std::size_t right_piece = join + 1U;
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
      knot.translation.velocity[axis] = coefficients(
        static_cast<Eigen::Index>(6U * right_piece + 1U),
        static_cast<Eigen::Index>(axis)) / time_reference_s;
      knot.translation.acceleration[axis] = 2.0 * coefficients(
        static_cast<Eigen::Index>(6U * right_piece + 2U),
        static_cast<Eigen::Index>(axis)) /
        (time_reference_s * time_reference_s);
    }
    knot.yaw = request.interior_yaw_states[join];
    knots.push_back(knot);
  }
  knots.push_back(request.terminal);
  return knots;
}

}  // namespace

const CanonicalPiecewiseTrajectory &
UncertifiedMinimumJerkCandidate::trajectory() const noexcept
{
  return trajectory_;
}

std::string_view minimum_jerk_generator_profile_id() noexcept
{
  return
    "racing-planning-minco-s3nu-v1@gcopter-"
    "e0444f6d47b84f972ced91746b05feb36ce1fd4f";
}

std::string_view
UncertifiedMinimumJerkCandidate::generator_profile_id() const noexcept
{
  return minimum_jerk_generator_profile_id();
}

UncertifiedMinimumJerkCandidate::UncertifiedMinimumJerkCandidate(
  CanonicalPiecewiseTrajectory trajectory)
: trajectory_(std::move(trajectory)) {}

MinimumJerkCandidateBuildResult build_uncertified_minimum_jerk_candidate(
  const MinimumJerkCandidateRequest & request,
  const CanonicalTrajectoryBuildLimits limits)
{
  const std::size_t piece_count = request.piece_durations_s.size();
  if (piece_count == 0U ||
    request.interior_positions_m.size() != piece_count - 1U ||
    request.interior_yaw_states.size() != piece_count - 1U ||
    limits.maximum_piece_count == 0U ||
    !std::isfinite(limits.maximum_total_duration_s) ||
    limits.maximum_total_duration_s < kMinimumQuinticDurationS)
  {
    return failure(MinimumJerkCandidateBuildStatus::InvalidRequest);
  }
  // Enforce hard work bounds before scanning any caller-owned vectors.
  if (piece_count > limits.maximum_piece_count ||
    piece_count > kHardMaximumMinimumJerkPieceCount)
  {
    return failure(MinimumJerkCandidateBuildStatus::ResourceLimit);
  }
  if (!finite_knot(request.start) || !finite_knot(request.terminal) ||
    !std::all_of(
      request.interior_positions_m.begin(),
      request.interior_positions_m.end(), finite_vector) ||
    !std::all_of(
      request.interior_yaw_states.begin(),
      request.interior_yaw_states.end(), finite_yaw))
  {
    return failure(MinimumJerkCandidateBuildStatus::InvalidRequest);
  }

  MinimumJerkCandidateBuildStatus clock_failure =
    MinimumJerkCandidateBuildStatus::NumericalAdaptationFailure;
  const auto clock = make_binary_clock(
    request.piece_durations_s, limits, clock_failure);
  if (!clock.has_value()) {
    return failure(clock_failure);
  }
  const auto duration_extrema = std::minmax_element(
    clock->durations_s.begin(), clock->durations_s.end());
  const double time_reference_s = *duration_extrema.second;
  if (static_cast<long double>(*duration_extrema.second) >
    kMaximumRepresentedDurationRatio *
    static_cast<long double>(*duration_extrema.first))
  {
    // V1 bounds the relative fifth-power scale before nondimensionalizing the
    // global time variable. This is not a feasibility result.
    return failure(
      MinimumJerkCandidateBuildStatus::NumericalAdaptationFailure);
  }

  std::vector<double> scaled_durations{};
  scaled_durations.reserve(piece_count);
  for (const double physical_duration_s : clock->durations_s) {
    const double scaled_duration = physical_duration_s / time_reference_s;
    if (!std::isfinite(scaled_duration) || scaled_duration <= 0.0 ||
      scaled_duration > 1.0)
    {
      return failure(
        MinimumJerkCandidateBuildStatus::NumericalAdaptationFailure);
    }
    scaled_durations.push_back(scaled_duration);
  }
  const auto scaled_head = scaled_pva_matrix(request.start, time_reference_s);
  const auto scaled_terminal = scaled_pva_matrix(
    request.terminal, time_reference_s);
  if (!scaled_head.has_value() || !scaled_terminal.has_value()) {
    return failure(
      MinimumJerkCandidateBuildStatus::NumericalAdaptationFailure);
  }

  Eigen::Matrix3Xd interior_positions(
    3, static_cast<Eigen::Index>(piece_count - 1U));
  for (std::size_t waypoint = 0U;
    waypoint < request.interior_positions_m.size(); ++waypoint)
  {
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
      interior_positions(
        static_cast<Eigen::Index>(axis),
        static_cast<Eigen::Index>(waypoint)) =
        request.interior_positions_m[waypoint][axis];
    }
  }
  Eigen::VectorXd durations(static_cast<Eigen::Index>(piece_count));
  for (std::size_t index = 0U; index < piece_count; ++index) {
    durations(static_cast<Eigen::Index>(index)) = scaled_durations[index];
  }

  PinnedMincoS3Nu solver{};
  if (!solver.set_conditions(
      *scaled_head, *scaled_terminal,
      static_cast<int>(piece_count)) ||
    !solver.set_parameters(interior_positions, durations))
  {
    return failure(
      MinimumJerkCandidateBuildStatus::NumericalAdaptationFailure);
  }
  const auto & power_coefficients = solver.coefficients();
  if (!solver_constraints_match(
      request, scaled_durations, time_reference_s, power_coefficients))
  {
    return failure(
      MinimumJerkCandidateBuildStatus::NumericalAdaptationFailure);
  }

  std::vector<QuinticPieceCoefficients> pieces{};
  pieces.reserve(piece_count);
  std::vector<YawState> yaw_knots{};
  yaw_knots.reserve(piece_count + 1U);
  yaw_knots.push_back(request.start.yaw);
  yaw_knots.insert(
    yaw_knots.end(), request.interior_yaw_states.begin(),
    request.interior_yaw_states.end());
  yaw_knots.push_back(request.terminal.yaw);

  for (std::size_t piece_index = 0U;
    piece_index < piece_count; ++piece_index)
  {
    QuinticPieceCoefficients piece{};
    piece.start_time_s = clock->start_times_s[piece_index];
    piece.end_time_s = clock->end_times_s[piece_index];
    piece.duration_s = clock->durations_s[piece_index];
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
      if (!power_to_normalized_bernstein(
          power_coefficients, piece_index, axis,
          scaled_durations[piece_index],
          piece.position_bernstein_m[axis]))
      {
        return failure(
          MinimumJerkCandidateBuildStatus::NumericalAdaptationFailure);
      }
    }
    if (!make_yaw_controls(
        yaw_knots[piece_index], yaw_knots[piece_index + 1U],
        piece.duration_s, piece.yaw_bernstein_rad))
    {
      return failure(
        MinimumJerkCandidateBuildStatus::NumericalAdaptationFailure);
    }
    pieces.push_back(piece);
  }

  auto trajectory = detail::CanonicalTrajectoryAssembler::assemble(
    make_metadata_knots(request, power_coefficients, time_reference_s),
    std::move(pieces),
    clock->total_duration_s);
  if (!trajectory.has_value() ||
    !canonical_projection_is_sane(*trajectory, request))
  {
    return failure(
      MinimumJerkCandidateBuildStatus::CanonicalValidationFailed);
  }

  UncertifiedMinimumJerkCandidate candidate{std::move(*trajectory)};
  return {
    MinimumJerkCandidateBuildStatus::UncertifiedCandidateBuilt,
    std::optional<UncertifiedMinimumJerkCandidate>{std::move(candidate)}};
}

}  // namespace racing_planning
