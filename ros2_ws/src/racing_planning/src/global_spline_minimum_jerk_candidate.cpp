#include "racing_planning/global_spline_minimum_jerk_candidate.hpp"

#include <Eigen/Core>
#include <Eigen/LU>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <new>
#include <optional>
#include <utility>
#include <vector>

namespace racing_planning
{
namespace
{

constexpr std::size_t kDegree = 5U;
constexpr std::size_t kEndpointMultiplicity = kDegree + 1U;
constexpr std::size_t kEquilibrationIterations = 2U;
constexpr double kMinimumReciprocalCondition =
  1.4901161193847656e-8;  // 2^-26 == sqrt(binary64 epsilon).
constexpr long double kResidualMultiplier = 4096.0L;
constexpr std::size_t kLegacyEquivalenceProbeSubdivisions = 8U;
constexpr long double kLegacyEquivalenceToleranceMultiplier =
  268435456.0L;  // 2^28: bounded diagnostic tolerance, never a safety proof.
constexpr std::string_view kGeneratorProfileId{
  "racing-planning-global-bspline-finalizer-v2+minco-s3nu-gate@"
  "gcopter-"
  "e0444f6d47b84f972ced91746b05feb36ce1fd4f"};

struct InterpolationSystem
{
  Eigen::MatrixXd matrix{};
  Eigen::MatrixXd right_hand_side{};
};

struct FinalizedControls
{
  Eigen::MatrixXd translation{};
  Eigen::MatrixXd yaw{};
  Eigen::MatrixXd translation_matrix{};
  Eigen::MatrixXd yaw_matrix{};
};

GlobalSplineMinimumJerkBuildResult failure(
  const GlobalSplineMinimumJerkBuildStatus status)
{
  return {status, std::nullopt};
}

bool narrow_finite(const long double value, double & result)
{
  if (!std::isfinite(value) ||
    std::abs(value) >
    static_cast<long double>(std::numeric_limits<double>::max()))
  {
    return false;
  }
  result = static_cast<double>(value);
  return std::isfinite(result);
}

std::vector<double> make_open_knots(
  const std::vector<double> & normalized_breaks,
  const std::size_t internal_multiplicity)
{
  std::vector<double> knots{};
  knots.reserve(
    2U * kEndpointMultiplicity +
    (normalized_breaks.size() - 2U) * internal_multiplicity);
  knots.insert(knots.end(), kEndpointMultiplicity, 0.0);
  for (std::size_t index = 1U; index + 1U < normalized_breaks.size(); ++index) {
    knots.insert(
      knots.end(), internal_multiplicity, normalized_breaks[index]);
  }
  knots.insert(knots.end(), kEndpointMultiplicity, 1.0);
  return knots;
}

bool differentiate_control_net(
  std::vector<long double> & controls,
  std::vector<long double> & knots,
  std::size_t & degree)
{
  if (degree == 0U || controls.size() < 2U ||
    knots.size() != controls.size() + degree + 1U)
  {
    return false;
  }
  std::vector<long double> derivative{};
  derivative.reserve(controls.size() - 1U);
  for (std::size_t index = 0U; index + 1U < controls.size(); ++index) {
    const long double denominator =
      knots[index + degree + 1U] - knots[index + 1U];
    if (!(denominator > 0.0L) || !std::isfinite(denominator)) {
      return false;
    }
    const long double value = static_cast<long double>(degree) *
      (controls[index + 1U] - controls[index]) / denominator;
    if (!std::isfinite(value)) {
      return false;
    }
    derivative.push_back(value);
  }
  knots.erase(knots.begin());
  knots.pop_back();
  controls = std::move(derivative);
  --degree;
  return true;
}

std::optional<long double> evaluate_scalar_spline(
  std::vector<long double> controls,
  std::vector<long double> knots,
  std::size_t degree,
  const long double normalized_time,
  const std::size_t derivative_order)
{
  for (std::size_t order = 0U; order < derivative_order; ++order) {
    if (!differentiate_control_net(controls, knots, degree)) {
      return std::nullopt;
    }
  }
  if (controls.empty() || knots.size() != controls.size() + degree + 1U ||
    !std::isfinite(normalized_time))
  {
    return std::nullopt;
  }
  const long double domain_start = knots[degree];
  const long double domain_finish = knots[controls.size()];
  if (normalized_time < domain_start || normalized_time > domain_finish) {
    return std::nullopt;
  }

  std::size_t span = controls.size() - 1U;
  if (normalized_time < domain_finish) {
    const auto upper = std::upper_bound(
      knots.begin(), knots.end(), normalized_time);
    if (upper == knots.begin()) {
      return std::nullopt;
    }
    span = static_cast<std::size_t>(
      std::distance(knots.begin(), upper) - 1);
    span = std::max(degree, std::min(span, controls.size() - 1U));
  }

  std::vector<long double> working(degree + 1U);
  for (std::size_t index = 0U; index <= degree; ++index) {
    working[index] = controls[span - degree + index];
  }
  for (std::size_t recursion = 1U; recursion <= degree; ++recursion) {
    for (std::size_t index = degree + 1U; index-- > recursion; ) {
      const std::size_t knot_index = span - degree + index;
      const long double denominator =
        knots[span + 1U + index - recursion] - knots[knot_index];
      if (!(denominator > 0.0L) || !std::isfinite(denominator)) {
        return std::nullopt;
      }
      const long double alpha =
        (normalized_time - knots[knot_index]) / denominator;
      working[index] =
        (1.0L - alpha) * working[index - 1U] + alpha * working[index];
    }
  }
  if (!std::isfinite(working[degree])) {
    return std::nullopt;
  }
  return working[degree];
}

std::optional<Eigen::VectorXd> basis_derivative_row(
  const std::vector<double> & knots,
  const std::size_t control_count,
  const double normalized_time,
  const std::size_t derivative_order)
{
  if (control_count == 0U || derivative_order > 2U) {
    return std::nullopt;
  }
  const std::vector<long double> working_knots(knots.begin(), knots.end());
  Eigen::VectorXd row(static_cast<Eigen::Index>(control_count));
  for (std::size_t control = 0U; control < control_count; ++control) {
    std::vector<long double> unit_controls(control_count, 0.0L);
    unit_controls[control] = 1.0L;
    const auto value = evaluate_scalar_spline(
      std::move(unit_controls), working_knots, kDegree,
      static_cast<long double>(normalized_time), derivative_order);
    if (!value.has_value() ||
      !narrow_finite(*value, row(static_cast<Eigen::Index>(control))))
    {
      return std::nullopt;
    }
  }
  return row;
}

bool scaled_value(
  const double physical_value,
  const double time_reference_s,
  const std::size_t derivative_order,
  double & result)
{
  long double value = static_cast<long double>(physical_value);
  for (std::size_t order = 0U; order < derivative_order; ++order) {
    value *= static_cast<long double>(time_reference_s);
  }
  return narrow_finite(value, result);
}

std::optional<InterpolationSystem> build_translation_system(
  const MinimumJerkCandidateRequest & request,
  const std::vector<double> & normalized_breaks,
  const double time_reference_s)
{
  const std::size_t piece_count = normalized_breaks.size() - 1U;
  const std::size_t control_count = piece_count + 5U;
  const auto knots = make_open_knots(normalized_breaks, 1U);
  InterpolationSystem system{};
  system.matrix.resize(
    static_cast<Eigen::Index>(control_count),
    static_cast<Eigen::Index>(control_count));
  system.right_hand_side.resize(
    static_cast<Eigen::Index>(control_count), 3);

  auto assign_row = [&](const std::size_t row_index,
      const double time, const std::size_t derivative_order,
      const std::array<double, 3> & values) -> bool
    {
      const auto basis = basis_derivative_row(
        knots, control_count, time, derivative_order);
      if (!basis.has_value()) {
        return false;
      }
      system.matrix.row(static_cast<Eigen::Index>(row_index)) =
        basis->transpose();
      for (std::size_t axis = 0U; axis < 3U; ++axis) {
        if (!scaled_value(
            values[axis], time_reference_s, derivative_order,
            system.right_hand_side(
              static_cast<Eigen::Index>(row_index),
              static_cast<Eigen::Index>(axis))))
        {
          return false;
        }
      }
      return true;
    };

  if (!assign_row(0U, 0.0, 0U, request.start.translation.position) ||
    !assign_row(1U, 0.0, 1U, request.start.translation.velocity) ||
    !assign_row(2U, 0.0, 2U, request.start.translation.acceleration))
  {
    return std::nullopt;
  }
  for (std::size_t index = 1U; index < piece_count; ++index) {
    if (!assign_row(
        2U + index, normalized_breaks[index], 0U,
        request.interior_positions_m[index - 1U]))
    {
      return std::nullopt;
    }
  }
  const std::size_t final_row = piece_count + 2U;
  if (!assign_row(
      final_row, 1.0, 0U, request.terminal.translation.position) ||
    !assign_row(
      final_row + 1U, 1.0, 1U, request.terminal.translation.velocity) ||
    !assign_row(
      final_row + 2U, 1.0, 2U,
      request.terminal.translation.acceleration))
  {
    return std::nullopt;
  }
  return system;
}

std::optional<InterpolationSystem> build_yaw_system(
  const MinimumJerkCandidateRequest & request,
  const std::vector<double> & normalized_breaks,
  const double time_reference_s)
{
  const std::size_t piece_count = normalized_breaks.size() - 1U;
  const std::size_t control_count = 3U * piece_count + 3U;
  const auto knots = make_open_knots(normalized_breaks, 3U);
  InterpolationSystem system{};
  system.matrix.resize(
    static_cast<Eigen::Index>(control_count),
    static_cast<Eigen::Index>(control_count));
  system.right_hand_side.resize(
    static_cast<Eigen::Index>(control_count), 1);

  std::vector<YawState> yaw_states{};
  yaw_states.reserve(piece_count + 1U);
  yaw_states.push_back(request.start.yaw);
  yaw_states.insert(
    yaw_states.end(), request.interior_yaw_states.begin(),
    request.interior_yaw_states.end());
  yaw_states.push_back(request.terminal.yaw);
  for (std::size_t index = 0U; index <= piece_count; ++index) {
    const std::array<double, 3> values{{
      yaw_states[index].unwrapped_yaw_rad,
      yaw_states[index].yaw_rate_rad_s,
      yaw_states[index].yaw_acceleration_rad_s2}};
    for (std::size_t order = 0U; order <= 2U; ++order) {
      const std::size_t row_index = 3U * index + order;
      const auto basis = basis_derivative_row(
        knots, control_count, normalized_breaks[index], order);
      if (!basis.has_value()) {
        return std::nullopt;
      }
      system.matrix.row(static_cast<Eigen::Index>(row_index)) =
        basis->transpose();
      if (!scaled_value(
          values[order], time_reference_s, order,
          system.right_hand_side(static_cast<Eigen::Index>(row_index), 0)))
      {
        return std::nullopt;
      }
    }
  }
  return system;
}

bool backward_error_is_small(
  const Eigen::MatrixXd & matrix,
  const Eigen::MatrixXd & solution,
  const Eigen::MatrixXd & right_hand_side)
{
  long double matrix_norm = 0.0L;
  for (Eigen::Index row = 0; row < matrix.rows(); ++row) {
    long double sum = 0.0L;
    for (Eigen::Index column = 0; column < matrix.cols(); ++column) {
      sum += std::abs(static_cast<long double>(matrix(row, column)));
    }
    matrix_norm = std::max(matrix_norm, sum);
  }

  const long double tolerance = kResidualMultiplier *
    static_cast<long double>(std::numeric_limits<double>::epsilon());
  for (Eigen::Index rhs = 0; rhs < right_hand_side.cols(); ++rhs) {
    long double solution_norm = 0.0L;
    long double rhs_norm = 0.0L;
    long double residual_norm = 0.0L;
    for (Eigen::Index row = 0; row < matrix.rows(); ++row) {
      solution_norm = std::max(
        solution_norm,
        std::abs(static_cast<long double>(solution(row, rhs))));
      rhs_norm = std::max(
        rhs_norm,
        std::abs(static_cast<long double>(right_hand_side(row, rhs))));
      long double represented = 0.0L;
      long double absolute_term_sum = 0.0L;
      for (Eigen::Index column = 0; column < matrix.cols(); ++column) {
        const long double term =
          static_cast<long double>(matrix(row, column)) *
          static_cast<long double>(solution(column, rhs));
        represented += term;
        absolute_term_sum += std::abs(term);
      }
      const long double requested = right_hand_side(row, rhs);
      const long double residual = std::abs(represented - requested);
      residual_norm = std::max(residual_norm, residual);
      const long double row_scale = std::max(
          {
            1.0L, absolute_term_sum, std::abs(requested)});
      if (!std::isfinite(represented) || !std::isfinite(absolute_term_sum) ||
        residual > tolerance * row_scale)
      {
        return false;
      }
    }
    const long double denominator =
      matrix_norm * solution_norm + rhs_norm;
    if (!std::isfinite(denominator) ||
      (denominator == 0.0L ? residual_norm != 0.0L :
      residual_norm / denominator > tolerance))
    {
      return false;
    }
  }
  return true;
}

std::optional<Eigen::MatrixXd> solve_equilibrated(
  const InterpolationSystem & system)
{
  if (system.matrix.rows() == 0 ||
    system.matrix.rows() != system.matrix.cols() ||
    system.right_hand_side.rows() != system.matrix.rows() ||
    !system.matrix.allFinite() || !system.right_hand_side.allFinite())
  {
    return std::nullopt;
  }

  Eigen::MatrixXd equilibrated = system.matrix;
  Eigen::MatrixXd scaled_rhs = system.right_hand_side;
  Eigen::VectorXd solution_scale = Eigen::VectorXd::Ones(system.matrix.cols());
  for (std::size_t iteration = 0U;
    iteration < kEquilibrationIterations; ++iteration)
  {
    for (Eigen::Index row = 0; row < equilibrated.rows(); ++row) {
      const double scale = equilibrated.row(row).cwiseAbs().maxCoeff();
      if (!std::isfinite(scale) || scale <= 0.0) {
        return std::nullopt;
      }
      equilibrated.row(row) /= scale;
      scaled_rhs.row(row) /= scale;
    }
    for (Eigen::Index column = 0; column < equilibrated.cols(); ++column) {
      const double scale = equilibrated.col(column).cwiseAbs().maxCoeff();
      if (!std::isfinite(scale) || scale <= 0.0) {
        return std::nullopt;
      }
      equilibrated.col(column) /= scale;
      solution_scale(column) /= scale;
    }
  }
  if (!equilibrated.allFinite() || !scaled_rhs.allFinite() ||
    !solution_scale.allFinite())
  {
    return std::nullopt;
  }

  Eigen::FullPivLU<Eigen::MatrixXd> decomposition{};
  decomposition.setThreshold(kMinimumReciprocalCondition);
  decomposition.compute(equilibrated);
  const double reciprocal_condition = decomposition.rcond();
  if (decomposition.rank() != equilibrated.cols() ||
    !std::isfinite(reciprocal_condition) ||
    reciprocal_condition < kMinimumReciprocalCondition)
  {
    return std::nullopt;
  }
  Eigen::MatrixXd solution = decomposition.solve(scaled_rhs);
  for (Eigen::Index row = 0; row < solution.rows(); ++row) {
    solution.row(row) *= solution_scale(row);
  }
  if (!solution.allFinite() ||
    !backward_error_is_small(
      system.matrix, solution, system.right_hand_side))
  {
    return std::nullopt;
  }
  return solution;
}

template<typename BasisDerived, typename ControlsDerived>
bool physical_residual_matches(
  const double actual,
  const double target,
  const Eigen::MatrixBase<BasisDerived> & normalized_basis_row,
  const Eigen::MatrixBase<ControlsDerived> & controls,
  const double time_reference_s,
  const std::size_t derivative_order)
{
  long double term_sum = 0.0L;
  for (Eigen::Index index = 0; index < controls.size(); ++index) {
    term_sum += std::abs(
      static_cast<long double>(normalized_basis_row(index)) *
      static_cast<long double>(controls(index)));
  }
  for (std::size_t order = 0U; order < derivative_order; ++order) {
    term_sum /= static_cast<long double>(time_reference_s);
  }
  const long double scale = std::max(
      {
        1.0L, term_sum,
        std::abs(static_cast<long double>(actual)),
        std::abs(static_cast<long double>(target))});
  const long double tolerance = kResidualMultiplier *
    static_cast<long double>(std::numeric_limits<double>::epsilon()) * scale;
  return std::isfinite(actual) && std::isfinite(target) &&
         std::abs(
    static_cast<long double>(actual) - static_cast<long double>(target)) <=
         tolerance;
}

bool independent_physical_constraints_match(
  const GlobalQuinticBsplineTrajectory & trajectory,
  const MinimumJerkCandidateRequest & request,
  const FinalizedControls & controls,
  const double time_reference_s)
{
  const std::size_t piece_count = trajectory.piece_count();
  std::vector<YawState> yaw_states{};
  yaw_states.reserve(piece_count + 1U);
  yaw_states.push_back(request.start.yaw);
  yaw_states.insert(
    yaw_states.end(), request.interior_yaw_states.begin(),
    request.interior_yaw_states.end());
  yaw_states.push_back(request.terminal.yaw);

  for (std::size_t break_index = 0U;
    break_index <= piece_count; ++break_index)
  {
    const auto sample = trajectory.sample_at(
      trajectory.break_time_s(break_index));
    if (!sample.has_value()) {
      return false;
    }
    const bool endpoint = break_index == 0U || break_index == piece_count;
    if (endpoint) {
      const QuinticKnot & target =
        break_index == 0U ? request.start : request.terminal;
      const std::array<const std::array<double, 3> *, 3> translation_targets{{
        &target.translation.position,
        &target.translation.velocity,
        &target.translation.acceleration}};
      const std::array<const std::array<double, 3> *, 3> translation_actual{{
        &sample->translation.position,
        &sample->translation.velocity,
        &sample->translation.acceleration}};
      const std::size_t base_row =
        break_index == 0U ? 0U : piece_count + 2U;
      for (std::size_t order = 0U; order <= 2U; ++order) {
        for (std::size_t axis = 0U; axis < 3U; ++axis) {
          if (!physical_residual_matches(
              (*translation_actual[order])[axis],
              (*translation_targets[order])[axis],
              controls.translation_matrix.row(
                static_cast<Eigen::Index>(base_row + order)),
              controls.translation.col(static_cast<Eigen::Index>(axis)),
              time_reference_s, order))
          {
            return false;
          }
        }
      }
    } else {
      const std::size_t row = 2U + break_index;
      for (std::size_t axis = 0U; axis < 3U; ++axis) {
        if (!physical_residual_matches(
            sample->translation.position[axis],
            request.interior_positions_m[break_index - 1U][axis],
            controls.translation_matrix.row(static_cast<Eigen::Index>(row)),
            controls.translation.col(static_cast<Eigen::Index>(axis)),
            time_reference_s, 0U))
        {
          return false;
        }
      }
    }

    const std::array<double, 3> yaw_actual{{
      sample->yaw.unwrapped_yaw_rad,
      sample->yaw.yaw_rate_rad_s,
      sample->yaw.yaw_acceleration_rad_s2}};
    const std::array<double, 3> yaw_target{{
      yaw_states[break_index].unwrapped_yaw_rad,
      yaw_states[break_index].yaw_rate_rad_s,
      yaw_states[break_index].yaw_acceleration_rad_s2}};
    for (std::size_t order = 0U; order <= 2U; ++order) {
      const std::size_t row = 3U * break_index + order;
      if (!physical_residual_matches(
          yaw_actual[order], yaw_target[order],
          controls.yaw_matrix.row(static_cast<Eigen::Index>(row)),
          controls.yaw.col(0), time_reference_s, order))
      {
        return false;
      }
    }
  }
  return true;
}

bool diagnostic_value_matches(const double left, const double right) noexcept
{
  if (!std::isfinite(left) || !std::isfinite(right)) {
    return false;
  }
  const long double scale = std::max(
      {
        1.0L,
        std::abs(static_cast<long double>(left)),
        std::abs(static_cast<long double>(right))});
  const long double tolerance = kLegacyEquivalenceToleranceMultiplier *
    static_cast<long double>(std::numeric_limits<double>::epsilon()) * scale;
  const long double difference = std::abs(
    static_cast<long double>(left) - static_cast<long double>(right));
  return difference <= tolerance;
}

bool diagnostic_sample_matches(
  const CanonicalTrajectorySample & global,
  const CanonicalTrajectorySample & legacy) noexcept
{
  for (std::size_t axis = 0U; axis < 3U; ++axis) {
    if (!diagnostic_value_matches(
        global.translation.position[axis],
        legacy.translation.position[axis]) ||
      !diagnostic_value_matches(
        global.translation.velocity[axis],
        legacy.translation.velocity[axis]) ||
      !diagnostic_value_matches(
        global.translation.acceleration[axis],
        legacy.translation.acceleration[axis]))
    {
      return false;
    }
  }
  const bool yaw_matches = diagnostic_value_matches(
    global.yaw.unwrapped_yaw_rad, legacy.yaw.unwrapped_yaw_rad);
  const bool yaw_rate_matches = diagnostic_value_matches(
    global.yaw.yaw_rate_rad_s, legacy.yaw.yaw_rate_rad_s);
  const bool yaw_acceleration_matches = diagnostic_value_matches(
    global.yaw.yaw_acceleration_rad_s2,
    legacy.yaw.yaw_acceleration_rad_s2);
  return yaw_matches && yaw_rate_matches && yaw_acceleration_matches;
}

bool legacy_candidate_matches_global_diagnostic(
  const CanonicalPiecewiseTrajectory & legacy,
  const GlobalQuinticBsplineTrajectory & global)
{
  if (legacy.piece_count() != global.piece_count() ||
    legacy.duration_s() != global.duration_s())
  {
    return false;
  }
  for (std::size_t piece = 0U; piece < global.piece_count(); ++piece) {
    const double start = global.break_time_s(piece);
    const double finish = global.break_time_s(piece + 1U);
    for (std::size_t probe = 0U;
      probe <= kLegacyEquivalenceProbeSubdivisions; ++probe)
    {
      double time_s = start;
      if (probe == kLegacyEquivalenceProbeSubdivisions) {
        time_s = finish;
      } else if (probe != 0U &&
        !narrow_finite(
          static_cast<long double>(start) +
          (static_cast<long double>(finish) - start) *
          static_cast<long double>(probe) /
          static_cast<long double>(kLegacyEquivalenceProbeSubdivisions),
          time_s))
      {
        return false;
      }
      const auto legacy_sample = legacy.sample_at(time_s);
      const auto global_sample = global.sample_at(time_s);
      if (!legacy_sample.has_value() || !global_sample.has_value() ||
        !diagnostic_sample_matches(*global_sample, *legacy_sample))
      {
        return false;
      }
    }
  }
  return true;
}

GlobalSplineMinimumJerkBuildStatus map_legacy_failure(
  const MinimumJerkCandidateBuildStatus status)
{
  switch (status) {
    case MinimumJerkCandidateBuildStatus::InvalidRequest:
      return GlobalSplineMinimumJerkBuildStatus::InvalidRequest;
    case MinimumJerkCandidateBuildStatus::ResourceLimit:
      return GlobalSplineMinimumJerkBuildStatus::ResourceLimit;
    case MinimumJerkCandidateBuildStatus::NumericalAdaptationFailure:
    case MinimumJerkCandidateBuildStatus::CanonicalValidationFailed:
    case MinimumJerkCandidateBuildStatus::UncertifiedCandidateBuilt:
      return GlobalSplineMinimumJerkBuildStatus::LegacyQualityGateRejected;
  }
  return GlobalSplineMinimumJerkBuildStatus::LegacyQualityGateRejected;
}

}  // namespace

const GlobalQuinticBsplineTrajectory &
UncertifiedGlobalSplineMinimumJerkCandidate::trajectory() const noexcept
{
  return trajectory_;
}

std::string_view global_spline_minimum_jerk_generator_profile_id() noexcept
{
  return kGeneratorProfileId;
}

std::string_view
UncertifiedGlobalSplineMinimumJerkCandidate::generator_profile_id() const noexcept
{
  return global_spline_minimum_jerk_generator_profile_id();
}

UncertifiedGlobalSplineMinimumJerkCandidate::UncertifiedGlobalSplineMinimumJerkCandidate(
  GlobalQuinticBsplineTrajectory trajectory)
: trajectory_(std::move(trajectory)) {}

GlobalSplineMinimumJerkBuildResult
build_uncertified_global_spline_minimum_jerk_candidate(
  const MinimumJerkCandidateRequest & request,
  const CanonicalTrajectoryBuildLimits limits) try
{
  // V2 deliberately retains the pinned V1 adapter as the first compatibility,
  // work-budget, duration-ratio, and numerical-quality gate. Its independent
  // rounded pieces are never trusted as the final continuity representation.
  const auto legacy = build_uncertified_minimum_jerk_candidate(request, limits);
  if (legacy.status !=
    MinimumJerkCandidateBuildStatus::UncertifiedCandidateBuilt)
  {
    return failure(map_legacy_failure(legacy.status));
  }
  if (!legacy.candidate.has_value()) {
    return failure(
      GlobalSplineMinimumJerkBuildStatus::LegacyQualityGateRejected);
  }

  const auto & legacy_trajectory = legacy.candidate->trajectory();
  const std::size_t piece_count = legacy_trajectory.piece_count();
  std::vector<double> physical_breaks{};
  physical_breaks.reserve(piece_count + 1U);
  physical_breaks.push_back(0.0);
  for (std::size_t piece = 0U; piece < piece_count; ++piece) {
    physical_breaks.push_back(legacy_trajectory.piece(piece).end_time_s);
  }
  const double time_reference_s = legacy_trajectory.duration_s();
  if (piece_count == 0U || !std::isfinite(time_reference_s) ||
    time_reference_s <= 0.0 || physical_breaks.back() != time_reference_s)
  {
    return failure(
      GlobalSplineMinimumJerkBuildStatus::NumericalFinalizationFailure);
  }

  std::vector<double> normalized_breaks(piece_count + 1U, 0.0);
  normalized_breaks.back() = 1.0;
  for (std::size_t index = 1U; index < piece_count; ++index) {
    if (!narrow_finite(
        static_cast<long double>(physical_breaks[index]) /
        static_cast<long double>(time_reference_s),
        normalized_breaks[index]) ||
      !(normalized_breaks[index] > normalized_breaks[index - 1U]) ||
      !(normalized_breaks[index] < 1.0))
    {
      return failure(
        GlobalSplineMinimumJerkBuildStatus::NumericalFinalizationFailure);
    }
  }

  const auto translation_system = build_translation_system(
    request, normalized_breaks, time_reference_s);
  const auto yaw_system = build_yaw_system(
    request, normalized_breaks, time_reference_s);
  if (!translation_system.has_value() || !yaw_system.has_value()) {
    return failure(
      GlobalSplineMinimumJerkBuildStatus::NumericalFinalizationFailure);
  }
  const auto translation_controls = solve_equilibrated(*translation_system);
  const auto yaw_controls = solve_equilibrated(*yaw_system);
  if (!translation_controls.has_value() || !yaw_controls.has_value()) {
    return failure(
      GlobalSplineMinimumJerkBuildStatus::NumericalFinalizationFailure);
  }

  std::vector<GlobalQuinticBsplineTrajectory::TranslationControlPoint>
  translation_control_points(
    static_cast<std::size_t>(translation_controls->rows()));
  for (Eigen::Index row = 0; row < translation_controls->rows(); ++row) {
    for (Eigen::Index axis = 0; axis < 3; ++axis) {
      translation_control_points[static_cast<std::size_t>(row)]
      [static_cast<std::size_t>(axis)] =
        (*translation_controls)(row, axis);
    }
  }
  std::vector<double> yaw_control_points(
    static_cast<std::size_t>(yaw_controls->rows()));
  for (Eigen::Index row = 0; row < yaw_controls->rows(); ++row) {
    yaw_control_points[static_cast<std::size_t>(row)] =
      (*yaw_controls)(row, 0);
  }

  auto assembled = GlobalQuinticBsplineTrajectory::create(
    physical_breaks, translation_control_points, yaw_control_points);
  switch (assembled.status) {
    case GlobalQuinticBsplineBuildStatus::ResourceLimit:
      return failure(GlobalSplineMinimumJerkBuildStatus::ResourceLimit);
    case GlobalQuinticBsplineBuildStatus::NumericallyUnrepresentable:
      return failure(
        GlobalSplineMinimumJerkBuildStatus::NumericalFinalizationFailure);
    case GlobalQuinticBsplineBuildStatus::InvalidInput:
      return failure(
        GlobalSplineMinimumJerkBuildStatus::GlobalAssemblyFailed);
    case GlobalQuinticBsplineBuildStatus::Ready:
      break;
  }
  if (!assembled.trajectory.has_value()) {
    return failure(GlobalSplineMinimumJerkBuildStatus::GlobalAssemblyFailed);
  }

  FinalizedControls finalized{
    *translation_controls, *yaw_controls,
    translation_system->matrix, yaw_system->matrix};
  if (!independent_physical_constraints_match(
      *assembled.trajectory, request, finalized, time_reference_s))
  {
    return failure(
      GlobalSplineMinimumJerkBuildStatus::NumericalFinalizationFailure);
  }
  // This bounded comparison detects a finalizer/profile disagreement. It is a
  // diagnostic quality gate only: its tolerance is never used as a continuity,
  // corridor, dynamics, or execution proof.
  if (!legacy_candidate_matches_global_diagnostic(
      legacy_trajectory, *assembled.trajectory))
  {
    return failure(
      GlobalSplineMinimumJerkBuildStatus::NumericalFinalizationFailure);
  }

  UncertifiedGlobalSplineMinimumJerkCandidate candidate{
    std::move(*assembled.trajectory)};
  return {
    GlobalSplineMinimumJerkBuildStatus::UncertifiedCandidateBuilt,
    std::optional<UncertifiedGlobalSplineMinimumJerkCandidate>{
      std::move(candidate)}};
} catch (const std::bad_alloc &) {
  return failure(GlobalSplineMinimumJerkBuildStatus::ResourceLimit);
}

}  // namespace racing_planning
