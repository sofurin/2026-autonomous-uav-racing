#include "racing_planning/pre_gate_reachability.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>

namespace racing_planning
{
namespace
{

bool finite_vector(const std::array<double, 3> & vector)
{
  return std::all_of(
    vector.begin(), vector.end(),
    [](const double value) {return std::isfinite(value);});
}

bool same_knot(const QuinticKnot & left, const QuinticKnot & right)
{
  return left.translation.position == right.translation.position &&
         left.translation.velocity == right.translation.velocity &&
         left.translation.acceleration == right.translation.acceleration &&
         left.yaw.unwrapped_yaw_rad == right.yaw.unwrapped_yaw_rad &&
         left.yaw.yaw_rate_rad_s == right.yaw.yaw_rate_rad_s &&
         left.yaw.yaw_acceleration_rad_s2 ==
         right.yaw.yaw_acceleration_rad_s2;
}

bool valid_limits(const PreGateReachabilityLimits & limits)
{
  return std::isfinite(limits.maximum_trajectory_duration_s) &&
         limits.maximum_trajectory_duration_s > 0.0 &&
         std::isfinite(limits.maximum_translational_speed_m_s) &&
         limits.maximum_translational_speed_m_s > 0.0 &&
         std::isfinite(limits.maximum_translational_acceleration_m_s2) &&
         limits.maximum_translational_acceleration_m_s2 > 0.0 &&
         std::isfinite(limits.maximum_translational_jerk_m_s3) &&
         limits.maximum_translational_jerk_m_s3 > 0.0 &&
         std::isfinite(limits.maximum_yaw_rate_rad_s) &&
         limits.maximum_yaw_rate_rad_s > 0.0 &&
         std::isfinite(limits.maximum_yaw_acceleration_rad_s2) &&
         limits.maximum_yaw_acceleration_rad_s2 > 0.0 &&
         std::isfinite(limits.corridor_clearance_m) &&
         limits.corridor_clearance_m >= 0.0 &&
         limits.maximum_piece_count > 0U &&
         limits.maximum_piece_count <= kHardMaximumPreGatePieceCount &&
         limits.maximum_corridor_count > 0U &&
         limits.maximum_corridor_count <=
         kHardMaximumPreGateCorridorCount &&
         limits.maximum_total_half_spaces > 0U &&
         limits.maximum_total_half_spaces <=
         kHardMaximumPreGateTotalHalfSpaces &&
         limits.maximum_piece_corridor_checks > 0U &&
         limits.maximum_piece_corridor_checks <=
         kHardMaximumPreGatePieceCorridorChecks &&
         limits.maximum_half_space_projections > 0U &&
         limits.maximum_half_space_projections <=
         kHardMaximumPreGateHalfSpaceProjections;
}

bool valid_half_space(const ConvexHalfSpace & half_space)
{
  return finite_vector(half_space.normal) &&
         std::isfinite(half_space.maximum_projection_m) &&
         std::any_of(
           half_space.normal.begin(), half_space.normal.end(),
           [](const double component) {return component != 0.0;});
}

double maximum_absolute(const ScalarBounds & bounds)
{
  return std::max(std::abs(bounds.minimum), std::abs(bounds.maximum));
}

QuinticSegment yaw_as_scalar_segment(const QuinticPieceCoefficients & piece)
{
  QuinticSegment::PositionBernsteinControlPoints controls{};
  controls[0] = piece.yaw_bernstein_rad;
  return QuinticSegment::from_position_bernstein(
    controls, piece.duration_s);
}

bool realized_matches_knot(
  const TrajectoryState & translation, const TrajectoryState & yaw,
  const QuinticKnot & knot)
{
  return translation.position == knot.translation.position &&
         translation.velocity == knot.translation.velocity &&
         translation.acceleration == knot.translation.acceleration &&
         yaw.position[0] == knot.yaw.unwrapped_yaw_rad &&
         yaw.velocity[0] == knot.yaw.yaw_rate_rad_s &&
         yaw.acceleration[0] == knot.yaw.yaw_acceleration_rad_s2;
}

}  // namespace

PreGateReachabilityWitness::PreGateReachabilityWitness(
  CanonicalPiecewiseTrajectory trajectory,
  std::vector<std::vector<ConvexHalfSpace>> assigned_corridors,
  const PreGateReachabilityLimits limits,
  const PreGateContinuousBounds bounds)
: trajectory_(std::move(trajectory)),
  assigned_corridors_(std::move(assigned_corridors)),
  limits_(limits),
  bounds_(bounds) {}

const CanonicalPiecewiseTrajectory &
PreGateReachabilityWitness::trajectory() const noexcept
{
  return trajectory_;
}

const std::vector<std::vector<ConvexHalfSpace>> &
PreGateReachabilityWitness::assigned_corridors() const noexcept
{
  return assigned_corridors_;
}

const PreGateReachabilityLimits &
PreGateReachabilityWitness::limits() const noexcept
{
  return limits_;
}

const PreGateContinuousBounds &
PreGateReachabilityWitness::bounds() const noexcept
{
  return bounds_;
}

PreGateReachabilityResult check_pre_gate_reachability(
  const CanonicalPiecewiseTrajectory & trajectory,
  const QuinticKnot & required_start,
  const QuinticKnot & required_crossing,
  const std::vector<std::vector<ConvexHalfSpace>> & corridor_union,
  const PreGateReachabilityLimits & limits)
{
  PreGateReachabilityResult result{};
  if (!valid_limits(limits) || corridor_union.empty()) {
    return result;
  }
  if (trajectory.piece_count() > limits.maximum_piece_count ||
    corridor_union.size() > limits.maximum_corridor_count)
  {
    result.status = PreGateReachabilityStatus::WorkBudgetExceeded;
    return result;
  }

  std::size_t total_half_spaces = 0U;
  for (const auto & corridor : corridor_union) {
    if (corridor.empty()) {
      return result;
    }
    if (corridor.size() >
      limits.maximum_total_half_spaces - total_half_spaces)
    {
      result.status = PreGateReachabilityStatus::WorkBudgetExceeded;
      return result;
    }
    if (!std::all_of(
        corridor.begin(), corridor.end(), valid_half_space))
    {
      return result;
    }
    total_half_spaces += corridor.size();
  }

  if (!same_knot(trajectory.realized_start_knot(), required_start) ||
    !same_knot(trajectory.realized_terminal_knot(), required_crossing))
  {
    result.status = PreGateReachabilityStatus::BoundaryMismatch;
    return result;
  }
  if (trajectory.duration_s() > limits.maximum_trajectory_duration_s) {
    result.status =
      PreGateReachabilityStatus::DynamicsWitnessRejected;
    return result;
  }

  std::optional<QuinticSegment> previous_translation{};
  std::optional<QuinticSegment> previous_yaw{};
  std::optional<TrajectoryState> terminal_translation{};
  std::optional<TrajectoryState> terminal_yaw{};
  std::vector<std::vector<ConvexHalfSpace>> assigned_corridors{};
  assigned_corridors.reserve(trajectory.piece_count());
  for (std::size_t piece_index = 0U;
    piece_index < trajectory.piece_count(); ++piece_index)
  {
    const auto & piece = trajectory.piece(piece_index);
    try {
      const auto translation =
        QuinticSegment::from_position_bernstein(
        piece.position_bernstein_m, piece.duration_s);
      const auto yaw = yaw_as_scalar_segment(piece);
      const auto translation_start = translation.sample(0.0);
      const auto yaw_start = yaw.sample(0.0);
      if (piece_index == 0U &&
        !realized_matches_knot(
          translation_start, yaw_start, required_start))
      {
        result.status = PreGateReachabilityStatus::BoundaryMismatch;
        return result;
      }
      if (previous_translation.has_value()) {
        bool exact_translation_c3 = true;
        for (std::size_t derivative_order = 0U;
          derivative_order <= 3U; ++derivative_order)
        {
          exact_translation_c3 = exact_translation_c3 &&
            previous_translation->exact_endpoint_derivative_matches(
            translation, derivative_order);
        }
        bool exact_yaw_c2 = true;
        for (std::size_t derivative_order = 0U;
          derivative_order <= 2U; ++derivative_order)
        {
          exact_yaw_c2 = exact_yaw_c2 &&
            previous_yaw->exact_endpoint_derivative_matches(
            yaw, derivative_order);
        }
        if (!exact_translation_c3 || !exact_yaw_c2) {
          result.status =
            PreGateReachabilityStatus::JoinContinuityRejected;
          return result;
        }
      }
      terminal_translation = translation.sample(piece.duration_s);
      terminal_yaw = yaw.sample(piece.duration_s);
      previous_translation = translation;
      previous_yaw = yaw;

      const double speed =
        translation.conservative_derivative_norm_bound(1U);
      const double acceleration =
        translation.conservative_derivative_norm_bound(2U);
      const double jerk =
        translation.conservative_derivative_norm_bound(3U);
      const double yaw_rate = maximum_absolute(
        yaw.projected_derivative_bounds({1.0, 0.0, 0.0}, 1U));
      const double yaw_acceleration = maximum_absolute(
        yaw.projected_derivative_bounds({1.0, 0.0, 0.0}, 2U));
      result.bounds.maximum_speed_m_s = std::max(
        result.bounds.maximum_speed_m_s, speed);
      result.bounds.maximum_acceleration_m_s2 = std::max(
        result.bounds.maximum_acceleration_m_s2, acceleration);
      result.bounds.maximum_jerk_m_s3 = std::max(
        result.bounds.maximum_jerk_m_s3, jerk);
      result.bounds.maximum_yaw_rate_rad_s = std::max(
        result.bounds.maximum_yaw_rate_rad_s, yaw_rate);
      result.bounds.maximum_yaw_acceleration_rad_s2 = std::max(
        result.bounds.maximum_yaw_acceleration_rad_s2, yaw_acceleration);
      ++result.pieces_checked;

      if (speed > limits.maximum_translational_speed_m_s ||
        acceleration > limits.maximum_translational_acceleration_m_s2 ||
        jerk > limits.maximum_translational_jerk_m_s3 ||
        yaw_rate > limits.maximum_yaw_rate_rad_s ||
        yaw_acceleration > limits.maximum_yaw_acceleration_rad_s2)
      {
        result.status =
          PreGateReachabilityStatus::DynamicsWitnessRejected;
        return result;
      }

      bool contained = false;
      for (const auto & corridor : corridor_union) {
        if (result.piece_corridor_checks >=
          limits.maximum_piece_corridor_checks ||
          corridor.size() >
          limits.maximum_half_space_projections -
          result.half_space_projections)
        {
          result.status =
            PreGateReachabilityStatus::WorkBudgetExceeded;
          return result;
        }
        ++result.piece_corridor_checks;
        result.half_space_projections += corridor.size();
        if (translation.is_contained_in_convex_corridor(
            corridor, limits.corridor_clearance_m))
        {
          contained = true;
          assigned_corridors.push_back(corridor);
          break;
        }
      }
      if (!contained) {
        result.status =
          PreGateReachabilityStatus::CorridorWitnessRejected;
        return result;
      }
    } catch (const std::invalid_argument &) {
      result.status = PreGateReachabilityStatus::InvalidInput;
      return result;
    } catch (const std::overflow_error &) {
      result.status = PreGateReachabilityStatus::NumericalFailure;
      return result;
    }
  }

  if (!realized_matches_knot(
      *terminal_translation, *terminal_yaw, required_crossing))
  {
    result.status = PreGateReachabilityStatus::BoundaryMismatch;
    return result;
  }
  PreGateReachabilityWitness witness{
    trajectory, std::move(assigned_corridors), limits, result.bounds};
  result.witness =
    std::optional<PreGateReachabilityWitness>{std::move(witness)};
  result.status = PreGateReachabilityStatus::WitnessAccepted;
  return result;
}

}  // namespace racing_planning
