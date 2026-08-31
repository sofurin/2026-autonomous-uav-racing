#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

#include "racing_planning/pre_gate_reachability.hpp"

namespace racing_planning
{
namespace
{

QuinticKnot knot(
  const double x, const double velocity_x = 0.0,
  const double acceleration_x = 0.0, const double yaw_rad = 0.0,
  const double yaw_rate_rad_s = 0.0)
{
  return {
    {{x, 0.0, -1.0}, {velocity_x, 0.0, 0.0},
      {acceleration_x, 0.0, 0.0}},
    {yaw_rad, yaw_rate_rad_s, 0.0}};
}

CanonicalPiecewiseTrajectory build_trajectory(
  const std::vector<QuinticKnot> & knots,
  const std::vector<double> & durations_s)
{
  auto result = CanonicalPiecewiseTrajectory::create(knots, durations_s);
  if (result.status != CanonicalTrajectoryBuildStatus::Ready ||
    !result.trajectory.has_value())
  {
    throw std::runtime_error("test trajectory construction failed");
  }
  return std::move(*result.trajectory);
}

std::vector<ConvexHalfSpace> x_box(
  const double minimum_x, const double maximum_x)
{
  return {
    {{{1.0, 0.0, 0.0}}, maximum_x},
    {{{-1.0, 0.0, 0.0}}, -minimum_x},
    {{{0.0, 1.0, 0.0}}, 1.0},
    {{{0.0, -1.0, 0.0}}, 1.0},
    {{{0.0, 0.0, 1.0}}, 0.0},
    {{{0.0, 0.0, -1.0}}, 2.0}};
}

PreGateReachabilityLimits permissive_limits()
{
  PreGateReachabilityLimits limits{};
  limits.maximum_trajectory_duration_s = 20.0;
  limits.maximum_translational_speed_m_s = 20.0;
  limits.maximum_translational_acceleration_m_s2 = 100.0;
  limits.maximum_translational_jerk_m_s3 = 1000.0;
  limits.maximum_yaw_rate_rad_s = 10.0;
  limits.maximum_yaw_acceleration_rad_s2 = 100.0;
  limits.corridor_clearance_m = 0.0;
  limits.maximum_piece_count = 8U;
  limits.maximum_corridor_count = 8U;
  limits.maximum_total_half_spaces = 64U;
  limits.maximum_piece_corridor_checks = 32U;
  return limits;
}

TEST(PreGateReachability, AcceptsAContinuousNonzeroCrossingStateWitness)
{
  const std::vector<QuinticKnot> knots{
    // Binary-friendly boundary values make the actual imported coefficients,
    // not just the requested knots, match the required PVA/yaw state exactly.
    knot(0.0, 0.25, 0.0, 0.0, 0.25),
    knot(2.0, 0.5, 0.0, 0.5, 0.0)};
  const auto trajectory = build_trajectory(knots, {5.0});
  std::vector<std::vector<ConvexHalfSpace>> corridors{
    x_box(-1.0, 3.0)};
  auto limits = permissive_limits();

  const auto result = check_pre_gate_reachability(
    trajectory, knots.front(), knots.back(), corridors, limits);

  EXPECT_EQ(result.status, PreGateReachabilityStatus::WitnessAccepted);
  EXPECT_EQ(result.pieces_checked, 1U);
  EXPECT_EQ(result.piece_corridor_checks, 1U);
  EXPECT_GT(result.bounds.maximum_speed_m_s, 0.0);
  EXPECT_LE(
    result.bounds.maximum_speed_m_s,
    permissive_limits().maximum_translational_speed_m_s);
  EXPECT_LE(
    result.bounds.maximum_yaw_rate_rad_s,
    permissive_limits().maximum_yaw_rate_rad_s);
  ASSERT_TRUE(result.witness.has_value());
  EXPECT_EQ(result.witness->trajectory().piece_count(), 1U);
  EXPECT_EQ(result.witness->assigned_corridors().size(), 1U);
  EXPECT_DOUBLE_EQ(
    result.witness->limits().corridor_clearance_m,
    permissive_limits().corridor_clearance_m);
  EXPECT_DOUBLE_EQ(
    result.witness->bounds().maximum_speed_m_s,
    result.bounds.maximum_speed_m_s);

  const double bound_corridor_projection =
    result.witness->assigned_corridors()[0][0].maximum_projection_m;
  corridors[0][0].maximum_projection_m = -100.0;
  limits.corridor_clearance_m = 100.0;
  EXPECT_DOUBLE_EQ(
    result.witness->assigned_corridors()[0][0].maximum_projection_m,
    bound_corridor_projection);
  EXPECT_DOUBLE_EQ(
    result.witness->limits().corridor_clearance_m, 0.0);
}

static_assert(
  !std::is_default_constructible_v<PreGateReachabilityWitness>,
  "a pre-gate witness must only come from the checker");

TEST(PreGateReachability, RejectsContinuousInteriorCorridorOvershoot)
{
  const std::vector<QuinticKnot> knots{
    knot(0.5, 4.0), knot(0.5, -4.0)};
  const auto trajectory = build_trajectory(knots, {1.0});
  auto limits = permissive_limits();
  limits.maximum_translational_speed_m_s = 100.0;

  const auto result = check_pre_gate_reachability(
    trajectory, knots.front(), knots.back(), {x_box(0.0, 1.0)}, limits);

  EXPECT_EQ(
    result.status, PreGateReachabilityStatus::CorridorWitnessRejected);
}

TEST(PreGateReachability, RejectsContinuousDerivativePeaks)
{
  const std::vector<QuinticKnot> knots{
    knot(0.0, 0.0, 0.0, 0.0, 0.0),
    knot(1.0, 0.0, 0.0, 1.0, 0.0)};
  const auto trajectory = build_trajectory(knots, {0.2});
  auto limits = permissive_limits();
  limits.maximum_translational_speed_m_s = 1.0;
  limits.maximum_yaw_rate_rad_s = 1.0;

  const auto result = check_pre_gate_reachability(
    trajectory, knots.front(), knots.back(), {x_box(-1.0, 2.0)}, limits);

  EXPECT_EQ(
    result.status, PreGateReachabilityStatus::DynamicsWitnessRejected);
}

TEST(PreGateReachability, RejectsABinaryPvaDiscontinuityAtAJoin)
{
  const std::vector<QuinticKnot> knots{
    knot(0.0, 0.0, 0.0, 0.0, 0.0),
    knot(1.0, 0.5, -0.2, 0.2, 0.1),
    knot(2.0, 0.0, 0.0, 0.4, 0.0)};
  const auto trajectory = build_trajectory(knots, {2.0, 2.0});

  const auto result = check_pre_gate_reachability(
    trajectory, knots.front(), knots.back(), {x_box(-1.0, 3.0)},
    permissive_limits());

  EXPECT_EQ(
    result.status, PreGateReachabilityStatus::JoinContinuityRejected);
  EXPECT_FALSE(result.witness.has_value());
}

TEST(PreGateReachability, RejectsC2PiecesWhoseJerkDiffersAtTheJoin)
{
  const std::vector<QuinticKnot> knots{
    knot(0.0), knot(1.0), knot(3.0)};
  const auto trajectory = build_trajectory(knots, {1.0, 1.0});

  const auto result = check_pre_gate_reachability(
    trajectory, knots.front(), knots.back(), {x_box(-1.0, 4.0)},
    permissive_limits());

  EXPECT_EQ(
    result.status, PreGateReachabilityStatus::JoinContinuityRejected);
  EXPECT_FALSE(result.witness.has_value());
}

TEST(PreGateReachability, AcceptsANontrivialMovingMultiPieceC3Trajectory)
{
  // These are samples of x(t) = 20 t^3 at t = 0, 1, 2.  Scaling by 20
  // makes every reconstructed Bernstein control exactly integral, including
  // the shared nonzero jerk of 120 m/s^3.
  const std::vector<QuinticKnot> knots{
    knot(0.0, 0.0, 0.0),
    knot(20.0, 60.0, 120.0),
    knot(160.0, 240.0, 240.0)};
  const auto trajectory = build_trajectory(knots, {1.0, 1.0});
  auto limits = permissive_limits();
  limits.maximum_translational_speed_m_s = 300.0;
  limits.maximum_translational_acceleration_m_s2 = 300.0;

  const auto result = check_pre_gate_reachability(
    trajectory, knots.front(), knots.back(), {x_box(-1.0, 161.0)},
    limits);

  EXPECT_EQ(result.status, PreGateReachabilityStatus::WitnessAccepted);
  EXPECT_EQ(result.pieces_checked, 2U);
  ASSERT_TRUE(result.witness.has_value());
  EXPECT_EQ(result.witness->trajectory().piece_count(), 2U);
}

TEST(PreGateReachability, RequiresEachWholePieceInsideOneCorridorMember)
{
  const std::vector<QuinticKnot> split_knots{
    knot(0.0), knot(1.0), knot(2.0)};
  const std::vector<std::vector<ConvexHalfSpace>> corridor_union{
    x_box(-0.1, 1.1), x_box(0.9, 2.1)};
  const auto split = build_trajectory(split_knots, {1.0, 1.0});

  const auto accepted = check_pre_gate_reachability(
    split, split_knots.front(), split_knots.back(), corridor_union,
    permissive_limits());
  EXPECT_EQ(
    accepted.status, PreGateReachabilityStatus::WitnessAccepted);

  const std::vector<QuinticKnot> unsplit_knots{knot(0.0), knot(2.0)};
  const auto unsplit = build_trajectory(unsplit_knots, {2.0});
  const auto rejected = check_pre_gate_reachability(
    unsplit, unsplit_knots.front(), unsplit_knots.back(), corridor_union,
    permissive_limits());
  EXPECT_EQ(
    rejected.status, PreGateReachabilityStatus::CorridorWitnessRejected);
}

TEST(PreGateReachability, KeepsWorkExhaustionDistinctFromWitnessRejection)
{
  const std::vector<QuinticKnot> knots{knot(0.0), knot(1.0)};
  const auto trajectory = build_trajectory(knots, {1.0});
  const std::vector<std::vector<ConvexHalfSpace>> corridors{
    x_box(10.0, 11.0), x_box(-1.0, 2.0)};
  auto one_check = permissive_limits();
  one_check.maximum_piece_corridor_checks = 1U;

  const auto exhausted = check_pre_gate_reachability(
    trajectory, knots.front(), knots.back(), corridors, one_check);
  EXPECT_EQ(
    exhausted.status, PreGateReachabilityStatus::WorkBudgetExceeded);
  EXPECT_EQ(exhausted.piece_corridor_checks, 1U);

  auto two_checks = one_check;
  two_checks.maximum_piece_corridor_checks = 2U;
  const auto accepted = check_pre_gate_reachability(
    trajectory, knots.front(), knots.back(), corridors, two_checks);
  EXPECT_EQ(
    accepted.status, PreGateReachabilityStatus::WitnessAccepted);
  EXPECT_EQ(accepted.piece_corridor_checks, 2U);
}

TEST(PreGateReachability, EnforcesHalfSpaceInputAndProjectionBudgets)
{
  const std::vector<QuinticKnot> knots{knot(0.0), knot(1.0)};
  const auto trajectory = build_trajectory(knots, {1.0});
  const auto corridor = x_box(-1.0, 2.0);

  auto input_budget = permissive_limits();
  input_budget.maximum_total_half_spaces = corridor.size() - 1U;
  const auto input_exhausted = check_pre_gate_reachability(
    trajectory, knots.front(), knots.back(), {corridor}, input_budget);
  EXPECT_EQ(
    input_exhausted.status,
    PreGateReachabilityStatus::WorkBudgetExceeded);
  EXPECT_EQ(input_exhausted.half_space_projections, 0U);

  auto projection_budget = permissive_limits();
  projection_budget.maximum_half_space_projections = corridor.size() - 1U;
  const auto projection_exhausted = check_pre_gate_reachability(
    trajectory, knots.front(), knots.back(), {corridor},
    projection_budget);
  EXPECT_EQ(
    projection_exhausted.status,
    PreGateReachabilityStatus::WorkBudgetExceeded);
  EXPECT_EQ(projection_exhausted.half_space_projections, 0U);
}

TEST(PreGateReachability, RejectsCallerBudgetsAboveHardCaps)
{
  const std::vector<QuinticKnot> knots{knot(0.0), knot(1.0)};
  const auto trajectory = build_trajectory(knots, {1.0});
  auto limits = permissive_limits();
  limits.maximum_piece_count =
    kHardMaximumPreGatePieceCount + 1U;

  const auto result = check_pre_gate_reachability(
    trajectory, knots.front(), knots.back(), {x_box(-1.0, 2.0)},
    limits);

  EXPECT_EQ(result.status, PreGateReachabilityStatus::InvalidInput);
  EXPECT_EQ(result.pieces_checked, 0U);
  EXPECT_EQ(result.piece_corridor_checks, 0U);
  EXPECT_FALSE(result.witness.has_value());
}

TEST(PreGateReachability, UsesOutwardDynamicsBoundsAtTheLimit)
{
  const std::vector<QuinticKnot> knots{
    knot(0.0, 0.0, 0.0, 0.0, 0.0),
    knot(1.0, 0.0, 0.0, 0.5, 0.0)};
  const auto trajectory = build_trajectory(knots, {2.0});
  const auto corridor = x_box(-1.0, 2.0);
  const auto baseline = check_pre_gate_reachability(
    trajectory, knots.front(), knots.back(), {corridor},
    permissive_limits());
  ASSERT_EQ(
    baseline.status, PreGateReachabilityStatus::WitnessAccepted);
  ASSERT_GT(baseline.bounds.maximum_speed_m_s, 0.0);

  auto exact_limit = permissive_limits();
  exact_limit.maximum_translational_speed_m_s =
    baseline.bounds.maximum_speed_m_s;
  EXPECT_EQ(
    check_pre_gate_reachability(
      trajectory, knots.front(), knots.back(), {corridor},
      exact_limit).status,
    PreGateReachabilityStatus::WitnessAccepted);

  auto underestimated = exact_limit;
  underestimated.maximum_translational_speed_m_s = std::nextafter(
    baseline.bounds.maximum_speed_m_s, 0.0);
  EXPECT_EQ(
    check_pre_gate_reachability(
      trajectory, knots.front(), knots.back(), {corridor},
      underestimated).status,
    PreGateReachabilityStatus::DynamicsWitnessRejected);
}

TEST(PreGateReachability, RejectsBoundarySubstitutionAndInvalidConfiguration)
{
  const std::vector<QuinticKnot> knots{knot(0.0), knot(1.0, 0.4)};
  const auto trajectory = build_trajectory(knots, {1.0});

  const auto substituted = check_pre_gate_reachability(
    trajectory, knots.front(), knot(1.0, 0.5), {x_box(-1.0, 2.0)},
    permissive_limits());
  EXPECT_EQ(
    substituted.status, PreGateReachabilityStatus::BoundaryMismatch);

  auto invalid_limits = permissive_limits();
  invalid_limits.maximum_translational_jerk_m_s3 = 0.0;
  const auto invalid = check_pre_gate_reachability(
    trajectory, knots.front(), knots.back(), {x_box(-1.0, 2.0)},
    invalid_limits);
  EXPECT_EQ(invalid.status, PreGateReachabilityStatus::InvalidInput);

  auto too_short = permissive_limits();
  too_short.maximum_trajectory_duration_s = 0.5;
  const auto duration_rejected = check_pre_gate_reachability(
    trajectory, trajectory.realized_start_knot(),
    trajectory.realized_terminal_knot(), {x_box(-1.0, 2.0)}, too_short);
  EXPECT_EQ(
    duration_rejected.status,
    PreGateReachabilityStatus::DynamicsWitnessRejected);
}

TEST(PreGateReachability, BindsSamplerRealizedBoundariesNotRequestedMetadata)
{
  const std::vector<QuinticKnot> requested{
    knot(-0.8, 0.4, 0.1, 0.25, 0.02),
    knot(0.6, 0.0, 0.0, 0.25, 0.0)};
  const auto trajectory = build_trajectory(requested, {3.0});
  const auto realized_start = trajectory.realized_start_knot();
  const auto realized_terminal = trajectory.realized_terminal_knot();
  ASSERT_NE(
    realized_start.translation.velocity,
    requested.front().translation.velocity);

  const auto accepted = check_pre_gate_reachability(
    trajectory, realized_start, realized_terminal,
    {x_box(-1.0, 1.0)}, permissive_limits());
  EXPECT_EQ(
    accepted.status, PreGateReachabilityStatus::WitnessAccepted);

  const auto rejected_metadata = check_pre_gate_reachability(
    trajectory, requested.front(), requested.back(),
    {x_box(-1.0, 1.0)}, permissive_limits());
  EXPECT_EQ(
    rejected_metadata.status, PreGateReachabilityStatus::BoundaryMismatch);
}

TEST(PreGateReachability, AppliesClearanceToTheContinuousCorridor)
{
  const std::vector<QuinticKnot> knots{knot(0.2), knot(0.8)};
  const auto trajectory = build_trajectory(knots, {1.0});
  auto limits = permissive_limits();
  limits.corridor_clearance_m = 0.25;

  const auto result = check_pre_gate_reachability(
    trajectory, knots.front(), knots.back(), {x_box(0.0, 1.0)}, limits);

  EXPECT_EQ(
    result.status, PreGateReachabilityStatus::CorridorWitnessRejected);
}

TEST(PreGateReachability, ReportsProjectionOverflowAsNumericalFailure)
{
  const std::vector<QuinticKnot> knots{knot(0.0), knot(1.0)};
  const auto trajectory = build_trajectory(knots, {1.0});
  auto limits = permissive_limits();
  limits.corridor_clearance_m = 1.0;
  const double maximum = std::numeric_limits<double>::max();
  const std::vector<ConvexHalfSpace> ill_conditioned{
    {{{maximum, maximum, maximum}}, maximum}};

  const auto result = check_pre_gate_reachability(
    trajectory, knots.front(), knots.back(), {ill_conditioned}, limits);

  EXPECT_EQ(
    result.status, PreGateReachabilityStatus::NumericalFailure);
}

}  // namespace
}  // namespace racing_planning
