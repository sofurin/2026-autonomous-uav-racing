#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "racing_planning/quintic_segment.hpp"

namespace racing_planning
{
namespace
{

TEST(QuinticSegment, ImportsExactBernsteinControlsForCanonicalCertification)
{
  const QuinticSegment::PositionBernsteinControlPoints controls{{
    {{0.0, 0.2, 0.7, 1.1, 1.4, 1.5}},
    {{-1.0, -0.8, -0.3, 0.2, 0.4, 0.5}},
    {{2.0, 2.0, 2.0, 2.0, 2.0, 2.0}}}};
  const auto segment = QuinticSegment::from_position_bernstein(
    controls, 1.7);

  EXPECT_EQ(segment.position_bernstein_control_points(), controls);
  EXPECT_DOUBLE_EQ(segment.duration(), 1.7);
  EXPECT_DOUBLE_EQ(segment.sample(0.0).position[0], controls[0][0]);
  EXPECT_DOUBLE_EQ(
    segment.sample(segment.duration()).position[1], controls[1][5]);
  const auto x_bounds = segment.projected_derivative_bounds(
    {1.0, 0.0, 0.0}, 0U);
  EXPECT_LE(x_bounds.minimum, 0.0);
  EXPECT_GE(x_bounds.maximum, 1.5);
}

TEST(QuinticSegment, RejectsUnrepresentableRawBernsteinDerivatives)
{
  QuinticSegment::PositionBernsteinControlPoints controls{};
  controls[0][0] = std::numeric_limits<double>::max();
  controls[0][1] = -std::numeric_limits<double>::max();

  EXPECT_THROW(
    QuinticSegment::from_position_bernstein(
      controls, kMinimumQuinticDurationS),
    std::overflow_error);
  controls[0][0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(
    QuinticSegment::from_position_bernstein(controls, 1.0),
    std::invalid_argument);
}

TEST(QuinticSegment, SamplesJerkFromTheSameBernsteinPolynomial)
{
  const TrajectoryState start{{0.0, 0.0, 0.0}, {}, {}};
  const TrajectoryState finish{{1.0, 0.0, 0.0}, {}, {}};
  const QuinticSegment segment{start, finish, 1.0};

  const auto start_jerk = segment.sample_derivative(0.0, 3U);
  const auto finish_jerk =
    segment.sample_derivative(segment.duration(), 3U);

  EXPECT_DOUBLE_EQ(start_jerk[0], 60.0);
  EXPECT_DOUBLE_EQ(finish_jerk[0], 60.0);
  EXPECT_EQ(
    segment.sample_derivative(0.5, 0U),
    segment.sample(0.5).position);
  EXPECT_THROW(segment.sample_derivative(0.5, 6U), std::invalid_argument);
}

TEST(QuinticSegment, ExactJoinCheckRejectsJerkValuesThatRoundToTheSameDouble)
{
  QuinticSegment::PositionBernsteinControlPoints left_controls{};
  QuinticSegment::PositionBernsteinControlPoints right_controls{};
  left_controls[0][2] = -0.016666666666666666;
  right_controls[0][3] = 0.01666666666666667;
  const QuinticSegment left = QuinticSegment::from_position_bernstein(
    left_controls, std::nextafter(1.0, 0.0));
  const QuinticSegment right = QuinticSegment::from_position_bernstein(
    right_controls, 1.0);

  EXPECT_EQ(
    left.sample_derivative(left.duration(), 3U),
    right.sample_derivative(0.0, 3U));
  EXPECT_TRUE(left.exact_endpoint_derivative_matches(right, 0U));
  EXPECT_TRUE(left.exact_endpoint_derivative_matches(right, 1U));
  EXPECT_TRUE(left.exact_endpoint_derivative_matches(right, 2U));
  EXPECT_FALSE(left.exact_endpoint_derivative_matches(right, 3U));
}

TEST(QuinticSegment, ExactJoinCheckAccountsForUnequalDurationPowers)
{
  QuinticSegment::PositionBernsteinControlPoints left_controls{};
  QuinticSegment::PositionBernsteinControlPoints right_controls{};
  left_controls[0][2] = -1.0;
  right_controls[0][3] = 8.0;
  const QuinticSegment left = QuinticSegment::from_position_bernstein(
    left_controls, 1.0);
  const QuinticSegment right = QuinticSegment::from_position_bernstein(
    right_controls, 2.0);

  for (std::size_t derivative_order = 0U;
    derivative_order <= 3U; ++derivative_order)
  {
    EXPECT_TRUE(
      left.exact_endpoint_derivative_matches(right, derivative_order));
  }
  EXPECT_THROW(
    left.exact_endpoint_derivative_matches(right, 6U),
    std::invalid_argument);
}

TEST(QuinticSegment, MatchesPositionVelocityAndAccelerationAtBothEnds)
{
  const TrajectoryState start{
    {1.0, -2.0, 0.5}, {0.4, -0.2, 0.1}, {0.05, 0.0, -0.05}};
  const TrajectoryState finish{
    {4.0, 1.0, -0.5}, {1.2, 0.3, 0.0}, {0.0, -0.1, 0.05}};
  const QuinticSegment segment{start, finish, 2.5};

  const auto first = segment.sample(0.0);
  const auto last = segment.sample(2.5);

  for (std::size_t axis = 0; axis < 3; ++axis) {
    EXPECT_NEAR(first.position[axis], start.position[axis], 1e-10);
    EXPECT_NEAR(first.velocity[axis], start.velocity[axis], 1e-10);
    EXPECT_NEAR(first.acceleration[axis], start.acceleration[axis], 1e-10);
    EXPECT_NEAR(last.position[axis], finish.position[axis], 1e-9);
    EXPECT_NEAR(last.velocity[axis], finish.velocity[axis], 1e-9);
    EXPECT_NEAR(last.acceleration[axis], finish.acceleration[axis], 1e-9);
  }
}

TEST(QuinticSegment, PreservesNonzeroForwardVelocityThroughGateEndpoint)
{
  const TrajectoryState start{{0.0, 0.0, -1.0}, {0.5, 0.0, 0.0}, {0.0, 0.0, 0.0}};
  const TrajectoryState finish{{2.0, 0.0, -1.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
  const QuinticSegment segment{start, finish, 1.5};

  const auto last = segment.sample(segment.duration());

  EXPECT_NEAR(last.velocity[0], 1.0, 1e-9);
  EXPECT_NEAR(last.velocity[1], 0.0, 1e-9);
  EXPECT_NEAR(last.velocity[2], 0.0, 1e-9);
}

TEST(QuinticSegment, ClampsSamplesToSegmentTimeRange)
{
  const TrajectoryState start{{0.0, 1.0, 2.0}, {}, {}};
  const TrajectoryState finish{{3.0, 4.0, 5.0}, {}, {}};
  const QuinticSegment segment{start, finish, 2.0};

  EXPECT_EQ(segment.sample(-1.0).position, start.position);
  EXPECT_NEAR(segment.sample(9.0).position[0], finish.position[0], 1e-9);
}

TEST(QuinticSegment, RejectsNonpositiveOrNonfiniteDuration)
{
  const TrajectoryState state{};
  EXPECT_THROW(QuinticSegment(state, state, 0.0), std::invalid_argument);
  EXPECT_THROW(
    QuinticSegment(state, state, std::numeric_limits<double>::infinity()),
    std::invalid_argument);
}

TEST(QuinticSegment, RejectsNonfiniteSampleTimes)
{
  const QuinticSegment segment{TrajectoryState{}, TrajectoryState{}, 1.0};

  EXPECT_THROW(
    segment.sample(std::numeric_limits<double>::quiet_NaN()),
    std::invalid_argument);
  EXPECT_THROW(
    segment.sample(std::numeric_limits<double>::infinity()),
    std::invalid_argument);
}

TEST(QuinticSegment, ExtendsDurationUntilSpeedAndAccelerationStayWithinLimits)
{
  const TrajectoryState start{{0.5, 0.0, 0.0}, {0.4, 0.0, 0.0}, {}};
  const TrajectoryState finish{{1.0, 0.0, 0.0}, {}, {}};

  const double duration = constrained_quintic_duration(
    start, finish, 0.5, 1.0, 1.5);
  const QuinticSegment segment{start, finish, duration};

  EXPECT_GT(duration, 0.5);
  EXPECT_LE(segment.conservative_derivative_norm_bound(1U), 1.0 + 1e-9);
  EXPECT_LE(segment.conservative_derivative_norm_bound(2U), 1.5 + 1e-9);
  for (std::size_t index = 0; index <= 1000; ++index) {
    const auto state = segment.sample(duration * static_cast<double>(index) / 1000.0);
    const double speed = std::sqrt(
      state.velocity[0] * state.velocity[0] +
      state.velocity[1] * state.velocity[1] +
      state.velocity[2] * state.velocity[2]);
    const double acceleration = std::sqrt(
      state.acceleration[0] * state.acceleration[0] +
      state.acceleration[1] * state.acceleration[1] +
      state.acceleration[2] * state.acceleration[2]);
    EXPECT_LE(speed, 1.0 + 1e-6);
    EXPECT_LE(acceleration, 1.5 + 1e-6);
  }
}

TEST(QuinticSegment, DurationSearchDoesNotSkipANonmonotonicFeasibleWindow)
{
  const TrajectoryState start{
    {-1.683378180488944, 0.0, 0.0},
    {0.575939545291476, 0.0, 0.0},
    {0.7529158155666664, 0.0, 0.0}};
  const TrajectoryState finish{
    {-1.0896933330222964, 0.0, 0.0},
    {0.7664093754719943, 0.0, 0.0},
    {0.05710724403616041, 0.0, 0.0}};

  const double duration_s = constrained_quintic_duration(
    start, finish, 0.1788486748188734, 1.0, 1.0);
  const QuinticSegment segment{start, finish, duration_s};

  EXPECT_GE(duration_s, 0.1788486748188734);
  EXPECT_LE(segment.conservative_derivative_norm_bound(1U), 1.0);
  EXPECT_LE(segment.conservative_derivative_norm_bound(2U), 1.0);
}

TEST(QuinticSegment, DurationSearchDoesNotClaimBudgetExhaustionIsInfeasible)
{
  const TrajectoryState start{{0.0, 0.0, 0.0}, {}, {-1.0, 0.0, 0.0}};
  const TrajectoryState finish{{1.0, 0.0, 0.0}, {}, {1.0, 0.0, 0.0}};
  const double max_speed_m_s = std::sqrt(10.0) * (1.0 + 1.0e-6);

  const auto result = search_constrained_quintic_duration(
    start, finish, 0.1, max_speed_m_s, 1000.0);

  EXPECT_EQ(result.status, DurationSearchStatus::NoCandidateWithinBudget);
  EXPECT_EQ(result.duration_s, 0.0);
  EXPECT_GT(result.evaluations, 0U);

  const QuinticSegment known_feasible{start, finish, std::sqrt(10.0)};
  EXPECT_LE(
    known_feasible.conservative_derivative_norm_bound(1U), max_speed_m_s);
  EXPECT_LE(known_feasible.conservative_derivative_norm_bound(2U), 1000.0);
}

TEST(QuinticSegment, ContinuousCorridorCheckRejectsInteriorOvershoot)
{
  const TrajectoryState start{{0.5, 0.0, 0.0}, {4.0, 0.0, 0.0}, {}};
  const TrajectoryState finish{{0.5, 0.0, 0.0}, {-4.0, 0.0, 0.0}, {}};
  const QuinticSegment segment{start, finish, 1.0};
  const std::vector<ConvexHalfSpace> corridor{
    {{{1.0, 0.0, 0.0}}, 1.0},
    {{{-1.0, 0.0, 0.0}}, 0.0},
    {{{0.0, 1.0, 0.0}}, 1.0},
    {{{0.0, -1.0, 0.0}}, 1.0}};

  ASSERT_LE(start.position[0], 1.0);
  ASSERT_LE(finish.position[0], 1.0);
  EXPECT_GT(segment.sample(0.5).position[0], 1.0);
  EXPECT_FALSE(segment.is_contained_in_convex_corridor(corridor, 0.0));
}

TEST(QuinticSegment, ContinuousBoundsContainEveryDenseSample)
{
  const TrajectoryState start{
    {1.0, -2.0, 0.5}, {0.4, -0.2, 0.1}, {0.05, 0.0, -0.05}};
  const TrajectoryState finish{
    {4.0, 1.0, -0.5}, {1.2, 0.3, 0.0}, {0.0, -0.1, 0.05}};
  const QuinticSegment segment{start, finish, 2.5};
  const std::array<double, 3> projection{{0.6, -0.8, 0.25}};
  const auto velocity_bounds = segment.projected_derivative_bounds(projection, 1U);
  const auto acceleration_bounds = segment.projected_derivative_bounds(projection, 2U);

  double sampled_peak_speed = 0.0;
  double sampled_peak_acceleration = 0.0;
  for (std::size_t index = 0U; index <= 2000U; ++index) {
    const auto state = segment.sample(
      segment.duration() * static_cast<double>(index) / 2000.0);
    const double projected_velocity =
      projection[0] * state.velocity[0] +
      projection[1] * state.velocity[1] +
      projection[2] * state.velocity[2];
    const double projected_acceleration =
      projection[0] * state.acceleration[0] +
      projection[1] * state.acceleration[1] +
      projection[2] * state.acceleration[2];
    EXPECT_GE(projected_velocity, velocity_bounds.minimum - 1e-10);
    EXPECT_LE(projected_velocity, velocity_bounds.maximum + 1e-10);
    EXPECT_GE(projected_acceleration, acceleration_bounds.minimum - 1e-10);
    EXPECT_LE(projected_acceleration, acceleration_bounds.maximum + 1e-10);
    sampled_peak_speed = std::max(sampled_peak_speed, std::sqrt(
      state.velocity[0] * state.velocity[0] +
      state.velocity[1] * state.velocity[1] +
      state.velocity[2] * state.velocity[2]));
    sampled_peak_acceleration = std::max(
      sampled_peak_acceleration, std::sqrt(
        state.acceleration[0] * state.acceleration[0] +
        state.acceleration[1] * state.acceleration[1] +
        state.acceleration[2] * state.acceleration[2]));
  }
  EXPECT_GE(
    segment.conservative_derivative_norm_bound(1U), sampled_peak_speed);
  EXPECT_GE(
    segment.conservative_derivative_norm_bound(2U), sampled_peak_acceleration);
}

TEST(QuinticSegment, MatchesAnalyticBernsteinBoundsForEveryDerivativeOrder)
{
  constexpr std::array<double, 6> position_controls{{0.0, 2.0, -3.0, 5.0, -1.0, 4.0}};
  constexpr std::array<double, 2> durations_s{{0.7, 2.3}};

  for (const double duration_s : durations_s) {
    const double duration_squared_s2 = duration_s * duration_s;
    TrajectoryState start{};
    TrajectoryState finish{};
    start.position[0] = position_controls[0];
    start.velocity[0] =
      5.0 * (position_controls[1] - position_controls[0]) / duration_s;
    start.acceleration[0] =
      20.0 * (position_controls[2] - 2.0 * position_controls[1] +
      position_controls[0]) / duration_squared_s2;
    finish.position[0] = position_controls[5];
    finish.velocity[0] =
      5.0 * (position_controls[5] - position_controls[4]) / duration_s;
    finish.acceleration[0] =
      20.0 * (position_controls[5] - 2.0 * position_controls[4] +
      position_controls[3]) / duration_squared_s2;
    const QuinticSegment segment{start, finish, duration_s};

    auto forward_differences = position_controls;
    std::size_t control_count = forward_differences.size();
    double physical_derivative_scale = 1.0;
    for (std::size_t derivative_order = 0U; derivative_order <= 5U;
      ++derivative_order)
    {
      if (derivative_order > 0U) {
        for (std::size_t index = 0U; index + 1U < control_count; ++index) {
          forward_differences[index] =
            forward_differences[index + 1U] - forward_differences[index];
        }
        --control_count;
        physical_derivative_scale *=
          static_cast<double>(6U - derivative_order) / duration_s;
      }

      double expected_minimum = std::numeric_limits<double>::infinity();
      double expected_maximum = -std::numeric_limits<double>::infinity();
      for (std::size_t index = 0U; index < control_count; ++index) {
        const double value =
          physical_derivative_scale * forward_differences[index];
        expected_minimum = std::min(expected_minimum, value);
        expected_maximum = std::max(expected_maximum, value);
      }
      const auto actual = segment.projected_derivative_bounds(
        {1.0, 0.0, 0.0}, derivative_order);
      EXPECT_NEAR(actual.minimum, expected_minimum, 1e-8);
      EXPECT_NEAR(actual.maximum, expected_maximum, 1e-8);
    }
  }
}

TEST(QuinticSegment, CorridorMarginShrinksTheCertifiedRegion)
{
  const TrajectoryState start{{0.2, 0.0, 0.0}, {}, {}};
  const TrajectoryState finish{{0.8, 0.0, 0.0}, {}, {}};
  const QuinticSegment segment{start, finish, 1.0};
  const std::vector<ConvexHalfSpace> corridor{
    {{{1.0, 0.0, 0.0}}, 1.0}, {{{-1.0, 0.0, 0.0}}, 0.0}};

  EXPECT_TRUE(segment.is_contained_in_convex_corridor(corridor, 0.10));
  EXPECT_FALSE(segment.is_contained_in_convex_corridor(corridor, 0.25));
}

TEST(QuinticSegment, CorridorCheckIsInvariantToPositiveHalfSpaceScaling)
{
  const TrajectoryState state{{1.0, 0.0, 0.0}, {}, {}};
  const QuinticSegment segment{state, state, 1.0};
  const std::vector<ConvexHalfSpace> unit_scaled{
    {{{1.0, 0.0, 0.0}}, 1.1}};
  const std::vector<ConvexHalfSpace> tiny_scaled{
    {{{1.0e-15, 0.0, 0.0}}, 1.1e-15}};
  const std::vector<ConvexHalfSpace> huge_scaled{
    {{{1.0e12, 0.0, 0.0}}, 1.1e12}};

  EXPECT_TRUE(segment.is_contained_in_convex_corridor(unit_scaled, 0.0));
  EXPECT_TRUE(segment.is_contained_in_convex_corridor(tiny_scaled, 0.0));
  EXPECT_TRUE(segment.is_contained_in_convex_corridor(huge_scaled, 0.0));
  EXPECT_FALSE(segment.is_contained_in_convex_corridor(unit_scaled, 0.2));
  EXPECT_FALSE(segment.is_contained_in_convex_corridor(tiny_scaled, 0.2));
  EXPECT_FALSE(segment.is_contained_in_convex_corridor(huge_scaled, 0.2));
}

TEST(QuinticSegment, CorridorCheckRejectsCancellationConditionedProjection)
{
  const TrajectoryState state{{1.0e16 + 2.0, 1.0e16, 0.0}, {}, {}};
  const QuinticSegment segment{state, state, 1.0};
  const std::vector<ConvexHalfSpace> corridor{
    {{{1.0, -1.0, 0.0}}, 1.2 * std::sqrt(2.0)}};

  EXPECT_FALSE(segment.is_contained_in_convex_corridor(corridor, 0.0));
}

TEST(QuinticSegment, StaticDerivativeBoundsAreTranslationInvariant)
{
  for (const double coordinate : {0.0, 1.0e8, 1.0e16}) {
    const TrajectoryState state{{coordinate, coordinate, coordinate}, {}, {}};
    const QuinticSegment segment{state, state, 1.0};

    EXPECT_DOUBLE_EQ(segment.conservative_derivative_norm_bound(1U), 0.0);
    EXPECT_DOUBLE_EQ(segment.conservative_derivative_norm_bound(2U), 0.0);
  }
}

TEST(QuinticSegment, NormBoundsRoundOutwardAtALimit)
{
  const double small_velocity = std::ldexp(1.0, -27);
  const TrajectoryState start{
    {0.0, 0.0, 0.0}, {1.0, small_velocity, 0.0}, {}};
  const TrajectoryState finish{
    {1.0, small_velocity, 0.0}, {1.0, small_velocity, 0.0}, {}};
  const QuinticSegment segment{start, finish, 1.0};

  EXPECT_GT(segment.conservative_derivative_norm_bound(1U), 1.0);
  EXPECT_THROW(
    constrained_quintic_duration(start, finish, 1.0, 1.0, 1.0),
    std::invalid_argument);
}

TEST(QuinticSegment, NormProofRejectsMultiUlpHypotUnderestimate)
{
  const std::array<double, 3> velocity{{
    0x1.6cf1dffe393c3p-2,
    0x1.ed3f2198a679dp+0,
    0x1.4dcac09381f66p-3}};
  const double underestimated_limit = 0x1.f758909f5aff4p+0;
  const TrajectoryState start{{0.0, 0.0, 0.0}, velocity, {}};
  const TrajectoryState finish{velocity, velocity, {}};
  const QuinticSegment moving{start, finish, 1.0};

  EXPECT_GT(
    moving.conservative_derivative_norm_bound(1U),
    underestimated_limit);

  const QuinticSegment stationary{TrajectoryState{}, TrajectoryState{}, 1.0};
  EXPECT_FALSE(stationary.is_contained_in_convex_corridor(
    {{velocity, underestimated_limit}}, 1.0));
}

TEST(QuinticSegment, RejectsDurationsBelowNumericallySupportedMinimum)
{
  const TrajectoryState state{};
  const double too_short_s = std::nextafter(kMinimumQuinticDurationS, 0.0);

  EXPECT_THROW(QuinticSegment(state, state, too_short_s), std::invalid_argument);
  EXPECT_THROW(
    search_constrained_quintic_duration(state, state, too_short_s, 1.0, 1.0),
    std::invalid_argument);

  const QuinticSegment supported{state, state, kMinimumQuinticDurationS};
  EXPECT_DOUBLE_EQ(supported.conservative_derivative_norm_bound(5U), 0.0);
}

TEST(QuinticSegment, DurationSearchPreservesAFeasibleSeedBeyondItsGrowthHorizon)
{
  const TrajectoryState state{};

  const auto result = search_constrained_quintic_duration(
    state, state, 61.0, 1.0, 1.0);

  EXPECT_EQ(result.status, DurationSearchStatus::CandidateFound);
  EXPECT_DOUBLE_EQ(result.duration_s, 61.0);
  EXPECT_EQ(result.evaluations, 1U);
}

TEST(QuinticSegment, RejectsInvalidContinuousProofInputs)
{
  auto nonfinite = TrajectoryState{};
  nonfinite.position[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(QuinticSegment(nonfinite, TrajectoryState{}, 1.0), std::invalid_argument);

  const QuinticSegment segment{TrajectoryState{}, TrajectoryState{}, 1.0};
  EXPECT_THROW(
    segment.projected_derivative_bounds({1.0, 0.0, 0.0}, 6U),
    std::invalid_argument);
  EXPECT_THROW(
    segment.is_contained_in_convex_corridor(
      {{{{0.0, 0.0, 0.0}}, 1.0}}, 0.0),
    std::invalid_argument);
  EXPECT_THROW(
    segment.is_contained_in_convex_corridor(
      {{{{1.0, 0.0, 0.0}}, 1.0}}, -0.1),
    std::invalid_argument);
}

TEST(QuinticSegment, PreservesBoundaryForIllConditionedPhysicalTimeCase)
{
  const TrajectoryState start{
    {-1.6137278710246228, 0.0, 0.0},
    {1.298073113710976e-8, 0.0, 0.0},
    {-63117.789964697804, 0.0, 0.0}};
  const TrajectoryState finish{
    {1341919.9607776974, 0.0, 0.0},
    {208028.44785710739, 0.0, 0.0},
    {6.400637048438808e-13, 0.0, 0.0}};

  const QuinticSegment segment{start, finish, 1562208.5554130173};
  const auto last = segment.sample(segment.duration());
  const std::vector<ConvexHalfSpace> corridor{
    {{{1.0, 0.0, 0.0}}, 1341900.0}};

  EXPECT_NEAR(last.position[0], finish.position[0], 1e-9);
  EXPECT_NEAR(last.velocity[0], finish.velocity[0], 1e-8);
  EXPECT_NEAR(last.acceleration[0], finish.acceleration[0], 1e-12);
  EXPECT_FALSE(segment.is_contained_in_convex_corridor(corridor, 0.0));
}

TEST(QuinticSegment, RejectsBoundaryDerivativesLostAtCoordinateScale)
{
  const TrajectoryState start{{1.0e16, 0.0, 0.0}, {1.0, 0.0, 0.0}, {}};
  const TrajectoryState finish{{1.0e16, 0.0, 0.0}, {1.0, 0.0, 0.0}, {}};

  EXPECT_THROW(QuinticSegment(start, finish, 1.0), std::overflow_error);
}

TEST(QuinticSegment, RejectsLimitsBelowBoundaryConditions)
{
  const TrajectoryState start{{}, {0.5, 0.0, 0.0}, {2.0, 0.0, 0.0}};
  const TrajectoryState finish{};

  EXPECT_THROW(
    constrained_quintic_duration(start, finish, 1.0, 0.4, 3.0),
    std::invalid_argument);
  EXPECT_THROW(
    constrained_quintic_duration(start, finish, 1.0, 1.0, 1.5),
    std::invalid_argument);
}

}  // namespace
}  // namespace racing_planning
