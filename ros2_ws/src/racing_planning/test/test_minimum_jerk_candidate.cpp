#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <random>
#include <vector>

#include "racing_planning/minimum_jerk_candidate.hpp"
#include "racing_planning/pre_gate_reachability.hpp"

namespace racing_planning
{
namespace
{

QuinticKnot make_knot(
  const std::array<double, 3> & position,
  const std::array<double, 3> & velocity,
  const std::array<double, 3> & acceleration,
  const YawState yaw)
{
  return {{position, velocity, acceleration}, yaw};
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

std::array<double, 6> derivative_controls(
  std::array<double, 6> controls, const std::size_t derivative_order,
  const double duration_s)
{
  std::size_t count = controls.size();
  double scale = 1.0;
  for (std::size_t order = 0U; order < derivative_order; ++order) {
    for (std::size_t index = 0U; index + 1U < count; ++index) {
      controls[index] = controls[index + 1U] - controls[index];
    }
    --count;
    scale *= static_cast<double>(5U - order) / duration_s;
  }
  for (std::size_t index = 0U; index < count; ++index) {
    controls[index] *= scale;
  }
  return controls;
}

MinimumJerkCandidateRequest nonuniform_request()
{
  MinimumJerkCandidateRequest request{};
  request.start = make_knot(
    {0.0, -0.3, 0.2}, {0.4, 0.1, 0.0}, {0.0, 0.1, -0.1},
    {0.1, 0.2, 0.0});
  request.terminal = make_knot(
    {3.2, 0.6, 0.8}, {0.1, -0.2, 0.0}, {0.0, 0.0, 0.1},
    {0.9, 0.0, 0.0});
  request.interior_positions_m = {{
      {0.8, 0.4, 0.3},
      {2.1, -0.2, 0.6}}};
  request.interior_yaw_states = {
    {0.35, 0.1, -0.02},
    {0.65, 0.08, 0.01}};
  request.piece_durations_s = {0.7, 1.1, 0.9};
  return request;
}

std::vector<ConvexHalfSpace> wide_box()
{
  return {
    {{{1.0, 0.0, 0.0}}, 1000.0},
    {{{-1.0, 0.0, 0.0}}, 1000.0},
    {{{0.0, 1.0, 0.0}}, 1000.0},
    {{{0.0, -1.0, 0.0}}, 1000.0},
    {{{0.0, 0.0, 1.0}}, 1000.0},
    {{{0.0, 0.0, -1.0}}, 1000.0}};
}

PreGateReachabilityLimits permissive_reachability_limits()
{
  PreGateReachabilityLimits limits{};
  limits.maximum_trajectory_duration_s = 60.0;
  limits.maximum_translational_speed_m_s = 1.0e9;
  limits.maximum_translational_acceleration_m_s2 = 1.0e9;
  limits.maximum_translational_jerk_m_s3 = 1.0e9;
  limits.maximum_yaw_rate_rad_s = 1.0e9;
  limits.maximum_yaw_acceleration_rad_s2 = 1.0e9;
  limits.maximum_piece_count = 16U;
  limits.maximum_corridor_count = 4U;
  limits.maximum_total_half_spaces = 32U;
  limits.maximum_piece_corridor_checks = 16U;
  limits.maximum_half_space_projections = 256U;
  return limits;
}

TEST(MinimumJerkCandidate, LocksOnePieceCoefficientOrderWithGoldenPolynomial)
{
  MinimumJerkCandidateRequest request{};
  request.start = make_knot(
    {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {});
  request.terminal = make_knot(
    {1.0, -2.0, 0.5}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {});
  request.piece_durations_s = {1.0};

  const auto built = build_uncertified_minimum_jerk_candidate(request);

  ASSERT_EQ(
    built.status,
    MinimumJerkCandidateBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_TRUE(built.candidate.has_value());
  EXPECT_EQ(
    built.candidate->generator_profile_id(),
    "racing-planning-minco-s3nu-v1@gcopter-"
    "e0444f6d47b84f972ced91746b05feb36ce1fd4f");
  EXPECT_EQ(
    built.candidate->generator_profile_id(),
    minimum_jerk_generator_profile_id());
  const auto & piece = built.candidate->trajectory().piece(0U);
  const std::array<double, 6> unit_smoothstep{{0.0, 0.0, 0.0, 1.0, 1.0, 1.0}};
  for (std::size_t index = 0U; index < unit_smoothstep.size(); ++index) {
    EXPECT_NEAR(
      piece.position_bernstein_m[0][index], unit_smoothstep[index], 1.0e-12);
    EXPECT_NEAR(
      piece.position_bernstein_m[1][index],
      -2.0 * unit_smoothstep[index], 2.0e-12);
    EXPECT_NEAR(
      piece.position_bernstein_m[2][index],
      0.5 * unit_smoothstep[index], 1.0e-12);
  }
}

TEST(MinimumJerkCandidate, ConvertsPinnedAscendingPowerRowsWithDurationScaling)
{
  MinimumJerkCandidateRequest request{};
  // The unique physical-time polynomial is
  // 2 + 5t + 7.5t^2 + 8.75t^3 + 9.375t^4 + 9.6875t^5.
  request.start = make_knot(
    {2.0, 0.0, 0.0}, {5.0, 0.0, 0.0}, {15.0, 0.0, 0.0}, {});
  request.terminal = make_knot(
    {572.0, 0.0, 0.0}, {1215.0, 0.0, 0.0},
    {2120.0, 0.0, 0.0}, {});
  request.piece_durations_s = {2.0};

  const auto built = build_uncertified_minimum_jerk_candidate(request);

  ASSERT_EQ(
    built.status,
    MinimumJerkCandidateBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_TRUE(built.candidate.has_value());
  const std::array<double, 6> expected{{2.0, 4.0, 9.0, 24.0, 86.0, 572.0}};
  EXPECT_EQ(
    built.candidate->trajectory().piece(0U).position_bernstein_m[0],
    expected);
}

TEST(MinimumJerkCandidate, MatchesBaselineForNontrivialOnePieceBoundaryPva)
{
  MinimumJerkCandidateRequest request{};
  request.start = make_knot(
    {-0.4, 1.0, 0.2}, {0.3, -0.2, 0.1}, {0.1, 0.0, -0.2},
    {0.2, 0.1, -0.03});
  request.terminal = make_knot(
    {1.6, -0.7, 0.9}, {-0.1, 0.4, 0.0}, {0.0, -0.1, 0.2},
    {0.8, -0.05, 0.02});
  request.piece_durations_s = {1.7};

  const auto minco = build_uncertified_minimum_jerk_candidate(request);
  const auto baseline = CanonicalPiecewiseTrajectory::create(
    {request.start, request.terminal}, request.piece_durations_s);
  ASSERT_EQ(
    minco.status,
    MinimumJerkCandidateBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_TRUE(minco.candidate.has_value());
  ASSERT_EQ(baseline.status, CanonicalTrajectoryBuildStatus::Ready);
  ASSERT_TRUE(baseline.trajectory.has_value());

  for (std::size_t sample_index = 0U; sample_index <= 100U; ++sample_index) {
    const double time_s = 1.7 * static_cast<double>(sample_index) / 100.0;
    const auto minco_sample = minco.candidate->trajectory().sample_at(time_s);
    const auto baseline_sample = baseline.trajectory->sample_at(time_s);
    ASSERT_TRUE(minco_sample.has_value());
    ASSERT_TRUE(baseline_sample.has_value());
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
      EXPECT_NEAR(
        minco_sample->translation.position[axis],
        baseline_sample->translation.position[axis], 2.0e-12);
      EXPECT_NEAR(
        minco_sample->translation.velocity[axis],
        baseline_sample->translation.velocity[axis], 8.0e-12);
      EXPECT_NEAR(
        minco_sample->translation.acceleration[axis],
        baseline_sample->translation.acceleration[axis], 2.0e-11);
    }
    EXPECT_NEAR(
      minco_sample->yaw.unwrapped_yaw_rad,
      baseline_sample->yaw.unwrapped_yaw_rad, 2.0e-12);
  }
}

TEST(MinimumJerkCandidate, BuildsNonuniformMultiPieceCandidateOnOneClock)
{
  const auto request = nonuniform_request();

  const auto built = build_uncertified_minimum_jerk_candidate(request);

  ASSERT_EQ(
    built.status,
    MinimumJerkCandidateBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_TRUE(built.candidate.has_value());
  const auto & trajectory = built.candidate->trajectory();
  ASSERT_EQ(trajectory.piece_count(), 3U);
  EXPECT_DOUBLE_EQ(trajectory.piece(0U).start_time_s, 0.0);
  EXPECT_DOUBLE_EQ(
    trajectory.piece(0U).end_time_s,
    trajectory.piece(1U).start_time_s);
  EXPECT_DOUBLE_EQ(
    trajectory.piece(1U).end_time_s,
    trajectory.piece(2U).start_time_s);
  EXPECT_DOUBLE_EQ(trajectory.piece(2U).end_time_s, trajectory.duration_s());

  for (std::size_t join = 0U; join < 2U; ++join) {
    const auto & left = trajectory.piece(join);
    const auto & right = trajectory.piece(join + 1U);
    const auto sample = trajectory.sample_at(right.start_time_s);
    ASSERT_TRUE(sample.has_value());
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
      EXPECT_NEAR(
        sample->translation.position[axis],
        request.interior_positions_m[join][axis], 2.0e-11);
      for (std::size_t order = 0U; order <= 4U; ++order) {
        const auto left_derivative = derivative_controls(
          left.position_bernstein_m[axis], order, left.duration_s);
        const auto right_derivative = derivative_controls(
          right.position_bernstein_m[axis], order, right.duration_s);
        EXPECT_NEAR(
          left_derivative[5U - order], right_derivative[0U], 2.0e-8);
      }
    }
    for (std::size_t order = 0U; order <= 2U; ++order) {
      const auto left_derivative = derivative_controls(
        left.yaw_bernstein_rad, order, left.duration_s);
      const auto right_derivative = derivative_controls(
        right.yaw_bernstein_rad, order, right.duration_s);
      EXPECT_NEAR(
        left_derivative[5U - order], right_derivative[0U], 2.0e-11);
    }
  }
}

TEST(MinimumJerkCandidate, SolvesAndPublishesTheSameGapFreeBinaryClock)
{
  MinimumJerkCandidateRequest request{};
  request.start = make_knot({}, {}, {}, {});
  request.terminal = make_knot({3.0, 0.0, 0.0}, {}, {}, {});
  request.interior_positions_m = {{{0.5, 0.0, 0.0}, {1.5, 0.0, 0.0}}};
  request.interior_yaw_states = {{0.1, 0.0, 0.0}, {0.2, 0.0, 0.0}};
  request.piece_durations_s = {0.1, 0.2, 0.3};

  const auto built = build_uncertified_minimum_jerk_candidate(request);

  ASSERT_EQ(
    built.status,
    MinimumJerkCandidateBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_TRUE(built.candidate.has_value());
  const auto & trajectory = built.candidate->trajectory();
  double expected_start = 0.0;
  for (std::size_t index = 0U; index < request.piece_durations_s.size(); ++index) {
    const double expected_end = expected_start + request.piece_durations_s[index];
    EXPECT_DOUBLE_EQ(trajectory.piece(index).start_time_s, expected_start);
    EXPECT_DOUBLE_EQ(trajectory.piece(index).end_time_s, expected_end);
    EXPECT_DOUBLE_EQ(
      trajectory.piece(index).duration_s, expected_end - expected_start);
    expected_start = expected_end;
  }
}

TEST(MinimumJerkCandidate, NondimensionalizesUniformMicrosecondDurations)
{
  MinimumJerkCandidateRequest request{};
  request.start = make_knot({}, {}, {}, {});
  request.terminal = make_knot({1.0, 0.0, 0.0}, {}, {}, {});
  request.interior_positions_m = {{{0.25, 0.0, 0.0}, {0.75, 0.0, 0.0}}};
  request.interior_yaw_states = {{}, {}};
  request.piece_durations_s = {
    kMinimumQuinticDurationS,
    kMinimumQuinticDurationS,
    kMinimumQuinticDurationS};

  const auto built = build_uncertified_minimum_jerk_candidate(request);

  ASSERT_EQ(
    built.status,
    MinimumJerkCandidateBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_TRUE(built.candidate.has_value());
  const auto & trajectory = built.candidate->trajectory();
  ASSERT_EQ(trajectory.piece_count(), 3U);
  const auto first_join = trajectory.sample_at(
    trajectory.piece(1U).start_time_s);
  const auto second_join = trajectory.sample_at(
    trajectory.piece(2U).start_time_s);
  ASSERT_TRUE(first_join.has_value());
  ASSERT_TRUE(second_join.has_value());
  EXPECT_NEAR(
    first_join->translation.position[0], 0.25, 1.0e-10);
  EXPECT_NEAR(
    second_join->translation.position[0], 0.75, 1.0e-10);
}

TEST(MinimumJerkCandidate, BoundsTheV1RepresentedDurationRatio)
{
  MinimumJerkCandidateRequest request{};
  request.start = make_knot({}, {}, {}, {});
  request.terminal = make_knot({1.0, 0.0, 0.0}, {}, {}, {});
  request.interior_positions_m = {{{0.25, 0.0, 0.0}, {0.75, 0.0, 0.0}}};
  request.interior_yaw_states = {{}, {}};
  request.piece_durations_s = {0.03125, 1.0, 0.03125};

  const auto boundary = build_uncertified_minimum_jerk_candidate(request);
  EXPECT_EQ(
    boundary.status,
    MinimumJerkCandidateBuildStatus::UncertifiedCandidateBuilt);
  EXPECT_TRUE(boundary.candidate.has_value());

  request.piece_durations_s[0U] = std::nextafter(0.03125, 0.0);
  const auto outside = build_uncertified_minimum_jerk_candidate(request);
  EXPECT_EQ(
    outside.status,
    MinimumJerkCandidateBuildStatus::NumericalAdaptationFailure);
  EXPECT_FALSE(outside.candidate.has_value());
}

TEST(MinimumJerkCandidate, RemainsUntrustedAndFailsTheCurrentExactJoinGate)
{
  auto request = nonuniform_request();
  // Isolate translation: exact all-zero yaw passes C0..C2 independently.
  request.start.yaw = {};
  request.terminal.yaw = {};
  request.interior_yaw_states.assign(2U, {});
  const auto built = build_uncertified_minimum_jerk_candidate(request);
  ASSERT_EQ(
    built.status,
    MinimumJerkCandidateBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_TRUE(built.candidate.has_value());
  const auto & trajectory = built.candidate->trajectory();

  bool every_translation_join_is_exact_c3 = true;
  for (std::size_t join = 0U; join + 1U < trajectory.piece_count(); ++join) {
    const auto left = QuinticSegment::from_position_bernstein(
      trajectory.piece(join).position_bernstein_m,
      trajectory.piece(join).duration_s);
    const auto right = QuinticSegment::from_position_bernstein(
      trajectory.piece(join + 1U).position_bernstein_m,
      trajectory.piece(join + 1U).duration_s);
    for (std::size_t order = 0U; order <= 3U; ++order) {
      every_translation_join_is_exact_c3 =
        every_translation_join_is_exact_c3 &&
        left.exact_endpoint_derivative_matches(right, order);
    }
  }
  EXPECT_FALSE(every_translation_join_is_exact_c3);

  const auto checked = check_pre_gate_reachability(
    trajectory, trajectory.realized_start_knot(),
    trajectory.realized_terminal_knot(), {wide_box()},
    permissive_reachability_limits());

  EXPECT_EQ(
    checked.status, PreGateReachabilityStatus::JoinContinuityRejected);
  EXPECT_FALSE(checked.witness.has_value());
}

TEST(MinimumJerkCandidate, IsDeterministicForARepeatedFixedRequest)
{
  const auto request = nonuniform_request();
  const auto first = build_uncertified_minimum_jerk_candidate(request);
  const auto second = build_uncertified_minimum_jerk_candidate(request);
  ASSERT_EQ(
    first.status,
    MinimumJerkCandidateBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_EQ(second.status, first.status);
  ASSERT_TRUE(first.candidate.has_value());
  ASSERT_TRUE(second.candidate.has_value());
  const auto & first_trajectory = first.candidate->trajectory();
  const auto & second_trajectory = second.candidate->trajectory();
  ASSERT_EQ(first_trajectory.piece_count(), second_trajectory.piece_count());
  for (std::size_t index = 0U; index < first_trajectory.piece_count(); ++index) {
    EXPECT_EQ(
      first_trajectory.piece(index).position_bernstein_m,
      second_trajectory.piece(index).position_bernstein_m);
    EXPECT_EQ(
      first_trajectory.piece(index).yaw_bernstein_rad,
      second_trajectory.piece(index).yaw_bernstein_rad);
  }
}

TEST(MinimumJerkCandidate, PreservesContinuousUnwrappedYawAcrossPi)
{
  MinimumJerkCandidateRequest request{};
  request.start = make_knot({}, {}, {}, {3.0, 0.1, 0.0});
  request.terminal = make_knot(
    {2.0, 0.0, 0.0}, {}, {}, {3.7, 0.0, 0.0});
  request.interior_positions_m = {{{0.8, 0.2, 0.0}}};
  request.interior_yaw_states = {{3.35, 0.15, -0.02}};
  request.piece_durations_s = {1.0, 1.2};

  const auto built = build_uncertified_minimum_jerk_candidate(request);

  ASSERT_EQ(
    built.status,
    MinimumJerkCandidateBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_TRUE(built.candidate.has_value());
  const auto at_join = built.candidate->trajectory().sample_at(1.0);
  const auto at_end = built.candidate->trajectory().sample_at(2.2);
  ASSERT_TRUE(at_join.has_value());
  ASSERT_TRUE(at_end.has_value());
  EXPECT_GT(at_join->yaw.unwrapped_yaw_rad, std::acos(-1.0));
  EXPECT_GT(at_end->yaw.unwrapped_yaw_rad, std::acos(-1.0));
  EXPECT_NEAR(at_join->yaw.unwrapped_yaw_rad, 3.35, 1.0e-12);
  EXPECT_NEAR(at_end->yaw.unwrapped_yaw_rad, 3.7, 1.0e-12);
}

TEST(MinimumJerkCandidate, HandlesABoundedDeterministicNumericSweep)
{
  std::mt19937 generator{0x5A17U};
  std::uniform_real_distribution<double> position{-2.0, 2.0};
  std::uniform_real_distribution<double> velocity{-0.4, 0.4};
  std::uniform_real_distribution<double> acceleration{-0.2, 0.2};
  std::uniform_real_distribution<double> duration{0.35, 1.4};

  for (std::size_t piece_count = 1U; piece_count <= 8U; ++piece_count) {
    for (std::size_t trial = 0U; trial < 12U; ++trial) {
      MinimumJerkCandidateRequest request{};
      for (std::size_t axis = 0U; axis < 3U; ++axis) {
        request.start.translation.position[axis] = position(generator);
        request.start.translation.velocity[axis] = velocity(generator);
        request.start.translation.acceleration[axis] = acceleration(generator);
        request.terminal.translation.position[axis] = position(generator);
        request.terminal.translation.velocity[axis] = velocity(generator);
        request.terminal.translation.acceleration[axis] = acceleration(generator);
      }
      request.start.yaw = {2.8, 0.1, 0.0};
      request.terminal.yaw = {3.6, -0.05, 0.0};
      request.piece_durations_s.resize(piece_count);
      for (double & piece_duration_s : request.piece_durations_s) {
        piece_duration_s = duration(generator);
      }
      for (std::size_t waypoint = 0U; waypoint + 1U < piece_count; ++waypoint) {
        request.interior_positions_m.push_back(
          {position(generator), position(generator), position(generator)});
        const double fraction = static_cast<double>(waypoint + 1U) /
          static_cast<double>(piece_count);
        request.interior_yaw_states.push_back(
          {2.8 + 0.8 * fraction, velocity(generator),
            acceleration(generator)});
      }

      const auto built = build_uncertified_minimum_jerk_candidate(request);
      ASSERT_EQ(
        built.status,
        MinimumJerkCandidateBuildStatus::UncertifiedCandidateBuilt)
        << "piece_count=" << piece_count << " trial=" << trial;
      ASSERT_TRUE(built.candidate.has_value());
      const auto & trajectory = built.candidate->trajectory();
      for (std::size_t piece = 0U; piece < piece_count; ++piece) {
        const auto sample = trajectory.sample_at(
          0.5 * (trajectory.piece(piece).start_time_s +
          trajectory.piece(piece).end_time_s));
        ASSERT_TRUE(sample.has_value());
        EXPECT_TRUE(finite_vector(sample->translation.position));
        EXPECT_TRUE(finite_vector(sample->translation.velocity));
        EXPECT_TRUE(finite_vector(sample->translation.acceleration));
        EXPECT_TRUE(finite_yaw(sample->yaw));
      }
    }
  }
}

TEST(MinimumJerkCandidate, FailsClosedBeforeSolverOnInvalidShapeAndLimits)
{
  MinimumJerkCandidateRequest request{};
  request.start = make_knot({}, {}, {}, {});
  request.terminal = make_knot({1.0, 0.0, 0.0}, {}, {}, {});

  const auto empty_build = build_uncertified_minimum_jerk_candidate(request);
  EXPECT_EQ(
    empty_build.status,
    MinimumJerkCandidateBuildStatus::InvalidRequest);
  EXPECT_FALSE(empty_build.candidate.has_value());
  EXPECT_EQ(
    minimum_jerk_generator_profile_id(),
    "racing-planning-minco-s3nu-v1@gcopter-"
    "e0444f6d47b84f972ced91746b05feb36ce1fd4f");

  request.piece_durations_s = {1.0, 1.0};
  EXPECT_EQ(
    build_uncertified_minimum_jerk_candidate(request).status,
    MinimumJerkCandidateBuildStatus::InvalidRequest);

  request.interior_positions_m = {{{0.5, 0.0, 0.0}}};
  request.interior_yaw_states = {{}};
  request.piece_durations_s[1U] = 0.0;
  EXPECT_EQ(
    build_uncertified_minimum_jerk_candidate(request).status,
    MinimumJerkCandidateBuildStatus::InvalidRequest);

  request.piece_durations_s[1U] = 1.0;
  CanonicalTrajectoryBuildLimits one_piece{};
  one_piece.maximum_piece_count = 1U;
  EXPECT_EQ(
    build_uncertified_minimum_jerk_candidate(request, one_piece).status,
    MinimumJerkCandidateBuildStatus::ResourceLimit);

  CanonicalTrajectoryBuildLimits short_total{};
  short_total.maximum_total_duration_s = 1.5;
  EXPECT_EQ(
    build_uncertified_minimum_jerk_candidate(request, short_total).status,
    MinimumJerkCandidateBuildStatus::ResourceLimit);

  request.interior_positions_m[0U][1U] =
    std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(
    build_uncertified_minimum_jerk_candidate(request).status,
    MinimumJerkCandidateBuildStatus::InvalidRequest);

  request = {};
  request.start = make_knot({}, {}, {}, {});
  request.terminal = make_knot({1.0, 0.0, 0.0}, {}, {}, {});
  request.piece_durations_s.assign(33U, 1.0);
  request.interior_positions_m.assign(32U, {0.5, 0.0, 0.0});
  request.interior_positions_m[0U][0U] =
    std::numeric_limits<double>::quiet_NaN();
  request.interior_yaw_states.assign(32U, {});
  CanonicalTrajectoryBuildLimits raised_piece_limit{};
  raised_piece_limit.maximum_piece_count = 64U;
  raised_piece_limit.maximum_total_duration_s = 60.0;
  EXPECT_EQ(
    build_uncertified_minimum_jerk_candidate(
      request, raised_piece_limit).status,
    MinimumJerkCandidateBuildStatus::ResourceLimit);
}

TEST(MinimumJerkCandidate, ReportsNumericalFailureWithoutClaimingInfeasibility)
{
  MinimumJerkCandidateRequest request{};
  request.start = make_knot(
    {std::numeric_limits<double>::max(), 0.0, 0.0}, {}, {}, {});
  request.terminal = make_knot(
    {-std::numeric_limits<double>::max(), 0.0, 0.0}, {}, {}, {});
  request.piece_durations_s = {1.0};

  const auto built = build_uncertified_minimum_jerk_candidate(request);

  EXPECT_EQ(
    built.status,
    MinimumJerkCandidateBuildStatus::NumericalAdaptationFailure);
  EXPECT_FALSE(built.candidate.has_value());
}

}  // namespace
}  // namespace racing_planning
