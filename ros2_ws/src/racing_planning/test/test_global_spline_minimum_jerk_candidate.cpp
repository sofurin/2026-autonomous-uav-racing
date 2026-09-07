#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "racing_planning/global_spline_minimum_jerk_candidate.hpp"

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

MinimumJerkCandidateRequest nonuniform_request()
{
  MinimumJerkCandidateRequest request{};
  request.start = make_knot(
    {0.0, -0.3, 0.2}, {0.4, 0.1, 0.0}, {0.0, 0.1, -0.1},
    {3.0, 0.2, 0.0});
  request.terminal = make_knot(
    {3.2, 0.6, 0.8}, {0.1, -0.2, 0.0}, {0.0, 0.0, 0.1},
    {3.8, 0.0, 0.0});
  request.interior_positions_m = {{
    {0.8, 0.4, 0.3},
    {2.1, -0.2, 0.6}}};
  request.interior_yaw_states = {
    {3.3, 0.1, -0.02},
    {3.6, 0.08, 0.01}};
  request.piece_durations_s = {0.7, 1.1, 0.9};
  return request;
}

void expect_samples_near(
  const CanonicalTrajectorySample & left,
  const CanonicalTrajectorySample & right,
  const double tolerance)
{
  for (std::size_t axis = 0U; axis < 3U; ++axis) {
    EXPECT_NEAR(
      left.translation.position[axis], right.translation.position[axis],
      tolerance);
    EXPECT_NEAR(
      left.translation.velocity[axis], right.translation.velocity[axis],
      5.0 * tolerance);
    EXPECT_NEAR(
      left.translation.acceleration[axis],
      right.translation.acceleration[axis], 20.0 * tolerance);
  }
  EXPECT_NEAR(
    left.yaw.unwrapped_yaw_rad, right.yaw.unwrapped_yaw_rad, tolerance);
  EXPECT_NEAR(
    left.yaw.yaw_rate_rad_s, right.yaw.yaw_rate_rad_s,
    5.0 * tolerance);
  EXPECT_NEAR(
    left.yaw.yaw_acceleration_rad_s2,
    right.yaw.yaw_acceleration_rad_s2, 20.0 * tolerance);
}

TEST(GlobalSplineMinimumJerkCandidate, BuildsOnePieceGoldenQuintic)
{
  MinimumJerkCandidateRequest request{};
  request.start = make_knot({}, {}, {}, {});
  request.terminal = make_knot({1.0, -2.0, 0.5}, {}, {}, {1.0, 0.0, 0.0});
  request.piece_durations_s = {1.0};

  const auto built =
    build_uncertified_global_spline_minimum_jerk_candidate(request);

  ASSERT_EQ(
    built.status,
    GlobalSplineMinimumJerkBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_TRUE(built.candidate.has_value());
  const auto & trajectory = built.candidate->trajectory();
  ASSERT_EQ(trajectory.translation_control_points_m().size(), 6U);
  ASSERT_EQ(trajectory.yaw_control_points_rad().size(), 6U);
  const std::array<double, 6> smoothstep{{0.0, 0.0, 0.0, 1.0, 1.0, 1.0}};
  for (std::size_t index = 0U; index < smoothstep.size(); ++index) {
    EXPECT_NEAR(
      trajectory.translation_control_points_m()[index][0],
      smoothstep[index], 1.0e-12);
    EXPECT_NEAR(
      trajectory.translation_control_points_m()[index][1],
      -2.0 * smoothstep[index], 2.0e-12);
    EXPECT_NEAR(
      trajectory.yaw_control_points_rad()[index], smoothstep[index],
      1.0e-12);
  }
  EXPECT_EQ(
    built.candidate->generator_profile_id(),
    "racing-planning-global-bspline-finalizer-v2+minco-s3nu-gate@"
    "gcopter-e0444f6d47b84f972ced91746b05feb36ce1fd4f");
  EXPECT_EQ(
    built.candidate->generator_profile_id(),
    global_spline_minimum_jerk_generator_profile_id());
}

TEST(GlobalSplineMinimumJerkCandidate, MatchesLegacyOnNonuniformThreePieceMotion)
{
  const auto request = nonuniform_request();
  const auto legacy = build_uncertified_minimum_jerk_candidate(request);
  const auto built =
    build_uncertified_global_spline_minimum_jerk_candidate(request);
  ASSERT_EQ(
    legacy.status, MinimumJerkCandidateBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_TRUE(legacy.candidate.has_value());
  ASSERT_EQ(
    built.status,
    GlobalSplineMinimumJerkBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_TRUE(built.candidate.has_value());

  const double duration_s = built.candidate->trajectory().duration_s();
  for (std::size_t index = 0U; index <= 120U; ++index) {
    const double time_s = duration_s * static_cast<double>(index) / 120.0;
    const auto expected = legacy.candidate->trajectory().sample_at(time_s);
    const auto actual = built.candidate->trajectory().sample_at(time_s);
    ASSERT_TRUE(expected.has_value());
    ASSERT_TRUE(actual.has_value());
    expect_samples_near(*actual, *expected, 2.0e-9);
  }
}

TEST(GlobalSplineMinimumJerkCandidate, SamplesOneStructuralFunctionAcrossJoins)
{
  const auto request = nonuniform_request();
  const auto built =
    build_uncertified_global_spline_minimum_jerk_candidate(request);
  ASSERT_EQ(
    built.status,
    GlobalSplineMinimumJerkBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_TRUE(built.candidate.has_value());
  const auto & trajectory = built.candidate->trajectory();

  for (std::size_t join = 1U; join < trajectory.piece_count(); ++join) {
    const double time_s = trajectory.break_time_s(join);
    const auto left = trajectory.sample_at(std::nextafter(time_s, 0.0));
    const auto exact = trajectory.sample_at(time_s);
    const auto right = trajectory.sample_at(
      std::nextafter(time_s, trajectory.duration_s()));
    ASSERT_TRUE(left.has_value());
    ASSERT_TRUE(exact.has_value());
    ASSERT_TRUE(right.has_value());
    expect_samples_near(*left, *exact, 2.0e-10);
    expect_samples_near(*right, *exact, 2.0e-10);
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
      EXPECT_NEAR(
        exact->translation.position[axis],
        request.interior_positions_m[join - 1U][axis], 2.0e-10);
    }
    EXPECT_NEAR(
      exact->yaw.unwrapped_yaw_rad,
      request.interior_yaw_states[join - 1U].unwrapped_yaw_rad, 2.0e-10);
    EXPECT_NEAR(
      exact->yaw.yaw_rate_rad_s,
      request.interior_yaw_states[join - 1U].yaw_rate_rad_s, 2.0e-9);
    EXPECT_NEAR(
      exact->yaw.yaw_acceleration_rad_s2,
      request.interior_yaw_states[join - 1U].yaw_acceleration_rad_s2,
      2.0e-8);
  }
}

TEST(GlobalSplineMinimumJerkCandidate, PreservesContinuousUnwrappedYawAcrossPi)
{
  const auto request = nonuniform_request();
  const auto built =
    build_uncertified_global_spline_minimum_jerk_candidate(request);
  ASSERT_EQ(
    built.status,
    GlobalSplineMinimumJerkBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_TRUE(built.candidate.has_value());
  const auto sample = built.candidate->trajectory().sample_at(0.7);
  ASSERT_TRUE(sample.has_value());
  EXPECT_GT(sample->yaw.unwrapped_yaw_rad, std::acos(-1.0));
  EXPECT_NEAR(sample->yaw.unwrapped_yaw_rad, 3.3, 2.0e-10);
}

TEST(GlobalSplineMinimumJerkCandidate, KeepsTheLegacyRatioQualityBoundary)
{
  MinimumJerkCandidateRequest request{};
  request.start = make_knot({}, {}, {}, {});
  request.terminal = make_knot({1.0, 0.0, 0.0}, {}, {}, {});
  request.interior_positions_m = {{{0.25, 0.0, 0.0}, {0.75, 0.0, 0.0}}};
  request.interior_yaw_states = {{}, {}};
  request.piece_durations_s = {0.03125, 1.0, 0.03125};

  const auto boundary =
    build_uncertified_global_spline_minimum_jerk_candidate(request);
  EXPECT_EQ(
    boundary.status,
    GlobalSplineMinimumJerkBuildStatus::UncertifiedCandidateBuilt);
  EXPECT_TRUE(boundary.candidate.has_value());

  request.piece_durations_s[0U] = std::nextafter(0.03125, 0.0);
  const auto outside =
    build_uncertified_global_spline_minimum_jerk_candidate(request);
  EXPECT_EQ(
    outside.status,
    GlobalSplineMinimumJerkBuildStatus::LegacyQualityGateRejected);
  EXPECT_FALSE(outside.candidate.has_value());
}

TEST(GlobalSplineMinimumJerkCandidate, SeparatesInvalidResourceAndNumericFailures)
{
  MinimumJerkCandidateRequest request{};
  EXPECT_EQ(
    global_spline_minimum_jerk_generator_profile_id(),
    "racing-planning-global-bspline-finalizer-v2+minco-s3nu-gate@"
    "gcopter-e0444f6d47b84f972ced91746b05feb36ce1fd4f");
  EXPECT_EQ(
    build_uncertified_global_spline_minimum_jerk_candidate(request).status,
    GlobalSplineMinimumJerkBuildStatus::InvalidRequest);

  request.start = make_knot({}, {}, {}, {});
  request.terminal = make_knot({1.0, 0.0, 0.0}, {}, {}, {});
  request.piece_durations_s.assign(33U, 1.0);
  request.interior_positions_m.assign(32U, {0.5, 0.0, 0.0});
  request.interior_yaw_states.assign(32U, {});
  CanonicalTrajectoryBuildLimits raised{};
  raised.maximum_piece_count = 64U;
  raised.maximum_total_duration_s = 60.0;
  EXPECT_EQ(
    build_uncertified_global_spline_minimum_jerk_candidate(
      request, raised).status,
    GlobalSplineMinimumJerkBuildStatus::ResourceLimit);

  request = {};
  request.start = make_knot({}, {}, {}, {});
  request.terminal = make_knot({1.0, 0.0, 0.0}, {}, {}, {});
  request.piece_durations_s = {61.0};
  raised.maximum_piece_count = 1U;
  raised.maximum_total_duration_s = 120.0;
  const auto representation_resource_limit =
    build_uncertified_global_spline_minimum_jerk_candidate(request, raised);
  EXPECT_EQ(
    representation_resource_limit.status,
    GlobalSplineMinimumJerkBuildStatus::ResourceLimit);
  EXPECT_FALSE(representation_resource_limit.candidate.has_value());

  request = {};
  request.start = make_knot(
    {std::numeric_limits<double>::max(), 0.0, 0.0}, {}, {}, {});
  request.terminal = make_knot(
    {-std::numeric_limits<double>::max(), 0.0, 0.0}, {}, {}, {});
  request.piece_durations_s = {1.0};
  EXPECT_EQ(
    build_uncertified_global_spline_minimum_jerk_candidate(request).status,
    GlobalSplineMinimumJerkBuildStatus::LegacyQualityGateRejected);

  request = {};
  const double velocity = std::numeric_limits<double>::max() / 39.9;
  request.start = make_knot({}, {}, {}, {0.0, velocity, 0.0});
  request.terminal = make_knot({}, {}, {}, {0.0, velocity, 0.0});
  request.interior_positions_m = {{{0.0, 0.0, 0.0}}};
  request.interior_yaw_states = {{0.0, velocity, 0.0}};
  request.piece_durations_s = {20.0, 20.0};
  EXPECT_EQ(
    build_uncertified_global_spline_minimum_jerk_candidate(request).status,
    GlobalSplineMinimumJerkBuildStatus::NumericalFinalizationFailure);
}

TEST(GlobalSplineMinimumJerkCandidate, IsDeterministicForRepeatedRequests)
{
  const auto request = nonuniform_request();
  const auto first =
    build_uncertified_global_spline_minimum_jerk_candidate(request);
  const auto second =
    build_uncertified_global_spline_minimum_jerk_candidate(request);
  ASSERT_EQ(
    first.status,
    GlobalSplineMinimumJerkBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_EQ(second.status, first.status);
  ASSERT_TRUE(first.candidate.has_value());
  ASSERT_TRUE(second.candidate.has_value());
  EXPECT_EQ(
    first.candidate->trajectory().translation_control_points_m(),
    second.candidate->trajectory().translation_control_points_m());
  EXPECT_EQ(
    first.candidate->trajectory().yaw_control_points_rad(),
    second.candidate->trajectory().yaw_control_points_rad());
}

TEST(GlobalSplineMinimumJerkCandidate, BuildsAtTheThirtyTwoPieceHardCap)
{
  MinimumJerkCandidateRequest request{};
  constexpr std::size_t piece_count = 32U;
  const double duration = 0.01;
  request.start = make_knot({}, {}, {}, {});
  request.terminal = make_knot({}, {}, {}, {});
  request.piece_durations_s.assign(piece_count, duration);
  request.interior_yaw_states.assign(piece_count - 1U, {});
  request.interior_positions_m.assign(
    piece_count - 1U, {0.0, 0.0, 0.0});
  CanonicalTrajectoryBuildLimits limits{};
  limits.maximum_piece_count = piece_count;
  limits.maximum_total_duration_s = 1.0;

  const auto built =
    build_uncertified_global_spline_minimum_jerk_candidate(request, limits);

  ASSERT_EQ(
    built.status,
    GlobalSplineMinimumJerkBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_TRUE(built.candidate.has_value());
  EXPECT_EQ(built.candidate->trajectory().piece_count(), piece_count);
  const auto midpoint = built.candidate->trajectory().sample_at(
    0.5 * built.candidate->trajectory().duration_s());
  ASSERT_TRUE(midpoint.has_value());
  EXPECT_DOUBLE_EQ(midpoint->translation.position[0U], 0.0);
  EXPECT_DOUBLE_EQ(midpoint->translation.velocity[0U], 0.0);
}

}  // namespace
}  // namespace racing_planning
