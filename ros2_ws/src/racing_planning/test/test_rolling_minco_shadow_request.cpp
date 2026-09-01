#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>
#include <vector>

#include "racing_planning/rolling_minco_shadow_request.hpp"

namespace racing_planning
{
namespace
{

constexpr std::uint64_t kTrackerSourceInstance = 4201U;
constexpr std::uint64_t kWorldFrameEpoch = 17U;
constexpr std::uint64_t kMonotonicClockEpoch = 23U;

static_assert(!std::is_default_constructible_v<OrderedFreshGatePrefix>);
static_assert(!std::is_default_constructible_v<UncertifiedRollingMincoShadowCandidate>);
static_assert(!std::is_aggregate_v<UncertifiedRollingMincoShadowCandidate>);
static_assert(
  static_cast<std::uint8_t>(RollingMincoShadowBuildStatus::UncertifiedCandidateBuilt) == 0U);
static_assert(
  static_cast<std::uint8_t>(RollingMincoShadowBuildStatus::InvalidPrefix) == 1U);
static_assert(
  static_cast<std::uint8_t>(RollingMincoShadowBuildStatus::InvalidEventTimeStart) == 2U);
static_assert(
  static_cast<std::uint8_t>(RollingMincoShadowBuildStatus::InvalidCourseHeading) == 3U);
static_assert(
  static_cast<std::uint8_t>(RollingMincoShadowBuildStatus::InvalidPolicy) == 4U);
static_assert(
  static_cast<std::uint8_t>(RollingMincoShadowBuildStatus::TotalDurationLimitExceeded) == 5U);
static_assert(
  static_cast<std::uint8_t>(RollingMincoShadowBuildStatus::BackendRequestRejected) == 6U);
static_assert(
  static_cast<std::uint8_t>(RollingMincoShadowBuildStatus::ResourceLimit) == 7U);
static_assert(
  static_cast<std::uint8_t>(RollingMincoShadowBuildStatus::MincoQualityGateRejected) == 8U);
static_assert(
  static_cast<std::uint8_t>(RollingMincoShadowBuildStatus::NumericalFinalizationFailure) == 9U);
static_assert(
  static_cast<std::uint8_t>(RollingMincoShadowBuildStatus::GlobalAssemblyFailed) == 10U);
static_assert(
  static_cast<std::uint8_t>(RollingMincoShadowBuildStatus::InternalFailure) == 11U);

QuinticKnot make_start(
  const std::array<double, 3> & position = {0.0, 0.0, 1.0},
  const double yaw_rad = 0.0)
{
  return {{position, {}, {}}, {yaw_rad, 0.0, 0.0}};
}

RollingMincoShadowPolicy test_policy()
{
  RollingMincoShadowPolicy policy{};
  policy.nominal_speed_m_s = 1.0;
  policy.minimum_piece_duration_s = 0.25;
  policy.maximum_piece_duration_s = 2.0;
  policy.maximum_total_duration_s = 10.0;
  policy.post_terminal_stop_distance_m = 0.5;
  return policy;
}

OrderedFreshGatePrefix make_prefix(
  const std::size_t gate_count, const double gate_height_m = 1.0)
{
  GateTrackConfig tracker_config{};
  tracker_config.confirmations_required = 1U;
  tracker_config.maximum_observations_per_batch = 8U;
  tracker_config.maximum_live_tracks = 8U;
  GateTrackManager tracker(
    {kTrackerSourceInstance, kWorldFrameEpoch, kMonotonicClockEpoch},
    tracker_config);

  GateObservationBatch batch{};
  batch.target_tracker_source_instance = kTrackerSourceInstance;
  batch.world_frame_epoch = kWorldFrameEpoch;
  batch.monotonic_clock_epoch = kMonotonicClockEpoch;
  batch.snapshot_time_s = 10.0;
  for (std::size_t index = 0U; index < gate_count; ++index) {
    GateObservation observation{};
    observation.shape = index % 2U == 0U ? GateShape::Rectangle : GateShape::Circle;
    observation.center = {
      1.0 + static_cast<double>(index), 0.0, gate_height_m};
    observation.normal = {1.0, 0.0, 0.0};
    observation.quality = 0.9;
    observation.stamp_s = batch.snapshot_time_s;
    observation.center_uncertainty_m = 0.01;
    observation.normal_angle_uncertainty_rad = 0.01;
    batch.observations.push_back(observation);
  }
  const auto snapshot = tracker.update(batch);

  SerpentineCourseConfig course{};
  course.leg_gate_counts = {gate_count};
  course.sweep_lateral_sign = 0;
  course.minimum_track_quality = 0.5;
  course.maximum_track_age_s = 1.0;
  course.maximum_row_lateral_residual_m = 0.25;
  course.minimum_gate_spacing_m = 0.75;
  course.maximum_gate_spacing_m = 2.0;
  course.maximum_initial_lateral_offset_m = 0.5;
  course.minimum_inter_leg_lateral_offset_m = 1.0;
  course.maximum_inter_leg_lateral_offset_m = 2.0;
  course.maximum_transition_distance_m = 4.0;

  CourseFrame frame{};
  frame.start_position = {0.0, 0.0};
  frame.start_heading_rad = 0.0;
  frame.expected_tracker_source_instance = kTrackerSourceInstance;
  frame.world_frame_epoch = kWorldFrameEpoch;
  frame.monotonic_clock_epoch = kMonotonicClockEpoch;

  SerpentineGateSelector selector(course, frame);
  auto selected = selector.select_with_ordered_fresh_prefix(snapshot);
  EXPECT_EQ(selected.selection().status, SerpentineSelectionStatus::TargetReady);
  EXPECT_TRUE(selected.ordered_fresh_gate_prefix().has_value());
  return *selected.ordered_fresh_gate_prefix();
}

TEST(RollingMincoShadowRequest, BuildsOneThroughThreeGatePrefixesAsKPlusOnePieces)
{
  for (std::size_t gate_count = 1U; gate_count <= 3U; ++gate_count) {
    const auto prefix = make_prefix(gate_count);
    const auto built = build_uncertified_rolling_minco_shadow_candidate(
      prefix, make_start(), 0.0, test_policy());

    ASSERT_EQ(
      built.status, RollingMincoShadowBuildStatus::UncertifiedCandidateBuilt);
    ASSERT_TRUE(built.backend_status.has_value());
    EXPECT_EQ(
      *built.backend_status,
      GlobalSplineMinimumJerkBuildStatus::UncertifiedCandidateBuilt);
    ASSERT_TRUE(built.candidate.has_value());
    const auto & candidate = *built.candidate;
    const auto & request = candidate.request();
    EXPECT_EQ(request.interior_positions_m.size(), gate_count);
    EXPECT_EQ(request.interior_yaw_states.size(), gate_count);
    ASSERT_EQ(request.piece_durations_s.size(), gate_count + 1U);
    EXPECT_EQ(
      candidate.uncertified_minco_candidate().trajectory().piece_count(),
      gate_count + 1U);
    const auto & trajectory =
      candidate.uncertified_minco_candidate().trajectory();

    for (std::size_t index = 0U; index < gate_count; ++index) {
      EXPECT_EQ(request.interior_positions_m[index], prefix.gates()[index].track.center);
      EXPECT_DOUBLE_EQ(request.piece_durations_s[index], 1.0);
      EXPECT_DOUBLE_EQ(request.interior_yaw_states[index].unwrapped_yaw_rad, 0.0);
      EXPECT_DOUBLE_EQ(request.interior_yaw_states[index].yaw_rate_rad_s, 0.0);
      EXPECT_DOUBLE_EQ(request.interior_yaw_states[index].yaw_acceleration_rad_s2, 0.0);

      const auto at_gate = trajectory.sample_at(
        trajectory.break_time_s(index + 1U));
      ASSERT_TRUE(at_gate.has_value());
      for (std::size_t axis = 0U; axis < 3U; ++axis) {
        EXPECT_NEAR(
          at_gate->translation.position[axis],
          prefix.gates()[index].track.center[axis], 2.0e-10);
      }
      EXPECT_NEAR(at_gate->yaw.unwrapped_yaw_rad, 0.0, 2.0e-10);
    }
    EXPECT_DOUBLE_EQ(request.piece_durations_s.back(), 0.5);
    EXPECT_EQ(
      request.terminal.translation.position,
      (std::array<double, 3>{static_cast<double>(gate_count) + 0.5, 0.0, 1.0}));
    EXPECT_EQ(request.terminal.translation.velocity, (std::array<double, 3>{}));
    EXPECT_EQ(request.terminal.translation.acceleration, (std::array<double, 3>{}));
    EXPECT_DOUBLE_EQ(request.terminal.yaw.yaw_rate_rad_s, 0.0);
    EXPECT_DOUBLE_EQ(request.terminal.yaw.yaw_acceleration_rad_s2, 0.0);

    const auto realized_terminal = trajectory.realized_terminal_knot();
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
      EXPECT_NEAR(
        realized_terminal.translation.position[axis],
        request.terminal.translation.position[axis], 2.0e-10);
      EXPECT_NEAR(realized_terminal.translation.velocity[axis], 0.0, 2.0e-9);
      EXPECT_NEAR(
        realized_terminal.translation.acceleration[axis], 0.0, 2.0e-8);
    }
    EXPECT_NEAR(
      realized_terminal.yaw.unwrapped_yaw_rad,
      request.terminal.yaw.unwrapped_yaw_rad, 2.0e-10);
    EXPECT_NEAR(realized_terminal.yaw.yaw_rate_rad_s, 0.0, 2.0e-9);
    EXPECT_NEAR(
      realized_terminal.yaw.yaw_acceleration_rad_s2, 0.0, 2.0e-8);
  }
}

TEST(RollingMincoShadowRequest, RetainsTheSealedPrefixProvenanceAndGateBindings)
{
  const auto prefix = make_prefix(3U);
  const auto built = build_uncertified_rolling_minco_shadow_candidate(
    prefix, make_start(), 0.0, test_policy());

  ASSERT_TRUE(built.candidate.has_value());
  const auto & retained = built.candidate->source_prefix();
  EXPECT_EQ(retained.tracker_source_instance(), prefix.tracker_source_instance());
  EXPECT_EQ(retained.world_frame_epoch(), prefix.world_frame_epoch());
  EXPECT_EQ(retained.monotonic_clock_epoch(), prefix.monotonic_clock_epoch());
  EXPECT_EQ(retained.batch_revision(), prefix.batch_revision());
  EXPECT_DOUBLE_EQ(retained.snapshot_time_s(), prefix.snapshot_time_s());
  EXPECT_EQ(retained.completed_gate_count(), prefix.completed_gate_count());
  ASSERT_EQ(retained.gate_count(), prefix.gate_count());
  for (std::size_t index = 0U; index < retained.gate_count(); ++index) {
    EXPECT_EQ(retained.gates()[index].slot, prefix.gates()[index].slot);
    EXPECT_EQ(retained.gates()[index].track.id, prefix.gates()[index].track.id);
    EXPECT_EQ(
      retained.gates()[index].track.geometry_revision,
      prefix.gates()[index].track.geometry_revision);
  }
}

TEST(RollingMincoShadowRequest, ClampsEveryDistanceDerivedPieceDuration)
{
  auto policy = test_policy();
  policy.minimum_piece_duration_s = 0.5;
  policy.maximum_piece_duration_s = 1.5;
  policy.post_terminal_stop_distance_m = 3.0;
  const auto built = build_uncertified_rolling_minco_shadow_candidate(
    make_prefix(1U), make_start({0.9, 0.0, 1.0}), 0.0, policy);

  ASSERT_EQ(
    built.status, RollingMincoShadowBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_TRUE(built.candidate.has_value());
  const auto & durations = built.candidate->request().piece_durations_s;
  ASSERT_EQ(durations.size(), 2U);
  EXPECT_DOUBLE_EQ(durations[0U], 0.5);
  EXPECT_DOUBLE_EQ(durations[1U], 1.5);
}

TEST(RollingMincoShadowRequest, UsesThreeDimensionalDistanceForTiming)
{
  auto policy = test_policy();
  policy.nominal_speed_m_s = 2.0;
  const auto built = build_uncertified_rolling_minco_shadow_candidate(
    make_prefix(1U, 1.75), make_start(), 0.0, policy);

  ASSERT_EQ(
    built.status, RollingMincoShadowBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_TRUE(built.candidate.has_value());
  const auto & durations = built.candidate->request().piece_durations_s;
  ASSERT_EQ(durations.size(), 2U);
  // sqrt(1.0^2 + 0.75^2) / 2.0 = 0.625 seconds.
  EXPECT_DOUBLE_EQ(durations[0U], 0.625);
  EXPECT_DOUBLE_EQ(durations[1U], 0.25);
}

TEST(RollingMincoShadowRequest, LiftsCourseHeadingNearestToEventTimeYaw)
{
  const double pi = std::acos(-1.0);
  const auto built = build_uncertified_rolling_minco_shadow_candidate(
    make_prefix(2U), make_start({0.0, 0.0, 1.0}, 3.10), -3.10,
    test_policy());

  ASSERT_TRUE(built.candidate.has_value());
  const double expected_unwrapped_heading = -3.10 + 2.0 * pi;
  for (const auto & yaw : built.candidate->request().interior_yaw_states) {
    EXPECT_NEAR(yaw.unwrapped_yaw_rad, expected_unwrapped_heading, 1.0e-15);
    EXPECT_DOUBLE_EQ(yaw.yaw_rate_rad_s, 0.0);
    EXPECT_DOUBLE_EQ(yaw.yaw_acceleration_rad_s2, 0.0);
  }
  EXPECT_NEAR(
    built.candidate->request().terminal.yaw.unwrapped_yaw_rad,
    expected_unwrapped_heading, 1.0e-15);
  const auto & last_gate = built.candidate->source_prefix().gates()[1U].track.center;
  const auto & terminal = built.candidate->request().terminal.translation.position;
  EXPECT_NEAR(
    terminal[0U], last_gate[0U] + 0.5 * std::cos(expected_unwrapped_heading),
    1.0e-15);
  EXPECT_NEAR(
    terminal[1U], last_gate[1U] + 0.5 * std::sin(expected_unwrapped_heading),
    1.0e-15);
  EXPECT_DOUBLE_EQ(terminal[2U], last_gate[2U]);
}

TEST(RollingMincoShadowRequest, ReportsTotalDurationLimitBeforeCallingMinco)
{
  auto policy = test_policy();
  policy.maximum_total_duration_s = 3.49;

  const auto built = build_uncertified_rolling_minco_shadow_candidate(
    make_prefix(3U), make_start(), 0.0, policy);

  EXPECT_EQ(
    built.status, RollingMincoShadowBuildStatus::TotalDurationLimitExceeded);
  EXPECT_FALSE(built.backend_status.has_value());
  EXPECT_FALSE(built.candidate.has_value());
}

TEST(RollingMincoShadowRequest, RejectsInvalidStartHeadingAndPolicy)
{
  const auto prefix = make_prefix(1U);
  auto start = make_start();
  start.translation.position[0U] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(
    build_uncertified_rolling_minco_shadow_candidate(
      prefix, start, 0.0, test_policy()).status,
    RollingMincoShadowBuildStatus::InvalidEventTimeStart);

  EXPECT_EQ(
    build_uncertified_rolling_minco_shadow_candidate(
      prefix, make_start(), std::numeric_limits<double>::infinity(),
      test_policy()).status,
    RollingMincoShadowBuildStatus::InvalidCourseHeading);

  auto invalid_policy = test_policy();
  invalid_policy.nominal_speed_m_s = 0.0;
  EXPECT_EQ(
    build_uncertified_rolling_minco_shadow_candidate(
      prefix, make_start(), 0.0, invalid_policy).status,
    RollingMincoShadowBuildStatus::InvalidPolicy);
  invalid_policy = test_policy();
  invalid_policy.minimum_piece_duration_s =
    std::nextafter(kMinimumQuinticDurationS, 0.0);
  EXPECT_EQ(
    build_uncertified_rolling_minco_shadow_candidate(
      prefix, make_start(), 0.0, invalid_policy).status,
    RollingMincoShadowBuildStatus::InvalidPolicy);
  invalid_policy = test_policy();
  invalid_policy.maximum_piece_duration_s =
    invalid_policy.minimum_piece_duration_s / 2.0;
  EXPECT_EQ(
    build_uncertified_rolling_minco_shadow_candidate(
      prefix, make_start(), 0.0, invalid_policy).status,
    RollingMincoShadowBuildStatus::InvalidPolicy);
  invalid_policy = test_policy();
  invalid_policy.maximum_total_duration_s = 0.0;
  EXPECT_EQ(
    build_uncertified_rolling_minco_shadow_candidate(
      prefix, make_start(), 0.0, invalid_policy).status,
    RollingMincoShadowBuildStatus::InvalidPolicy);
  invalid_policy = test_policy();
  invalid_policy.post_terminal_stop_distance_m = 0.0;
  EXPECT_EQ(
    build_uncertified_rolling_minco_shadow_candidate(
      prefix, make_start(), 0.0, invalid_policy).status,
    RollingMincoShadowBuildStatus::InvalidPolicy);
  invalid_policy = test_policy();
  invalid_policy.nominal_speed_m_s =
    std::numeric_limits<double>::denorm_min();
  EXPECT_EQ(
    build_uncertified_rolling_minco_shadow_candidate(
      prefix, make_start(), 0.0, invalid_policy).status,
    RollingMincoShadowBuildStatus::InvalidPolicy);

  const std::array<double RollingMincoShadowPolicy::*, 5U> scalar_fields{{
    &RollingMincoShadowPolicy::nominal_speed_m_s,
    &RollingMincoShadowPolicy::minimum_piece_duration_s,
    &RollingMincoShadowPolicy::maximum_piece_duration_s,
    &RollingMincoShadowPolicy::maximum_total_duration_s,
    &RollingMincoShadowPolicy::post_terminal_stop_distance_m}};
  for (const auto field : scalar_fields) {
    invalid_policy = test_policy();
    invalid_policy.*field = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(
      build_uncertified_rolling_minco_shadow_candidate(
        prefix, make_start(), 0.0, invalid_policy).status,
      RollingMincoShadowBuildStatus::InvalidPolicy);
  }
}

TEST(RollingMincoShadowRequest, PreservesTheMincoDurationRatioQualityGate)
{
  auto policy = test_policy();
  policy.minimum_piece_duration_s = 1.0e-4;
  policy.post_terminal_stop_distance_m = 0.01;
  const auto built = build_uncertified_rolling_minco_shadow_candidate(
    make_prefix(1U), make_start(), 0.0, policy);

  EXPECT_EQ(
    built.status, RollingMincoShadowBuildStatus::MincoQualityGateRejected);
  ASSERT_TRUE(built.backend_status.has_value());
  EXPECT_EQ(
    *built.backend_status,
    GlobalSplineMinimumJerkBuildStatus::LegacyQualityGateRejected);
  EXPECT_FALSE(built.candidate.has_value());
}

}  // namespace
}  // namespace racing_planning
