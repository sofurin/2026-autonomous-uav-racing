#include "racing_planning_ros/rolling_minco_shadow_event_builder.hpp"

#include <gtest/gtest.h>

#include <racing_interfaces/msg/gate_detection.hpp>
#include <racing_interfaces/msg/gate_detection_array.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace racing_planning_ros
{
namespace
{

using Detection = racing_interfaces::msg::GateDetection;
using DetectionArray = racing_interfaces::msg::GateDetectionArray;

constexpr std::uint64_t kTrackerSourceInstance = 4101U;
constexpr std::uint64_t kWorldFrameEpoch = 4102U;
constexpr std::uint64_t kMonotonicClockEpoch = 4103U;

static_assert(
  static_cast<std::uint8_t>(
    RollingMincoShadowEventBuildRejectionReason::None) == 0U);
static_assert(
  static_cast<std::uint8_t>(
    RollingMincoShadowEventBuildRejectionReason::InternalFailure) == 6U);

builtin_interfaces::msg::Time stamp(const std::int32_t sec)
{
  builtin_interfaces::msg::Time result;
  result.sec = sec;
  result.nanosec = 250000000U;
  return result;
}

OpenVinsEventStateParserConfig parser_config()
{
  OpenVinsEventStateParserConfig config;
  config.imu_from_camera_depth_optical.rotation.w = 1.0;
  config.calibration_id = "sha256:test-depth-extrinsic";
  config.camera_to_imu_offset_s = 0.0;
  config.maximum_bracket_gap_s = 0.2;
  config.transform_translation_uncertainty_m = 0.03;
  config.transform_rotation_uncertainty_rad = 0.02;
  config.maximum_buffered_odometry_samples = 8U;
  return config;
}

nav_msgs::msg::Odometry odometry(const builtin_interfaces::msg::Time & time)
{
  nav_msgs::msg::Odometry result;
  result.header.frame_id = "global";
  result.header.stamp = time;
  result.child_frame_id = "imu";
  result.pose.pose.position.z = 1.0;
  result.pose.pose.orientation.w = 1.0;
  return result;
}

DetectionArray detection_batch(
  const builtin_interfaces::msg::Time & time,
  const std::uint32_t source_frame_index,
  const std::size_t detection_count)
{
  DetectionArray batch;
  batch.header.frame_id = "camera_depth_optical_frame";
  batch.header.stamp = time;
  batch.source_frame_index = source_frame_index;
  batch.source_image_width = 640U;
  batch.source_image_height = 480U;
  batch.roi.width = 640U;
  batch.roi.height = 480U;
  batch.is_full_frame = true;
  batch.valid_depth_fraction = 0.8F;
  batch.status_flags = DetectionArray::STATUS_OK;
  batch.evaluated_shape_mask =
    DetectionArray::EVALUATED_RECTANGLE | DetectionArray::EVALUATED_CIRCLE;
  for (std::size_t index = 0U; index < detection_count; ++index) {
    Detection detection;
    detection.shape = Detection::SHAPE_RECTANGLE;
    detection.pose.position.x = 1.0 + 1.5 * static_cast<double>(index);
    detection.pose.position.z = 0.0;
    detection.pose.orientation.y = -std::sqrt(0.5);
    detection.pose.orientation.w = std::sqrt(0.5);
    detection.measured_outer_width_m = 1.4F;
    detection.measured_outer_height_m = 0.9F;
    detection.nominal_opening_width_m = 1.2F;
    detection.nominal_opening_height_m = 0.7F;
    detection.plane_rms_m = 0.02F;
    detection.detection_quality = 0.9F;
    detection.geometry_confidence = 0.8F;
    batch.detections.push_back(detection);
  }
  return batch;
}

GateObservationAdapterConfig adapter_config()
{
  GateObservationAdapterConfig config;
  config.world_frame_id = "global";
  config.required_evaluated_shape_mask =
    DetectionArray::EVALUATED_RECTANGLE | DetectionArray::EVALUATED_CIRCLE;
  config.maximum_detections_per_batch = 16U;
  config.maximum_image_width_px = 1920U;
  config.maximum_image_height_px = 1080U;
  config.minimum_valid_depth_fraction = 0.25;
  config.quaternion_norm_tolerance = 1.0e-9;
  config.rectangle = {0.08, 0.04};
  config.circle = {0.06, 0.03};
  return config;
}

racing_planning::GateTrackManagerProvenance provenance()
{
  return {
    kTrackerSourceInstance, kWorldFrameEpoch, kMonotonicClockEpoch};
}

racing_planning::SerpentineGateSelector selector_for(
  const std::size_t required_gate_count)
{
  racing_planning::SerpentineCourseConfig config;
  config.leg_gate_counts = {required_gate_count};
  config.sweep_lateral_sign = 0;
  config.maximum_transition_distance_m = 8.0;
  config.target_rebind_radius_m = 0.6;
  racing_planning::CourseFrame frame;
  frame.start_position = {0.0, 0.0};
  frame.start_heading_rad = 0.0;
  frame.expected_tracker_source_instance = kTrackerSourceInstance;
  frame.world_frame_epoch = kWorldFrameEpoch;
  frame.monotonic_clock_epoch = kMonotonicClockEpoch;
  return racing_planning::SerpentineGateSelector{config, frame};
}

struct EventFixture final
{
  OpenVinsEventStateBuildResult state;
  GateTrackSelectionEventBuildResult selected;
};

EventFixture make_event(
  const std::int32_t seconds,
  const std::uint32_t source_frame_index,
  const std::size_t detection_count,
  const std::size_t required_gate_count)
{
  const auto event_stamp = stamp(seconds);
  OpenVinsEventStateParser parser{parser_config()};
  EXPECT_EQ(
    parser.ingest_openvins_odometry(odometry(event_stamp)),
    OpenVinsOdometryIngestStatus::Accepted);
  auto state = parser.try_make_event_state(
    detection_batch(event_stamp, source_frame_index, 0U).header,
    source_frame_index);
  EXPECT_TRUE(state.accepted());

  auto conversion = try_make_gate_observation_batch(
    detection_batch(event_stamp, source_frame_index, detection_count),
    state.event_state->global_from_camera(), provenance(), adapter_config());
  EXPECT_TRUE(conversion.accepted());
  EXPECT_EQ(conversion.batch()->observations.size(), detection_count);
  racing_planning::GateTrackConfig track_config;
  track_config.confirmations_required = 1U;
  GateTrackEventAdmission admission{provenance(), track_config};
  auto event = try_make_gate_track_event_snapshot(
    "global", state.event_state->world_header(), std::move(conversion),
    admission);
  EXPECT_TRUE(event.accepted());
  auto selector = selector_for(required_gate_count);
  auto selected = try_select_gate_track_event(
    std::move(*event.event), selector);
  EXPECT_TRUE(selected.accepted());
  return {std::move(state), std::move(selected)};
}

racing_planning::RollingMincoShadowPolicy policy()
{
  racing_planning::RollingMincoShadowPolicy result;
  result.nominal_speed_m_s = 2.0;
  result.minimum_piece_duration_s = 0.25;
  result.maximum_piece_duration_s = 3.0;
  result.maximum_total_duration_s = 8.0;
  result.post_terminal_stop_distance_m = 0.5;
  return result;
}

TEST(RollingMincoShadowEventBuilder, BuildsReadyPrefixFromMatchingEvent)
{
  auto fixture = make_event(12, 7U, 3U, 3U);
  ASSERT_TRUE(fixture.state.accepted());
  ASSERT_TRUE(fixture.selected.accepted());
  ASSERT_EQ(fixture.selected.selected_event->event().snapshot().tracks().size(), 3U)
    << "eligible=" << fixture.selected.selected_event->selection_result()
    .selection().diagnostics.eligible_candidate_count;
  ASSERT_EQ(
    fixture.selected.selected_event->selection_result().selection().status,
    racing_planning::SerpentineSelectionStatus::TargetReady)
    << "selection reason=" << static_cast<int>(
    fixture.selected.selected_event->selection_result().selection().reason);

  const auto built = try_build_uncertified_rolling_minco_shadow_event(
    *fixture.selected.selected_event, *fixture.state.event_state, 0.0,
    policy());

  ASSERT_TRUE(built.accepted());
  ASSERT_TRUE(built.build_result.has_value());
  EXPECT_EQ(
    built.build_result->status,
    racing_planning::RollingMincoShadowBuildStatus::
    UncertifiedCandidateBuilt);
  ASSERT_TRUE(built.build_result->candidate.has_value());
  EXPECT_EQ(
    built.build_result->candidate->source_prefix().gate_count(), 3U);
}

TEST(RollingMincoShadowEventBuilder, NonReadySelectionDoesNotCallBackend)
{
  auto fixture = make_event(12, 7U, 0U, 1U);
  ASSERT_TRUE(fixture.state.accepted());
  ASSERT_TRUE(fixture.selected.accepted());
  ASSERT_NE(
    fixture.selected.selected_event->selection_result().selection().status,
    racing_planning::SerpentineSelectionStatus::TargetReady);

  const auto built = try_build_uncertified_rolling_minco_shadow_event(
    *fixture.selected.selected_event, *fixture.state.event_state, 0.0,
    policy());

  ASSERT_TRUE(built.accepted());
  ASSERT_TRUE(built.build_result.has_value());
  EXPECT_EQ(
    built.build_result->status,
    racing_planning::RollingMincoShadowBuildStatus::InvalidPrefix);
  EXPECT_FALSE(built.build_result->backend_status.has_value());
  EXPECT_FALSE(built.build_result->candidate.has_value());
  EXPECT_EQ(built.solver_elapsed_ns, 0U);
}

TEST(RollingMincoShadowEventBuilder, RejectsDifferentEventHeader)
{
  auto selected_fixture = make_event(12, 7U, 1U, 1U);
  auto state_fixture = make_event(13, 7U, 1U, 1U);

  const auto built = try_build_uncertified_rolling_minco_shadow_event(
    *selected_fixture.selected.selected_event,
    *state_fixture.state.event_state, 0.0, policy());

  EXPECT_FALSE(built.accepted());
  EXPECT_EQ(
    built.rejection_reason,
    RollingMincoShadowEventBuildRejectionReason::HeaderMismatch);
  EXPECT_FALSE(built.build_result.has_value());
}

TEST(RollingMincoShadowEventBuilder, RejectsDifferentSourceFrameIndex)
{
  auto selected_fixture = make_event(12, 7U, 1U, 1U);
  auto state_fixture = make_event(12, 8U, 1U, 1U);

  const auto built = try_build_uncertified_rolling_minco_shadow_event(
    *selected_fixture.selected.selected_event,
    *state_fixture.state.event_state, 0.0, policy());

  EXPECT_FALSE(built.accepted());
  EXPECT_EQ(
    built.rejection_reason,
    RollingMincoShadowEventBuildRejectionReason::SourceFrameIndexMismatch);
  EXPECT_FALSE(built.build_result.has_value());
}

TEST(RollingMincoShadowEventBuilder, RejectsMovedFromState)
{
  auto fixture = make_event(12, 7U, 1U, 1U);
  auto retained = std::move(*fixture.state.event_state);
  ASSERT_TRUE(retained.valid());
  ASSERT_FALSE(fixture.state.event_state->valid());

  const auto built = try_build_uncertified_rolling_minco_shadow_event(
    *fixture.selected.selected_event, *fixture.state.event_state, 0.0,
    policy());

  EXPECT_FALSE(built.accepted());
  EXPECT_EQ(
    built.rejection_reason,
    RollingMincoShadowEventBuildRejectionReason::InvalidOpenVinsEventState);
}

TEST(RollingMincoShadowEventBuilder, PreBackendPolicyFailureHasZeroSolverTime)
{
  auto fixture = make_event(12, 7U, 1U, 1U);
  auto invalid_policy = policy();
  invalid_policy.nominal_speed_m_s = 0.0;

  const auto built = try_build_uncertified_rolling_minco_shadow_event(
    *fixture.selected.selected_event, *fixture.state.event_state, 0.0,
    invalid_policy);

  ASSERT_TRUE(built.accepted());
  ASSERT_TRUE(built.build_result.has_value());
  EXPECT_EQ(
    built.build_result->status,
    racing_planning::RollingMincoShadowBuildStatus::InvalidPolicy);
  EXPECT_FALSE(built.build_result->backend_status.has_value());
  EXPECT_FALSE(built.build_result->candidate.has_value());
  EXPECT_EQ(built.solver_elapsed_ns, 0U);
}

TEST(RollingMincoShadowEventBuilder, RejectsMovedFromSelectedEvent)
{
  auto fixture = make_event(12, 7U, 1U, 1U);
  auto retained = std::move(*fixture.selected.selected_event);
  ASSERT_TRUE(retained.valid());
  ASSERT_FALSE(fixture.selected.selected_event->valid());

  const auto built = try_build_uncertified_rolling_minco_shadow_event(
    *fixture.selected.selected_event, *fixture.state.event_state, 0.0,
    policy());

  EXPECT_FALSE(built.accepted());
  EXPECT_EQ(
    built.rejection_reason,
    RollingMincoShadowEventBuildRejectionReason::InvalidSelectedEvent);
}

}  // namespace
}  // namespace racing_planning_ros
