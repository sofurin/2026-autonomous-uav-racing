#include "racing_planning_ros/rolling_minco_shadow_result_adapter.hpp"

#include <gtest/gtest.h>

#include <racing_interfaces/msg/gate_detection.hpp>
#include <racing_interfaces/msg/gate_detection_array.hpp>
#include <racing_planning/canonical_content_id.hpp>
#include <racing_planning/global_spline_minimum_jerk_candidate.hpp>
#include <racing_planning/rolling_minco_shadow_request.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <type_traits>
#include <utility>
#include <vector>

namespace racing_planning_ros
{
namespace
{

using Detection = racing_interfaces::msg::GateDetection;
using DetectionArray = racing_interfaces::msg::GateDetectionArray;
using ShadowResult = racing_interfaces::msg::RollingMincoShadowResult;

constexpr std::uint64_t kTrackerSourceInstance = 101U;
constexpr std::uint64_t kWorldFrameEpoch = 202U;
constexpr std::uint64_t kMonotonicClockEpoch = 303U;

using ProductionAdapter = decltype(&try_make_rolling_minco_shadow_result);
static_assert(std::is_invocable_v<
  ProductionAdapter, const GateTrackSelectionEvent &,
  const racing_planning::RollingMincoShadowBuildResult &, std::uint64_t>);
static_assert(!std::is_invocable_v<
  ProductionAdapter, const GateTrackSelectionEvent &,
  const racing_planning::RollingMincoShadowBuildResult &, std::uint64_t,
  std::uint32_t>);
static_assert(
  static_cast<std::uint8_t>(
    RollingMincoShadowResultRejectionReason::None) == 0U);
static_assert(
  static_cast<std::uint8_t>(
    RollingMincoShadowResultRejectionReason::InternalFailure) == 11U);

GateObservationAdapterConfig adapter_config()
{
  GateObservationAdapterConfig config;
  config.world_frame_id = "map";
  config.required_evaluated_shape_mask =
    DetectionArray::EVALUATED_RECTANGLE | DetectionArray::EVALUATED_CIRCLE;
  config.maximum_detections_per_batch = 32U;
  config.maximum_image_width_px = 1920U;
  config.maximum_image_height_px = 1080U;
  config.minimum_valid_depth_fraction = 0.25;
  config.quaternion_norm_tolerance = 1e-9;
  config.rectangle = {0.08, 0.04};
  config.circle = {0.06, 0.03};
  return config;
}

DetectionArray detection_batch(const std::size_t detection_count)
{
  DetectionArray batch;
  batch.header.frame_id = "camera_depth_optical_frame";
  batch.header.stamp.sec = 12;
  batch.header.stamp.nanosec = 250000000U;
  batch.source_frame_index = 19U;
  batch.source_image_width = 640U;
  batch.source_image_height = 480U;
  batch.roi.width = 640U;
  batch.roi.height = 480U;
  batch.is_full_frame = true;
  batch.valid_depth_fraction = 0.75F;
  batch.status_flags = DetectionArray::STATUS_OK;
  batch.evaluated_shape_mask =
    DetectionArray::EVALUATED_RECTANGLE | DetectionArray::EVALUATED_CIRCLE;

  for (std::size_t index = 0U; index < detection_count; ++index) {
    Detection detection;
    detection.shape = index % 2U == 0U ?
      Detection::SHAPE_RECTANGLE : Detection::SHAPE_CIRCLE;
    detection.pose.position.x = 1.0 + 2.0 * static_cast<double>(index);
    detection.pose.position.y = 0.0;
    detection.pose.position.z = 1.0;
    detection.pose.orientation.y = -std::sqrt(0.5);
    detection.pose.orientation.w = std::sqrt(0.5);
    if (detection.shape == Detection::SHAPE_RECTANGLE) {
      detection.measured_outer_width_m = 1.4F;
      detection.measured_outer_height_m = 0.9F;
      detection.nominal_opening_width_m = 1.2F;
      detection.nominal_opening_height_m = 0.7F;
    } else {
      detection.measured_ring_radius_m = 0.7F;
      detection.nominal_opening_radius_m = 0.5F;
    }
    detection.plane_rms_m = 0.02F;
    detection.detection_quality = 0.8F;
    detection.geometry_confidence = 0.6F;
    batch.detections.push_back(detection);
  }
  return batch;
}

VerifiedRigidTransformAtBatch transform_at_batch()
{
  VerifiedRigidTransformAtBatch transform;
  transform.source_frame_index = 19U;
  transform.target_from_source.header.frame_id = "map";
  transform.target_from_source.header.stamp.sec = 12;
  transform.target_from_source.header.stamp.nanosec = 250000000U;
  transform.target_from_source.child_frame_id = "camera_depth_optical_frame";
  transform.target_from_source.transform.rotation.w = 1.0;
  transform.translation_uncertainty_m = 0.05;
  transform.rotation_uncertainty_rad = 0.01;
  return transform;
}

std_msgs::msg::Header world_header()
{
  std_msgs::msg::Header header;
  header.frame_id = "map";
  header.stamp.sec = 12;
  header.stamp.nanosec = 250000000U;
  return header;
}

racing_planning::GateTrackManagerProvenance provenance()
{
  return {kTrackerSourceInstance, kWorldFrameEpoch, kMonotonicClockEpoch};
}

racing_planning::SerpentineCourseConfig course_config_for(
  const std::size_t course_gate_count)
{
  racing_planning::SerpentineCourseConfig config;
  config.leg_gate_counts = {course_gate_count};
  config.sweep_lateral_sign = 0;
  config.minimum_gate_spacing_m = 0.75;
  config.maximum_transition_distance_m = 12.0;
  config.target_rebind_radius_m = 0.6;
  return config;
}

racing_planning::CourseFrame course_frame()
{
  racing_planning::CourseFrame frame;
  frame.start_position = {0.0, 0.0};
  frame.start_heading_rad = 0.0;
  frame.expected_tracker_source_instance = kTrackerSourceInstance;
  frame.world_frame_epoch = kWorldFrameEpoch;
  frame.monotonic_clock_epoch = kMonotonicClockEpoch;
  return frame;
}

struct SelectedEventFixture final
{
  std::unique_ptr<GateTrackEventAdmission> admission;
  std::unique_ptr<racing_planning::SerpentineGateSelector> selector;
  std::unique_ptr<GateTrackSelectionEventBuildResult> selected;
};

std::unique_ptr<SelectedEventFixture> selected_event(
  const std::size_t detection_count,
  const std::size_t course_gate_count)
{
  auto fixture = std::make_unique<SelectedEventFixture>();
  auto conversion = try_make_gate_observation_batch(
    detection_batch(detection_count), transform_at_batch(), provenance(),
    adapter_config());
  EXPECT_EQ(
    conversion.rejection_reason(), GateObservationBatchRejectionReason::None);
  EXPECT_TRUE(conversion.accepted());
  racing_planning::GateTrackConfig track_config;
  track_config.association_distance_m = 0.2;
  track_config.confirmations_required = 1U;
  fixture->admission = std::make_unique<GateTrackEventAdmission>(
    provenance(), track_config);
  auto event = try_make_gate_track_event_snapshot(
    "map", world_header(), std::move(conversion), *fixture->admission);
  EXPECT_EQ(
    event.rejection_reason, GateTrackEventSnapshotRejectionReason::None);
  EXPECT_TRUE(event.accepted());
  fixture->selector =
    std::make_unique<racing_planning::SerpentineGateSelector>(
    course_config_for(course_gate_count), course_frame());
  fixture->selected = std::make_unique<GateTrackSelectionEventBuildResult>(
    try_select_gate_track_event(std::move(*event.event), *fixture->selector));
  EXPECT_TRUE(fixture->selected->accepted());
  EXPECT_TRUE(fixture->selected->selected_event.has_value());
  return fixture;
}

racing_planning::RollingMincoShadowPolicy policy()
{
  racing_planning::RollingMincoShadowPolicy result;
  result.nominal_speed_m_s = 5.0;
  result.minimum_piece_duration_s = 0.25;
  result.maximum_piece_duration_s = 3.0;
  result.maximum_total_duration_s = 8.0;
  result.post_terminal_stop_distance_m = 0.5;
  return result;
}

racing_planning::QuinticKnot event_start()
{
  return {{{0.0, 0.0, 1.0}, {}, {}}, {0.0, 0.0, 0.0}};
}

const racing_planning::OrderedFreshGatePrefix & ready_prefix(
  const SelectedEventFixture & fixture)
{
  EXPECT_TRUE(fixture.selected->accepted());
  EXPECT_EQ(
    fixture.selected->selected_event->selection_result().selection().status,
    racing_planning::SerpentineSelectionStatus::TargetReady);
  EXPECT_TRUE(
    fixture.selected->selected_event->selection_result().
    ordered_fresh_gate_prefix().has_value());
  return *fixture.selected->selected_event->selection_result().
    ordered_fresh_gate_prefix();
}

racing_planning::RollingMincoShadowBuildResult build_candidate(
  const SelectedEventFixture & fixture)
{
  return racing_planning::build_uncertified_rolling_minco_shadow_candidate(
    ready_prefix(fixture), event_start(), 0.0, policy());
}

constexpr std::uint32_t all_missing_evidence()
{
  return ShadowResult::MISSING_EVIDENCE_PASSAGE_GEOMETRY |
         ShadowResult::MISSING_EVIDENCE_VERIFIED_CORRIDOR |
         ShadowResult::MISSING_EVIDENCE_CONTINUOUS_RANGE_WITNESS |
         ShadowResult::MISSING_EVIDENCE_ORDERED_PASSAGE_WITNESS |
         ShadowResult::MISSING_EVIDENCE_TERMINAL_STOP_WITNESS |
         ShadowResult::MISSING_EVIDENCE_BRAKING_WITNESS |
         ShadowResult::MISSING_EVIDENCE_TRACKING_TUBE |
         ShadowResult::MISSING_EVIDENCE_CONTROLLER_PROFILE |
         ShadowResult::MISSING_EVIDENCE_FRESHNESS_BINDING |
         ShadowResult::MISSING_EVIDENCE_START_CAPTURE;
}

TEST(RollingMincoShadowResultAdapter, SerializesThreeGateUncertifiedCandidate)
{
  auto selected = selected_event(3U, 3U);
  ASSERT_TRUE(selected->selected->accepted());
  const auto & prefix = ready_prefix(*selected);
  EXPECT_EQ(prefix.gate_count(), 3U);
  EXPECT_EQ(
    prefix.stop_reason(),
    racing_planning::OrderedFreshGatePrefixStopReason::CurrentLegEnd);
  for (std::size_t index = 0U; index < prefix.gate_count(); ++index) {
    EXPECT_NE(prefix.gates()[index].track.id, 0U);
    EXPECT_NE(prefix.gates()[index].track.geometry_revision, 0U);
  }
  const auto built = build_candidate(*selected);
  ASSERT_EQ(
    built.status,
    racing_planning::RollingMincoShadowBuildStatus::UncertifiedCandidateBuilt);

  const auto converted = try_make_rolling_minco_shadow_result(
    *selected->selected->selected_event, built, 1234U);

  ASSERT_TRUE(converted.accepted());
  ASSERT_TRUE(converted.message.has_value());
  EXPECT_TRUE(converted.message->shadow_only);
  EXPECT_TRUE(converted.message->candidate_only);
  EXPECT_EQ(
    converted.message->candidate_state,
    ShadowResult::CANDIDATE_STATE_UNCERTIFIED);
  EXPECT_EQ(
    converted.message->header,
    selected->selected->selected_event->event().header());
  EXPECT_EQ(
    converted.message->exact_event_time_token,
    selected->selected->selected_event->event().exact_event_time_token());
  EXPECT_EQ(converted.message->tracker_source_instance, kTrackerSourceInstance);
  EXPECT_EQ(converted.message->world_frame_epoch, kWorldFrameEpoch);
  EXPECT_EQ(converted.message->monotonic_clock_epoch, kMonotonicClockEpoch);
  EXPECT_EQ(
    converted.message->batch_revision,
    selected->selected->selected_event->event().snapshot().batch_revision());
  EXPECT_EQ(converted.message->source_frame_index, 19U);
  ASSERT_EQ(converted.message->prefix_gate_count, 3U);
  for (std::size_t index = 0U; index < prefix.gate_count(); ++index) {
    EXPECT_EQ(
      converted.message->prefix_leg_indices[index],
      prefix.gates()[index].slot.leg_index);
    EXPECT_EQ(
      converted.message->prefix_slot_indices[index],
      prefix.gates()[index].slot.slot_index);
    EXPECT_EQ(
      converted.message->prefix_course_indices[index],
      prefix.gates()[index].slot.course_index);
    EXPECT_EQ(
      converted.message->prefix_source_track_ids[index],
      prefix.gates()[index].track.id);
    EXPECT_EQ(
      converted.message->prefix_geometry_revisions[index],
      prefix.gates()[index].track.geometry_revision);
  }
  EXPECT_EQ(
    converted.message->prefix_stop_reason,
    ShadowResult::PREFIX_STOP_REASON_CURRENT_LEG_END);
  EXPECT_FALSE(converted.message->has_first_blocked_slot);
  EXPECT_EQ(converted.message->first_blocked_leg_index, 0U);
  EXPECT_EQ(converted.message->first_blocked_slot_index, 0U);
  EXPECT_EQ(converted.message->first_blocked_course_index, 0U);
  EXPECT_EQ(converted.message->possible_candidate_count, 0U);
  EXPECT_EQ(converted.message->compatible_candidate_count, 0U);
  EXPECT_EQ(converted.message->cross_slot_conflict_count, 0U);
  EXPECT_EQ(
    converted.message->builder_status,
    ShadowResult::BUILDER_STATUS_UNCERTIFIED_CANDIDATE_BUILT);
  EXPECT_EQ(
    converted.message->global_minco_profile_id,
    racing_planning::global_spline_minimum_jerk_generator_profile_id());
  EXPECT_EQ(
    converted.message->global_minco_status,
    ShadowResult::GLOBAL_MINCO_STATUS_UNCERTIFIED_CANDIDATE_BUILT);
  ASSERT_TRUE(built.candidate.has_value());
  const auto & request = built.candidate->request();
  EXPECT_EQ(
    std::vector<double>(
      converted.message->piece_durations_s.begin(),
      converted.message->piece_durations_s.end()),
    request.piece_durations_s);
  ASSERT_EQ(converted.message->piece_durations_s.size(), 4U);
  EXPECT_DOUBLE_EQ(
    converted.message->terminal_stop_position_m.x,
    request.terminal.translation.position[0U]);
  EXPECT_DOUBLE_EQ(
    converted.message->terminal_stop_position_m.y,
    request.terminal.translation.position[1U]);
  EXPECT_DOUBLE_EQ(
    converted.message->terminal_stop_position_m.z,
    request.terminal.translation.position[2U]);
  const auto & trajectory =
    built.candidate->uncertified_minco_candidate().trajectory();
  EXPECT_EQ(
    converted.message->trajectory_representation_profile_id,
    trajectory.representation_profile_id());
  const auto expected_content_id =
    racing_planning::compute_global_trajectory_content_id(trajectory);
  ASSERT_TRUE(expected_content_id.has_value());
  EXPECT_EQ(
    converted.message->trajectory_content_id_sha256,
    expected_content_id->hex());
  EXPECT_EQ(converted.message->trajectory_content_id_sha256.size(), 64U);
  EXPECT_EQ(converted.message->solver_elapsed_ns, 1234U);
  EXPECT_EQ(converted.message->missing_evidence_mask, all_missing_evidence());
}

TEST(RollingMincoShadowResultAdapter, SerializesBlockedPrefixDiagnostics)
{
  auto initial = selected_event(3U, 3U);
  ASSERT_EQ(ready_prefix(*initial).gate_count(), 3U);

  auto later_batch = detection_batch(3U);
  later_batch.detections.erase(later_batch.detections.begin() + 1);
  later_batch.header.stamp.sec = 15;
  later_batch.header.stamp.nanosec = 0U;
  later_batch.source_frame_index = 20U;
  auto later_transform = transform_at_batch();
  later_transform.source_frame_index = 20U;
  later_transform.target_from_source.header.stamp = later_batch.header.stamp;
  auto later_world_header = world_header();
  later_world_header.stamp = later_batch.header.stamp;
  auto conversion = try_make_gate_observation_batch(
    later_batch, later_transform, provenance(), adapter_config());
  ASSERT_TRUE(conversion.accepted());
  auto event = try_make_gate_track_event_snapshot(
    "map", later_world_header, std::move(conversion), *initial->admission);
  ASSERT_TRUE(event.accepted());
  auto selected = try_select_gate_track_event(
    std::move(*event.event), *initial->selector);
  ASSERT_TRUE(selected.accepted());
  ASSERT_TRUE(selected.selected_event.has_value());
  const auto & prefix = *selected.selected_event->selection_result().
    ordered_fresh_gate_prefix();
  ASSERT_EQ(prefix.gate_count(), 1U);
  ASSERT_EQ(
    prefix.stop_reason(),
    racing_planning::OrderedFreshGatePrefixStopReason::FutureExactTrackAbsent);
  ASSERT_TRUE(prefix.first_blocked_slot().has_value());
  const auto built =
    racing_planning::build_uncertified_rolling_minco_shadow_candidate(
    prefix, event_start(), 0.0, policy());
  ASSERT_EQ(
    built.status,
    racing_planning::RollingMincoShadowBuildStatus::UncertifiedCandidateBuilt);

  const auto converted = try_make_rolling_minco_shadow_result(
    *selected.selected_event, built, 9U);

  ASSERT_TRUE(converted.accepted());
  ASSERT_TRUE(converted.message.has_value());
  EXPECT_EQ(converted.message->prefix_gate_count, 1U);
  EXPECT_EQ(
    converted.message->prefix_stop_reason,
    ShadowResult::PREFIX_STOP_REASON_FUTURE_EXACT_TRACK_ABSENT);
  EXPECT_TRUE(converted.message->has_first_blocked_slot);
  EXPECT_EQ(
    converted.message->first_blocked_leg_index,
    prefix.first_blocked_slot()->leg_index);
  EXPECT_EQ(
    converted.message->first_blocked_slot_index,
    prefix.first_blocked_slot()->slot_index);
  EXPECT_EQ(
    converted.message->first_blocked_course_index,
    prefix.first_blocked_slot()->course_index);
  EXPECT_EQ(
    converted.message->possible_candidate_count,
    prefix.possible_candidate_count());
  EXPECT_EQ(
    converted.message->compatible_candidate_count,
    prefix.compatible_candidate_count());
  EXPECT_EQ(
    converted.message->cross_slot_conflict_count,
    prefix.cross_slot_conflict_count());
  EXPECT_EQ(converted.message->piece_durations_s.size(), 2U);
}

TEST(RollingMincoShadowResultAdapter, AcceptsEveryReachableBuildBackendPair)
{
  using BackendStatus = racing_planning::GlobalSplineMinimumJerkBuildStatus;
  using BuildStatus = racing_planning::RollingMincoShadowBuildStatus;
  struct Case final
  {
    BuildStatus build_status;
    std::optional<BackendStatus> backend_status;
  };
  const std::array<Case, 14U> cases{{
    {BuildStatus::UncertifiedCandidateBuilt,
      BackendStatus::UncertifiedCandidateBuilt},
    {BuildStatus::InvalidPrefix, std::nullopt},
    {BuildStatus::InvalidEventTimeStart, std::nullopt},
    {BuildStatus::InvalidCourseHeading, std::nullopt},
    {BuildStatus::InvalidPolicy, std::nullopt},
    {BuildStatus::TotalDurationLimitExceeded, std::nullopt},
    {BuildStatus::BackendRequestRejected, std::nullopt},
    {BuildStatus::BackendRequestRejected, BackendStatus::InvalidRequest},
    {BuildStatus::ResourceLimit, std::nullopt},
    {BuildStatus::ResourceLimit, BackendStatus::ResourceLimit},
    {BuildStatus::MincoQualityGateRejected,
      BackendStatus::LegacyQualityGateRejected},
    {BuildStatus::NumericalFinalizationFailure,
      BackendStatus::NumericalFinalizationFailure},
    {BuildStatus::GlobalAssemblyFailed, BackendStatus::GlobalAssemblyFailed},
    {BuildStatus::InternalFailure, std::nullopt},
  }};
  auto selected = selected_event(1U, 1U);
  ASSERT_TRUE(selected->selected->accepted());
  const auto successful = build_candidate(*selected);
  ASSERT_TRUE(successful.candidate.has_value());

  for (const auto & test_case : cases) {
    racing_planning::RollingMincoShadowBuildResult build_result;
    build_result.status = test_case.build_status;
    build_result.backend_status = test_case.backend_status;
    if (test_case.build_status == BuildStatus::UncertifiedCandidateBuilt) {
      build_result.candidate = successful.candidate;
    }

    const auto converted = try_make_rolling_minco_shadow_result(
      *selected->selected->selected_event, build_result, 0U);

    ASSERT_TRUE(converted.accepted())
      << "build=" << static_cast<int>(test_case.build_status);
    ASSERT_TRUE(converted.message.has_value());
    EXPECT_EQ(
      converted.message->builder_status,
      static_cast<std::uint8_t>(test_case.build_status));
    EXPECT_EQ(
      converted.message->global_minco_status,
      test_case.backend_status.has_value() ?
      static_cast<std::uint8_t>(*test_case.backend_status) :
      ShadowResult::GLOBAL_MINCO_STATUS_NOT_ATTEMPTED);
    EXPECT_EQ(
      converted.message->global_minco_profile_id.empty(),
      !test_case.backend_status.has_value());
    EXPECT_EQ(
      converted.message->piece_durations_s.empty(),
      test_case.build_status != BuildStatus::UncertifiedCandidateBuilt);
    EXPECT_EQ(converted.message->missing_evidence_mask, all_missing_evidence());
  }
}

TEST(RollingMincoShadowResultAdapter, RejectsUnknownAndImpossibleBuildShapes)
{
  using BackendStatus = racing_planning::GlobalSplineMinimumJerkBuildStatus;
  using BuildStatus = racing_planning::RollingMincoShadowBuildStatus;
  auto selected = selected_event(1U, 1U);
  const auto successful = build_candidate(*selected);
  ASSERT_TRUE(successful.candidate.has_value());

  auto malformed = successful;
  malformed.status = static_cast<BuildStatus>(0xffU);
  EXPECT_EQ(
    try_make_rolling_minco_shadow_result(
      *selected->selected->selected_event, malformed, 0U).rejection_reason,
    RollingMincoShadowResultRejectionReason::UnknownBuilderStatus);

  malformed = successful;
  malformed.backend_status = static_cast<BackendStatus>(0xffU);
  EXPECT_EQ(
    try_make_rolling_minco_shadow_result(
      *selected->selected->selected_event, malformed, 0U).rejection_reason,
    RollingMincoShadowResultRejectionReason::UnknownBackendStatus);

  malformed = successful;
  malformed.candidate.reset();
  EXPECT_EQ(
    try_make_rolling_minco_shadow_result(
      *selected->selected->selected_event, malformed, 0U).rejection_reason,
    RollingMincoShadowResultRejectionReason::CandidatePresenceInvariantViolation);

  malformed = successful;
  malformed.backend_status.reset();
  EXPECT_EQ(
    try_make_rolling_minco_shadow_result(
      *selected->selected->selected_event, malformed, 0U).rejection_reason,
    RollingMincoShadowResultRejectionReason::BackendStatusInvariantViolation);

  malformed = {};
  malformed.status = BuildStatus::MincoQualityGateRejected;
  malformed.backend_status = BackendStatus::InvalidRequest;
  EXPECT_EQ(
    try_make_rolling_minco_shadow_result(
      *selected->selected->selected_event, malformed, 0U).rejection_reason,
    RollingMincoShadowResultRejectionReason::BackendStatusInvariantViolation);

  malformed = {};
  malformed.status = BuildStatus::InvalidPolicy;
  malformed.backend_status = BackendStatus::ResourceLimit;
  EXPECT_EQ(
    try_make_rolling_minco_shadow_result(
      *selected->selected->selected_event, malformed, 0U).rejection_reason,
    RollingMincoShadowResultRejectionReason::BackendStatusInvariantViolation);
}

TEST(RollingMincoShadowResultAdapter, NonReadyEventAcceptsOnlyBareInvalidPrefix)
{
  using BuildStatus = racing_planning::RollingMincoShadowBuildStatus;
  auto selected = selected_event(0U, 1U);
  ASSERT_TRUE(selected->selected->accepted());
  ASSERT_EQ(
    selected->selected->selected_event->selection_result().selection().status,
    racing_planning::SerpentineSelectionStatus::NeedMoreEvidence);
  racing_planning::RollingMincoShadowBuildResult no_prefix;
  no_prefix.status = BuildStatus::InvalidPrefix;

  const auto converted = try_make_rolling_minco_shadow_result(
    *selected->selected->selected_event, no_prefix, 77U);

  ASSERT_TRUE(converted.accepted());
  ASSERT_TRUE(converted.message.has_value());
  EXPECT_EQ(converted.message->prefix_gate_count, 0U);
  EXPECT_EQ(
    converted.message->prefix_stop_reason,
    ShadowResult::PREFIX_STOP_REASON_NOT_AVAILABLE);
  EXPECT_EQ(
    converted.message->prefix_leg_indices,
    (std::array<std::uint64_t, 3U>{}));
  EXPECT_EQ(
    converted.message->prefix_source_track_ids,
    (std::array<std::uint64_t, 3U>{}));
  EXPECT_EQ(
    converted.message->builder_status,
    ShadowResult::BUILDER_STATUS_INVALID_PREFIX);
  EXPECT_EQ(
    converted.message->global_minco_status,
    ShadowResult::GLOBAL_MINCO_STATUS_NOT_ATTEMPTED);
  EXPECT_TRUE(converted.message->global_minco_profile_id.empty());
  EXPECT_TRUE(converted.message->piece_durations_s.empty());
  EXPECT_DOUBLE_EQ(converted.message->terminal_stop_position_m.x, 0.0);
  EXPECT_TRUE(converted.message->trajectory_content_id_sha256.empty());
  EXPECT_EQ(converted.message->solver_elapsed_ns, 77U);
  EXPECT_EQ(converted.message->missing_evidence_mask, all_missing_evidence());

  no_prefix.status = BuildStatus::InvalidPolicy;
  EXPECT_EQ(
    try_make_rolling_minco_shadow_result(
      *selected->selected->selected_event, no_prefix, 0U).rejection_reason,
    RollingMincoShadowResultRejectionReason::NonReadyBuildInvariantViolation);
}

TEST(RollingMincoShadowResultAdapter, RejectsCandidateFromAnotherSelectedEvent)
{
  auto three_gate_event = selected_event(3U, 3U);
  auto one_gate_event = selected_event(1U, 1U);
  const auto one_gate_candidate = build_candidate(*one_gate_event);
  ASSERT_TRUE(one_gate_candidate.candidate.has_value());

  const auto converted = try_make_rolling_minco_shadow_result(
    *three_gate_event->selected->selected_event, one_gate_candidate, 0U);

  EXPECT_FALSE(converted.accepted());
  EXPECT_FALSE(converted.message.has_value());
  EXPECT_EQ(
    converted.rejection_reason,
    RollingMincoShadowResultRejectionReason::CandidatePrefixMismatch);
}

}  // namespace
}  // namespace racing_planning_ros
