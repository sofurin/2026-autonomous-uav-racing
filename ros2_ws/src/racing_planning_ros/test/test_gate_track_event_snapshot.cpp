#include "racing_planning_ros/gate_track_event_snapshot.hpp"
#include "racing_planning_ros/planner_shadow_selection_adapter.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace racing_planning_ros
{
namespace
{

using Array = racing_interfaces::msg::GateDetectionArray;
using Detection = racing_interfaces::msg::GateDetection;

static_assert(!std::is_default_constructible_v<GateTrackEventSnapshot>);
static_assert(!std::is_copy_constructible_v<GateTrackEventSnapshot>);
static_assert(std::is_nothrow_move_constructible_v<GateTrackEventSnapshot>);
static_assert(!std::is_default_constructible_v<GateTrackSelectionEvent>);
static_assert(!std::is_copy_constructible_v<GateTrackSelectionEvent>);
static_assert(std::is_nothrow_move_constructible_v<GateTrackSelectionEvent>);
static_assert(!std::is_default_constructible_v<GateTrackEventAdmission>);
static_assert(!std::is_copy_constructible_v<GateTrackEventAdmission>);
static_assert(!std::is_move_constructible_v<GateTrackEventAdmission>);
using ProductionShadowAdapter = decltype(&try_make_planner_shadow_selection);
static_assert(!std::is_invocable_v<
  ProductionShadowAdapter, const GateTrackEventSnapshot &,
  const racing_planning::SerpentineSelection &>);
static_assert(std::is_invocable_v<
  ProductionShadowAdapter, const GateTrackSelectionEvent &>);

GateObservationAdapterConfig adapter_config()
{
  GateObservationAdapterConfig config;
  config.world_frame_id = "map";
  config.required_evaluated_shape_mask =
    Array::EVALUATED_RECTANGLE | Array::EVALUATED_CIRCLE;
  config.maximum_detections_per_batch = 32U;
  config.maximum_image_width_px = 1920U;
  config.maximum_image_height_px = 1080U;
  config.minimum_valid_depth_fraction = 0.25;
  config.quaternion_norm_tolerance = 1e-9;
  config.rectangle = {0.08, 0.04};
  config.circle = {0.06, 0.03};
  return config;
}

Array detection_batch(const std::int32_t sec = 12, const std::uint32_t nsec = 250000000U)
{
  Array batch;
  batch.header.frame_id = "camera_depth_optical_frame";
  batch.header.stamp.sec = sec;
  batch.header.stamp.nanosec = nsec;
  batch.source_frame_index = 19U;
  batch.source_image_width = 640U;
  batch.source_image_height = 480U;
  batch.roi.width = 640U;
  batch.roi.height = 480U;
  batch.is_full_frame = true;
  batch.valid_depth_fraction = 0.75F;
  batch.status_flags = Array::STATUS_OK;
  batch.evaluated_shape_mask =
    Array::EVALUATED_RECTANGLE | Array::EVALUATED_CIRCLE;

  Detection detection;
  detection.shape = Detection::SHAPE_RECTANGLE;
  detection.pose.position.x = 1.0;
  detection.pose.position.y = 2.0;
  detection.pose.position.z = 3.0;
  detection.pose.orientation.x = 1.0;
  detection.pose.orientation.w = 0.0;
  detection.measured_outer_width_m = 1.4F;
  detection.measured_outer_height_m = 0.9F;
  detection.nominal_opening_width_m = 1.2F;
  detection.nominal_opening_height_m = 0.7F;
  detection.plane_rms_m = 0.02F;
  detection.detection_quality = 0.8F;
  detection.geometry_confidence = 0.6F;
  batch.detections.push_back(detection);
  return batch;
}

VerifiedRigidTransformAtBatch transform_at(
  const std::int32_t sec = 12, const std::uint32_t nsec = 250000000U)
{
  VerifiedRigidTransformAtBatch transform;
  transform.source_frame_index = 19U;
  transform.target_from_source.header.frame_id = "map";
  transform.target_from_source.header.stamp.sec = sec;
  transform.target_from_source.header.stamp.nanosec = nsec;
  transform.target_from_source.child_frame_id = "camera_depth_optical_frame";
  transform.target_from_source.transform.rotation.z = std::sqrt(0.5);
  transform.target_from_source.transform.rotation.w = std::sqrt(0.5);
  transform.target_from_source.transform.translation.x = 10.0;
  transform.target_from_source.transform.translation.y = -1.0;
  transform.target_from_source.transform.translation.z = 0.5;
  transform.translation_uncertainty_m = 0.05;
  transform.rotation_uncertainty_rad = 0.01;
  return transform;
}

std_msgs::msg::Header world_header(
  const std::int32_t sec = 12, const std::uint32_t nsec = 250000000U)
{
  std_msgs::msg::Header header;
  header.frame_id = "map";
  header.stamp.sec = sec;
  header.stamp.nanosec = nsec;
  return header;
}

racing_planning::GateTrackManagerProvenance provenance()
{
  return {101U, 202U, 303U};
}

racing_planning::SerpentineGateSelector one_gate_selector()
{
  racing_planning::SerpentineCourseConfig config;
  config.leg_gate_counts = {1U};
  config.sweep_lateral_sign = 0;
  config.maximum_transition_distance_m = 12.0;
  config.target_rebind_radius_m = 0.6;
  racing_planning::CourseFrame frame;
  frame.start_position = {0.0, 0.0};
  frame.start_heading_rad = 0.0;
  frame.expected_tracker_source_instance = 101U;
  frame.world_frame_epoch = 202U;
  frame.monotonic_clock_epoch = 303U;
  return racing_planning::SerpentineGateSelector{config, frame};
}

TEST(GateTrackEventSnapshot, RunsConversionUpdateSelectionAndShadowEndToEnd)
{
  auto conversion = try_make_gate_observation_batch(
    detection_batch(), transform_at(), provenance(), adapter_config());
  ASSERT_TRUE(conversion.accepted());
  racing_planning::GateTrackConfig track_config;
  track_config.confirmations_required = 1U;
  GateTrackEventAdmission admission{provenance(), track_config};

  auto event = try_make_gate_track_event_snapshot(
    "map", world_header(), std::move(conversion), admission);

  ASSERT_TRUE(event.accepted());
  ASSERT_TRUE(event.event.has_value());
  EXPECT_EQ(event.event->source_frame_index(), 19U);
  EXPECT_FALSE(conversion.accepted());
  EXPECT_TRUE(conversion.apertures().empty());
  auto selector = one_gate_selector();
  auto selected = try_select_gate_track_event(
    std::move(*event.event), selector);
  ASSERT_TRUE(selected.accepted());
  ASSERT_TRUE(selected.selected_event.has_value());
  const auto & selection =
    selected.selected_event->selection_result().selection();
  ASSERT_EQ(
    selection.status, racing_planning::SerpentineSelectionStatus::TargetReady);
  const auto shadow = try_make_planner_shadow_selection(
    *selected.selected_event);
  ASSERT_TRUE(shadow.accepted());
  ASSERT_TRUE(shadow.message.has_value());
  EXPECT_EQ(shadow.message->header.frame_id, "map");
  EXPECT_EQ(shadow.message->tracker_source_instance, 101U);
  EXPECT_TRUE(shadow.message->has_active_target);
}

TEST(GateTrackEventSnapshot, ConfirmsOffAxisGateWithoutRelaxingUncertaintyOrStability)
{
  // Same production error/stability limits as the NUC profile. The diagonal
  // stationary gate is confirmable; a more distant or moving one is not.
  for (int scenario = 0; scenario < 3; ++scenario) {
    racing_planning::GateTrackConfig config;
    config.confirmations_required = 3U;
    config.association_distance_m = .75;
    config.maximum_stable_center_deviation_m = .4;
    config.maximum_stable_normal_angle_rad = .2;
    config.maximum_identity_center_deviation_m = .75;
    config.maximum_identity_normal_angle_rad = .35;
    GateTrackEventAdmission admission{provenance(), config};
    for (uint32_t i = 0; i < 3; ++i) {
      auto batch = detection_batch(20, i*100000000U);
      auto transform = transform_at(20, i*100000000U);
      batch.source_frame_index = transform.source_frame_index = 19U+i;
      transform.translation_uncertainty_m = .02;
      transform.rotation_uncertainty_rad = .035;
      auto & p = batch.detections.front().pose.position;
      p.x = scenario == 1 ? 1.8 : .8;
      p.y = scenario == 1 ? 1.8 : .8;
      p.z = scenario == 1 ? 3. : 1.5;
      if (scenario == 2 && i == 1) p.x += .2;
      auto converted = try_make_gate_observation_batch(
        batch, transform, provenance(), adapter_config());
      ASSERT_TRUE(converted.accepted());
      auto event = try_make_gate_track_event_snapshot(
        "map", world_header(20, i*100000000U), std::move(converted), admission);
      ASSERT_TRUE(event.accepted());
      ASSERT_EQ(event.event->snapshot().tracks().size(), 1U);
      const auto & track = event.event->snapshot().tracks().front();
      EXPECT_EQ(track.confirmed, scenario == 0 && i == 2) << scenario << ":" << i;
      EXPECT_GT(track.center_error_radius_m, .18);
    }
  }
}

TEST(GateTrackEventSnapshot, MovedFromSelectedResultIsNotAccepted)
{
  auto conversion = try_make_gate_observation_batch(
    detection_batch(), transform_at(), provenance(), adapter_config());
  ASSERT_TRUE(conversion.accepted());
  racing_planning::GateTrackConfig track_config;
  track_config.confirmations_required = 1U;
  GateTrackEventAdmission admission{provenance(), track_config};
  auto event = try_make_gate_track_event_snapshot(
    "map", world_header(), std::move(conversion), admission);
  ASSERT_TRUE(event.accepted());
  auto selector = one_gate_selector();
  auto source = try_select_gate_track_event(
    std::move(*event.event), selector);
  ASSERT_TRUE(source.accepted());

  auto destination = std::move(source);

  EXPECT_TRUE(destination.accepted());
  EXPECT_FALSE(source.accepted());
}

TEST(GateTrackEventSnapshot, RejectsOneNanosecondHeaderMismatchAtEpochScale)
{
  constexpr std::int32_t kEpochSec = 1700000000;
  auto conversion = try_make_gate_observation_batch(
    detection_batch(kEpochSec, 0U), transform_at(kEpochSec, 0U),
    provenance(), adapter_config());
  ASSERT_TRUE(conversion.accepted());
  racing_planning::GateTrackConfig track_config;
  track_config.confirmations_required = 1U;
  GateTrackEventAdmission admission{provenance(), track_config};

  const auto event = try_make_gate_track_event_snapshot(
    "map", world_header(kEpochSec, 1U), std::move(conversion), admission);

  EXPECT_FALSE(event.accepted());
  EXPECT_FALSE(event.event.has_value());
  EXPECT_EQ(
    event.rejection_reason,
    GateTrackEventSnapshotRejectionReason::EventTokenMismatch);
}

TEST(GateTrackEventSnapshot, RejectsInvalidConversionAndUnassignedHeader)
{
  auto zero_batch = detection_batch(0, 0U);
  auto rejected_conversion = try_make_gate_observation_batch(
    zero_batch, transform_at(0, 0U), provenance(), adapter_config());
  ASSERT_FALSE(rejected_conversion.accepted());
  GateTrackEventAdmission admission{provenance()};

  const auto rejected_event = try_make_gate_track_event_snapshot(
    "map", world_header(0, 0U), std::move(rejected_conversion), admission);
  EXPECT_FALSE(rejected_event.accepted());
  EXPECT_EQ(
    rejected_event.rejection_reason,
    GateTrackEventSnapshotRejectionReason::InvalidConversion);

  auto valid_conversion = try_make_gate_observation_batch(
    detection_batch(), transform_at(), provenance(), adapter_config());
  ASSERT_TRUE(valid_conversion.accepted());
  const auto zero_header_event = try_make_gate_track_event_snapshot(
    "map", world_header(0, 0U), std::move(valid_conversion), admission);
  EXPECT_FALSE(zero_header_event.accepted());
  EXPECT_EQ(
    zero_header_event.rejection_reason,
    GateTrackEventSnapshotRejectionReason::InvalidHeader);
}

TEST(GateTrackEventSnapshot, RejectsRelabelingConvertedWorldCoordinates)
{
  auto config = adapter_config();
  config.world_frame_id = "map_a";
  auto transform = transform_at();
  transform.target_from_source.header.frame_id = "map_a";
  auto conversion = try_make_gate_observation_batch(
    detection_batch(), transform, provenance(), config);
  ASSERT_TRUE(conversion.accepted());
  racing_planning::GateTrackConfig track_config;
  track_config.confirmations_required = 1U;
  GateTrackEventAdmission admission{provenance(), track_config};
  auto relabeled_header = world_header();
  relabeled_header.frame_id = "map_b";

  const auto event = try_make_gate_track_event_snapshot(
    "map_b", relabeled_header, std::move(conversion), admission);

  EXPECT_FALSE(event.accepted());
  EXPECT_FALSE(event.event.has_value());
  EXPECT_EQ(
    event.rejection_reason,
    GateTrackEventSnapshotRejectionReason::WorldFrameMismatch);
}

TEST(GateTrackEventSnapshot, MovedFromBuildResultIsNotAccepted)
{
  auto conversion = try_make_gate_observation_batch(
    detection_batch(), transform_at(), provenance(), adapter_config());
  ASSERT_TRUE(conversion.accepted());
  racing_planning::GateTrackConfig track_config;
  track_config.confirmations_required = 1U;
  GateTrackEventAdmission admission{provenance(), track_config};
  auto source = try_make_gate_track_event_snapshot(
    "map", world_header(), std::move(conversion), admission);
  ASSERT_TRUE(source.accepted());

  auto destination = std::move(source);

  EXPECT_TRUE(destination.accepted());
  EXPECT_FALSE(source.accepted());
}

TEST(GateTrackEventSnapshot, ReplayedDetectorFrameCannotManufactureConfirmation)
{
  racing_planning::GateTrackConfig track_config;
  track_config.confirmations_required = 3U;
  GateTrackEventAdmission admission{provenance(), track_config};

  auto first_conversion = try_make_gate_observation_batch(
    detection_batch(), transform_at(), provenance(), adapter_config());
  ASSERT_TRUE(first_conversion.accepted());
  const auto first = try_make_gate_track_event_snapshot(
    "map", world_header(), std::move(first_conversion), admission);
  ASSERT_TRUE(first.accepted());
  ASSERT_EQ(first.event->snapshot().tracks().size(), 1U);
  EXPECT_EQ(first.event->snapshot().tracks().front().full_observation_count, 1U);
  EXPECT_FALSE(first.event->snapshot().tracks().front().confirmed);

  auto replay_conversion = try_make_gate_observation_batch(
    detection_batch(), transform_at(), provenance(), adapter_config());
  ASSERT_TRUE(replay_conversion.accepted());
  const auto replay = try_make_gate_track_event_snapshot(
    "map", world_header(), std::move(replay_conversion), admission);
  EXPECT_FALSE(replay.accepted());
  EXPECT_EQ(
    replay.rejection_reason,
    GateTrackEventSnapshotRejectionReason::SourceEventReplay);
  EXPECT_EQ(admission.last_successful_update_diagnostics().batch_revision, 1U);

  auto second_batch = detection_batch(12, 350000000U);
  second_batch.source_frame_index = 20U;
  auto second_transform = transform_at(12, 350000000U);
  second_transform.source_frame_index = 20U;
  auto second_conversion = try_make_gate_observation_batch(
    second_batch, second_transform, provenance(), adapter_config());
  ASSERT_TRUE(second_conversion.accepted());
  const auto second = try_make_gate_track_event_snapshot(
    "map", world_header(12, 350000000U), std::move(second_conversion),
    admission);
  ASSERT_TRUE(second.accepted());
  ASSERT_EQ(second.event->snapshot().tracks().size(), 1U);
  EXPECT_EQ(second.event->snapshot().tracks().front().full_observation_count, 2U);
  EXPECT_FALSE(second.event->snapshot().tracks().front().confirmed);
}

TEST(GateTrackEventSnapshot, SourceSequenceRollbackCompromisesAdmission)
{
  racing_planning::GateTrackConfig track_config;
  track_config.confirmations_required = 1U;
  GateTrackEventAdmission admission{provenance(), track_config};
  auto first_conversion = try_make_gate_observation_batch(
    detection_batch(), transform_at(), provenance(), adapter_config());
  ASSERT_TRUE(first_conversion.accepted());
  const auto first = try_make_gate_track_event_snapshot(
    "map", world_header(), std::move(first_conversion), admission);
  ASSERT_TRUE(first.accepted());

  auto rollback_batch = detection_batch(12, 350000000U);
  rollback_batch.source_frame_index = 18U;
  auto rollback_transform = transform_at(12, 350000000U);
  rollback_transform.source_frame_index = 18U;
  auto rollback_conversion = try_make_gate_observation_batch(
    rollback_batch, rollback_transform, provenance(), adapter_config());
  ASSERT_TRUE(rollback_conversion.accepted());
  const auto rollback = try_make_gate_track_event_snapshot(
    "map", world_header(12, 350000000U), std::move(rollback_conversion),
    admission);
  EXPECT_FALSE(rollback.accepted());
  EXPECT_EQ(
    rollback.rejection_reason,
    GateTrackEventSnapshotRejectionReason::SourceEventRollback);

  auto later_batch = detection_batch(12, 450000000U);
  later_batch.source_frame_index = 20U;
  auto later_transform = transform_at(12, 450000000U);
  later_transform.source_frame_index = 20U;
  auto later_conversion = try_make_gate_observation_batch(
    later_batch, later_transform, provenance(), adapter_config());
  ASSERT_TRUE(later_conversion.accepted());
  const auto later = try_make_gate_track_event_snapshot(
    "map", world_header(12, 450000000U), std::move(later_conversion),
    admission);
  EXPECT_FALSE(later.accepted());
  EXPECT_EQ(
    later.rejection_reason,
    GateTrackEventSnapshotRejectionReason::AdmissionCompromised);
  EXPECT_EQ(admission.last_successful_update_diagnostics().batch_revision, 1U);
}

TEST(GateTrackEventSnapshot, LowerFrameAtSameTimestampCompromisesAdmission)
{
  racing_planning::GateTrackConfig track_config;
  track_config.confirmations_required = 1U;
  GateTrackEventAdmission admission{provenance(), track_config};
  auto first_conversion = try_make_gate_observation_batch(
    detection_batch(), transform_at(), provenance(), adapter_config());
  ASSERT_TRUE(first_conversion.accepted());
  const auto first = try_make_gate_track_event_snapshot(
    "map", world_header(), std::move(first_conversion), admission);
  ASSERT_TRUE(first.accepted());

  auto conflicting_batch = detection_batch();
  conflicting_batch.source_frame_index = 18U;
  auto conflicting_transform = transform_at();
  conflicting_transform.source_frame_index = 18U;
  auto conflicting_conversion = try_make_gate_observation_batch(
    conflicting_batch, conflicting_transform, provenance(), adapter_config());
  ASSERT_TRUE(conflicting_conversion.accepted());
  const auto conflict = try_make_gate_track_event_snapshot(
    "map", world_header(), std::move(conflicting_conversion), admission);
  EXPECT_FALSE(conflict.accepted());
  EXPECT_EQ(
    conflict.rejection_reason,
    GateTrackEventSnapshotRejectionReason::SourceEventRollback);

  auto later_batch = detection_batch(12, 350000000U);
  later_batch.source_frame_index = 20U;
  auto later_transform = transform_at(12, 350000000U);
  later_transform.source_frame_index = 20U;
  auto later_conversion = try_make_gate_observation_batch(
    later_batch, later_transform, provenance(), adapter_config());
  ASSERT_TRUE(later_conversion.accepted());
  const auto later = try_make_gate_track_event_snapshot(
    "map", world_header(12, 350000000U), std::move(later_conversion),
    admission);
  EXPECT_FALSE(later.accepted());
  EXPECT_EQ(
    later.rejection_reason,
    GateTrackEventSnapshotRejectionReason::AdmissionCompromised);
  EXPECT_EQ(admission.last_successful_update_diagnostics().batch_revision, 1U);
}

TEST(GateTrackEventSnapshot, SameFrameAtEarlierTimestampCompromisesAdmission)
{
  racing_planning::GateTrackConfig track_config;
  track_config.confirmations_required = 1U;
  GateTrackEventAdmission admission{provenance(), track_config};
  auto first_conversion = try_make_gate_observation_batch(
    detection_batch(), transform_at(), provenance(), adapter_config());
  ASSERT_TRUE(first_conversion.accepted());
  const auto first = try_make_gate_track_event_snapshot(
    "map", world_header(), std::move(first_conversion), admission);
  ASSERT_TRUE(first.accepted());

  auto conflicting_batch = detection_batch(12, 150000000U);
  auto conflicting_transform = transform_at(12, 150000000U);
  auto conflicting_conversion = try_make_gate_observation_batch(
    conflicting_batch, conflicting_transform, provenance(), adapter_config());
  ASSERT_TRUE(conflicting_conversion.accepted());
  const auto conflict = try_make_gate_track_event_snapshot(
    "map", world_header(12, 150000000U), std::move(conflicting_conversion),
    admission);
  EXPECT_FALSE(conflict.accepted());
  EXPECT_EQ(
    conflict.rejection_reason,
    GateTrackEventSnapshotRejectionReason::SourceEventRollback);

  auto later_batch = detection_batch(12, 350000000U);
  later_batch.source_frame_index = 20U;
  auto later_transform = transform_at(12, 350000000U);
  later_transform.source_frame_index = 20U;
  auto later_conversion = try_make_gate_observation_batch(
    later_batch, later_transform, provenance(), adapter_config());
  ASSERT_TRUE(later_conversion.accepted());
  const auto later = try_make_gate_track_event_snapshot(
    "map", world_header(12, 350000000U), std::move(later_conversion),
    admission);
  EXPECT_FALSE(later.accepted());
  EXPECT_EQ(
    later.rejection_reason,
    GateTrackEventSnapshotRejectionReason::AdmissionCompromised);
  EXPECT_EQ(admission.last_successful_update_diagnostics().batch_revision, 1U);
}

}  // namespace
}  // namespace racing_planning_ros
