#include "racing_planning_ros/planner_shadow_selection_adapter.hpp"
#include "racing_planning_ros/ros_event_time_token.hpp"
#include "planner_shadow_selection_adapter_test_seam.hpp"

#include <gtest/gtest.h>

#include <racing_planning/gate_track_manager.hpp>
#include <racing_planning/serpentine_gate_selector.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <utility>
#include <vector>

namespace racing_planning_ros
{
namespace
{

using racing_planning::GateObservationBatch;
using racing_planning::GateTrackManager;
using racing_planning::GateTrackManagerProvenance;
using racing_planning::SerpentineSelection;
using racing_planning::SerpentineSelectionReason;
using racing_planning::SerpentineSelectionStatus;
using ShadowMessage = racing_interfaces::msg::PlannerShadowSelection;

std_msgs::msg::Header world_header()
{
  std_msgs::msg::Header header;
  header.frame_id = "global";
  header.stamp.sec = 12;
  header.stamp.nanosec = 250000000U;
  return header;
}

GateObservationBatch empty_batch()
{
  GateObservationBatch batch;
  batch.target_tracker_source_instance = 101U;
  batch.world_frame_epoch = 202U;
  batch.monotonic_clock_epoch = 303U;
  batch.snapshot_time_s = 12.25;
  return batch;
}

GateObservationBatch one_gate_batch()
{
  auto batch = empty_batch();
  racing_planning::GateObservation observation;
  observation.shape = racing_planning::GateShape::Rectangle;
  observation.center = {1.0, 0.0, -1.0};
  observation.normal = {-1.0, 0.0, 0.0};
  observation.quality = 0.9;
  observation.stamp_s = batch.snapshot_time_s;
  observation.center_uncertainty_m = 0.02;
  observation.normal_angle_uncertainty_rad = 0.01;
  batch.observations.push_back(observation);
  return batch;
}

racing_planning::GateTrackSnapshot snapshot_with_one_track()
{
  racing_planning::GateTrackConfig config;
  config.confirmations_required = 1U;
  GateTrackManager manager{GateTrackManagerProvenance{101U, 202U, 303U}, config};
  return manager.update(one_gate_batch());
}

SerpentineSelection ready_selection(
  const racing_planning::GateTrackSnapshot & snapshot)
{
  SerpentineSelection selection;
  selection.status = SerpentineSelectionStatus::TargetReady;
  selection.reason = SerpentineSelectionReason::TargetResolved;
  racing_planning::SerpentineTarget target;
  target.slot = {1U, 2U, 5U};
  target.track = snapshot.tracks().front();
  target.rebound = true;
  selection.active_target = target;
  return selection;
}

PlannerShadowSelectionConversionResult try_make_planner_shadow_selection(
  const std_msgs::msg::Header & header,
  const racing_planning::GateTrackSnapshot & snapshot,
  const SerpentineSelection & selection)
{
  return racing_planning_ros::detail::try_make_planner_shadow_selection(
    "global", header, ros_event_time_token(header.stamp), snapshot, selection);
}

TEST(PlannerShadowSelectionAdapter, MapsReadyTargetAndSnapshotProvenance)
{
  const auto snapshot = snapshot_with_one_track();
  ASSERT_EQ(snapshot.tracks().size(), 1U);
  auto selection = ready_selection(snapshot);
  selection.diagnostics = {6U, 3U, 6U, 20U, 1U, 2U, 1U, 4U};

  const auto result = try_make_planner_shadow_selection(
    world_header(), snapshot, selection);

  ASSERT_TRUE(result.accepted());
  ASSERT_TRUE(result.message.has_value());
  const auto & message = *result.message;
  EXPECT_TRUE(message.shadow_only);
  EXPECT_EQ(message.header.frame_id, "global");
  EXPECT_EQ(message.header.stamp.sec, 12);
  EXPECT_EQ(message.header.stamp.nanosec, 250000000U);
  EXPECT_EQ(message.tracker_source_instance, 101U);
  EXPECT_EQ(message.world_frame_epoch, 202U);
  EXPECT_EQ(message.monotonic_clock_epoch, 303U);
  EXPECT_EQ(message.batch_revision, 1U);
  EXPECT_EQ(message.status, ShadowMessage::STATUS_TARGET_READY);
  EXPECT_EQ(message.reason, ShadowMessage::REASON_TARGET_RESOLVED);
  EXPECT_EQ(message.eligible_candidate_count, 6U);
  EXPECT_EQ(message.required_candidate_count, 3U);
  EXPECT_EQ(message.projected_candidate_count, 6U);
  EXPECT_EQ(message.evaluated_hypothesis_count, 20U);
  EXPECT_EQ(message.robust_hypothesis_count, 1U);
  EXPECT_EQ(message.rebind_possible_candidate_count, 2U);
  EXPECT_EQ(message.rebind_compatible_candidate_count, 1U);
  EXPECT_EQ(message.conflict_candidate_count, 4U);
  EXPECT_TRUE(message.has_active_target);
  EXPECT_EQ(message.active_leg_index, 1U);
  EXPECT_EQ(message.active_slot_index, 2U);
  EXPECT_EQ(message.active_course_index, 5U);
  EXPECT_EQ(message.active_source_track_id, snapshot.tracks().front().id);
  EXPECT_TRUE(message.active_target_rebound);
}

TEST(PlannerShadowSelectionAdapter, NonReadySelectionZerosActiveFields)
{
  GateTrackManager manager{GateTrackManagerProvenance{101U, 202U, 303U}};
  const auto snapshot = manager.update(empty_batch());
  SerpentineSelection selection;
  selection.status = SerpentineSelectionStatus::NeedMoreEvidence;
  selection.reason = SerpentineSelectionReason::CandidateTracksInsufficient;
  const auto result = try_make_planner_shadow_selection(
    world_header(), snapshot, selection);

  ASSERT_TRUE(result.accepted());
  ASSERT_TRUE(result.message.has_value());
  const auto & message = *result.message;
  EXPECT_EQ(message.status, ShadowMessage::STATUS_NEED_MORE_EVIDENCE);
  EXPECT_EQ(message.reason, ShadowMessage::REASON_CANDIDATE_TRACKS_INSUFFICIENT);
  EXPECT_FALSE(message.has_active_target);
  EXPECT_EQ(message.active_leg_index, 0U);
  EXPECT_EQ(message.active_slot_index, 0U);
  EXPECT_EQ(message.active_course_index, 0U);
  EXPECT_EQ(message.active_source_track_id, 0U);
  EXPECT_FALSE(message.active_target_rebound);
}

TEST(PlannerShadowSelectionAdapter, InconsistentReadyResultFailsClosed)
{
  GateTrackManager manager{GateTrackManagerProvenance{101U, 202U, 303U}};
  const auto snapshot = manager.update(empty_batch());
  SerpentineSelection selection;
  selection.status = SerpentineSelectionStatus::TargetReady;
  selection.reason = SerpentineSelectionReason::TargetResolved;

  const auto result = try_make_planner_shadow_selection(
    world_header(), snapshot, selection);

  EXPECT_FALSE(result.accepted());
  EXPECT_FALSE(result.message.has_value());
  EXPECT_EQ(
    result.rejection_reason,
    PlannerShadowSelectionRejectionReason::ActiveTargetInvariantViolation);
}

TEST(PlannerShadowSelectionAdapter, AcceptsOnlySelectorReachableStatusReasonPairs)
{
  constexpr std::array<SerpentineSelectionStatus, 7U> statuses{
    SerpentineSelectionStatus::TargetReady,
    SerpentineSelectionStatus::NeedMoreEvidence,
    SerpentineSelectionStatus::Ambiguous,
    SerpentineSelectionStatus::ReacquirePending,
    SerpentineSelectionStatus::CourseComplete,
    SerpentineSelectionStatus::ResetRequired,
    SerpentineSelectionStatus::InvalidInput,
  };
  constexpr std::array<SerpentineSelectionReason, 25U> reasons{
    SerpentineSelectionReason::None,
    SerpentineSelectionReason::TargetResolved,
    SerpentineSelectionReason::CandidateTracksInsufficient,
    SerpentineSelectionReason::ProjectionNumericInvalid,
    SerpentineSelectionReason::NoRobustHypothesis,
    SerpentineSelectionReason::MultipleRobustHypotheses,
    SerpentineSelectionReason::HypothesisBudgetExhausted,
    SerpentineSelectionReason::UnselectedTrackConflict,
    SerpentineSelectionReason::RebindNoCandidate,
    SerpentineSelectionReason::RebindMultipleCandidates,
    SerpentineSelectionReason::RebindFutureSlotConflict,
    SerpentineSelectionReason::TargetLeaseExpired,
    SerpentineSelectionReason::CourseCompleted,
    SerpentineSelectionReason::InvalidSnapshot,
    SerpentineSelectionReason::SnapshotProvenanceMismatch,
    SerpentineSelectionReason::SnapshotRollback,
    SerpentineSelectionReason::ResetLatched,
    SerpentineSelectionReason::NumericEnvironmentUnsupported,
    SerpentineSelectionReason::DuplicateEligibleTrackId,
    SerpentineSelectionReason::CandidateLimitExceeded,
    SerpentineSelectionReason::RebindAliasBudgetExhausted,
    SerpentineSelectionReason::InternalFailure,
    SerpentineSelectionReason::SnapshotTimeInvalid,
    SerpentineSelectionReason::InternalPlanUnavailable,
    SerpentineSelectionReason::RebindUncertainCandidate,
  };
  const std::vector<std::pair<SerpentineSelectionStatus, SerpentineSelectionReason>>
  valid_pairs{
    {SerpentineSelectionStatus::TargetReady, SerpentineSelectionReason::TargetResolved},
    {SerpentineSelectionStatus::NeedMoreEvidence,
      SerpentineSelectionReason::CandidateTracksInsufficient},
    {SerpentineSelectionStatus::NeedMoreEvidence,
      SerpentineSelectionReason::ProjectionNumericInvalid},
    {SerpentineSelectionStatus::NeedMoreEvidence,
      SerpentineSelectionReason::NoRobustHypothesis},
    {SerpentineSelectionStatus::NeedMoreEvidence,
      SerpentineSelectionReason::InternalPlanUnavailable},
    {SerpentineSelectionStatus::Ambiguous,
      SerpentineSelectionReason::HypothesisBudgetExhausted},
    {SerpentineSelectionStatus::Ambiguous,
      SerpentineSelectionReason::MultipleRobustHypotheses},
    {SerpentineSelectionStatus::Ambiguous,
      SerpentineSelectionReason::UnselectedTrackConflict},
    {SerpentineSelectionStatus::Ambiguous,
      SerpentineSelectionReason::RebindFutureSlotConflict},
    {SerpentineSelectionStatus::Ambiguous,
      SerpentineSelectionReason::RebindMultipleCandidates},
    {SerpentineSelectionStatus::Ambiguous,
      SerpentineSelectionReason::DuplicateEligibleTrackId},
    {SerpentineSelectionStatus::Ambiguous,
      SerpentineSelectionReason::CandidateLimitExceeded},
    {SerpentineSelectionStatus::ReacquirePending,
      SerpentineSelectionReason::RebindNoCandidate},
    {SerpentineSelectionStatus::ReacquirePending,
      SerpentineSelectionReason::RebindUncertainCandidate},
    {SerpentineSelectionStatus::ReacquirePending,
      SerpentineSelectionReason::TargetLeaseExpired},
    {SerpentineSelectionStatus::CourseComplete,
      SerpentineSelectionReason::CourseCompleted},
    {SerpentineSelectionStatus::ResetRequired, SerpentineSelectionReason::ResetLatched},
    {SerpentineSelectionStatus::ResetRequired,
      SerpentineSelectionReason::NumericEnvironmentUnsupported},
    {SerpentineSelectionStatus::ResetRequired,
      SerpentineSelectionReason::SnapshotProvenanceMismatch},
    {SerpentineSelectionStatus::ResetRequired,
      SerpentineSelectionReason::SnapshotRollback},
    {SerpentineSelectionStatus::ResetRequired, SerpentineSelectionReason::InternalFailure},
    {SerpentineSelectionStatus::ResetRequired,
      SerpentineSelectionReason::RebindAliasBudgetExhausted},
    {SerpentineSelectionStatus::InvalidInput, SerpentineSelectionReason::InvalidSnapshot},
    {SerpentineSelectionStatus::InvalidInput,
      SerpentineSelectionReason::ProjectionNumericInvalid},
  };
  const auto snapshot = snapshot_with_one_track();
  GateTrackManager invalid_manager{GateTrackManagerProvenance{101U, 202U, 303U}};
  auto invalid_snapshot = invalid_manager.update(empty_batch());
  auto invalid_snapshot_owner = std::move(invalid_snapshot);
  ASSERT_TRUE(invalid_snapshot_owner.valid());
  ASSERT_FALSE(invalid_snapshot.valid());
  ASSERT_EQ(valid_pairs.size(), 24U);

  for (const auto status : statuses) {
    for (const auto reason : reasons) {
      SerpentineSelection selection;
      selection.status = status;
      selection.reason = reason;
      if (status == SerpentineSelectionStatus::TargetReady &&
        reason == SerpentineSelectionReason::TargetResolved)
      {
        selection = ready_selection(snapshot);
      }
      const bool expected_valid = std::find(
        valid_pairs.begin(), valid_pairs.end(), std::make_pair(status, reason)) !=
        valid_pairs.end();

      const bool invalid_snapshot_pair =
        status == SerpentineSelectionStatus::InvalidInput &&
        reason == SerpentineSelectionReason::InvalidSnapshot;
      const auto & selected_snapshot = invalid_snapshot_pair ?
        invalid_snapshot : snapshot;
      const auto result = try_make_planner_shadow_selection(
        world_header(), selected_snapshot, selection);

      EXPECT_EQ(result.accepted(), expected_valid)
        << "status=" << static_cast<int>(status)
        << " reason=" << static_cast<int>(reason);
      if (!expected_valid) {
        EXPECT_EQ(
          result.rejection_reason,
          status == SerpentineSelectionStatus::InvalidInput &&
          reason == SerpentineSelectionReason::SnapshotTimeInvalid ?
          PlannerShadowSelectionRejectionReason::SnapshotSelectionInvariantViolation :
          PlannerShadowSelectionRejectionReason::InvalidStatusReasonPair);
      }
    }
  }
}

TEST(PlannerShadowSelectionAdapter, RejectsUnknownStatusAndReason)
{
  const auto snapshot = snapshot_with_one_track();
  SerpentineSelection selection;
  selection.status = static_cast<SerpentineSelectionStatus>(0xffU);
  selection.reason = SerpentineSelectionReason::CandidateTracksInsufficient;
  auto result = try_make_planner_shadow_selection(
    world_header(), snapshot, selection);
  EXPECT_EQ(
    result.rejection_reason,
    PlannerShadowSelectionRejectionReason::UnknownStatus);
  EXPECT_FALSE(result.message.has_value());

  selection.status = SerpentineSelectionStatus::NeedMoreEvidence;
  selection.reason = static_cast<SerpentineSelectionReason>(0xffU);
  result = try_make_planner_shadow_selection(world_header(), snapshot, selection);
  EXPECT_EQ(
    result.rejection_reason,
    PlannerShadowSelectionRejectionReason::UnknownReason);
  EXPECT_FALSE(result.message.has_value());
}

TEST(PlannerShadowSelectionAdapter, RejectsEveryActiveTargetInvariantViolation)
{
  const auto snapshot = snapshot_with_one_track();
  auto target = ready_selection(snapshot).active_target;
  ASSERT_TRUE(target.has_value());

  SerpentineSelection non_ready;
  non_ready.status = SerpentineSelectionStatus::NeedMoreEvidence;
  non_ready.reason = SerpentineSelectionReason::CandidateTracksInsufficient;
  non_ready.active_target = target;
  auto result = try_make_planner_shadow_selection(
    world_header(), snapshot, non_ready);
  EXPECT_EQ(
    result.rejection_reason,
    PlannerShadowSelectionRejectionReason::ActiveTargetInvariantViolation);

  auto zero_id = ready_selection(snapshot);
  zero_id.active_target->track.id = 0U;
  result = try_make_planner_shadow_selection(world_header(), snapshot, zero_id);
  EXPECT_EQ(
    result.rejection_reason,
    PlannerShadowSelectionRejectionReason::ActiveTargetInvariantViolation);

  auto missing_id = ready_selection(snapshot);
  missing_id.active_target->track.id = snapshot.tracks().front().id + 100U;
  result = try_make_planner_shadow_selection(world_header(), snapshot, missing_id);
  EXPECT_EQ(
    result.rejection_reason,
    PlannerShadowSelectionRejectionReason::ActiveTargetNotInSnapshot);
}

TEST(PlannerShadowSelectionAdapter, RejectsInvalidWorldHeaders)
{
  const auto snapshot = snapshot_with_one_track();
  SerpentineSelection selection;
  selection.status = SerpentineSelectionStatus::NeedMoreEvidence;
  selection.reason = SerpentineSelectionReason::CandidateTracksInsufficient;
  std::array<std_msgs::msg::Header, 3U> invalid_headers{
    world_header(), world_header(), world_header()};
  invalid_headers[0].frame_id.clear();
  invalid_headers[1].stamp.sec = -1;
  invalid_headers[2].stamp.nanosec = 1000000000U;

  for (const auto & header : invalid_headers) {
    const auto result = try_make_planner_shadow_selection(
      header, snapshot, selection);
    EXPECT_EQ(
      result.rejection_reason,
      PlannerShadowSelectionRejectionReason::InvalidHeader);
    EXPECT_FALSE(result.message.has_value());
  }
}

TEST(PlannerShadowSelectionAdapter, RejectsWorldFrameRelabeling)
{
  const auto snapshot = snapshot_with_one_track();
  SerpentineSelection selection;
  selection.status = SerpentineSelectionStatus::NeedMoreEvidence;
  selection.reason = SerpentineSelectionReason::CandidateTracksInsufficient;
  auto camera_header = world_header();
  camera_header.frame_id = "camera_depth_optical_frame";

  const auto result = racing_planning_ros::detail::try_make_planner_shadow_selection(
    "global", camera_header, ros_event_time_token(camera_header.stamp),
    snapshot, selection);

  EXPECT_FALSE(result.accepted());
  EXPECT_FALSE(result.message.has_value());
  EXPECT_EQ(
    result.rejection_reason,
    PlannerShadowSelectionRejectionReason::WorldFrameMismatch);
}

TEST(PlannerShadowSelectionAdapter, RejectsDiagnosticsOutsideWireInvariants)
{
  const auto snapshot = snapshot_with_one_track();
  SerpentineSelection selection;
  selection.status = SerpentineSelectionStatus::Ambiguous;
  selection.reason = SerpentineSelectionReason::CandidateLimitExceeded;
  selection.diagnostics.eligible_candidate_count = 4U;
  selection.diagnostics.projected_candidate_count = 5U;

  auto result = try_make_planner_shadow_selection(
    world_header(), snapshot, selection);
  EXPECT_FALSE(result.accepted());
  EXPECT_FALSE(result.message.has_value());

  selection.diagnostics.projected_candidate_count = 4U;
  selection.diagnostics.evaluated_hypothesis_count = 2U;
  selection.diagnostics.robust_hypothesis_count = 3U;
  result = try_make_planner_shadow_selection(world_header(), snapshot, selection);
  EXPECT_FALSE(result.accepted());
  EXPECT_FALSE(result.message.has_value());

  selection.diagnostics.robust_hypothesis_count = 2U;
  selection.diagnostics.rebind_possible_candidate_count = 3U;
  selection.diagnostics.rebind_compatible_candidate_count = 4U;
  result = try_make_planner_shadow_selection(world_header(), snapshot, selection);
  EXPECT_FALSE(result.accepted());
  EXPECT_FALSE(result.message.has_value());
}

TEST(PlannerShadowSelectionAdapter, RejectsSelectionThatCannotMatchSnapshotValidity)
{
  GateTrackManager manager{GateTrackManagerProvenance{101U, 202U, 303U}};
  auto moved_from = manager.update(empty_batch());
  const auto valid = std::move(moved_from);
  ASSERT_TRUE(valid.valid());
  ASSERT_FALSE(moved_from.valid());

  SerpentineSelection invalid_snapshot_result;
  invalid_snapshot_result.status = SerpentineSelectionStatus::InvalidInput;
  invalid_snapshot_result.reason = SerpentineSelectionReason::InvalidSnapshot;
  auto result = try_make_planner_shadow_selection(
    world_header(), valid, invalid_snapshot_result);
  EXPECT_FALSE(result.accepted());
  EXPECT_FALSE(result.message.has_value());

  SerpentineSelection impossible_complete_result;
  impossible_complete_result.status = SerpentineSelectionStatus::CourseComplete;
  impossible_complete_result.reason = SerpentineSelectionReason::CourseCompleted;
  result = try_make_planner_shadow_selection(
    world_header(), moved_from, impossible_complete_result);
  EXPECT_FALSE(result.accepted());
  EXPECT_FALSE(result.message.has_value());
}

TEST(PlannerShadowSelectionAdapter, RejectsOneNanosecondMismatchAtUnixEpochScale)
{
  GateTrackManager manager{GateTrackManagerProvenance{101U, 202U, 303U}};
  auto batch = empty_batch();
  batch.snapshot_time_s = 1700000000.0;
  auto exact_header = world_header();
  exact_header.stamp.sec = 1700000000;
  exact_header.stamp.nanosec = 0U;
  const auto snapshot = manager.update(batch);
  auto mismatched = world_header();
  mismatched.stamp.sec = 1700000000;
  mismatched.stamp.nanosec = 1U;
  ASSERT_DOUBLE_EQ(
    static_cast<double>(mismatched.stamp.sec) +
    static_cast<double>(mismatched.stamp.nanosec) * 1e-9,
    snapshot.snapshot_time_s());
  SerpentineSelection selection;
  selection.status = SerpentineSelectionStatus::NeedMoreEvidence;
  selection.reason = SerpentineSelectionReason::CandidateTracksInsufficient;

  const auto result = racing_planning_ros::detail::try_make_planner_shadow_selection(
    "global", mismatched, ros_event_time_token(exact_header.stamp),
    snapshot, selection);

  EXPECT_FALSE(result.accepted());
  EXPECT_FALSE(result.message.has_value());
  EXPECT_EQ(
    result.rejection_reason,
    PlannerShadowSelectionRejectionReason::HeaderSnapshotTimeMismatch);
}

TEST(PlannerShadowSelectionAdapter, InvalidSnapshotPreservesHeaderAndClearsProvenance)
{
  GateTrackManager manager{GateTrackManagerProvenance{101U, 202U, 303U}};
  auto moved_from = manager.update(empty_batch());
  auto valid_destination = std::move(moved_from);
  ASSERT_TRUE(valid_destination.valid());
  ASSERT_FALSE(moved_from.valid());
  SerpentineSelection selection;
  selection.status = SerpentineSelectionStatus::InvalidInput;
  selection.reason = SerpentineSelectionReason::InvalidSnapshot;

  const auto result = try_make_planner_shadow_selection(
    world_header(), moved_from, selection);

  ASSERT_TRUE(result.accepted());
  ASSERT_TRUE(result.message.has_value());
  const auto & message = *result.message;
  EXPECT_TRUE(message.shadow_only);
  EXPECT_EQ(message.header.frame_id, "global");
  EXPECT_EQ(message.header.stamp.sec, 12);
  EXPECT_EQ(message.header.stamp.nanosec, 250000000U);
  EXPECT_EQ(message.tracker_source_instance, 0U);
  EXPECT_EQ(message.world_frame_epoch, 0U);
  EXPECT_EQ(message.monotonic_clock_epoch, 0U);
  EXPECT_EQ(message.batch_revision, 0U);
  EXPECT_EQ(message.status, ShadowMessage::STATUS_INVALID_INPUT);
  EXPECT_EQ(message.reason, ShadowMessage::REASON_INVALID_SNAPSHOT);
  EXPECT_FALSE(message.has_active_target);
}

TEST(PlannerShadowSelectionAdapter, InvalidSnapshotStillRequiresExactEventToken)
{
  GateTrackManager manager{GateTrackManagerProvenance{101U, 202U, 303U}};
  auto moved_from = manager.update(empty_batch());
  const auto valid_destination = std::move(moved_from);
  ASSERT_TRUE(valid_destination.valid());
  ASSERT_FALSE(moved_from.valid());
  SerpentineSelection selection;
  selection.status = SerpentineSelectionStatus::InvalidInput;
  selection.reason = SerpentineSelectionReason::InvalidSnapshot;

  auto result = racing_planning_ros::detail::try_make_planner_shadow_selection(
    "global", world_header(), 0U, moved_from, selection);
  EXPECT_FALSE(result.accepted());
  EXPECT_EQ(
    result.rejection_reason,
    PlannerShadowSelectionRejectionReason::SnapshotEventTokenUnavailable);

  result = racing_planning_ros::detail::try_make_planner_shadow_selection(
    "global", world_header(), ros_event_time_token(world_header().stamp) + 1U,
    moved_from, selection);
  EXPECT_FALSE(result.accepted());
  EXPECT_EQ(
    result.rejection_reason,
    PlannerShadowSelectionRejectionReason::HeaderSnapshotTimeMismatch);
}

TEST(PlannerShadowSelectionAdapter, RejectsHeaderTimestampMismatch)
{
  GateTrackManager manager{GateTrackManagerProvenance{101U, 202U, 303U}};
  const auto snapshot = manager.update(empty_batch());
  auto mismatched = world_header();
  ++mismatched.stamp.nanosec;
  SerpentineSelection selection;

  selection.status = SerpentineSelectionStatus::NeedMoreEvidence;
  selection.reason = SerpentineSelectionReason::CandidateTracksInsufficient;
  const auto result = try_make_planner_shadow_selection(
    mismatched, snapshot, selection);

  EXPECT_FALSE(result.accepted());
  EXPECT_FALSE(result.message.has_value());
  EXPECT_EQ(
    result.rejection_reason,
    PlannerShadowSelectionRejectionReason::HeaderSnapshotTimeMismatch);
}

TEST(PlannerShadowSelectionAdapter, RejectsMissingAdjacentEventToken)
{
  GateTrackManager manager{GateTrackManagerProvenance{101U, 202U, 303U}};
  const auto snapshot = manager.update(empty_batch());
  SerpentineSelection selection;
  selection.status = SerpentineSelectionStatus::NeedMoreEvidence;
  selection.reason = SerpentineSelectionReason::CandidateTracksInsufficient;

  const auto result = racing_planning_ros::detail::try_make_planner_shadow_selection(
    "global", world_header(), 0U, snapshot, selection);

  EXPECT_FALSE(result.accepted());
  EXPECT_FALSE(result.message.has_value());
  EXPECT_EQ(
    result.rejection_reason,
    PlannerShadowSelectionRejectionReason::SnapshotEventTokenUnavailable);
}

TEST(PlannerShadowSelectionAdapter, RejectsUnassignedZeroTimestamp)
{
  GateTrackManager manager{GateTrackManagerProvenance{101U, 202U, 303U}};
  auto batch = empty_batch();
  batch.snapshot_time_s = 0.0;
  auto header = world_header();
  header.stamp.sec = 0;
  header.stamp.nanosec = 0U;
  const auto snapshot = manager.update(batch);
  SerpentineSelection selection;
  selection.status = SerpentineSelectionStatus::NeedMoreEvidence;
  selection.reason = SerpentineSelectionReason::CandidateTracksInsufficient;

  const auto result = try_make_planner_shadow_selection(
    header, snapshot, selection);

  EXPECT_FALSE(result.accepted());
  EXPECT_FALSE(result.message.has_value());
  EXPECT_EQ(
    result.rejection_reason,
    PlannerShadowSelectionRejectionReason::InvalidHeader);
}

}  // namespace
}  // namespace racing_planning_ros
