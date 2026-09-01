#include "racing_planning_ros/planner_shadow_selection_adapter.hpp"
#include "racing_planning_ros/ros_event_time_token.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>

namespace racing_planning_ros
{
namespace
{

using Message = racing_interfaces::msg::PlannerShadowSelection;
using Reason = racing_planning::SerpentineSelectionReason;
using Status = racing_planning::SerpentineSelectionStatus;

constexpr std::uint32_t kNanosecondsPerSecond = 1000000000U;

static_assert(sizeof(std::size_t) <= sizeof(std::uint64_t));

static_assert(static_cast<std::uint8_t>(Status::TargetReady) == Message::STATUS_TARGET_READY);
static_assert(
  static_cast<std::uint8_t>(Status::NeedMoreEvidence) ==
  Message::STATUS_NEED_MORE_EVIDENCE);
static_assert(static_cast<std::uint8_t>(Status::Ambiguous) == Message::STATUS_AMBIGUOUS);
static_assert(
  static_cast<std::uint8_t>(Status::ReacquirePending) ==
  Message::STATUS_REACQUIRE_PENDING);
static_assert(
  static_cast<std::uint8_t>(Status::CourseComplete) == Message::STATUS_COURSE_COMPLETE);
static_assert(
  static_cast<std::uint8_t>(Status::ResetRequired) == Message::STATUS_RESET_REQUIRED);
static_assert(static_cast<std::uint8_t>(Status::InvalidInput) == Message::STATUS_INVALID_INPUT);

static_assert(static_cast<std::uint8_t>(Reason::None) == Message::REASON_NONE);
static_assert(
  static_cast<std::uint8_t>(Reason::TargetResolved) == Message::REASON_TARGET_RESOLVED);
static_assert(
  static_cast<std::uint8_t>(Reason::CandidateTracksInsufficient) ==
  Message::REASON_CANDIDATE_TRACKS_INSUFFICIENT);
static_assert(
  static_cast<std::uint8_t>(Reason::ProjectionNumericInvalid) ==
  Message::REASON_PROJECTION_NUMERIC_INVALID);
static_assert(
  static_cast<std::uint8_t>(Reason::NoRobustHypothesis) ==
  Message::REASON_NO_ROBUST_HYPOTHESIS);
static_assert(
  static_cast<std::uint8_t>(Reason::MultipleRobustHypotheses) ==
  Message::REASON_MULTIPLE_ROBUST_HYPOTHESES);
static_assert(
  static_cast<std::uint8_t>(Reason::HypothesisBudgetExhausted) ==
  Message::REASON_HYPOTHESIS_BUDGET_EXHAUSTED);
static_assert(
  static_cast<std::uint8_t>(Reason::UnselectedTrackConflict) ==
  Message::REASON_UNSELECTED_TRACK_CONFLICT);
static_assert(
  static_cast<std::uint8_t>(Reason::RebindNoCandidate) ==
  Message::REASON_REBIND_NO_CANDIDATE);
static_assert(
  static_cast<std::uint8_t>(Reason::RebindMultipleCandidates) ==
  Message::REASON_REBIND_MULTIPLE_CANDIDATES);
static_assert(
  static_cast<std::uint8_t>(Reason::RebindFutureSlotConflict) ==
  Message::REASON_REBIND_FUTURE_SLOT_CONFLICT);
static_assert(
  static_cast<std::uint8_t>(Reason::TargetLeaseExpired) ==
  Message::REASON_TARGET_LEASE_EXPIRED);
static_assert(
  static_cast<std::uint8_t>(Reason::CourseCompleted) == Message::REASON_COURSE_COMPLETED);
static_assert(
  static_cast<std::uint8_t>(Reason::InvalidSnapshot) == Message::REASON_INVALID_SNAPSHOT);
static_assert(
  static_cast<std::uint8_t>(Reason::SnapshotProvenanceMismatch) ==
  Message::REASON_SNAPSHOT_PROVENANCE_MISMATCH);
static_assert(
  static_cast<std::uint8_t>(Reason::SnapshotRollback) == Message::REASON_SNAPSHOT_ROLLBACK);
static_assert(
  static_cast<std::uint8_t>(Reason::ResetLatched) == Message::REASON_RESET_LATCHED);
static_assert(
  static_cast<std::uint8_t>(Reason::NumericEnvironmentUnsupported) ==
  Message::REASON_NUMERIC_ENVIRONMENT_UNSUPPORTED);
static_assert(
  static_cast<std::uint8_t>(Reason::DuplicateEligibleTrackId) ==
  Message::REASON_DUPLICATE_ELIGIBLE_TRACK_ID);
static_assert(
  static_cast<std::uint8_t>(Reason::CandidateLimitExceeded) ==
  Message::REASON_CANDIDATE_LIMIT_EXCEEDED);
static_assert(
  static_cast<std::uint8_t>(Reason::RebindAliasBudgetExhausted) ==
  Message::REASON_REBIND_ALIAS_BUDGET_EXHAUSTED);
static_assert(
  static_cast<std::uint8_t>(Reason::InternalFailure) == Message::REASON_INTERNAL_FAILURE);
static_assert(
  static_cast<std::uint8_t>(Reason::SnapshotTimeInvalid) ==
  Message::REASON_SNAPSHOT_TIME_INVALID);
static_assert(
  static_cast<std::uint8_t>(Reason::InternalPlanUnavailable) ==
  Message::REASON_INTERNAL_PLAN_UNAVAILABLE);
static_assert(
  static_cast<std::uint8_t>(Reason::RebindUncertainCandidate) ==
  Message::REASON_REBIND_UNCERTAIN_CANDIDATE);

std::optional<std::uint8_t> wire_status(const Status status) noexcept
{
  switch (status) {
    case Status::TargetReady:
    case Status::NeedMoreEvidence:
    case Status::Ambiguous:
    case Status::ReacquirePending:
    case Status::CourseComplete:
    case Status::ResetRequired:
    case Status::InvalidInput:
      return static_cast<std::uint8_t>(status);
  }
  return std::nullopt;
}

std::optional<std::uint8_t> wire_reason(const Reason reason) noexcept
{
  switch (reason) {
    case Reason::None:
    case Reason::TargetResolved:
    case Reason::CandidateTracksInsufficient:
    case Reason::ProjectionNumericInvalid:
    case Reason::NoRobustHypothesis:
    case Reason::MultipleRobustHypotheses:
    case Reason::HypothesisBudgetExhausted:
    case Reason::UnselectedTrackConflict:
    case Reason::RebindNoCandidate:
    case Reason::RebindMultipleCandidates:
    case Reason::RebindFutureSlotConflict:
    case Reason::TargetLeaseExpired:
    case Reason::CourseCompleted:
    case Reason::InvalidSnapshot:
    case Reason::SnapshotProvenanceMismatch:
    case Reason::SnapshotRollback:
    case Reason::ResetLatched:
    case Reason::NumericEnvironmentUnsupported:
    case Reason::DuplicateEligibleTrackId:
    case Reason::CandidateLimitExceeded:
    case Reason::RebindAliasBudgetExhausted:
    case Reason::InternalFailure:
    case Reason::SnapshotTimeInvalid:
    case Reason::InternalPlanUnavailable:
    case Reason::RebindUncertainCandidate:
      return static_cast<std::uint8_t>(reason);
  }
  return std::nullopt;
}

bool selection_matches_snapshot(
  const racing_planning::GateTrackSnapshot & snapshot,
  const Status status, const Reason reason) noexcept
{
  if (snapshot.valid()) {
    return reason != Reason::InvalidSnapshot &&
           reason != Reason::SnapshotTimeInvalid;
  }
  return
    (status == Status::InvalidInput && reason == Reason::InvalidSnapshot) ||
    (status == Status::ResetRequired &&
    (reason == Reason::ResetLatched ||
    reason == Reason::NumericEnvironmentUnsupported));
}

bool valid_diagnostics(
  const racing_planning::SerpentineSelectionDiagnostics & diagnostics) noexcept
{
  if (diagnostics.robust_hypothesis_count > 2U ||
    diagnostics.projected_candidate_count > diagnostics.eligible_candidate_count ||
    diagnostics.robust_hypothesis_count > diagnostics.evaluated_hypothesis_count ||
    diagnostics.rebind_possible_candidate_count > diagnostics.eligible_candidate_count ||
    diagnostics.rebind_compatible_candidate_count >
    diagnostics.rebind_possible_candidate_count ||
    diagnostics.conflict_candidate_count > diagnostics.eligible_candidate_count)
  {
    return false;
  }
  return diagnostics.rebind_possible_candidate_count <=
         diagnostics.eligible_candidate_count - diagnostics.conflict_candidate_count;
}

bool valid_header(const std_msgs::msg::Header & header) noexcept
{
  return !header.frame_id.empty() && header.stamp.sec >= 0 &&
         header.stamp.nanosec < kNanosecondsPerSecond &&
         (header.stamp.sec != 0 || header.stamp.nanosec != 0U);
}

double stamp_seconds(const builtin_interfaces::msg::Time & stamp) noexcept
{
  return static_cast<double>(stamp.sec) +
         static_cast<double>(stamp.nanosec) * 1e-9;
}

PlannerShadowSelectionConversionResult reject(
  const PlannerShadowSelectionRejectionReason reason) noexcept
{
  return {reason, std::nullopt};
}

}  // namespace

PlannerShadowSelectionConversionResult try_make_planner_shadow_selection(
  const std::string & expected_world_frame_id,
  const std_msgs::msg::Header & world_snapshot_header,
  const std::uint64_t exact_event_time_token,
  const racing_planning::GateTrackSnapshot & snapshot,
  const racing_planning::SerpentineSelection & selection) noexcept
{
  const auto status = wire_status(selection.status);
  if (!status.has_value()) {
    return reject(PlannerShadowSelectionRejectionReason::UnknownStatus);
  }
  const auto reason = wire_reason(selection.reason);
  if (!reason.has_value()) {
    return reject(PlannerShadowSelectionRejectionReason::UnknownReason);
  }
  if (!racing_planning::is_valid_serpentine_selection_status_reason_pair(
      selection.status, selection.reason))
  {
    return reject(PlannerShadowSelectionRejectionReason::InvalidStatusReasonPair);
  }
  if (!selection_matches_snapshot(snapshot, selection.status, selection.reason)) {
    return reject(
      PlannerShadowSelectionRejectionReason::SnapshotSelectionInvariantViolation);
  }
  if (!valid_diagnostics(selection.diagnostics)) {
    return reject(PlannerShadowSelectionRejectionReason::InvalidDiagnostics);
  }

  const bool target_expected =
    selection.status == Status::TargetReady &&
    selection.reason == Reason::TargetResolved;
  if (selection.active_target.has_value() != target_expected ||
    (target_expected && selection.active_target->track.id == 0U))
  {
    return reject(
      PlannerShadowSelectionRejectionReason::ActiveTargetInvariantViolation);
  }

  if (expected_world_frame_id.empty() || !valid_header(world_snapshot_header)) {
    return reject(PlannerShadowSelectionRejectionReason::InvalidHeader);
  }
  if (world_snapshot_header.frame_id != expected_world_frame_id) {
    return reject(PlannerShadowSelectionRejectionReason::WorldFrameMismatch);
  }
  if (exact_event_time_token == 0U) {
    return reject(
      PlannerShadowSelectionRejectionReason::SnapshotEventTokenUnavailable);
  }
  if (ros_event_time_token(world_snapshot_header.stamp) != exact_event_time_token) {
    return reject(
      PlannerShadowSelectionRejectionReason::HeaderSnapshotTimeMismatch);
  }
  if (snapshot.valid() &&
    stamp_seconds(world_snapshot_header.stamp) != snapshot.snapshot_time_s())
  {
    return reject(
      PlannerShadowSelectionRejectionReason::HeaderSnapshotTimeMismatch);
  }

  if (target_expected) {
    if (!snapshot.valid()) {
      return reject(PlannerShadowSelectionRejectionReason::ActiveTargetNotInSnapshot);
    }
    const auto id = selection.active_target->track.id;
    const auto matching_track_count = static_cast<std::size_t>(std::count_if(
      snapshot.tracks().begin(), snapshot.tracks().end(),
      [id](const racing_planning::GateTrack & track) {return track.id == id;}));
    if (matching_track_count != 1U) {
      return reject(PlannerShadowSelectionRejectionReason::ActiveTargetNotInSnapshot);
    }
  }

  try {
    Message message;
    message.shadow_only = true;
    message.header = world_snapshot_header;
    message.status = *status;
    message.reason = *reason;

    if (snapshot.valid()) {
      message.tracker_source_instance = snapshot.tracker_source_instance();
      message.world_frame_epoch = snapshot.world_frame_epoch();
      message.monotonic_clock_epoch = snapshot.monotonic_clock_epoch();
      message.batch_revision = snapshot.batch_revision();
    }

    message.eligible_candidate_count = selection.diagnostics.eligible_candidate_count;
    message.required_candidate_count = selection.diagnostics.required_candidate_count;
    message.projected_candidate_count = selection.diagnostics.projected_candidate_count;
    message.evaluated_hypothesis_count = selection.diagnostics.evaluated_hypothesis_count;
    message.robust_hypothesis_count = selection.diagnostics.robust_hypothesis_count;
    message.rebind_possible_candidate_count =
      selection.diagnostics.rebind_possible_candidate_count;
    message.rebind_compatible_candidate_count =
      selection.diagnostics.rebind_compatible_candidate_count;
    message.conflict_candidate_count = selection.diagnostics.conflict_candidate_count;

    if (target_expected) {
      const auto & target = *selection.active_target;
      message.has_active_target = true;
      message.active_leg_index = static_cast<std::uint64_t>(target.slot.leg_index);
      message.active_slot_index = static_cast<std::uint64_t>(target.slot.slot_index);
      message.active_course_index = static_cast<std::uint64_t>(target.slot.course_index);
      message.active_source_track_id = target.track.id;
      message.active_target_rebound = target.rebound;
    }

    return {PlannerShadowSelectionRejectionReason::None, std::move(message)};
  } catch (...) {
    return reject(PlannerShadowSelectionRejectionReason::InternalFailure);
  }
}

}  // namespace racing_planning_ros
