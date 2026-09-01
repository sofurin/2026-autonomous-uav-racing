#include "racing_planning_ros/planner_shadow_selection_adapter.hpp"
#include "planner_shadow_selection_adapter_internal.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>

namespace racing_planning_ros
{
namespace
{

using Message = racing_interfaces::msg::PlannerShadowSelection;
using Reason = racing_planning::SerpentineSelectionReason;
using Status = racing_planning::SerpentineSelectionStatus;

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

}  // namespace

PlannerShadowSelectionConversionResult try_make_planner_shadow_selection(
  const GateTrackSelectionEvent & selected_event) noexcept
{
  if (!selected_event.valid()) {
    return {
      PlannerShadowSelectionRejectionReason::SnapshotSelectionInvariantViolation,
      std::nullopt};
  }
  const auto & event = selected_event.event();
  return planner_shadow_selection_adapter_internal::make_from_untrusted_parts(
    event.header().frame_id, event.header(), event.exact_event_time_token(),
    event.snapshot(), selected_event.selection_result().selection());
}

}  // namespace racing_planning_ros
