#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "racing_planning/gate_track_manager.hpp"

namespace racing_planning
{

struct SerpentineCourseConfig
{
  // One entry per horizontal leg. Examples: {3, 3} and {3, 3, 3}.
  std::vector<std::size_t> leg_gate_counts{};
  // Allows the selector to expose an uncertified observed prefix before every
  // gate in the current leg is visible. Default false preserves the original
  // full-leg locking contract. An incomplete incremental leg cannot accept a
  // crossing, because absence of an unseen earlier gate is not yet proven.
  bool allow_incremental_leg_acquisition{false};
  // Side on which successive rows progress relative to the initial heading:
  // +1 is left, -1 is right. Zero infers the side from the first uniquely
  // robust noninitial row and then seals it for every later row.
  int sweep_lateral_sign{0};
  double minimum_track_quality{0.5};
  double maximum_track_age_s{1.0};
  double maximum_row_lateral_residual_m{0.3};
  double minimum_gate_spacing_m{0.75};
  double maximum_gate_spacing_m{4.0};
  double maximum_initial_lateral_offset_m{0.75};
  double minimum_inter_leg_lateral_offset_m{1.0};
  double maximum_inter_leg_lateral_offset_m{1.75};
  double maximum_transition_distance_m{5.0};
  double maximum_first_gate_backward_m{0.25};
  // Maximum horizontal lateral/forward slope of the first-to-last gate cone.
  // This avoids using inverse trigonometry as a safety comparison.
  double maximum_leg_lateral_slope{0.365};
  double target_rebind_radius_m{0.35};
  double completed_exclusion_radius_m{0.6};
  std::size_t maximum_candidate_tracks{24U};
  std::size_t maximum_hypotheses{4096U};
  // Includes the acquisition ID. Exhaustion is an identity-integrity failure
  // and latches ResetRequired rather than forgetting an older alias.
  std::size_t maximum_track_aliases_per_slot{4U};
  // A tracker source instance is globally single-use. This bounds how many
  // superseded source IDs remain permanently reserved by one selector.
  std::size_t maximum_retired_tracker_source_instances{8U};
};

struct CourseFrame
{
  std::array<double, 2> start_position{};
  double start_heading_rad{0.0};
  // Planning accepts snapshots from exactly one externally allocated tracker
  // instance, fixed world-frame epoch, and monotonic-clock namespace. All
  // three identities must be nonzero and a mismatch latches ResetRequired
  // until explicit reset.
  std::uint64_t expected_tracker_source_instance{0U};
  std::uint64_t world_frame_epoch{0U};
  std::uint64_t monotonic_clock_epoch{0U};
  // Conservative horizontal world-frame bound about start_position.
  double start_position_error_radius_m{0.0};
};

struct LogicalGateSlot
{
  std::size_t leg_index{0U};
  std::size_t slot_index{0U};
  std::size_t course_index{0U};
};

inline bool operator==(const LogicalGateSlot & left, const LogicalGateSlot & right) noexcept
{
  return left.leg_index == right.leg_index &&
         left.slot_index == right.slot_index &&
         left.course_index == right.course_index;
}

inline bool operator!=(const LogicalGateSlot & left, const LogicalGateSlot & right) noexcept
{
  return !(left == right);
}

enum class SerpentineSelectionStatus : std::uint8_t
{
  TargetReady = 0U,
  NeedMoreEvidence = 1U,
  Ambiguous = 2U,
  ReacquirePending = 3U,
  CourseComplete = 4U,
  ResetRequired = 5U,
  InvalidInput = 6U,
};

// Stable telemetry classification for shadow runs and bag replay. Explicit
// values are part of the machine-readable contract. A reason never grants
// target, trajectory, crossing, controller, or vehicle-motion authority.
enum class SerpentineSelectionReason : std::uint8_t
{
  None = 0U,
  TargetResolved = 1U,
  CandidateTracksInsufficient = 2U,
  ProjectionNumericInvalid = 3U,
  NoRobustHypothesis = 4U,
  MultipleRobustHypotheses = 5U,
  HypothesisBudgetExhausted = 6U,
  UnselectedTrackConflict = 7U,
  RebindNoCandidate = 8U,
  RebindMultipleCandidates = 9U,
  RebindFutureSlotConflict = 10U,
  TargetLeaseExpired = 11U,
  CourseCompleted = 12U,
  InvalidSnapshot = 13U,
  SnapshotProvenanceMismatch = 14U,
  SnapshotRollback = 15U,
  ResetLatched = 16U,
  NumericEnvironmentUnsupported = 17U,
  DuplicateEligibleTrackId = 18U,
  CandidateLimitExceeded = 19U,
  RebindAliasBudgetExhausted = 20U,
  InternalFailure = 21U,
  SnapshotTimeInvalid = 22U,
  InternalPlanUnavailable = 23U,
  RebindUncertainCandidate = 24U,
};

// Stable core contract shared by selector telemetry adapters. This describes
// status/reason type validity; a boundary must additionally validate the
// concrete snapshot state and active-target invariants for the call.
constexpr bool is_valid_serpentine_selection_status_reason_pair(
  const SerpentineSelectionStatus status,
  const SerpentineSelectionReason reason) noexcept
{
  switch (status) {
    case SerpentineSelectionStatus::TargetReady:
      return reason == SerpentineSelectionReason::TargetResolved;
    case SerpentineSelectionStatus::NeedMoreEvidence:
      return reason == SerpentineSelectionReason::CandidateTracksInsufficient ||
             reason == SerpentineSelectionReason::ProjectionNumericInvalid ||
             reason == SerpentineSelectionReason::NoRobustHypothesis ||
             reason == SerpentineSelectionReason::InternalPlanUnavailable;
    case SerpentineSelectionStatus::Ambiguous:
      return reason == SerpentineSelectionReason::HypothesisBudgetExhausted ||
             reason == SerpentineSelectionReason::MultipleRobustHypotheses ||
             reason == SerpentineSelectionReason::UnselectedTrackConflict ||
             reason == SerpentineSelectionReason::RebindFutureSlotConflict ||
             reason == SerpentineSelectionReason::RebindMultipleCandidates ||
             reason == SerpentineSelectionReason::DuplicateEligibleTrackId ||
             reason == SerpentineSelectionReason::CandidateLimitExceeded;
    case SerpentineSelectionStatus::ReacquirePending:
      return reason == SerpentineSelectionReason::RebindNoCandidate ||
             reason == SerpentineSelectionReason::RebindUncertainCandidate ||
             reason == SerpentineSelectionReason::TargetLeaseExpired;
    case SerpentineSelectionStatus::CourseComplete:
      return reason == SerpentineSelectionReason::CourseCompleted;
    case SerpentineSelectionStatus::ResetRequired:
      return reason == SerpentineSelectionReason::ResetLatched ||
             reason == SerpentineSelectionReason::NumericEnvironmentUnsupported ||
             reason == SerpentineSelectionReason::SnapshotProvenanceMismatch ||
             reason == SerpentineSelectionReason::SnapshotRollback ||
             reason == SerpentineSelectionReason::InternalFailure ||
             reason == SerpentineSelectionReason::RebindAliasBudgetExhausted;
    case SerpentineSelectionStatus::InvalidInput:
      return reason == SerpentineSelectionReason::InvalidSnapshot ||
             reason == SerpentineSelectionReason::SnapshotTimeInvalid ||
             reason == SerpentineSelectionReason::ProjectionNumericInvalid;
  }
  return false;
}

// Bounded scalar-only observability. Hypothesis and conflict counts may
// saturate once the selector has enough evidence to prove ambiguity. No gate
// identity, geometry, shape, timestamp, or future-slot detail is exposed.
struct SerpentineSelectionDiagnostics
{
  std::uint32_t eligible_candidate_count{0U};
  std::uint32_t required_candidate_count{0U};
  std::uint32_t projected_candidate_count{0U};
  std::uint32_t evaluated_hypothesis_count{0U};
  std::uint32_t robust_hypothesis_count{0U};
  std::uint32_t rebind_possible_candidate_count{0U};
  std::uint32_t rebind_compatible_candidate_count{0U};
  std::uint32_t conflict_candidate_count{0U};
};

struct SerpentineTarget
{
  LogicalGateSlot slot{};
  GateTrack track{};
  // Immutable acquisition position used for logical-slot rebinding.
  std::array<double, 3> locked_center{};
  bool rebound{false};
};

struct SerpentineSelection
{
  SerpentineSelectionStatus status{SerpentineSelectionStatus::NeedMoreEvidence};
  // Preview/future gates are deliberately not exposed through this field.
  std::optional<SerpentineTarget> active_target{};
  // Observability only: neither field participates in any authority decision.
  SerpentineSelectionReason reason{SerpentineSelectionReason::None};
  SerpentineSelectionDiagnostics diagnostics{};
};

// Why a ready active target did not yield another gate in the rolling prefix.
// Stable values are intended for bag telemetry; none grants motion authority.
enum class OrderedFreshGatePrefixStopReason : std::uint8_t
{
  CurrentLegEnd = 0U,
  CapacityReached = 1U,
  FutureExactTrackAbsent = 2U,
  FutureExactTrackIneligible = 3U,
  FutureExactTrackUncertain = 4U,
  FutureSlotAmbiguous = 5U,
  CrossSlotConflict = 6U,
  InternalPlanInvariant = 7U,
  // The exact ID is fresh/eligible, but its conservative enclosure is wholly
  // outside the locked slot's possible rebind region. Kept distinct from an
  // overlapping enclosure that merely cannot prove certain compatibility.
  FutureExactTrackIncompatible = 8U,
  // The observed incremental prefix is valid, but the configured leg has one
  // or more slots for which no identity has been acquired yet.
  FutureSlotUnobserved = 9U,
};

// Non-forgeable ordered geometry from exactly one selector-admitted snapshot.
// The first entry is the active target returned by the same selection call.
// Later entries remain on the current locked leg and retain their exact locked
// IDs; this product never rebinds a future slot. It is bounded planning input,
// not crossing, trajectory-adoption, controller, or vehicle-motion authority.
class OrderedFreshGatePrefix final
{
public:
  static constexpr std::size_t kMaximumGateCount = 3U;

  OrderedFreshGatePrefix(const OrderedFreshGatePrefix &) = default;
  OrderedFreshGatePrefix & operator=(const OrderedFreshGatePrefix &) = default;
  OrderedFreshGatePrefix(OrderedFreshGatePrefix &&) noexcept = default;
  OrderedFreshGatePrefix & operator=(OrderedFreshGatePrefix &&) noexcept = default;

  std::uint64_t tracker_source_instance() const noexcept;
  std::uint64_t world_frame_epoch() const noexcept;
  std::uint64_t monotonic_clock_epoch() const noexcept;
  std::uint64_t batch_revision() const noexcept;
  double snapshot_time_s() const noexcept;
  std::size_t completed_gate_count() const noexcept;
  std::size_t gate_count() const noexcept;
  const std::array<SerpentineTarget, kMaximumGateCount> & gates() const noexcept;
  OrderedFreshGatePrefixStopReason stop_reason() const noexcept;
  const std::optional<LogicalGateSlot> & first_blocked_slot() const noexcept;
  std::uint32_t possible_candidate_count() const noexcept;
  std::uint32_t compatible_candidate_count() const noexcept;
  std::uint32_t cross_slot_conflict_count() const noexcept;

private:
  friend class SerpentineGateSelector;

  OrderedFreshGatePrefix() = default;

  std::uint64_t tracker_source_instance_{0U};
  std::uint64_t world_frame_epoch_{0U};
  std::uint64_t monotonic_clock_epoch_{0U};
  std::uint64_t batch_revision_{0U};
  double snapshot_time_s_{0.0};
  std::size_t completed_gate_count_{0U};
  std::size_t gate_count_{0U};
  std::array<SerpentineTarget, kMaximumGateCount> gates_{};
  OrderedFreshGatePrefixStopReason stop_reason_{
    OrderedFreshGatePrefixStopReason::CurrentLegEnd};
  std::optional<LogicalGateSlot> first_blocked_slot_{};
  std::uint32_t possible_candidate_count_{0U};
  std::uint32_t compatible_candidate_count_{0U};
  std::uint32_t cross_slot_conflict_count_{0U};
};

class SerpentineSelectionWithOrderedFreshGatePrefix final
{
public:
  SerpentineSelectionWithOrderedFreshGatePrefix(
    const SerpentineSelectionWithOrderedFreshGatePrefix &) = default;
  SerpentineSelectionWithOrderedFreshGatePrefix & operator=(
    const SerpentineSelectionWithOrderedFreshGatePrefix &) = default;
  SerpentineSelectionWithOrderedFreshGatePrefix(
    SerpentineSelectionWithOrderedFreshGatePrefix &&) noexcept = default;
  SerpentineSelectionWithOrderedFreshGatePrefix & operator=(
    SerpentineSelectionWithOrderedFreshGatePrefix &&) noexcept = default;

  const SerpentineSelection & selection() const noexcept;
  const std::optional<OrderedFreshGatePrefix> &
  ordered_fresh_gate_prefix() const noexcept;

private:
  friend class SerpentineGateSelector;

  SerpentineSelectionWithOrderedFreshGatePrefix(
    SerpentineSelection selection,
    std::optional<OrderedFreshGatePrefix> ordered_fresh_gate_prefix) noexcept;

  SerpentineSelection selection_{};
  // Present only when selection is TargetReady. A ready selection always
  // contributes its active target, while unsafe future evidence truncates the
  // prefix without revoking that independently proven active target.
  std::optional<OrderedFreshGatePrefix> ordered_fresh_gate_prefix_{};
};

struct VerifiedGateCrossing
{
  std::uint64_t world_frame_epoch{0U};
  LogicalGateSlot slot{};
  std::uint64_t track_id{0U};
  double stamp_s{0.0};
  // Set only by the upstream plane-side/clearance crossing verifier.
  bool plane_crossing_verified{false};
};

enum class CrossingResult : std::uint8_t
{
  Accepted,
  NoActiveTarget,
  NotVerified,
  WrongEpoch,
  WrongSlot,
  WrongTrack,
  StaleEvent,
  CourseComplete,
  ResetRequired,
  OrderedLegIncomplete,
};

// Pure deterministic ordering core. All GateTrack centers must be snapshots in
// one fixed world frame and all timestamps must use one clock domain.
class SerpentineGateSelector
{
public:
  SerpentineGateSelector(SerpentineCourseConfig config, CourseFrame course_frame);
  // Cursor and crossing authority are single-instance state; neither
  // duplication nor transfer is supported.
  SerpentineGateSelector(const SerpentineGateSelector &) = delete;
  SerpentineGateSelector & operator=(const SerpentineGateSelector &) = delete;
  SerpentineGateSelector(SerpentineGateSelector &&) = delete;
  SerpentineGateSelector & operator=(SerpentineGateSelector &&) = delete;

  SerpentineSelection select(const GateTrackSnapshot & snapshot) noexcept;

  // Selects once and, only for TargetReady, seals up to three fresh exact-ID
  // targets from that same snapshot. Prefix construction is fixed-capacity and
  // cannot infer the next leg or mutate a future slot's identity.
  SerpentineSelectionWithOrderedFreshGatePrefix
  select_with_ordered_fresh_prefix(
    const GateTrackSnapshot & snapshot) noexcept;

  CrossingResult confirm_crossing(const VerifiedGateCrossing & crossing) noexcept;

  // A frame reset is intentionally destructive to mission progress and locks.
  // Replacing the tracker/world frame requires a globally new source instance;
  // the same source may only retain or strictly advance its clock epoch.
  void reset(CourseFrame course_frame);

  std::size_t completed_gate_count() const noexcept;
  bool course_complete() const noexcept;

private:
  static constexpr std::size_t kHardMaximumTrackAliasesPerSlot = 16U;
  static constexpr std::size_t kHardMaximumRetiredTrackerSourceInstances = 64U;

  struct PlannedSlot
  {
    LogicalGateSlot slot{};
    // The most recently resolved ID names the only crossing event accepted for
    // this slot. aliases retains every prior ID for reservation and retirement.
    std::uint64_t track_id{0U};
    std::array<std::uint64_t, kHardMaximumTrackAliasesPerSlot> aliases{};
    std::size_t alias_count{0U};
    std::array<double, 3> locked_center{};
    double locked_center_error_radius_m{0.0};
    // Refreshed only by a successful, unambiguous resolution. The final slot's
    // latest value becomes the next leg's horizontal anchor.
    std::array<double, 3> latest_resolved_center{};
    double latest_resolved_center_error_radius_m{0.0};
    // True once this logical slot has been rebound away from its acquisition
    // identity. It remains true so retries of the same sealed batch are
    // authority-idempotent.
    bool rebound{false};
  };

  struct RetiredSlot
  {
    LogicalGateSlot slot{};
    std::array<std::uint64_t, kHardMaximumTrackAliasesPerSlot> aliases{};
    std::size_t alias_count{0U};
    std::array<double, 3> center{};
    double center_error_radius_m{0.0};
  };

  enum class IncrementalLegExtensionResult : std::uint8_t
  {
    Unchanged,
    Extended,
    RebaseRequired,
    Ambiguous,
    InvalidProjection,
  };

  bool track_is_eligible(const GateTrack & track, double now_s) const;
  std::vector<const GateTrack *> eligible_tracks(
    const std::vector<GateTrack> & tracks, double now_s) const;
  SerpentineSelection select_tracks(
    const std::vector<GateTrack> & tracks, double now_s);
  SerpentineSelection infer_and_lock_current_leg(
    const std::vector<const GateTrack *> & tracks, double now_s,
    SerpentineSelectionDiagnostics diagnostics);
  IncrementalLegExtensionResult extend_incremental_leg_plan(
    const std::vector<const GateTrack *> & tracks,
    SerpentineSelectionDiagnostics & diagnostics);
  SerpentineSelection resolve_active_target(
    const std::vector<const GateTrack *> & tracks, double now_s,
    SerpentineSelectionDiagnostics diagnostics);
  std::size_t course_index(std::size_t leg_index, std::size_t slot_index) const;
  static bool has_alias(const PlannedSlot & slot, std::uint64_t track_id) noexcept;
  static bool has_alias(const RetiredSlot & slot, std::uint64_t track_id) noexcept;
  bool append_alias(PlannedSlot & slot, std::uint64_t track_id) noexcept;
  bool tracker_source_is_retired(std::uint64_t source_instance) const noexcept;
  bool retire_current_tracker_source() noexcept;
  void revoke_target_authority() noexcept;
  void latch_reset_required() noexcept;

  SerpentineCourseConfig config_{};
  CourseFrame course_frame_{};
  std::array<
    std::uint64_t,
    kHardMaximumRetiredTrackerSourceInstances> retired_tracker_source_instances_{};
  std::size_t retired_tracker_source_count_{0U};
  std::array<double, 2> leg_anchor_{};
  double leg_anchor_error_radius_m_{0.0};
  std::size_t current_leg_index_{0U};
  std::size_t current_slot_index_{0U};
  std::size_t completed_gate_count_{0U};
  std::size_t configured_gate_count_{0U};
  int resolved_sweep_lateral_sign_{0};
  std::vector<PlannedSlot> active_leg_plan_{};
  std::vector<RetiredSlot> retired_slots_{};
  bool target_has_been_presented_{false};
  double target_ready_since_s_{0.0};
  long double target_valid_until_s_{0.0L};
  bool has_accepted_crossing_watermark_{false};
  double last_accepted_crossing_time_s_{0.0};
  bool has_snapshot_cursor_{false};
  bool snapshot_floor_is_exclusive_{false};
  std::uint64_t last_snapshot_batch_revision_{0U};
  double last_snapshot_time_s_{0.0};
  bool reset_required_{false};
};

}  // namespace racing_planning
