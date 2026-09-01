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
  // Side on which successive rows progress relative to the initial heading:
  // +1 is left, -1 is right. Required when more than one leg is configured.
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
  TargetReady,
  NeedMoreEvidence,
  Ambiguous,
  ReacquirePending,
  CourseComplete,
  ResetRequired,
  InvalidInput,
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
};

// Pure deterministic ordering core. All GateTrack centers must be snapshots in
// one fixed world frame and all timestamps must use one clock domain.
class SerpentineGateSelector
{
public:
  SerpentineGateSelector(SerpentineCourseConfig config, CourseFrame course_frame);

  SerpentineSelection select(const GateTrackSnapshot & snapshot);

  CrossingResult confirm_crossing(const VerifiedGateCrossing & crossing);

  // A frame reset is intentionally destructive to mission progress and locks.
  void reset(CourseFrame course_frame);

  std::size_t completed_gate_count() const noexcept;
  bool course_complete() const noexcept;

private:
  struct PlannedSlot
  {
    LogicalGateSlot slot{};
    std::uint64_t track_id{0U};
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

  bool track_is_eligible(const GateTrack & track, double now_s) const;
  std::vector<const GateTrack *> eligible_tracks(
    const std::vector<GateTrack> & tracks, double now_s) const;
  SerpentineSelection select_tracks(
    const std::vector<GateTrack> & tracks, double now_s);
  SerpentineSelection infer_and_lock_current_leg(
    const std::vector<const GateTrack *> & tracks, double now_s);
  SerpentineSelection resolve_active_target(
    const std::vector<const GateTrack *> & tracks, double now_s);
  std::size_t course_index(std::size_t leg_index, std::size_t slot_index) const;
  void revoke_target_authority() noexcept;

  SerpentineCourseConfig config_{};
  CourseFrame course_frame_{};
  std::array<double, 2> leg_anchor_{};
  double leg_anchor_error_radius_m_{0.0};
  std::size_t current_leg_index_{0U};
  std::size_t current_slot_index_{0U};
  std::size_t completed_gate_count_{0U};
  std::vector<PlannedSlot> active_leg_plan_{};
  std::vector<std::uint64_t> completed_track_ids_{};
  std::vector<std::array<double, 3>> completed_centers_{};
  bool target_has_been_presented_{false};
  double target_ready_since_s_{0.0};
  double target_valid_until_s_{0.0};
  bool has_snapshot_cursor_{false};
  std::uint64_t last_snapshot_batch_revision_{0U};
  double last_snapshot_time_s_{0.0};
  bool reset_required_{false};
};

}  // namespace racing_planning
