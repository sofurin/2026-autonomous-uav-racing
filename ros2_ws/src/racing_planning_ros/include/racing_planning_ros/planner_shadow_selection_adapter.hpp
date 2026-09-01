#pragma once

#include <racing_interfaces/msg/planner_shadow_selection.hpp>
#include <racing_planning/gate_track_manager.hpp>
#include <racing_planning/serpentine_gate_selector.hpp>
#include <std_msgs/msg/header.hpp>

#include <cstdint>
#include <optional>
#include <string>

namespace racing_planning_ros
{

enum class PlannerShadowSelectionRejectionReason : std::uint8_t
{
  None = 0U,
  InvalidHeader = 1U,
  WorldFrameMismatch = 2U,
  HeaderSnapshotTimeMismatch = 3U,
  SnapshotEventTokenUnavailable = 4U,
  UnknownStatus = 5U,
  UnknownReason = 6U,
  InvalidStatusReasonPair = 7U,
  SnapshotSelectionInvariantViolation = 8U,
  InvalidDiagnostics = 9U,
  ActiveTargetInvariantViolation = 10U,
  ActiveTargetNotInSnapshot = 11U,
  InternalFailure = 12U,
};

struct PlannerShadowSelectionConversionResult final
{
  PlannerShadowSelectionRejectionReason rejection_reason{
    PlannerShadowSelectionRejectionReason::InternalFailure};
  std::optional<racing_interfaces::msg::PlannerShadowSelection> message{};

  bool accepted() const noexcept
  {
    return rejection_reason == PlannerShadowSelectionRejectionReason::None &&
           message.has_value();
  }
};

// Pure conversion only. The snapshot and selection must come from adjacent
// GateTrackManager::update()/SerpentineGateSelector::select() calls in one
// callback; neither object carries a cryptographic binding to the other.
// expected_world_frame_id must come from the trusted ingress configuration;
// passing world_snapshot_header.frame_id would allow a relabelled header to
// authenticate itself.
// exact_event_time_token must be copied from the accepted adjacent
// GateObservationBatchConversionResult, not recomputed from this header.
// No trajectory, crossing, controller, or vehicle command is produced.
[[nodiscard]] PlannerShadowSelectionConversionResult
try_make_planner_shadow_selection(
  const std::string & expected_world_frame_id,
  const std_msgs::msg::Header & world_snapshot_header,
  std::uint64_t exact_event_time_token,
  const racing_planning::GateTrackSnapshot & snapshot,
  const racing_planning::SerpentineSelection & selection) noexcept;

}  // namespace racing_planning_ros
