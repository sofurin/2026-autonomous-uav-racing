#pragma once

#include "racing_planning_ros/gate_track_event_snapshot.hpp"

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

// Production/shadow-node entry point. The opaque selected event proves that
// header, exact event identity, tracker snapshot, and selector result were
// created in one consuming conversion/update/select chain.
[[nodiscard]] PlannerShadowSelectionConversionResult
try_make_planner_shadow_selection(
  const GateTrackSelectionEvent & selected_event) noexcept;

}  // namespace racing_planning_ros
