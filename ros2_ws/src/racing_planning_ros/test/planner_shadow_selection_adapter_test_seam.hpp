#pragma once

#include "planner_shadow_selection_adapter_internal.hpp"

namespace racing_planning_ros::detail
{

// Private test-only seam for exhaustive malformed-input coverage. Production
// code receives no installed declaration and must use GateTrackSelectionEvent.
[[nodiscard]] static PlannerShadowSelectionConversionResult
try_make_planner_shadow_selection(
  const std::string & expected_world_frame_id,
  const std_msgs::msg::Header & world_snapshot_header,
  std::uint64_t exact_event_time_token,
  const racing_planning::GateTrackSnapshot & snapshot,
  const racing_planning::SerpentineSelection & selection) noexcept
{
  return planner_shadow_selection_adapter_internal::make_from_untrusted_parts(
    expected_world_frame_id, world_snapshot_header, exact_event_time_token,
    snapshot, selection);
}

}  // namespace racing_planning_ros::detail
