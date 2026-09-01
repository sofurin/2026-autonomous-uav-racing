#pragma once

#include "racing_planning_ros/gate_track_event_snapshot.hpp"
#include "racing_planning_ros/openvins_event_state_parser.hpp"

#include <racing_planning/rolling_minco_shadow_request.hpp>

#include <cstdint>
#include <optional>

namespace racing_planning_ros
{

enum class RollingMincoShadowEventBuildRejectionReason : std::uint8_t
{
  None = 0U,
  InvalidSelectedEvent = 1U,
  InvalidOpenVinsEventState = 2U,
  HeaderMismatch = 3U,
  EventTokenMismatch = 4U,
  SourceFrameIndexMismatch = 5U,
  InternalFailure = 6U,
};

struct RollingMincoShadowEventBuildResult final
{
  RollingMincoShadowEventBuildRejectionReason rejection_reason{
    RollingMincoShadowEventBuildRejectionReason::InternalFailure};
  std::optional<racing_planning::RollingMincoShadowBuildResult> build_result{};
  std::uint64_t solver_elapsed_ns{0U};

  bool accepted() const noexcept
  {
    return rejection_reason ==
           RollingMincoShadowEventBuildRejectionReason::None &&
           build_result.has_value();
  }
};

// This is the production ROS boundary for the rolling MINCO core. It accepts
// only a sealed selector event and a sealed OpenVINS state carrying the same
// exact camera event identity. A non-ready selector result is represented as
// the diagnostic core status InvalidPrefix without calling the MINCO backend.
// Nothing returned here grants trajectory adoption or vehicle authority.
[[nodiscard]] RollingMincoShadowEventBuildResult
try_build_uncertified_rolling_minco_shadow_event(
  const GateTrackSelectionEvent & selected_event,
  const SealedOpenVinsEventState & openvins_event_state,
  double course_heading_rad,
  racing_planning::RollingMincoShadowPolicy policy) noexcept;

}  // namespace racing_planning_ros
