#pragma once

#include "racing_planning_ros/gate_track_event_snapshot.hpp"

#include <racing_interfaces/msg/rolling_minco_shadow_result.hpp>
#include <racing_planning/rolling_minco_shadow_request.hpp>

#include <cstdint>
#include <optional>

namespace racing_planning_ros
{

enum class RollingMincoShadowResultRejectionReason : std::uint8_t
{
  None = 0U,
  InvalidSelectedEvent = 1U,
  UnknownBuilderStatus = 2U,
  UnknownBackendStatus = 3U,
  CandidatePresenceInvariantViolation = 4U,
  BackendStatusInvariantViolation = 5U,
  NonReadyBuildInvariantViolation = 6U,
  CandidatePrefixMismatch = 7U,
  CandidateRequestInvariantViolation = 8U,
  ContentIdUnavailable = 9U,
  ResourceLimit = 10U,
  InternalFailure = 11U,
};

struct RollingMincoShadowResultConversionResult final
{
  RollingMincoShadowResultRejectionReason rejection_reason{
    RollingMincoShadowResultRejectionReason::InternalFailure};
  std::optional<racing_interfaces::msg::RollingMincoShadowResult> message{};

  bool accepted() const noexcept
  {
    return rejection_reason == RollingMincoShadowResultRejectionReason::None &&
           message.has_value();
  }
};

// Converts exactly one sealed selection event and its diagnostic core build
// result. The only caller-supplied telemetry is elapsed time; missing evidence
// is fixed internally to every currently defined bit and cannot be cleared.
// The output is permanently UNCERTIFIED candidate-only shadow telemetry.
[[nodiscard]] RollingMincoShadowResultConversionResult
try_make_rolling_minco_shadow_result(
  const GateTrackSelectionEvent & selected_event,
  const racing_planning::RollingMincoShadowBuildResult & build_result,
  std::uint64_t solver_elapsed_ns) noexcept;

}  // namespace racing_planning_ros
