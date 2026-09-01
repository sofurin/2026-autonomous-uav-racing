#include "racing_planning_ros/rolling_minco_shadow_event_builder.hpp"

#include <racing_planning/serpentine_gate_selector.hpp>

#include <chrono>
#include <cstdint>
#include <limits>
#include <optional>
#include <type_traits>
#include <utility>

namespace racing_planning_ros
{
namespace
{

using RejectionReason = RollingMincoShadowEventBuildRejectionReason;

RollingMincoShadowEventBuildResult reject(
  const RejectionReason reason) noexcept
{
  return {reason, std::nullopt, 0U};
}

bool same_header(
  const std_msgs::msg::Header & left,
  const std_msgs::msg::Header & right) noexcept
{
  return left.frame_id == right.frame_id &&
         left.stamp.sec == right.stamp.sec &&
         left.stamp.nanosec == right.stamp.nanosec;
}

std::uint64_t elapsed_nanoseconds(
  const std::chrono::steady_clock::time_point start,
  const std::chrono::steady_clock::time_point finish) noexcept
{
  if (finish <= start) {
    return 0U;
  }
  const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
    finish - start).count();
  if (elapsed <= 0) {
    return 0U;
  }
  using UnsignedCount = std::make_unsigned_t<decltype(elapsed)>;
  const auto unsigned_elapsed = static_cast<UnsignedCount>(elapsed);
  if (unsigned_elapsed > std::numeric_limits<std::uint64_t>::max()) {
    return std::numeric_limits<std::uint64_t>::max();
  }
  return static_cast<std::uint64_t>(unsigned_elapsed);
}

}  // namespace

RollingMincoShadowEventBuildResult
try_build_uncertified_rolling_minco_shadow_event(
  const GateTrackSelectionEvent & selected_event,
  const SealedOpenVinsEventState & openvins_event_state,
  const double course_heading_rad,
  const racing_planning::RollingMincoShadowPolicy policy) noexcept
{
  if (!selected_event.valid()) {
    return reject(RejectionReason::InvalidSelectedEvent);
  }
  if (!openvins_event_state.valid()) {
    return reject(RejectionReason::InvalidOpenVinsEventState);
  }
  if (!same_header(
      selected_event.event().header(), openvins_event_state.world_header()))
  {
    return reject(RejectionReason::HeaderMismatch);
  }
  if (selected_event.event().exact_event_time_token() !=
    openvins_event_state.exact_camera_event_time_token())
  {
    return reject(RejectionReason::EventTokenMismatch);
  }
  if (selected_event.event().source_frame_index() !=
    openvins_event_state.source_frame_index())
  {
    return reject(RejectionReason::SourceFrameIndexMismatch);
  }

  const auto & selection = selected_event.selection_result();
  const bool ready = selection.selection().status ==
    racing_planning::SerpentineSelectionStatus::TargetReady;
  if (!ready) {
    racing_planning::RollingMincoShadowBuildResult diagnostic;
    diagnostic.status =
      racing_planning::RollingMincoShadowBuildStatus::InvalidPrefix;
    return {
      RejectionReason::None,
      std::optional<racing_planning::RollingMincoShadowBuildResult>{
        std::move(diagnostic)},
      0U};
  }
  if (!selection.ordered_fresh_gate_prefix().has_value()) {
    return reject(RejectionReason::InvalidSelectedEvent);
  }

  try {
    const auto start = std::chrono::steady_clock::now();
    auto build =
      racing_planning::build_uncertified_rolling_minco_shadow_candidate(
      *selection.ordered_fresh_gate_prefix(),
      openvins_event_state.shadow_head(), course_heading_rad, policy);
    const auto finish = std::chrono::steady_clock::now();
    const std::uint64_t solver_elapsed_ns = build.backend_status.has_value() ?
      elapsed_nanoseconds(start, finish) : 0U;
    return {
      RejectionReason::None,
      std::optional<racing_planning::RollingMincoShadowBuildResult>{
        std::move(build)},
      solver_elapsed_ns};
  } catch (...) {
    return reject(RejectionReason::InternalFailure);
  }
}

}  // namespace racing_planning_ros
