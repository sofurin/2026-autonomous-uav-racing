#pragma once

#include "racing_planning_ros/gate_observation_adapter.hpp"

#include <racing_planning/gate_track_manager.hpp>
#include <racing_planning/serpentine_gate_selector.hpp>
#include <std_msgs/msg/header.hpp>

#include <cstdint>
#include <optional>
#include <string>

namespace racing_planning_ros
{

enum class GateTrackEventSnapshotRejectionReason : std::uint8_t
{
  None = 0U,
  InvalidConversion = 1U,
  InvalidHeader = 2U,
  WorldFrameMismatch = 3U,
  EventTokenMismatch = 4U,
  SnapshotTimeMismatch = 5U,
  TrackerUpdateFailure = 6U,
  InternalFailure = 7U,
  SourceEventReplay = 8U,
  SourceEventRollback = 9U,
  AdmissionCompromised = 10U,
};

class GateTrackEventAdmission;
class GateTrackEventSnapshot;
struct GateTrackEventSnapshotBuildResult;

[[nodiscard]] GateTrackEventSnapshotBuildResult
try_make_gate_track_event_snapshot(
  const std::string & expected_world_frame_id,
  const std_msgs::msg::Header & world_snapshot_header,
  GateObservationBatchConversionResult && conversion,
  GateTrackEventAdmission & admission) noexcept;

// Stateful single-source ingress. Owning the core tracker and both frame/time
// watermarks in one non-copyable object prevents one detector frame from being
// replayed into multiple confirmation updates. A rollback compromises this
// admission instance and requires reconstruction with a fresh tracker source.
class GateTrackEventAdmission final
{
public:
  explicit GateTrackEventAdmission(
    racing_planning::GateTrackManagerProvenance provenance,
    racing_planning::GateTrackConfig config = {});
  GateTrackEventAdmission(const GateTrackEventAdmission &) = delete;
  GateTrackEventAdmission & operator=(const GateTrackEventAdmission &) = delete;
  GateTrackEventAdmission(GateTrackEventAdmission &&) = delete;
  GateTrackEventAdmission & operator=(GateTrackEventAdmission &&) = delete;

  racing_planning::GateTrackUpdateDiagnostics
  last_successful_update_diagnostics() const noexcept;

private:
  friend GateTrackEventSnapshotBuildResult try_make_gate_track_event_snapshot(
    const std::string & expected_world_frame_id,
    const std_msgs::msg::Header & world_snapshot_header,
    GateObservationBatchConversionResult && conversion,
    GateTrackEventAdmission & admission) noexcept;

  racing_planning::GateTrackManager manager_;
  bool has_event_watermark_{false};
  bool compromised_{false};
  std::uint32_t last_source_frame_index_{0U};
  std::int32_t last_event_sec_{0};
  std::uint32_t last_event_nanosec_{0U};
};

// Opaque ROS event envelope. Only the factory above can bind an accepted
// detector conversion, its exact sec/nsec identity, trusted world header, and
// the GateTrackManager snapshot produced by consuming that conversion.
class GateTrackEventSnapshot final
{
public:
  GateTrackEventSnapshot(const GateTrackEventSnapshot &) = delete;
  GateTrackEventSnapshot & operator=(const GateTrackEventSnapshot &) = delete;
  GateTrackEventSnapshot(GateTrackEventSnapshot && source) noexcept;
  GateTrackEventSnapshot & operator=(GateTrackEventSnapshot &&) = delete;

  bool valid() const noexcept;
  const std_msgs::msg::Header & header() const noexcept;
  std::uint64_t exact_event_time_token() const noexcept;
  std::uint32_t source_frame_index() const noexcept;
  const racing_planning::GateTrackSnapshot & snapshot() const noexcept;

private:
  friend GateTrackEventSnapshotBuildResult try_make_gate_track_event_snapshot(
    const std::string & expected_world_frame_id,
    const std_msgs::msg::Header & world_snapshot_header,
    GateObservationBatchConversionResult && conversion,
    GateTrackEventAdmission & admission) noexcept;

  GateTrackEventSnapshot(
    std_msgs::msg::Header header, std::uint64_t exact_event_time_token,
    std::uint32_t source_frame_index,
    racing_planning::GateTrackSnapshot snapshot) noexcept;

  std_msgs::msg::Header header_{};
  std::uint64_t exact_event_time_token_{0U};
  std::uint32_t source_frame_index_{0U};
  racing_planning::GateTrackSnapshot snapshot_;
};

struct GateTrackEventSnapshotBuildResult final
{
  GateTrackEventSnapshotBuildResult() = default;
  GateTrackEventSnapshotBuildResult(
    const GateTrackEventSnapshotBuildResult &) = delete;
  GateTrackEventSnapshotBuildResult & operator=(
    const GateTrackEventSnapshotBuildResult &) = delete;
  GateTrackEventSnapshotBuildResult(
    GateTrackEventSnapshotBuildResult && source) noexcept;
  GateTrackEventSnapshotBuildResult & operator=(
    GateTrackEventSnapshotBuildResult &&) = delete;

  GateTrackEventSnapshotRejectionReason rejection_reason{
    GateTrackEventSnapshotRejectionReason::InternalFailure};
  std::optional<GateTrackEventSnapshot> event{};

  bool accepted() const noexcept
  {
    return rejection_reason == GateTrackEventSnapshotRejectionReason::None &&
           event.has_value() && event->valid();
  }
};

enum class GateTrackSelectionEventRejectionReason : std::uint8_t
{
  None = 0U,
  InvalidEvent = 1U,
  InternalInvariantFailure = 2U,
};

class GateTrackSelectionEvent;
struct GateTrackSelectionEventBuildResult;

// Consumes one valid event and runs exactly one selector call against its
// enclosed snapshot. No public API accepts an independently supplied
// selection, so a result from another revision cannot be attached later.
[[nodiscard]] GateTrackSelectionEventBuildResult
try_select_gate_track_event(
  GateTrackEventSnapshot && event,
  racing_planning::SerpentineGateSelector & selector) noexcept;

class GateTrackSelectionEvent final
{
public:
  GateTrackSelectionEvent(const GateTrackSelectionEvent &) = delete;
  GateTrackSelectionEvent & operator=(const GateTrackSelectionEvent &) = delete;
  GateTrackSelectionEvent(GateTrackSelectionEvent && source) noexcept;
  GateTrackSelectionEvent & operator=(GateTrackSelectionEvent &&) = delete;

  bool valid() const noexcept;
  const GateTrackEventSnapshot & event() const noexcept;
  const racing_planning::SerpentineSelectionWithOrderedFreshGatePrefix &
  selection_result() const noexcept;

private:
  friend GateTrackSelectionEventBuildResult try_select_gate_track_event(
    GateTrackEventSnapshot && event,
    racing_planning::SerpentineGateSelector & selector) noexcept;

  GateTrackSelectionEvent(
    GateTrackEventSnapshot event,
    racing_planning::SerpentineSelectionWithOrderedFreshGatePrefix
    selection_result) noexcept;

  GateTrackEventSnapshot event_;
  racing_planning::SerpentineSelectionWithOrderedFreshGatePrefix
    selection_result_;
};

struct GateTrackSelectionEventBuildResult final
{
  GateTrackSelectionEventBuildResult() = default;
  GateTrackSelectionEventBuildResult(
    const GateTrackSelectionEventBuildResult &) = delete;
  GateTrackSelectionEventBuildResult & operator=(
    const GateTrackSelectionEventBuildResult &) = delete;
  GateTrackSelectionEventBuildResult(
    GateTrackSelectionEventBuildResult && source) noexcept;
  GateTrackSelectionEventBuildResult & operator=(
    GateTrackSelectionEventBuildResult &&) = delete;

  GateTrackSelectionEventRejectionReason rejection_reason{
    GateTrackSelectionEventRejectionReason::InternalInvariantFailure};
  std::optional<GateTrackSelectionEvent> selected_event{};

  bool accepted() const noexcept
  {
    return rejection_reason == GateTrackSelectionEventRejectionReason::None &&
           selected_event.has_value() && selected_event->valid();
  }
};

}  // namespace racing_planning_ros
