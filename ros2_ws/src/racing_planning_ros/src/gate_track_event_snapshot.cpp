#include "racing_planning_ros/gate_track_event_snapshot.hpp"
#include "racing_planning_ros/ros_event_time_token.hpp"

#include <builtin_interfaces/msg/time.hpp>

#include <cmath>
#include <utility>

namespace racing_planning_ros
{
namespace
{

constexpr std::uint32_t kNanosecondsPerSecond = 1000000000U;

bool valid_header(const std_msgs::msg::Header & header) noexcept
{
  return !header.frame_id.empty() && header.stamp.sec >= 0 &&
         header.stamp.nanosec < kNanosecondsPerSecond &&
         (header.stamp.sec != 0 || header.stamp.nanosec != 0U);
}

double stamp_seconds(const builtin_interfaces::msg::Time & stamp) noexcept
{
  return static_cast<double>(stamp.sec) +
         static_cast<double>(stamp.nanosec) * 1e-9;
}

GateTrackEventSnapshotBuildResult reject(
  const GateTrackEventSnapshotRejectionReason reason) noexcept
{
  GateTrackEventSnapshotBuildResult result;
  result.rejection_reason = reason;
  return result;
}

GateTrackSelectionEventBuildResult reject_selection(
  const GateTrackSelectionEventRejectionReason reason) noexcept
{
  GateTrackSelectionEventBuildResult result;
  result.rejection_reason = reason;
  return result;
}

bool same_target(
  const racing_planning::SerpentineTarget & left,
  const racing_planning::SerpentineTarget & right) noexcept
{
  return left.slot == right.slot && left.track.id == right.track.id &&
         left.track.geometry_revision == right.track.geometry_revision &&
         left.track.shape == right.track.shape &&
         left.track.center == right.track.center &&
         left.track.normal == right.track.normal &&
         left.track.quality == right.track.quality &&
         left.track.last_observation_partial ==
         right.track.last_observation_partial &&
         left.track.last_seen_s == right.track.last_seen_s &&
         left.track.observation_count == right.track.observation_count &&
         left.track.full_observation_count ==
         right.track.full_observation_count &&
         left.track.confirmed == right.track.confirmed &&
         left.track.center_error_radius_m ==
         right.track.center_error_radius_m &&
         left.track.normal_angle_error_rad ==
         right.track.normal_angle_error_rad &&
         left.track.geometry_held_from_prior_full_observation ==
         right.track.geometry_held_from_prior_full_observation &&
         left.locked_center == right.locked_center &&
         left.rebound == right.rebound;
}

}  // namespace

GateTrackEventSnapshot::GateTrackEventSnapshot(
  std_msgs::msg::Header header, const std::uint64_t exact_event_time_token,
  const std::uint32_t source_frame_index,
  racing_planning::GateTrackSnapshot snapshot) noexcept
: header_(std::move(header)),
  exact_event_time_token_(exact_event_time_token),
  source_frame_index_(source_frame_index),
  snapshot_(std::move(snapshot))
{
}

GateTrackEventSnapshot::GateTrackEventSnapshot(
  GateTrackEventSnapshot && source) noexcept
: header_(std::move(source.header_)),
  exact_event_time_token_(std::exchange(source.exact_event_time_token_, 0U)),
  source_frame_index_(source.source_frame_index_),
  snapshot_(std::move(source.snapshot_))
{
  source.source_frame_index_ = 0U;
}

bool GateTrackEventSnapshot::valid() const noexcept
{
  if (!valid_header(header_) || exact_event_time_token_ == 0U ||
    ros_event_time_token(header_.stamp) != exact_event_time_token_ ||
    !snapshot_.valid())
  {
    return false;
  }
  const double header_time_s = stamp_seconds(header_.stamp);
  return std::isfinite(header_time_s) &&
         header_time_s == snapshot_.snapshot_time_s();
}

const std_msgs::msg::Header & GateTrackEventSnapshot::header() const noexcept
{
  return header_;
}

std::uint64_t GateTrackEventSnapshot::exact_event_time_token() const noexcept
{
  return exact_event_time_token_;
}

std::uint32_t GateTrackEventSnapshot::source_frame_index() const noexcept
{
  return source_frame_index_;
}

const racing_planning::GateTrackSnapshot & GateTrackEventSnapshot::snapshot() const noexcept
{
  return snapshot_;
}

GateTrackEventSnapshotBuildResult::GateTrackEventSnapshotBuildResult(
  GateTrackEventSnapshotBuildResult && source) noexcept
: rejection_reason(source.rejection_reason), event(std::move(source.event))
{
  source.rejection_reason =
    GateTrackEventSnapshotRejectionReason::InternalFailure;
  source.event.reset();
}

GateTrackEventAdmission::GateTrackEventAdmission(
  const racing_planning::GateTrackManagerProvenance provenance,
  racing_planning::GateTrackConfig config)
: manager_(provenance, std::move(config))
{
}

racing_planning::GateTrackUpdateDiagnostics
GateTrackEventAdmission::last_successful_update_diagnostics() const noexcept
{
  return manager_.last_successful_update_diagnostics();
}

GateTrackSelectionEvent::GateTrackSelectionEvent(
  GateTrackEventSnapshot event,
  racing_planning::SerpentineSelectionWithOrderedFreshGatePrefix
  selection_result) noexcept
: event_(std::move(event)), selection_result_(std::move(selection_result))
{
}

GateTrackSelectionEvent::GateTrackSelectionEvent(
  GateTrackSelectionEvent && source) noexcept
: event_(std::move(source.event_)),
  selection_result_(std::move(source.selection_result_))
{
}

bool GateTrackSelectionEvent::valid() const noexcept
{
  if (!event_.valid() ||
    !racing_planning::is_valid_serpentine_selection_status_reason_pair(
      selection_result_.selection().status,
      selection_result_.selection().reason))
  {
    return false;
  }
  const bool ready = selection_result_.selection().status ==
    racing_planning::SerpentineSelectionStatus::TargetReady;
  if (!ready) {
    return !selection_result_.selection().active_target.has_value() &&
           !selection_result_.ordered_fresh_gate_prefix().has_value();
  }
  if (!selection_result_.selection().active_target.has_value() ||
    !selection_result_.ordered_fresh_gate_prefix().has_value())
  {
    return false;
  }
  const auto & prefix = *selection_result_.ordered_fresh_gate_prefix();
  const auto & snapshot = event_.snapshot();
  return prefix.tracker_source_instance() ==
           snapshot.tracker_source_instance() &&
         prefix.world_frame_epoch() == snapshot.world_frame_epoch() &&
         prefix.monotonic_clock_epoch() ==
           snapshot.monotonic_clock_epoch() &&
         prefix.batch_revision() == snapshot.batch_revision() &&
         prefix.snapshot_time_s() == snapshot.snapshot_time_s() &&
         prefix.gate_count() > 0U &&
         prefix.gate_count() <=
           racing_planning::OrderedFreshGatePrefix::kMaximumGateCount &&
         same_target(
           prefix.gates()[0U],
           *selection_result_.selection().active_target);
}

const GateTrackEventSnapshot & GateTrackSelectionEvent::event() const noexcept
{
  return event_;
}

const racing_planning::SerpentineSelectionWithOrderedFreshGatePrefix &
GateTrackSelectionEvent::selection_result() const noexcept
{
  return selection_result_;
}

GateTrackSelectionEventBuildResult::GateTrackSelectionEventBuildResult(
  GateTrackSelectionEventBuildResult && source) noexcept
: rejection_reason(source.rejection_reason),
  selected_event(std::move(source.selected_event))
{
  source.rejection_reason =
    GateTrackSelectionEventRejectionReason::InternalInvariantFailure;
  source.selected_event.reset();
}

GateTrackSelectionEventBuildResult try_select_gate_track_event(
  GateTrackEventSnapshot && event,
  racing_planning::SerpentineGateSelector & selector) noexcept
{
  if (!event.valid()) {
    return reject_selection(GateTrackSelectionEventRejectionReason::InvalidEvent);
  }
  auto selection_result = selector.select_with_ordered_fresh_prefix(
    event.snapshot());
  GateTrackSelectionEvent selected{
    std::move(event), std::move(selection_result)};
  if (!selected.valid()) {
    return reject_selection(
      GateTrackSelectionEventRejectionReason::InternalInvariantFailure);
  }
  GateTrackSelectionEventBuildResult result;
  result.rejection_reason = GateTrackSelectionEventRejectionReason::None;
  result.selected_event.emplace(std::move(selected));
  return result;
}

GateTrackEventSnapshotBuildResult try_make_gate_track_event_snapshot(
  const std::string & expected_world_frame_id,
  const std_msgs::msg::Header & world_snapshot_header,
  GateObservationBatchConversionResult && conversion,
  GateTrackEventAdmission & admission) noexcept
{
  if (!conversion.accepted()) {
    return reject(GateTrackEventSnapshotRejectionReason::InvalidConversion);
  }

  try {
    const auto exact_event_time_token = conversion.exact_event_time_token_;
    const auto source_frame_index = conversion.source_frame_index_;
    auto converted_world_frame_id =
      std::move(conversion.converted_world_frame_id_);
    auto batch = std::move(*conversion.batch_);
    conversion.batch_.reset();
    conversion.apertures_.clear();
    conversion.exact_event_time_token_ = 0U;
    conversion.source_frame_index_ = 0U;
    conversion.converted_world_frame_id_.clear();

    if (expected_world_frame_id.empty() || !valid_header(world_snapshot_header)) {
      return reject(GateTrackEventSnapshotRejectionReason::InvalidHeader);
    }
    if (world_snapshot_header.frame_id != expected_world_frame_id ||
      converted_world_frame_id != expected_world_frame_id)
    {
      return reject(GateTrackEventSnapshotRejectionReason::WorldFrameMismatch);
    }
    if (exact_event_time_token == 0U ||
      ros_event_time_token(world_snapshot_header.stamp) != exact_event_time_token)
    {
      return reject(GateTrackEventSnapshotRejectionReason::EventTokenMismatch);
    }
    const double header_time_s = stamp_seconds(world_snapshot_header.stamp);
    if (!std::isfinite(header_time_s) || header_time_s != batch.snapshot_time_s) {
      return reject(GateTrackEventSnapshotRejectionReason::SnapshotTimeMismatch);
    }
    if (admission.compromised_) {
      return reject(GateTrackEventSnapshotRejectionReason::AdmissionCompromised);
    }
    if (admission.has_event_watermark_) {
      const bool frame_equal =
        source_frame_index == admission.last_source_frame_index_;
      const bool stamp_equal =
        world_snapshot_header.stamp.sec == admission.last_event_sec_ &&
        world_snapshot_header.stamp.nanosec == admission.last_event_nanosec_;
      if (frame_equal && stamp_equal) {
        return reject(GateTrackEventSnapshotRejectionReason::SourceEventReplay);
      }
      const bool frame_regressed =
        source_frame_index < admission.last_source_frame_index_;
      const bool stamp_regressed =
        world_snapshot_header.stamp.sec < admission.last_event_sec_ ||
        (world_snapshot_header.stamp.sec == admission.last_event_sec_ &&
        world_snapshot_header.stamp.nanosec < admission.last_event_nanosec_);
      // Frame identity and timestamp are one detector-event identity. Once a
      // watermark exists both dimensions must advance strictly together. A
      // one-dimensional reuse/conflict is not a benign replay: it proves the
      // stream can no longer establish a unique order, so latch fail-closed.
      if (frame_regressed || stamp_regressed || frame_equal || stamp_equal)
      {
        admission.compromised_ = true;
        return reject(GateTrackEventSnapshotRejectionReason::SourceEventRollback);
      }
    }

    // Copy every allocating ROS-owned field before the transactional tracker
    // update. Construction after update is move-only/noexcept, so an envelope
    // allocation failure cannot advance tracker state without returning the
    // matching event.
    std_msgs::msg::Header sealed_header = world_snapshot_header;
    try {
      racing_planning::GateTrackSnapshot snapshot = admission.manager_.update(batch);
      if (!snapshot.valid() || snapshot.snapshot_time_s() != header_time_s) {
        admission.compromised_ = true;
        return reject(GateTrackEventSnapshotRejectionReason::InternalFailure);
      }
      GateTrackEventSnapshot event{
        std::move(sealed_header), exact_event_time_token, source_frame_index,
        std::move(snapshot)};
      GateTrackEventSnapshotBuildResult result;
      result.rejection_reason = GateTrackEventSnapshotRejectionReason::None;
      result.event.emplace(std::move(event));
      admission.has_event_watermark_ = true;
      admission.last_source_frame_index_ = source_frame_index;
      admission.last_event_sec_ = world_snapshot_header.stamp.sec;
      admission.last_event_nanosec_ = world_snapshot_header.stamp.nanosec;
      return result;
    } catch (...) {
      return reject(GateTrackEventSnapshotRejectionReason::TrackerUpdateFailure);
    }
  } catch (...) {
    return reject(GateTrackEventSnapshotRejectionReason::InternalFailure);
  }
}

}  // namespace racing_planning_ros
