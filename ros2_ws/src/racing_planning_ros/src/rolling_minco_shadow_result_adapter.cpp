#include "racing_planning_ros/rolling_minco_shadow_result_adapter.hpp"

#include <racing_planning/canonical_content_id.hpp>
#include <racing_planning/global_spline_minimum_jerk_candidate.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <new>
#include <optional>
#include <string_view>

namespace racing_planning_ros
{
namespace
{

using BackendStatus = racing_planning::GlobalSplineMinimumJerkBuildStatus;
using BuildStatus = racing_planning::RollingMincoShadowBuildStatus;
using Message = racing_interfaces::msg::RollingMincoShadowResult;
using PrefixStopReason = racing_planning::OrderedFreshGatePrefixStopReason;
using RejectionReason = RollingMincoShadowResultRejectionReason;

static_assert(sizeof(std::size_t) <= sizeof(std::uint64_t));
static_assert(racing_planning::OrderedFreshGatePrefix::kMaximumGateCount == 3U);

static_assert(
  static_cast<std::uint8_t>(BuildStatus::UncertifiedCandidateBuilt) ==
  Message::BUILDER_STATUS_UNCERTIFIED_CANDIDATE_BUILT);
static_assert(
  static_cast<std::uint8_t>(BuildStatus::InvalidPrefix) ==
  Message::BUILDER_STATUS_INVALID_PREFIX);
static_assert(
  static_cast<std::uint8_t>(BuildStatus::InvalidEventTimeStart) ==
  Message::BUILDER_STATUS_INVALID_EVENT_TIME_START);
static_assert(
  static_cast<std::uint8_t>(BuildStatus::InvalidCourseHeading) ==
  Message::BUILDER_STATUS_INVALID_COURSE_HEADING);
static_assert(
  static_cast<std::uint8_t>(BuildStatus::InvalidPolicy) ==
  Message::BUILDER_STATUS_INVALID_POLICY);
static_assert(
  static_cast<std::uint8_t>(BuildStatus::TotalDurationLimitExceeded) ==
  Message::BUILDER_STATUS_TOTAL_DURATION_LIMIT_EXCEEDED);
static_assert(
  static_cast<std::uint8_t>(BuildStatus::BackendRequestRejected) ==
  Message::BUILDER_STATUS_BACKEND_REQUEST_REJECTED);
static_assert(
  static_cast<std::uint8_t>(BuildStatus::ResourceLimit) ==
  Message::BUILDER_STATUS_RESOURCE_LIMIT);
static_assert(
  static_cast<std::uint8_t>(BuildStatus::MincoQualityGateRejected) ==
  Message::BUILDER_STATUS_MINCO_QUALITY_GATE_REJECTED);
static_assert(
  static_cast<std::uint8_t>(BuildStatus::NumericalFinalizationFailure) ==
  Message::BUILDER_STATUS_NUMERICAL_FINALIZATION_FAILURE);
static_assert(
  static_cast<std::uint8_t>(BuildStatus::GlobalAssemblyFailed) ==
  Message::BUILDER_STATUS_GLOBAL_ASSEMBLY_FAILED);
static_assert(
  static_cast<std::uint8_t>(BuildStatus::InternalFailure) ==
  Message::BUILDER_STATUS_INTERNAL_FAILURE);

static_assert(
  static_cast<std::uint8_t>(BackendStatus::UncertifiedCandidateBuilt) ==
  Message::GLOBAL_MINCO_STATUS_UNCERTIFIED_CANDIDATE_BUILT);
static_assert(
  static_cast<std::uint8_t>(BackendStatus::InvalidRequest) ==
  Message::GLOBAL_MINCO_STATUS_INVALID_REQUEST);
static_assert(
  static_cast<std::uint8_t>(BackendStatus::ResourceLimit) ==
  Message::GLOBAL_MINCO_STATUS_RESOURCE_LIMIT);
static_assert(
  static_cast<std::uint8_t>(BackendStatus::LegacyQualityGateRejected) ==
  Message::GLOBAL_MINCO_STATUS_LEGACY_QUALITY_GATE_REJECTED);
static_assert(
  static_cast<std::uint8_t>(BackendStatus::NumericalFinalizationFailure) ==
  Message::GLOBAL_MINCO_STATUS_NUMERICAL_FINALIZATION_FAILURE);
static_assert(
  static_cast<std::uint8_t>(BackendStatus::GlobalAssemblyFailed) ==
  Message::GLOBAL_MINCO_STATUS_GLOBAL_ASSEMBLY_FAILED);

static_assert(
  static_cast<std::uint8_t>(PrefixStopReason::CurrentLegEnd) ==
  Message::PREFIX_STOP_REASON_CURRENT_LEG_END);
static_assert(
  static_cast<std::uint8_t>(PrefixStopReason::CapacityReached) ==
  Message::PREFIX_STOP_REASON_CAPACITY_REACHED);
static_assert(
  static_cast<std::uint8_t>(PrefixStopReason::FutureExactTrackAbsent) ==
  Message::PREFIX_STOP_REASON_FUTURE_EXACT_TRACK_ABSENT);
static_assert(
  static_cast<std::uint8_t>(PrefixStopReason::FutureExactTrackIneligible) ==
  Message::PREFIX_STOP_REASON_FUTURE_EXACT_TRACK_INELIGIBLE);
static_assert(
  static_cast<std::uint8_t>(PrefixStopReason::FutureExactTrackUncertain) ==
  Message::PREFIX_STOP_REASON_FUTURE_EXACT_TRACK_UNCERTAIN);
static_assert(
  static_cast<std::uint8_t>(PrefixStopReason::FutureSlotAmbiguous) ==
  Message::PREFIX_STOP_REASON_FUTURE_SLOT_AMBIGUOUS);
static_assert(
  static_cast<std::uint8_t>(PrefixStopReason::CrossSlotConflict) ==
  Message::PREFIX_STOP_REASON_CROSS_SLOT_CONFLICT);
static_assert(
  static_cast<std::uint8_t>(PrefixStopReason::InternalPlanInvariant) ==
  Message::PREFIX_STOP_REASON_INTERNAL_PLAN_INVARIANT);
static_assert(
  static_cast<std::uint8_t>(PrefixStopReason::FutureExactTrackIncompatible) ==
  Message::PREFIX_STOP_REASON_FUTURE_EXACT_TRACK_INCOMPATIBLE);
static_assert(
  static_cast<std::uint8_t>(PrefixStopReason::FutureSlotUnobserved) ==
  Message::PREFIX_STOP_REASON_FUTURE_SLOT_UNOBSERVED);

constexpr std::uint32_t kAllMissingEvidence =
  Message::MISSING_EVIDENCE_PASSAGE_GEOMETRY |
  Message::MISSING_EVIDENCE_VERIFIED_CORRIDOR |
  Message::MISSING_EVIDENCE_CONTINUOUS_RANGE_WITNESS |
  Message::MISSING_EVIDENCE_ORDERED_PASSAGE_WITNESS |
  Message::MISSING_EVIDENCE_TERMINAL_STOP_WITNESS |
  Message::MISSING_EVIDENCE_BRAKING_WITNESS |
  Message::MISSING_EVIDENCE_TRACKING_TUBE |
  Message::MISSING_EVIDENCE_CONTROLLER_PROFILE |
  Message::MISSING_EVIDENCE_FRESHNESS_BINDING |
  Message::MISSING_EVIDENCE_START_CAPTURE;
static_assert(kAllMissingEvidence == 1023U);

RollingMincoShadowResultConversionResult reject(
  const RejectionReason reason) noexcept
{
  return {reason, std::nullopt};
}

bool known_build_status(const BuildStatus status) noexcept
{
  switch (status) {
    case BuildStatus::UncertifiedCandidateBuilt:
    case BuildStatus::InvalidPrefix:
    case BuildStatus::InvalidEventTimeStart:
    case BuildStatus::InvalidCourseHeading:
    case BuildStatus::InvalidPolicy:
    case BuildStatus::TotalDurationLimitExceeded:
    case BuildStatus::BackendRequestRejected:
    case BuildStatus::ResourceLimit:
    case BuildStatus::MincoQualityGateRejected:
    case BuildStatus::NumericalFinalizationFailure:
    case BuildStatus::GlobalAssemblyFailed:
    case BuildStatus::InternalFailure:
      return true;
  }
  return false;
}

bool known_backend_status(const BackendStatus status) noexcept
{
  switch (status) {
    case BackendStatus::UncertifiedCandidateBuilt:
    case BackendStatus::InvalidRequest:
    case BackendStatus::ResourceLimit:
    case BackendStatus::LegacyQualityGateRejected:
    case BackendStatus::NumericalFinalizationFailure:
    case BackendStatus::GlobalAssemblyFailed:
      return true;
  }
  return false;
}

bool known_prefix_stop_reason(const PrefixStopReason reason) noexcept
{
  switch (reason) {
    case PrefixStopReason::CurrentLegEnd:
    case PrefixStopReason::CapacityReached:
    case PrefixStopReason::FutureExactTrackAbsent:
    case PrefixStopReason::FutureExactTrackIneligible:
    case PrefixStopReason::FutureExactTrackUncertain:
    case PrefixStopReason::FutureSlotAmbiguous:
    case PrefixStopReason::CrossSlotConflict:
    case PrefixStopReason::InternalPlanInvariant:
    case PrefixStopReason::FutureExactTrackIncompatible:
    case PrefixStopReason::FutureSlotUnobserved:
      return true;
  }
  return false;
}

bool backend_matches_build(
  const BuildStatus build_status,
  const std::optional<BackendStatus> backend_status) noexcept
{
  switch (build_status) {
    case BuildStatus::UncertifiedCandidateBuilt:
      return backend_status == BackendStatus::UncertifiedCandidateBuilt;
    case BuildStatus::InvalidPrefix:
    case BuildStatus::InvalidEventTimeStart:
    case BuildStatus::InvalidCourseHeading:
    case BuildStatus::InvalidPolicy:
    case BuildStatus::TotalDurationLimitExceeded:
    case BuildStatus::InternalFailure:
      return !backend_status.has_value();
    case BuildStatus::BackendRequestRejected:
      return !backend_status.has_value() ||
             backend_status == BackendStatus::InvalidRequest;
    case BuildStatus::ResourceLimit:
      return !backend_status.has_value() ||
             backend_status == BackendStatus::ResourceLimit;
    case BuildStatus::MincoQualityGateRejected:
      return backend_status == BackendStatus::LegacyQualityGateRejected;
    case BuildStatus::NumericalFinalizationFailure:
      return backend_status == BackendStatus::NumericalFinalizationFailure;
    case BuildStatus::GlobalAssemblyFailed:
      return backend_status == BackendStatus::GlobalAssemblyFailed;
  }
  return false;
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

bool same_prefix(
  const racing_planning::OrderedFreshGatePrefix & left,
  const racing_planning::OrderedFreshGatePrefix & right) noexcept
{
  if (left.tracker_source_instance() != right.tracker_source_instance() ||
    left.world_frame_epoch() != right.world_frame_epoch() ||
    left.monotonic_clock_epoch() != right.monotonic_clock_epoch() ||
    left.batch_revision() != right.batch_revision() ||
    left.snapshot_time_s() != right.snapshot_time_s() ||
    left.completed_gate_count() != right.completed_gate_count() ||
    left.gate_count() != right.gate_count() ||
    left.stop_reason() != right.stop_reason() ||
    left.first_blocked_slot() != right.first_blocked_slot() ||
    left.possible_candidate_count() != right.possible_candidate_count() ||
    left.compatible_candidate_count() != right.compatible_candidate_count() ||
    left.cross_slot_conflict_count() != right.cross_slot_conflict_count())
  {
    return false;
  }
  for (std::size_t index = 0U;
    index < racing_planning::OrderedFreshGatePrefix::kMaximumGateCount; ++index)
  {
    if (!same_target(left.gates()[index], right.gates()[index])) {
      return false;
    }
  }
  return true;
}

bool finite_vector(const std::array<double, 3> & values) noexcept
{
  return std::all_of(
    values.begin(), values.end(), [](const double value) {
      return std::isfinite(value);
    });
}

bool valid_success_candidate(
  const racing_planning::UncertifiedRollingMincoShadowCandidate & candidate,
  const racing_planning::OrderedFreshGatePrefix & event_prefix) noexcept
{
  if (!same_prefix(candidate.source_prefix(), event_prefix)) {
    return false;
  }
  const auto gate_count = event_prefix.gate_count();
  const auto & request = candidate.request();
  const auto & trajectory = candidate.uncertified_minco_candidate().trajectory();
  if (gate_count == 0U ||
    gate_count > racing_planning::OrderedFreshGatePrefix::kMaximumGateCount ||
    request.interior_positions_m.size() != gate_count ||
    request.interior_yaw_states.size() != gate_count ||
    request.piece_durations_s.size() != gate_count + 1U ||
    trajectory.piece_count() != gate_count + 1U ||
    !finite_vector(request.terminal.translation.position) ||
    request.terminal.translation.velocity != std::array<double, 3>{} ||
    request.terminal.translation.acceleration != std::array<double, 3>{} ||
    !std::isfinite(request.terminal.yaw.unwrapped_yaw_rad) ||
    request.terminal.yaw.yaw_rate_rad_s != 0.0 ||
    request.terminal.yaw.yaw_acceleration_rad_s2 != 0.0)
  {
    return false;
  }
  for (std::size_t index = 0U; index < gate_count; ++index) {
    if (request.interior_positions_m[index] !=
      event_prefix.gates()[index].track.center)
    {
      return false;
    }
  }
  return std::all_of(
    request.piece_durations_s.begin(), request.piece_durations_s.end(),
    [](const double duration_s) {
      return std::isfinite(duration_s) && duration_s > 0.0;
    });
}

void fill_prefix(
  Message & message,
  const racing_planning::OrderedFreshGatePrefix & prefix)
{
  message.prefix_gate_count = static_cast<std::uint8_t>(prefix.gate_count());
  for (std::size_t index = 0U; index < prefix.gate_count(); ++index) {
    const auto & target = prefix.gates()[index];
    message.prefix_leg_indices[index] = target.slot.leg_index;
    message.prefix_slot_indices[index] = target.slot.slot_index;
    message.prefix_course_indices[index] = target.slot.course_index;
    message.prefix_source_track_ids[index] = target.track.id;
    message.prefix_geometry_revisions[index] = target.track.geometry_revision;
  }
  message.prefix_stop_reason = static_cast<std::uint8_t>(prefix.stop_reason());
  if (prefix.first_blocked_slot().has_value()) {
    const auto & blocked = *prefix.first_blocked_slot();
    message.has_first_blocked_slot = true;
    message.first_blocked_leg_index = blocked.leg_index;
    message.first_blocked_slot_index = blocked.slot_index;
    message.first_blocked_course_index = blocked.course_index;
    message.possible_candidate_count = prefix.possible_candidate_count();
    message.compatible_candidate_count = prefix.compatible_candidate_count();
    message.cross_slot_conflict_count = prefix.cross_slot_conflict_count();
  }
}

}  // namespace

RollingMincoShadowResultConversionResult
try_make_rolling_minco_shadow_result(
  const GateTrackSelectionEvent & selected_event,
  const racing_planning::RollingMincoShadowBuildResult & build_result,
  const std::uint64_t solver_elapsed_ns) noexcept
{
  if (!selected_event.valid()) {
    return reject(RejectionReason::InvalidSelectedEvent);
  }
  if (!known_build_status(build_result.status)) {
    return reject(RejectionReason::UnknownBuilderStatus);
  }
  if (build_result.backend_status.has_value() &&
    !known_backend_status(*build_result.backend_status))
  {
    return reject(RejectionReason::UnknownBackendStatus);
  }

  const bool success = build_result.status ==
    BuildStatus::UncertifiedCandidateBuilt;
  if (build_result.candidate.has_value() != success) {
    return reject(RejectionReason::CandidatePresenceInvariantViolation);
  }
  if (!backend_matches_build(build_result.status, build_result.backend_status)) {
    return reject(RejectionReason::BackendStatusInvariantViolation);
  }

  const auto & selection = selected_event.selection_result();
  const bool ready = selection.selection().status ==
    racing_planning::SerpentineSelectionStatus::TargetReady;
  if (!ready &&
    (build_result.status != BuildStatus::InvalidPrefix ||
    build_result.backend_status.has_value() || build_result.candidate.has_value()))
  {
    return reject(RejectionReason::NonReadyBuildInvariantViolation);
  }

  const racing_planning::OrderedFreshGatePrefix * event_prefix = nullptr;
  if (ready) {
    if (!selection.ordered_fresh_gate_prefix().has_value()) {
      return reject(RejectionReason::InvalidSelectedEvent);
    }
    event_prefix = &*selection.ordered_fresh_gate_prefix();
    if (!known_prefix_stop_reason(event_prefix->stop_reason())) {
      return reject(RejectionReason::InvalidSelectedEvent);
    }
  }
  if (success && !same_prefix(
      build_result.candidate->source_prefix(), *event_prefix))
  {
    return reject(RejectionReason::CandidatePrefixMismatch);
  }
  if (success && !valid_success_candidate(
      *build_result.candidate, *event_prefix))
  {
    return reject(RejectionReason::CandidateRequestInvariantViolation);
  }

  try {
    Message message;
    message.shadow_only = true;
    message.candidate_only = true;
    message.candidate_state = Message::CANDIDATE_STATE_UNCERTIFIED;
    message.header = selected_event.event().header();
    message.exact_event_time_token =
      selected_event.event().exact_event_time_token();
    const auto & snapshot = selected_event.event().snapshot();
    message.tracker_source_instance = snapshot.tracker_source_instance();
    message.world_frame_epoch = snapshot.world_frame_epoch();
    message.monotonic_clock_epoch = snapshot.monotonic_clock_epoch();
    message.batch_revision = snapshot.batch_revision();
    message.source_frame_index = selected_event.event().source_frame_index();
    message.prefix_stop_reason = Message::PREFIX_STOP_REASON_NOT_AVAILABLE;
    if (event_prefix != nullptr) {
      fill_prefix(message, *event_prefix);
    }
    message.builder_status = static_cast<std::uint8_t>(build_result.status);
    message.global_minco_status = Message::GLOBAL_MINCO_STATUS_NOT_ATTEMPTED;
    if (build_result.backend_status.has_value()) {
      const std::string_view profile =
        racing_planning::global_spline_minimum_jerk_generator_profile_id();
      if (profile.empty() || profile.size() > 160U) {
        return reject(RejectionReason::InternalFailure);
      }
      message.global_minco_profile_id.assign(profile.begin(), profile.end());
      message.global_minco_status =
        static_cast<std::uint8_t>(*build_result.backend_status);
    }

    if (success) {
      const auto & candidate = *build_result.candidate;
      const auto & request = candidate.request();
      message.piece_durations_s.assign(
        request.piece_durations_s.begin(), request.piece_durations_s.end());
      message.terminal_stop_position_m.x =
        request.terminal.translation.position[0U];
      message.terminal_stop_position_m.y =
        request.terminal.translation.position[1U];
      message.terminal_stop_position_m.z =
        request.terminal.translation.position[2U];
      const auto & trajectory =
        candidate.uncertified_minco_candidate().trajectory();
      const std::string_view representation_profile =
        trajectory.representation_profile_id();
      if (representation_profile.empty() || representation_profile.size() > 160U) {
        return reject(RejectionReason::InternalFailure);
      }
      message.trajectory_representation_profile_id.assign(
        representation_profile.begin(), representation_profile.end());
      const auto content_id =
        racing_planning::compute_global_trajectory_content_id(trajectory);
      if (!content_id.has_value()) {
        return reject(RejectionReason::ContentIdUnavailable);
      }
      message.trajectory_content_id_sha256 = content_id->hex();
      if (message.trajectory_content_id_sha256.size() != 64U) {
        return reject(RejectionReason::InternalFailure);
      }
    }

    message.solver_elapsed_ns = solver_elapsed_ns;
    message.missing_evidence_mask = kAllMissingEvidence;
    return {
      RejectionReason::None,
      std::optional<Message>{std::move(message)}};
  } catch (const std::bad_alloc &) {
    return reject(RejectionReason::ResourceLimit);
  } catch (...) {
    return reject(RejectionReason::InternalFailure);
  }
}

}  // namespace racing_planning_ros
