#include "racing_planning/turnaround_evidence.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace racing_planning
{
namespace
{

constexpr std::size_t kHardMaximumCorridorCount = 64U;
constexpr std::size_t kHardMaximumTotalHalfSpaces = 1024U;
constexpr double kHardMaximumEvidenceValiditySpanS = 86400.0;

bool finite_vector(const std::array<double, 3> & vector)
{
  return std::all_of(
    vector.begin(), vector.end(),
    [](const double value) {return std::isfinite(value);});
}

bool finite_state(const TrajectoryState & state)
{
  return finite_vector(state.position) && finite_vector(state.velocity) &&
         finite_vector(state.acceleration);
}

bool stamp_is_structurally_valid(
  const EvidenceStamp & stamp, const double maximum_validity_span_s)
{
  const long double validity_span_s =
    static_cast<long double>(stamp.valid_until_s) -
    static_cast<long double>(stamp.valid_from_s);
  return stamp.world_frame_epoch != 0U &&
         stamp.monotonic_time_epoch != 0U && stamp.revision != 0U &&
         std::isfinite(stamp.valid_from_s) &&
         std::isfinite(stamp.valid_until_s) &&
         stamp.valid_from_s < stamp.valid_until_s &&
         std::isfinite(validity_span_s) && validity_span_s > 0.0L &&
         validity_span_s <=
         static_cast<long double>(maximum_validity_span_s);
}

bool stamp_is_current(const EvidenceStamp & stamp, const double now_s)
{
  return stamp.valid_from_s <= now_s && now_s < stamp.valid_until_s;
}

EvidenceCheck make_check(
  const EvidenceCheckStatus status, const EvidenceCheckReason reason)
{
  EvidenceCheck result{};
  result.status = status;
  result.reason = reason;
  return result;
}

EvidenceBinding base_binding(const TurnaroundPlanningEvidence & evidence)
{
  EvidenceBinding binding{};
  binding.world_frame_epoch = evidence.vehicle.stamp.world_frame_epoch;
  binding.monotonic_time_epoch = evidence.vehicle.stamp.monotonic_time_epoch;
  binding.vehicle_revision = evidence.vehicle.stamp.revision;
  binding.terminal_gate_revision = evidence.terminal_gate.stamp.revision;
  binding.locked_gate_id = evidence.terminal_gate.locked_gate_id;
  binding.free_space_revision = evidence.free_space.stamp.revision;
  binding.source_valid_until_s = std::min({
    evidence.vehicle.stamp.valid_until_s,
    evidence.terminal_gate.stamp.valid_until_s,
    evidence.free_space.stamp.valid_until_s});
  return binding;
}

}  // namespace

TurnaroundEvidenceValidator::TurnaroundEvidenceValidator(
  EvidenceValidationConfig config)
: config_(std::move(config))
{
  if (!std::isfinite(config_.maximum_vehicle_state_age_s) ||
    config_.maximum_vehicle_state_age_s <= 0.0 ||
    !std::isfinite(config_.minimum_base_remaining_validity_s) ||
    config_.minimum_base_remaining_validity_s <= 0.0 ||
    !std::isfinite(config_.minimum_directional_remaining_validity_s) ||
    config_.minimum_directional_remaining_validity_s <= 0.0 ||
    !std::isfinite(config_.maximum_evidence_validity_span_s) ||
    config_.maximum_evidence_validity_span_s <= 0.0 ||
    config_.minimum_base_remaining_validity_s >
    config_.maximum_evidence_validity_span_s ||
    config_.minimum_directional_remaining_validity_s >
    config_.maximum_evidence_validity_span_s ||
    config_.maximum_evidence_validity_span_s >
    kHardMaximumEvidenceValiditySpanS ||
    config_.maximum_corridor_count == 0U ||
    config_.maximum_corridor_count > kHardMaximumCorridorCount ||
    config_.maximum_total_half_spaces == 0U ||
    config_.maximum_total_half_spaces > kHardMaximumTotalHalfSpaces)
  {
    throw std::invalid_argument("turnaround evidence validation configuration is invalid");
  }
}

EvidenceCheck TurnaroundEvidenceValidator::check(
  const TurnaroundPlanningEvidence & evidence,
  const EvidenceValidationContext & context) const
{
  const bool has_current_next_revision =
    context.current_next_leg_revision.has_value();
  const bool has_current_next_hypothesis =
    context.current_next_leg_hypothesis_id.has_value();
  if (context.world_frame_epoch == 0U ||
    context.monotonic_time_epoch == 0U ||
    context.current_vehicle_revision == 0U ||
    context.current_terminal_gate_revision == 0U ||
    context.current_free_space_revision == 0U ||
    has_current_next_revision != has_current_next_hypothesis ||
    (has_current_next_revision &&
    (*context.current_next_leg_revision == 0U ||
    *context.current_next_leg_hypothesis_id == 0U)) ||
    !std::isfinite(context.now_s) ||
    !finite_state(evidence.vehicle.state) ||
    !std::isfinite(evidence.vehicle.position_uncertainty_m) ||
    evidence.vehicle.position_uncertainty_m < 0.0 ||
    !std::isfinite(evidence.vehicle.speed_uncertainty_m_s) ||
    evidence.vehicle.speed_uncertainty_m_s < 0.0 ||
    !std::isfinite(evidence.vehicle.acceleration_uncertainty_m_s2) ||
    evidence.vehicle.acceleration_uncertainty_m_s2 < 0.0 ||
    !std::isfinite(evidence.vehicle.yaw_rad) ||
    !std::isfinite(evidence.vehicle.yaw_rate_rad_s) ||
    !std::isfinite(evidence.vehicle.yaw_uncertainty_rad) ||
    evidence.vehicle.yaw_uncertainty_rad < 0.0 ||
    !std::isfinite(evidence.vehicle.yaw_rate_uncertainty_rad_s) ||
    evidence.vehicle.yaw_rate_uncertainty_rad_s < 0.0 ||
    !std::isfinite(evidence.vehicle.sample_time_s) ||
    !finite_vector(evidence.terminal_gate.center_m) ||
    !std::isfinite(evidence.terminal_gate.outbound_heading_rad) ||
    !std::isfinite(evidence.terminal_gate.center_uncertainty_m) ||
    evidence.terminal_gate.center_uncertainty_m < 0.0 ||
    !std::isfinite(evidence.terminal_gate.heading_uncertainty_rad) ||
    evidence.terminal_gate.heading_uncertainty_rad < 0.0 ||
    evidence.terminal_gate.locked_gate_id == 0U ||
    evidence.free_space.parent_locked_gate_id == 0U ||
    evidence.free_space.parent_terminal_gate_revision == 0U ||
    !std::isfinite(evidence.free_space.boundary_uncertainty_m) ||
    evidence.free_space.boundary_uncertainty_m < 0.0 ||
    !stamp_is_structurally_valid(
      evidence.vehicle.stamp, config_.maximum_evidence_validity_span_s) ||
    !stamp_is_structurally_valid(
      evidence.terminal_gate.stamp,
      config_.maximum_evidence_validity_span_s) ||
    !stamp_is_structurally_valid(
      evidence.free_space.stamp,
      config_.maximum_evidence_validity_span_s) ||
    evidence.free_space.corridors.empty())
  {
    return make_check(
      EvidenceCheckStatus::InvalidInput, EvidenceCheckReason::InvalidEvidence);
  }

  if (evidence.free_space.corridors.size() > config_.maximum_corridor_count) {
    return make_check(
      EvidenceCheckStatus::ResourceLimit, EvidenceCheckReason::BudgetExceeded);
  }
  std::size_t total_half_spaces = 0U;
  for (const auto & corridor : evidence.free_space.corridors) {
    if (corridor.empty()) {
      return make_check(
        EvidenceCheckStatus::InvalidInput, EvidenceCheckReason::InvalidEvidence);
    }
    if (total_half_spaces > config_.maximum_total_half_spaces ||
      corridor.size() > config_.maximum_total_half_spaces - total_half_spaces)
    {
      return make_check(
        EvidenceCheckStatus::ResourceLimit, EvidenceCheckReason::BudgetExceeded);
    }
    total_half_spaces += corridor.size();
    for (const auto & half_space : corridor) {
      const double normal_norm = std::hypot(
        half_space.normal[0], half_space.normal[1], half_space.normal[2]);
      if (!finite_vector(half_space.normal) || !std::isfinite(normal_norm) ||
        normal_norm == 0.0 ||
        !std::isfinite(half_space.maximum_projection_m))
      {
        return make_check(
          EvidenceCheckStatus::InvalidInput, EvidenceCheckReason::InvalidEvidence);
      }
    }
  }

  const auto & vehicle_stamp = evidence.vehicle.stamp;
  if (vehicle_stamp.world_frame_epoch != context.world_frame_epoch ||
    evidence.terminal_gate.stamp.world_frame_epoch !=
    vehicle_stamp.world_frame_epoch ||
    evidence.free_space.stamp.world_frame_epoch !=
    vehicle_stamp.world_frame_epoch)
  {
    return make_check(
      EvidenceCheckStatus::StaleOrMismatchedBase,
      EvidenceCheckReason::BaseFrameMismatch);
  }
  if (vehicle_stamp.monotonic_time_epoch != context.monotonic_time_epoch ||
    evidence.terminal_gate.stamp.monotonic_time_epoch !=
    vehicle_stamp.monotonic_time_epoch ||
    evidence.free_space.stamp.monotonic_time_epoch !=
    vehicle_stamp.monotonic_time_epoch)
  {
    return make_check(
      EvidenceCheckStatus::StaleOrMismatchedBase,
      EvidenceCheckReason::BaseClockMismatch);
  }
  if (vehicle_stamp.revision != context.current_vehicle_revision ||
    evidence.terminal_gate.stamp.revision !=
    context.current_terminal_gate_revision ||
    evidence.free_space.stamp.revision != context.current_free_space_revision)
  {
    return make_check(
      EvidenceCheckStatus::StaleOrMismatchedBase,
      EvidenceCheckReason::BaseRevisionMismatch);
  }
  if (evidence.free_space.parent_locked_gate_id !=
    evidence.terminal_gate.locked_gate_id ||
    evidence.free_space.parent_terminal_gate_revision !=
    evidence.terminal_gate.stamp.revision)
  {
    return make_check(
      EvidenceCheckStatus::StaleOrMismatchedBase,
      EvidenceCheckReason::BaseAssociationMismatch);
  }

  EvidenceBinding binding = base_binding(evidence);
  const long double base_remaining_validity_s =
    static_cast<long double>(binding.source_valid_until_s) -
    static_cast<long double>(context.now_s);
  if (!std::isfinite(base_remaining_validity_s) ||
    !stamp_is_current(vehicle_stamp, context.now_s) ||
    !stamp_is_current(evidence.terminal_gate.stamp, context.now_s) ||
    !stamp_is_current(evidence.free_space.stamp, context.now_s) ||
    base_remaining_validity_s <
    static_cast<long double>(config_.minimum_base_remaining_validity_s))
  {
    return make_check(
      EvidenceCheckStatus::StaleOrMismatchedBase,
      EvidenceCheckReason::BaseEvidenceStale);
  }

  const long double vehicle_state_age_s =
    static_cast<long double>(context.now_s) -
    static_cast<long double>(evidence.vehicle.sample_time_s);
  if (evidence.vehicle.sample_time_s < vehicle_stamp.valid_from_s ||
    evidence.vehicle.sample_time_s >= vehicle_stamp.valid_until_s ||
    evidence.vehicle.sample_time_s > context.now_s ||
    !std::isfinite(vehicle_state_age_s) ||
    vehicle_state_age_s >
    static_cast<long double>(config_.maximum_vehicle_state_age_s))
  {
    return make_check(
      EvidenceCheckStatus::StaleOrMismatchedBase,
      EvidenceCheckReason::VehicleStateStale);
  }

  if (!evidence.next_leg) {
    EvidenceCheck result = make_check(
      EvidenceCheckStatus::ReadyForStopCandidateOnly,
      EvidenceCheckReason::NextLegMissing);
    result.binding = binding;
    return result;
  }

  const auto & preview = *evidence.next_leg;
  if (!finite_vector(preview.gate_center_m) ||
    !std::isfinite(preview.approach_heading_rad) ||
    !std::isfinite(preview.center_uncertainty_m) ||
    preview.center_uncertainty_m < 0.0 ||
    !std::isfinite(preview.heading_uncertainty_rad) ||
    preview.heading_uncertainty_rad < 0.0 ||
    preview.parent_locked_gate_id == 0U ||
    preview.parent_terminal_gate_revision == 0U ||
    preview.unique_hypothesis_id == 0U ||
    !stamp_is_structurally_valid(
      preview.stamp, config_.maximum_evidence_validity_span_s))
  {
    EvidenceCheck result = make_check(
      EvidenceCheckStatus::ReadyForStopCandidateOnly,
      EvidenceCheckReason::NextLegInvalid);
    result.binding = binding;
    return result;
  }
  if (preview.stamp.world_frame_epoch != binding.world_frame_epoch) {
    EvidenceCheck result = make_check(
      EvidenceCheckStatus::ReadyForStopCandidateOnly,
      EvidenceCheckReason::NextLegFrameMismatch);
    result.binding = binding;
    return result;
  }
  if (preview.stamp.monotonic_time_epoch != binding.monotonic_time_epoch) {
    EvidenceCheck result = make_check(
      EvidenceCheckStatus::ReadyForStopCandidateOnly,
      EvidenceCheckReason::NextLegClockMismatch);
    result.binding = binding;
    return result;
  }
  if (preview.parent_locked_gate_id !=
    evidence.terminal_gate.locked_gate_id ||
    preview.parent_terminal_gate_revision !=
    evidence.terminal_gate.stamp.revision)
  {
    EvidenceCheck result = make_check(
      EvidenceCheckStatus::ReadyForStopCandidateOnly,
      EvidenceCheckReason::NextLegParentMismatch);
    result.binding = binding;
    return result;
  }
  if (!has_current_next_revision ||
    preview.stamp.revision != *context.current_next_leg_revision ||
    preview.unique_hypothesis_id !=
    *context.current_next_leg_hypothesis_id)
  {
    EvidenceCheck result = make_check(
      EvidenceCheckStatus::ReadyForStopCandidateOnly,
      EvidenceCheckReason::NextLegRevisionMismatch);
    result.binding = binding;
    return result;
  }

  const double directional_valid_until_s = std::min(
    binding.source_valid_until_s, preview.stamp.valid_until_s);
  const long double directional_remaining_validity_s =
    static_cast<long double>(directional_valid_until_s) -
    static_cast<long double>(context.now_s);
  if (!std::isfinite(directional_remaining_validity_s) ||
    !stamp_is_current(preview.stamp, context.now_s) ||
    directional_remaining_validity_s <
    static_cast<long double>(config_.minimum_directional_remaining_validity_s))
  {
    EvidenceCheck result = make_check(
      EvidenceCheckStatus::ReadyForStopCandidateOnly,
      EvidenceCheckReason::NextLegStale);
    result.binding = binding;
    return result;
  }

  binding.next_leg_revision = preview.stamp.revision;
  binding.next_leg_hypothesis_id = preview.unique_hypothesis_id;
  binding.source_valid_until_s = directional_valid_until_s;
  EvidenceCheck result = make_check(
    EvidenceCheckStatus::ReadyForDirectionalCandidate,
    EvidenceCheckReason::None);
  result.binding = binding;
  return result;
}

}  // namespace racing_planning
