#pragma once

#include "racing_planning/quintic_segment.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace racing_planning
{

struct EvidenceStamp
{
  std::uint64_t world_frame_epoch{0U};
  std::uint64_t monotonic_time_epoch{0U};
  // Source-local revision. It must change whenever any payload field changes
  // and must not be reused within the same pair of epochs.
  std::uint64_t revision{0U};
  // Admissibility interval on the named monotonic clock, not a creation-time
  // interval. Parent causality is represented by explicit parent revisions.
  double valid_from_s{0.0};
  double valid_until_s{0.0};
};

struct VehicleStateEvidence
{
  TrajectoryState state{};
  double position_uncertainty_m{0.0};
  double speed_uncertainty_m_s{0.0};
  double acceleration_uncertainty_m_s2{0.0};
  double yaw_rad{0.0};
  double yaw_rate_rad_s{0.0};
  double yaw_uncertainty_rad{0.0};
  double yaw_rate_uncertainty_rad_s{0.0};
  double sample_time_s{0.0};
  EvidenceStamp stamp{};
};

struct TerminalGateEvidence
{
  std::array<double, 3> center_m{};
  double outbound_heading_rad{0.0};
  double center_uncertainty_m{0.0};
  double heading_uncertainty_rad{0.0};
  std::uint64_t locked_gate_id{0U};
  EvidenceStamp stamp{};
};

struct NextLegPreviewEvidence
{
  std::array<double, 3> gate_center_m{};
  double approach_heading_rad{0.0};
  double center_uncertainty_m{0.0};
  double heading_uncertainty_rad{0.0};
  std::uint64_t parent_locked_gate_id{0U};
  std::uint64_t parent_terminal_gate_revision{0U};
  std::uint64_t unique_hypothesis_id{0U};
  EvidenceStamp stamp{};
};

struct VerifiedCorridorEvidence
{
  std::vector<std::vector<ConvexHalfSpace>> corridors{};
  std::uint64_t parent_locked_gate_id{0U};
  std::uint64_t parent_terminal_gate_revision{0U};
  double boundary_uncertainty_m{0.0};
  EvidenceStamp stamp{};
};

struct TurnaroundPlanningEvidence
{
  VehicleStateEvidence vehicle{};
  TerminalGateEvidence terminal_gate{};
  std::optional<NextLegPreviewEvidence> next_leg{};
  VerifiedCorridorEvidence free_space{};
};

// Supplied from authoritative current frame/clock and source-revision
// registries, independently of the evidence snapshots being validated.
struct EvidenceValidationContext
{
  std::uint64_t world_frame_epoch{0U};
  std::uint64_t monotonic_time_epoch{0U};
  std::uint64_t current_vehicle_revision{0U};
  std::uint64_t current_terminal_gate_revision{0U};
  std::uint64_t current_free_space_revision{0U};
  std::optional<std::uint64_t> current_next_leg_revision{};
  std::optional<std::uint64_t> current_next_leg_hypothesis_id{};
  double now_s{0.0};
};

struct EvidenceValidationConfig
{
  double maximum_vehicle_state_age_s{0.20};
  double minimum_base_remaining_validity_s{0.10};
  double minimum_directional_remaining_validity_s{0.20};
  double maximum_evidence_validity_span_s{3600.0};
  std::size_t maximum_corridor_count{16U};
  std::size_t maximum_total_half_spaces{256U};
};

enum class EvidenceCheckStatus : std::uint8_t
{
  ReadyForDirectionalCandidate,
  // Base inputs may be used to generate and then validate a stop candidate;
  // this status does not claim that any safe stop trajectory already exists.
  ReadyForStopCandidateOnly,
  StaleOrMismatchedBase,
  InvalidInput,
  ResourceLimit,
};

enum class EvidenceCheckReason : std::uint8_t
{
  None,
  NextLegMissing,
  NextLegInvalid,
  NextLegStale,
  NextLegFrameMismatch,
  NextLegClockMismatch,
  NextLegParentMismatch,
  NextLegRevisionMismatch,
  BaseEvidenceStale,
  BaseFrameMismatch,
  BaseClockMismatch,
  BaseRevisionMismatch,
  BaseAssociationMismatch,
  VehicleStateStale,
  InvalidEvidence,
  BudgetExceeded,
};

struct EvidenceBinding
{
  std::uint64_t world_frame_epoch{0U};
  std::uint64_t monotonic_time_epoch{0U};
  std::uint64_t vehicle_revision{0U};
  std::uint64_t terminal_gate_revision{0U};
  std::uint64_t locked_gate_id{0U};
  std::uint64_t free_space_revision{0U};
  std::optional<std::uint64_t> next_leg_revision{};
  std::optional<std::uint64_t> next_leg_hypothesis_id{};
  double source_valid_until_s{0.0};
};

struct EvidenceCheck
{
  EvidenceCheckStatus status{EvidenceCheckStatus::InvalidInput};
  EvidenceCheckReason reason{EvidenceCheckReason::InvalidEvidence};
  EvidenceBinding binding{};
};

// Validates planning evidence only. A successful check is a prerequisite for
// candidate generation and never authorizes motion or gate crossing.
class TurnaroundEvidenceValidator
{
public:
  explicit TurnaroundEvidenceValidator(EvidenceValidationConfig config = {});

  EvidenceCheck check(
    const TurnaroundPlanningEvidence & evidence,
    const EvidenceValidationContext & context) const;

private:
  EvidenceValidationConfig config_{};
};

}  // namespace racing_planning
