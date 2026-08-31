#pragma once

#include "racing_planning/quintic_segment.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace racing_planning
{

struct EvidenceSourceIdentity
{
  // Changes whenever the producing process/profile is restarted or replaced.
  // Revisions are monotonic and never reused within one source instance.
  std::uint64_t source_instance_id{0U};
  std::uint64_t revision{0U};
};

struct EvidenceStamp
{
  std::uint64_t world_frame_epoch{0U};
  std::uint64_t monotonic_time_epoch{0U};
  EvidenceSourceIdentity source{};
  // Admissibility interval on the named monotonic clock, not a creation-time
  // interval. Parent causality is represented by explicit parent source
  // instances and revisions.
  double valid_from_s{0.0};
  double valid_until_s{0.0};
};

enum class GeometryTemporalModel : std::uint8_t
{
  Invalid = 0U,
  // The published fixed-world region is guaranteed safe at every instant in
  // the half-open coverage interval. Moving-scene producers may publish only
  // a conservative fixed-world intersection; exploiting motion requires a
  // separate future time-indexed contract.
  FixedWorldForEntireIntervalV1 = 1U,
};

struct GeometryCoverageInterval
{
  std::uint64_t monotonic_time_epoch{0U};
  double guaranteed_from_s{0.0};
  double guaranteed_until_s{0.0};
  GeometryTemporalModel model{GeometryTemporalModel::Invalid};
};

struct VehicleStateEvidence
{
  std::uint64_t vehicle_instance_id{0U};
  TrajectoryState state{};
  double position_uncertainty_m{0.0};
  double speed_uncertainty_m_s{0.0};
  double acceleration_uncertainty_m_s2{0.0};
  // Nominal angles are canonical in the closed interval [-pi, pi].
  double yaw_rad{0.0};
  double yaw_rate_rad_s{0.0};
  // Nonnegative and no greater than pi.
  double yaw_uncertainty_rad{0.0};
  double yaw_rate_uncertainty_rad_s{0.0};
  double sample_time_s{0.0};
  EvidenceStamp stamp{};
};

struct GuaranteedInnerPrismV1
{
  // Shape adapters output this mathematical proof product; raw circle radius,
  // rectangle dimensions, contours, and class labels never enter the
  // trajectory core. Any static aperture shape may use V1 if it can produce a
  // sufficiently large guaranteed inner prism. Otherwise it fails closed.
  std::array<double, 3> center_m{};
  // Passage-local frame. cross(aperture_unit_axis_u, aperture_unit_axis_v) points
  // along outbound_unit_normal. The validator checks the actual binary vectors;
  // later proofs must not silently replace them with an idealized frame.
  std::array<double, 3> outbound_unit_normal{};
  std::array<double, 3> aperture_unit_axis_u{};
  std::array<double, 3> aperture_unit_axis_v{};
  // This fixed-world prism is
  // {center + d*n + u*axis_u + v*axis_v | each coordinate is within
  // its named bounds}. Every lower bound is strictly negative and every upper
  // bound strictly positive. The producer guarantees that the entire prism is
  // an inner subset of the real open passage for every passage pose/opening
  // admitted by this evidence revision. Perception uncertainty has therefore
  // already been eroded once; the vehicle/tracking tube is NOT yet included.
  double normal_min_offset_m{0.0};
  double normal_max_offset_m{0.0};
  double axis_u_min_offset_m{0.0};
  double axis_u_max_offset_m{0.0};
  double axis_v_min_offset_m{0.0};
  double axis_v_max_offset_m{0.0};
};

struct RobustPlanarSeparator
{
  // Robust separator model used to prove an actual ordered crossing. Every
  // true separator point lies in this radius about the inner prism's center_m,
  // and every true outward normal lies in this angular cone about the inner
  // prism's outbound_unit_normal. The cone is strictly below pi/2 so the
  // outbound sign cannot flip. These fields are not passage erosion inputs.
  double maximum_center_position_error_m{0.0};
  double maximum_outbound_normal_error_rad{0.0};
};

struct CertifiedPlanarPassageEvidence
{
  GuaranteedInnerPrismV1 guaranteed_inner{};
  RobustPlanarSeparator separator{};
  std::uint64_t locked_passage_id{0U};
  EvidenceStamp stamp{};
  GeometryCoverageInterval geometry_coverage{};
};

struct NextLegPreviewEvidence
{
  std::array<double, 3> passage_center_m{};
  // Canonical in the closed interval [-pi, pi].
  double approach_heading_rad{0.0};
  double center_uncertainty_m{0.0};
  double heading_uncertainty_rad{0.0};
  std::uint64_t parent_locked_passage_id{0U};
  std::uint64_t parent_terminal_passage_source_instance_id{0U};
  std::uint64_t parent_terminal_passage_revision{0U};
  std::uint64_t unique_hypothesis_id{0U};
  EvidenceStamp stamp{};
  GeometryCoverageInterval geometry_coverage{};
};

struct VerifiedCorridorEvidence
{
  std::vector<std::vector<ConvexHalfSpace>> corridors{};
  std::uint64_t parent_locked_passage_id{0U};
  std::uint64_t parent_terminal_passage_source_instance_id{0U};
  std::uint64_t parent_terminal_passage_revision{0U};
  // Outward-summed with the airframe and position-tracking radii before use.
  double boundary_uncertainty_m{0.0};
  EvidenceStamp stamp{};
  GeometryCoverageInterval geometry_coverage{};
};

enum class GuaranteedBrakingModel : std::uint8_t
{
  Invalid = 0U,
  // The physical closed-loop profile guarantees a bound on actual vehicle
  // center-of-mass path length, independent of braking direction. During
  // actuation delay plus brake build-up, speed magnitude can increase at no
  // more than maximum_forward_acceleration_before_braking_m_s2. After full
  // brake authority is established, speed magnitude decreases at no less
  // than guaranteed_braking_deceleration_m_s2 until zero. This supports a
  // conservative spherical reachable-set proof; it is not an axis-specific
  // acceleration claim and does not imply that braking follows gate normal.
  ScalarSpeedPathLengthBoundV1 = 1U,
};

struct MotionSafetyEnvelopeEvidence
{
  // End-to-end physical guarantees, not desired limits. The profile includes
  // the airframe, estimator, controller, actuators, and operating mode. Its
  // source must revoke the execution lease whenever admitted disturbance or
  // health conditions no longer hold. The start admission and trajectory
  // certifier conservatively add state/tracking errors before comparing against
  // the certified speed, acceleration, and yaw-rate domain.
  std::uint64_t vehicle_instance_id{0U};
  std::uint64_t closed_loop_configuration_id{0U};
  std::uint64_t operating_mode_id{0U};
  double maximum_certified_trajectory_duration_s{0.0};
  double maximum_certified_speed_m_s{0.0};
  double maximum_certified_acceleration_m_s2{0.0};
  double maximum_certified_jerk_m_s3{0.0};
  double maximum_certified_yaw_rate_rad_s{0.0};
  double maximum_certified_yaw_acceleration_rad_s2{0.0};
  double airframe_bounding_radius_m{0.0};
  double maximum_position_tracking_error_m{0.0};
  double maximum_speed_tracking_error_m_s{0.0};
  double maximum_acceleration_tracking_error_m_s2{0.0};
  double maximum_yaw_tracking_error_rad{0.0};
  double maximum_yaw_rate_tracking_error_rad_s{0.0};
  GuaranteedBrakingModel guaranteed_braking_model{
    GuaranteedBrakingModel::Invalid};
  double maximum_actuation_delay_s{0.0};
  double maximum_brake_build_up_s{0.0};
  double maximum_forward_acceleration_before_braking_m_s2{0.0};
  double guaranteed_braking_deceleration_m_s2{0.0};
  EvidenceStamp stamp{};
};

// Raw admission input only. Candidate generators must consume the validator's
// admitted product below, never this producer-populated type directly. Keeping
// the preview out of the base input makes the stop branch structurally
// preview-independent.
struct BaseTurnaroundPlanningEvidence
{
  VehicleStateEvidence vehicle{};
  CertifiedPlanarPassageEvidence terminal_passage{};
  VerifiedCorridorEvidence free_space{};
  MotionSafetyEnvelopeEvidence motion_envelope{};
};

// Admission wrapper only. A directional generator must receive a separately
// validated next-leg dependency together with the base evidence.
struct TurnaroundPlanningEvidence : BaseTurnaroundPlanningEvidence
{
  std::optional<NextLegPreviewEvidence> next_leg{};
};

struct NextLegEvidenceIdentity
{
  EvidenceSourceIdentity source{};
  std::uint64_t hypothesis_id{0U};
};

// Supplied from authoritative current frame/clock and source registries,
// independently of the evidence snapshots being admitted for planning.
struct EvidenceValidationContext
{
  std::uint64_t world_frame_epoch{0U};
  std::uint64_t monotonic_time_epoch{0U};
  EvidenceSourceIdentity current_vehicle{};
  EvidenceSourceIdentity current_terminal_passage{};
  EvidenceSourceIdentity current_free_space{};
  EvidenceSourceIdentity current_motion_envelope{};
  std::optional<NextLegEvidenceIdentity> current_next_leg{};
  std::uint64_t active_vehicle_instance_id{0U};
  std::uint64_t active_closed_loop_configuration_id{0U};
  std::uint64_t active_operating_mode_id{0U};
  double now_s{0.0};
};

struct EvidenceValidationConfig
{
  double maximum_vehicle_state_age_s{0.20};
  // Applies to passage/corridor/motion-profile inputs, not the high-rate initial
  // vehicle sample. Adoption captures a newer vehicle state into the candidate.
  double minimum_environment_remaining_validity_s{0.10};
  double minimum_directional_remaining_validity_s{0.20};
  double maximum_evidence_validity_span_s{3600.0};
  std::size_t maximum_corridor_count{16U};
  std::size_t maximum_total_half_spaces{256U};
  double minimum_passage_extent_m{1.0e-4};
  double maximum_passage_extent_m{100.0};
  double maximum_absolute_world_coordinate_m{1000.0};
  // Independent trust-store cap for the optimistic braking guarantee. A motion
  // profile cannot enlarge this value by self-declaring a broader domain.
  double maximum_trusted_braking_deceleration_m_s2{20.0};
};

enum class EvidenceCheckStatus : std::uint8_t
{
  // Inputs may be used to generate and validate a directional candidate; no
  // passage-topology, corridor, or dynamics witness exists merely from this value.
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

struct PlanningEvidenceBinding
{
  // Full per-source provenance. No aggregate expiry is exposed: candidate
  // latest-start calculation depends on duration and each source's last use.
  // The vehicle stamp is an initial-condition provenance only, not an
  // adoption/execution revision lock.
  EvidenceStamp initial_vehicle_state_stamp{};
  EvidenceStamp terminal_passage_stamp{};
  GeometryCoverageInterval terminal_passage_geometry_coverage{};
  std::uint64_t locked_passage_id{0U};
  EvidenceStamp free_space_stamp{};
  GeometryCoverageInterval free_space_geometry_coverage{};
  EvidenceStamp motion_envelope_stamp{};
  std::uint64_t vehicle_instance_id{0U};
  std::uint64_t closed_loop_configuration_id{0U};
  std::uint64_t operating_mode_id{0U};
};

struct NextLegEvidenceBinding
{
  // Present only for a candidate that actually uses next-leg geometry.
  EvidenceStamp next_leg_stamp{};
  GeometryCoverageInterval next_leg_geometry_coverage{};
  std::uint64_t next_leg_hypothesis_id{0U};
};

struct CandidateEvidenceBindings
{
  // Store this compound object as part of the candidate/proof. Never detach a
  // next-leg binding and attach it to a different base provenance set.
  PlanningEvidenceBinding base{};
  std::optional<NextLegEvidenceBinding> next_leg{};
};

class TurnaroundEvidenceValidator;

// Non-forgeable proof products for downstream candidate generators. Their
// constructors are private to the validator; callers may copy a successful
// admission but cannot construct one from unchecked producer evidence.
class AdmittedBaseTurnaroundEvidence final
{
public:
  AdmittedBaseTurnaroundEvidence(
    const AdmittedBaseTurnaroundEvidence &) = default;
  AdmittedBaseTurnaroundEvidence & operator=(
    const AdmittedBaseTurnaroundEvidence &) = default;

  const BaseTurnaroundPlanningEvidence & evidence() const noexcept
  {
    return evidence_;
  }

  const PlanningEvidenceBinding & binding() const noexcept
  {
    return binding_;
  }

private:
  friend class TurnaroundEvidenceValidator;

  AdmittedBaseTurnaroundEvidence(
    const BaseTurnaroundPlanningEvidence & evidence,
    const PlanningEvidenceBinding & binding)
  : evidence_(evidence), binding_(binding) {}

  BaseTurnaroundPlanningEvidence evidence_{};
  PlanningEvidenceBinding binding_{};
};

class AdmittedDirectionalTurnaroundEvidence final
{
public:
  AdmittedDirectionalTurnaroundEvidence(
    const AdmittedDirectionalTurnaroundEvidence &) = default;
  AdmittedDirectionalTurnaroundEvidence & operator=(
    const AdmittedDirectionalTurnaroundEvidence &) = default;

  const BaseTurnaroundPlanningEvidence & base_evidence() const noexcept
  {
    return base_evidence_;
  }

  const NextLegPreviewEvidence & next_leg_evidence() const noexcept
  {
    return next_leg_evidence_;
  }

  const CandidateEvidenceBindings & bindings() const noexcept
  {
    return bindings_;
  }

private:
  friend class TurnaroundEvidenceValidator;

  AdmittedDirectionalTurnaroundEvidence(
    const BaseTurnaroundPlanningEvidence & base_evidence,
    const NextLegPreviewEvidence & next_leg_evidence,
    const CandidateEvidenceBindings & bindings)
  : base_evidence_(base_evidence),
    next_leg_evidence_(next_leg_evidence),
    bindings_(bindings) {}

  BaseTurnaroundPlanningEvidence base_evidence_{};
  NextLegPreviewEvidence next_leg_evidence_{};
  CandidateEvidenceBindings bindings_{};
};

// Execution-lease inputs and adoption authority are deliberately absent from
// this admission layer. The future atomic adoption validator must introduce a
// separately sealed product that binds exact snapshots, clock/frame epochs,
// revocation generations, and the complete absolute execution-plus-guard
// window. No public aggregate may be treated as execution authorization.

struct EvidenceCheck
{
  EvidenceCheckStatus status{EvidenceCheckStatus::InvalidInput};
  EvidenceCheckReason reason{EvidenceCheckReason::InvalidEvidence};
  // Diagnostic only. Downstream generators take one of the sealed products.
  CandidateEvidenceBindings bindings{};
  std::optional<AdmittedBaseTurnaroundEvidence> admitted_base{};
  std::optional<AdmittedDirectionalTurnaroundEvidence> admitted_directional{};
};

// Admits one internally consistent planning snapshot. It may require the
// vehicle revision to equal the latest sample at this instant. Candidate
// adoption is a different operation: it checks the latest vehicle sample
// against a certified start capture tube and atomically acquires execution
// leases, without requiring the original vehicle revision to remain latest.
// A successful check never authorizes motion or passage crossing.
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
