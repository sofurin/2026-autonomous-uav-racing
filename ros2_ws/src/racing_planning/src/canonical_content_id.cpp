#include "racing_planning/canonical_content_id.hpp"

#include "canonical_sha256.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace racing_planning
{
namespace
{

constexpr std::string_view kCanonicalMagic{
  "racing-planning-canonical-content-id"};
constexpr std::uint64_t kGlobalTrajectorySchemaVersion = 1U;
constexpr std::uint64_t kContinuousWitnessSchemaVersion = 1U;
constexpr std::uint64_t kBaseEvidenceSchemaVersion = 2U;
constexpr std::uint64_t kDirectionalEvidenceSchemaVersion = 2U;
constexpr std::string_view kGlobalTrajectoryDomain{"global-trajectory"};
constexpr std::string_view kContinuousWitnessDomain{
  "global-spline-continuous-witness"};
constexpr std::string_view kBaseEvidenceDomain{"base-evidence-snapshot"};
constexpr std::string_view kDirectionalEvidenceDomain{
  "directional-evidence-snapshot"};
constexpr std::uint64_t kBinary64ExponentMask = 0x7ff0000000000000ULL;
constexpr std::uint64_t kBinary64OneBits = 0x3ff0000000000000ULL;

static_assert(sizeof(std::size_t) <= sizeof(std::uint64_t));

bool binary64_and_uint64_layouts_match() noexcept
{
  if constexpr (sizeof(double) != sizeof(std::uint64_t)) {
    return false;
  } else {
    constexpr double one = 1.0;
    std::uint64_t bits = 0U;
    std::memcpy(&bits, &one, sizeof(bits));
    return bits == kBinary64OneBits;
  }
}

class CanonicalEncoder final
{
public:
  bool begin(
    const std::string_view domain, const std::uint64_t schema_version) noexcept
  {
    // Every schema begins with the raw, fixed ASCII magic, followed by a u64-length-
    // prefixed object domain and the u64 schema version. Every integer and
    // length below is big-endian; every binary64 is its raw big-endian bit
    // pattern. Arrays and vectors are emitted in declaration order.
    return append_raw(kCanonicalMagic) && append_string(domain) &&
           append_u64(schema_version);
  }

  bool append_u64(const std::uint64_t value) noexcept
  {
    std::array<std::uint8_t, 8> bytes{};
    for (std::size_t index = 0U; index < bytes.size(); ++index) {
      const std::size_t shift = (bytes.size() - 1U - index) * 8U;
      bytes[index] = static_cast<std::uint8_t>(value >> shift);
    }
    return append_raw(bytes.data(), bytes.size());
  }

  bool append_size(const std::size_t value) noexcept
  {
    return append_u64(static_cast<std::uint64_t>(value));
  }

  bool append_double(const double value) noexcept
  {
    if constexpr (
      sizeof(double) != sizeof(std::uint64_t) ||
      !std::numeric_limits<double>::is_iec559 ||
      std::numeric_limits<double>::digits != 53 ||
      std::numeric_limits<double>::max_exponent != 1024)
    {
      return fail();
    } else {
      // IEC 60559 does not by itself require floating words and uint64 words
      // to use the same in-memory order. The raw-bit encoder deliberately
      // fails closed on mixed-order layouts instead of emitting a different
      // wire identity or misclassifying a non-finite value.
      if (!binary64_and_uint64_layouts_match()) {
        return fail();
      }
      std::uint64_t bits = 0U;
      std::memcpy(&bits, &value, sizeof(bits));
      if ((bits & kBinary64ExponentMask) == kBinary64ExponentMask) {
        return fail();
      }
      return append_u64(bits);
    }
  }

  bool append_string(const std::string_view value) noexcept
  {
    return append_size(value.size()) && append_raw(value);
  }

  bool append_digest(const std::array<std::uint8_t, 32> & digest) noexcept
  {
    return append_size(digest.size()) &&
           append_raw(digest.data(), digest.size());
  }

  std::optional<std::array<std::uint8_t, 32>> finish() noexcept
  {
    if (!valid_) {
      return std::nullopt;
    }
    return sha256_.finish();
  }

private:
  bool append_raw(const std::string_view value) noexcept
  {
    if (!valid_) {
      return false;
    }
    if (!sha256_.update(
        reinterpret_cast<const std::uint8_t *>(value.data()), value.size()))
    {
      return fail();
    }
    return true;
  }

  bool append_raw(const std::uint8_t * data, const std::size_t size) noexcept
  {
    if (!valid_) {
      return false;
    }
    if (!sha256_.update(data, size)) {
      return fail();
    }
    return true;
  }

  bool fail() noexcept
  {
    valid_ = false;
    return false;
  }

  detail::CanonicalSha256 sha256_{};
  bool valid_{true};
};

bool append_vector3(
  CanonicalEncoder & encoder, const std::array<double, 3> & vector) noexcept
{
  if (!encoder.append_size(vector.size())) {
    return false;
  }
  for (const double value : vector) {
    if (!encoder.append_double(value)) {
      return false;
    }
  }
  return true;
}

bool append_trajectory_state(
  CanonicalEncoder & encoder, const TrajectoryState & state) noexcept
{
  return append_vector3(encoder, state.position) &&
         append_vector3(encoder, state.velocity) &&
         append_vector3(encoder, state.acceleration);
}

bool append_yaw_state(
  CanonicalEncoder & encoder, const YawState & state) noexcept
{
  return encoder.append_double(state.unwrapped_yaw_rad) &&
         encoder.append_double(state.yaw_rate_rad_s) &&
         encoder.append_double(state.yaw_acceleration_rad_s2);
}

bool append_quintic_knot(
  CanonicalEncoder & encoder, const QuinticKnot & knot) noexcept
{
  return append_trajectory_state(encoder, knot.translation) &&
         append_yaw_state(encoder, knot.yaw);
}

bool append_translation_controls(
  CanonicalEncoder & encoder,
  const std::vector<GlobalQuinticBsplineTrajectory::TranslationControlPoint> &
  controls) noexcept
{
  if (!encoder.append_size(controls.size())) {
    return false;
  }
  for (const auto & control : controls) {
    if (!append_vector3(encoder, control)) {
      return false;
    }
  }
  return true;
}

bool append_scalar_controls(
  CanonicalEncoder & encoder, const std::vector<double> & controls) noexcept
{
  if (!encoder.append_size(controls.size())) {
    return false;
  }
  for (const double control : controls) {
    if (!encoder.append_double(control)) {
      return false;
    }
  }
  return true;
}

bool append_global_trajectory(
  CanonicalEncoder & encoder,
  const GlobalQuinticBsplineTrajectory & trajectory)
{
  // The evaluator's internal knot vectors are not independently mutable:
  // this representation profile derives them deterministically from these
  // encoded breaks and the fixed translation/yaw multiplicity rules. Encoding
  // them again would create two canonical sources for the same state.
  if (!encoder.append_string(trajectory.representation_profile_id())) {
    return false;
  }
  if (trajectory.piece_count() == std::numeric_limits<std::size_t>::max()) {
    return false;
  }
  const std::size_t break_count = trajectory.piece_count() + 1U;
  if (!encoder.append_size(break_count)) {
    return false;
  }
  for (std::size_t index = 0U; index < break_count; ++index) {
    if (!encoder.append_double(trajectory.break_time_s(index))) {
      return false;
    }
  }
  return append_translation_controls(
    encoder, trajectory.translation_control_points_m()) &&
         append_scalar_controls(encoder, trajectory.yaw_control_points_rad()) &&
         append_translation_controls(
    encoder, trajectory.translation_velocity_control_points_m_s()) &&
         append_translation_controls(
    encoder, trajectory.translation_acceleration_control_points_m_s2()) &&
         append_scalar_controls(
    encoder, trajectory.yaw_rate_control_points_rad_s()) &&
         append_scalar_controls(
    encoder, trajectory.yaw_acceleration_control_points_rad_s2()) &&
         append_quintic_knot(encoder, trajectory.realized_start_knot()) &&
         append_quintic_knot(encoder, trajectory.realized_terminal_knot());
}

bool append_half_space(
  CanonicalEncoder & encoder, const ConvexHalfSpace & half_space) noexcept
{
  return append_vector3(encoder, half_space.normal) &&
         encoder.append_double(half_space.maximum_projection_m);
}

bool append_corridor_union(
  CanonicalEncoder & encoder,
  const std::vector<std::vector<ConvexHalfSpace>> & corridors) noexcept
{
  if (!encoder.append_size(corridors.size())) {
    return false;
  }
  for (const auto & corridor : corridors) {
    if (!encoder.append_size(corridor.size())) {
      return false;
    }
    for (const auto & half_space : corridor) {
      if (!append_half_space(encoder, half_space)) {
        return false;
      }
    }
  }
  return true;
}

bool append_assigned_corridor_indices(
  CanonicalEncoder & encoder,
  const std::vector<std::size_t> & indices) noexcept
{
  if (!encoder.append_size(indices.size())) {
    return false;
  }
  for (const std::size_t index : indices) {
    if (!encoder.append_size(index)) {
      return false;
    }
  }
  return true;
}

bool append_continuous_requirements(
  CanonicalEncoder & encoder,
  const GlobalSplineContinuousRequirements & requirements) noexcept
{
  return encoder.append_double(requirements.maximum_trajectory_duration_s) &&
         encoder.append_double(
    requirements.maximum_translational_speed_m_s) &&
         encoder.append_double(
    requirements.maximum_translational_acceleration_m_s2) &&
         encoder.append_double(
    requirements.maximum_stored_acceleration_field_rate_m_s3) &&
         encoder.append_double(
    requirements.maximum_ideal_position_jerk_m_s3) &&
         encoder.append_double(requirements.maximum_yaw_rate_rad_s) &&
         encoder.append_double(
    requirements.maximum_yaw_acceleration_rad_s2) &&
         encoder.append_double(
    requirements.maximum_velocity_consistency_error_m_s) &&
         encoder.append_double(
    requirements.maximum_acceleration_consistency_error_m_s2) &&
         encoder.append_double(
    requirements.maximum_yaw_rate_consistency_error_rad_s) &&
         encoder.append_double(
    requirements.maximum_yaw_acceleration_consistency_error_rad_s2) &&
         encoder.append_double(requirements.corridor_clearance_m);
}

bool append_continuous_work_limits(
  CanonicalEncoder & encoder,
  const GlobalSplineContinuousWorkLimits & work_limits) noexcept
{
  return encoder.append_size(work_limits.maximum_span_count) &&
         encoder.append_size(work_limits.maximum_corridor_count) &&
         encoder.append_size(work_limits.maximum_total_half_spaces) &&
         encoder.append_size(work_limits.maximum_span_corridor_checks) &&
         encoder.append_size(work_limits.maximum_half_space_projections);
}

bool append_continuous_bounds(
  CanonicalEncoder & encoder,
  const GlobalSplineContinuousBounds & bounds) noexcept
{
  return encoder.append_double(
    bounds.maximum_returned_velocity_field_norm_m_s) &&
         encoder.append_double(
    bounds.maximum_ideal_velocity_field_norm_m_s) &&
         encoder.append_double(
    bounds.maximum_returned_acceleration_field_norm_m_s2) &&
         encoder.append_double(
    bounds.maximum_ideal_acceleration_field_norm_m_s2) &&
         encoder.append_double(
    bounds.maximum_stored_acceleration_field_rate_norm_m_s3) &&
         encoder.append_double(
    bounds.maximum_ideal_position_jerk_norm_m_s3) &&
         encoder.append_double(
    bounds.maximum_returned_yaw_rate_field_abs_rad_s) &&
         encoder.append_double(
    bounds.maximum_ideal_yaw_rate_field_abs_rad_s) &&
         encoder.append_double(
    bounds.maximum_returned_yaw_acceleration_field_abs_rad_s2) &&
         encoder.append_double(
    bounds.maximum_ideal_yaw_acceleration_field_abs_rad_s2) &&
         encoder.append_double(
    bounds.maximum_velocity_consistency_error_m_s) &&
         encoder.append_double(
    bounds.maximum_acceleration_consistency_error_m_s2) &&
         encoder.append_double(
    bounds.maximum_yaw_rate_consistency_error_rad_s) &&
         encoder.append_double(
    bounds.maximum_yaw_acceleration_consistency_error_rad_s2);
}

bool append_source_identity(
  CanonicalEncoder & encoder,
  const EvidenceSourceIdentity & identity) noexcept
{
  return encoder.append_u64(identity.source_instance_id) &&
         encoder.append_u64(identity.revision);
}

bool append_stamp(
  CanonicalEncoder & encoder, const EvidenceStamp & stamp) noexcept
{
  return encoder.append_u64(stamp.world_frame_epoch) &&
         encoder.append_u64(stamp.monotonic_time_epoch) &&
         append_source_identity(encoder, stamp.source) &&
         encoder.append_double(stamp.valid_from_s) &&
         encoder.append_double(stamp.valid_until_s);
}

bool append_geometry_coverage(
  CanonicalEncoder & encoder,
  const GeometryCoverageInterval & coverage) noexcept
{
  return encoder.append_u64(coverage.monotonic_time_epoch) &&
         encoder.append_double(coverage.guaranteed_from_s) &&
         encoder.append_double(coverage.guaranteed_until_s) &&
         encoder.append_u64(static_cast<std::uint64_t>(coverage.model));
}

bool append_vehicle_evidence(
  CanonicalEncoder & encoder, const VehicleStateEvidence & vehicle) noexcept
{
  return encoder.append_u64(vehicle.vehicle_instance_id) &&
         append_trajectory_state(encoder, vehicle.state) &&
         encoder.append_double(vehicle.position_uncertainty_m) &&
         encoder.append_double(vehicle.speed_uncertainty_m_s) &&
         encoder.append_double(vehicle.acceleration_uncertainty_m_s2) &&
         encoder.append_double(vehicle.yaw_rad) &&
         encoder.append_double(vehicle.yaw_rate_rad_s) &&
         encoder.append_double(vehicle.yaw_uncertainty_rad) &&
         encoder.append_double(vehicle.yaw_rate_uncertainty_rad_s) &&
         encoder.append_double(vehicle.sample_time_s) &&
         append_stamp(encoder, vehicle.stamp);
}

bool append_inner_prism(
  CanonicalEncoder & encoder, const GuaranteedInnerPrismV1 & prism) noexcept
{
  return append_vector3(encoder, prism.center_m) &&
         append_vector3(encoder, prism.outbound_unit_normal) &&
         append_vector3(encoder, prism.aperture_unit_axis_u) &&
         append_vector3(encoder, prism.aperture_unit_axis_v) &&
         encoder.append_double(prism.normal_min_offset_m) &&
         encoder.append_double(prism.normal_max_offset_m) &&
         encoder.append_double(prism.axis_u_min_offset_m) &&
         encoder.append_double(prism.axis_u_max_offset_m) &&
         encoder.append_double(prism.axis_v_min_offset_m) &&
         encoder.append_double(prism.axis_v_max_offset_m);
}

bool append_terminal_passage(
  CanonicalEncoder & encoder,
  const CertifiedPlanarPassageEvidence & passage) noexcept
{
  return append_inner_prism(encoder, passage.guaranteed_inner) &&
         encoder.append_double(
    passage.separator.maximum_center_position_error_m) &&
         encoder.append_double(
    passage.separator.maximum_outbound_normal_error_rad) &&
         encoder.append_u64(passage.locked_passage_id) &&
         append_stamp(encoder, passage.stamp) &&
         append_geometry_coverage(encoder, passage.geometry_coverage);
}

bool append_next_leg_evidence(
  CanonicalEncoder & encoder,
  const NextLegPreviewEvidence & next_leg) noexcept
{
  return append_vector3(encoder, next_leg.passage_center_m) &&
         encoder.append_double(next_leg.approach_heading_rad) &&
         encoder.append_double(next_leg.center_uncertainty_m) &&
         encoder.append_double(next_leg.heading_uncertainty_rad) &&
         encoder.append_u64(next_leg.parent_locked_passage_id) &&
         encoder.append_u64(
    next_leg.parent_terminal_passage_source_instance_id) &&
         encoder.append_u64(next_leg.parent_terminal_passage_revision) &&
         encoder.append_u64(next_leg.unique_hypothesis_id) &&
         append_stamp(encoder, next_leg.stamp) &&
         append_geometry_coverage(encoder, next_leg.geometry_coverage);
}

bool append_free_space_evidence(
  CanonicalEncoder & encoder,
  const VerifiedCorridorEvidence & free_space) noexcept
{
  return append_corridor_union(encoder, free_space.corridors) &&
         encoder.append_u64(free_space.parent_locked_passage_id) &&
         encoder.append_u64(
    free_space.parent_terminal_passage_source_instance_id) &&
         encoder.append_u64(
    free_space.parent_terminal_passage_revision) &&
         encoder.append_double(free_space.boundary_uncertainty_m) &&
         append_stamp(encoder, free_space.stamp) &&
         append_geometry_coverage(encoder, free_space.geometry_coverage);
}

bool append_motion_envelope(
  CanonicalEncoder & encoder,
  const MotionSafetyEnvelopeEvidence & envelope) noexcept
{
  return encoder.append_u64(envelope.vehicle_instance_id) &&
         encoder.append_u64(envelope.closed_loop_configuration_id) &&
         encoder.append_u64(envelope.operating_mode_id) &&
         encoder.append_double(
    envelope.maximum_certified_trajectory_duration_s) &&
         encoder.append_double(envelope.maximum_certified_speed_m_s) &&
         encoder.append_double(
    envelope.maximum_certified_acceleration_m_s2) &&
         encoder.append_double(envelope.maximum_certified_jerk_m_s3) &&
         encoder.append_double(envelope.maximum_certified_yaw_rate_rad_s) &&
         encoder.append_double(
    envelope.maximum_certified_yaw_acceleration_rad_s2) &&
         encoder.append_double(envelope.airframe_bounding_radius_m) &&
         encoder.append_double(envelope.maximum_position_tracking_error_m) &&
         encoder.append_double(envelope.maximum_speed_tracking_error_m_s) &&
         encoder.append_double(
    envelope.maximum_acceleration_tracking_error_m_s2) &&
         encoder.append_double(envelope.maximum_yaw_tracking_error_rad) &&
         encoder.append_double(
    envelope.maximum_yaw_rate_tracking_error_rad_s) &&
         encoder.append_u64(
    static_cast<std::uint64_t>(envelope.guaranteed_braking_model)) &&
         encoder.append_double(envelope.maximum_actuation_delay_s) &&
         encoder.append_double(envelope.maximum_brake_build_up_s) &&
         encoder.append_double(
    envelope.maximum_forward_acceleration_before_braking_m_s2) &&
         encoder.append_double(
    envelope.guaranteed_braking_deceleration_m_s2) &&
         append_stamp(encoder, envelope.stamp);
}

bool append_base_evidence(
  CanonicalEncoder & encoder,
  const BaseTurnaroundPlanningEvidence & evidence) noexcept
{
  return append_vehicle_evidence(encoder, evidence.vehicle) &&
         append_terminal_passage(encoder, evidence.terminal_passage) &&
         append_free_space_evidence(encoder, evidence.free_space) &&
         append_motion_envelope(encoder, evidence.motion_envelope);
}

bool append_planning_binding(
  CanonicalEncoder & encoder,
  const PlanningEvidenceBinding & binding) noexcept
{
  return append_stamp(encoder, binding.initial_vehicle_state_stamp) &&
         append_stamp(encoder, binding.terminal_passage_stamp) &&
         append_geometry_coverage(
    encoder, binding.terminal_passage_geometry_coverage) &&
         encoder.append_u64(binding.locked_passage_id) &&
         append_stamp(encoder, binding.free_space_stamp) &&
         append_geometry_coverage(
    encoder, binding.free_space_geometry_coverage) &&
         append_stamp(encoder, binding.motion_envelope_stamp) &&
         encoder.append_u64(binding.vehicle_instance_id) &&
         encoder.append_u64(binding.closed_loop_configuration_id) &&
         encoder.append_u64(binding.operating_mode_id);
}

bool append_next_leg_binding(
  CanonicalEncoder & encoder,
  const NextLegEvidenceBinding & binding) noexcept
{
  return append_stamp(encoder, binding.next_leg_stamp) &&
         append_geometry_coverage(
    encoder, binding.next_leg_geometry_coverage) &&
         encoder.append_u64(binding.next_leg_hypothesis_id);
}

std::optional<std::array<std::uint8_t, 32>> compute_base_digest(
  const BaseTurnaroundPlanningEvidence & evidence,
  const PlanningEvidenceBinding & binding) noexcept
{
  CanonicalEncoder encoder{};
  if (!encoder.begin(kBaseEvidenceDomain, kBaseEvidenceSchemaVersion) ||
    !append_base_evidence(encoder, evidence) ||
    !append_planning_binding(encoder, binding))
  {
    return std::nullopt;
  }
  return encoder.finish();
}

std::string to_hex(const std::array<std::uint8_t, 32> & bytes)
{
  constexpr std::array<char, 16> kHexDigits{
    '0', '1', '2', '3', '4', '5', '6', '7',
    '8', '9', 'a', 'b', 'c', 'd', 'e', 'f'};
  std::string result(bytes.size() * 2U, '0');
  for (std::size_t index = 0U; index < bytes.size(); ++index) {
    result[index * 2U] = kHexDigits[bytes[index] >> 4U];
    result[index * 2U + 1U] = kHexDigits[bytes[index] & 0x0fU];
  }
  return result;
}

}  // namespace

GlobalTrajectoryContentId::GlobalTrajectoryContentId(
  std::array<std::uint8_t, 32> bytes) noexcept
: bytes_(std::move(bytes)) {}

GlobalTrajectoryContentId::~GlobalTrajectoryContentId() noexcept = default;

const std::array<std::uint8_t, 32> & GlobalTrajectoryContentId::bytes()
const noexcept
{
  return bytes_;
}

std::string GlobalTrajectoryContentId::hex() const
{
  return to_hex(bytes_);
}

bool GlobalTrajectoryContentId::operator==(
  const GlobalTrajectoryContentId & other) const noexcept
{
  return bytes_ == other.bytes_;
}

bool GlobalTrajectoryContentId::operator!=(
  const GlobalTrajectoryContentId & other) const noexcept
{
  return !(*this == other);
}

GlobalSplineContinuousWitnessContentId::GlobalSplineContinuousWitnessContentId(
  std::array<std::uint8_t, 32> bytes) noexcept
: bytes_(std::move(bytes)) {}

GlobalSplineContinuousWitnessContentId::
~GlobalSplineContinuousWitnessContentId() noexcept = default;

const std::array<std::uint8_t, 32> &
GlobalSplineContinuousWitnessContentId::bytes() const noexcept
{
  return bytes_;
}

std::string GlobalSplineContinuousWitnessContentId::hex() const
{
  return to_hex(bytes_);
}

bool GlobalSplineContinuousWitnessContentId::operator==(
  const GlobalSplineContinuousWitnessContentId & other) const noexcept
{
  return bytes_ == other.bytes_;
}

bool GlobalSplineContinuousWitnessContentId::operator!=(
  const GlobalSplineContinuousWitnessContentId & other) const noexcept
{
  return !(*this == other);
}

BaseEvidenceSnapshotContentId::BaseEvidenceSnapshotContentId(
  std::array<std::uint8_t, 32> bytes) noexcept
: bytes_(std::move(bytes)) {}

BaseEvidenceSnapshotContentId::~BaseEvidenceSnapshotContentId() noexcept =
  default;

const std::array<std::uint8_t, 32> & BaseEvidenceSnapshotContentId::bytes()
const noexcept
{
  return bytes_;
}

std::string BaseEvidenceSnapshotContentId::hex() const
{
  return to_hex(bytes_);
}

bool BaseEvidenceSnapshotContentId::operator==(
  const BaseEvidenceSnapshotContentId & other) const noexcept
{
  return bytes_ == other.bytes_;
}

bool BaseEvidenceSnapshotContentId::operator!=(
  const BaseEvidenceSnapshotContentId & other) const noexcept
{
  return !(*this == other);
}

DirectionalEvidenceSnapshotContentId::DirectionalEvidenceSnapshotContentId(
  std::array<std::uint8_t, 32> bytes) noexcept
: bytes_(std::move(bytes)) {}

DirectionalEvidenceSnapshotContentId::~DirectionalEvidenceSnapshotContentId()
noexcept = default;

const std::array<std::uint8_t, 32> &
DirectionalEvidenceSnapshotContentId::bytes() const noexcept
{
  return bytes_;
}

std::string DirectionalEvidenceSnapshotContentId::hex() const
{
  return to_hex(bytes_);
}

bool DirectionalEvidenceSnapshotContentId::operator==(
  const DirectionalEvidenceSnapshotContentId & other) const noexcept
{
  return bytes_ == other.bytes_;
}

bool DirectionalEvidenceSnapshotContentId::operator!=(
  const DirectionalEvidenceSnapshotContentId & other) const noexcept
{
  return !(*this == other);
}

std::optional<GlobalTrajectoryContentId>
compute_global_trajectory_content_id(
  const GlobalQuinticBsplineTrajectory & trajectory) noexcept
{
  try {
    CanonicalEncoder encoder{};
    if (!encoder.begin(
        kGlobalTrajectoryDomain, kGlobalTrajectorySchemaVersion) ||
      !append_global_trajectory(encoder, trajectory))
    {
      return std::nullopt;
    }
    auto digest = encoder.finish();
    if (!digest.has_value()) {
      return std::nullopt;
    }
    return GlobalTrajectoryContentId{std::move(*digest)};
  } catch (...) {
    return std::nullopt;
  }
}

std::optional<GlobalSplineContinuousWitnessContentId>
compute_global_spline_continuous_witness_content_id(
  const GlobalSplineContinuousWitness & witness) noexcept
{
  try {
    const auto trajectory_id =
      compute_global_trajectory_content_id(witness.trajectory());
    if (!trajectory_id.has_value()) {
      return std::nullopt;
    }
    CanonicalEncoder encoder{};
    if (!encoder.begin(
        kContinuousWitnessDomain, kContinuousWitnessSchemaVersion) ||
      !encoder.append_digest(trajectory_id->bytes()) ||
      !append_quintic_knot(encoder, witness.required_start()) ||
      !append_quintic_knot(encoder, witness.required_terminal()) ||
      !append_corridor_union(encoder, witness.corridor_union()) ||
      !append_assigned_corridor_indices(
        encoder, witness.assigned_corridor_indices()) ||
      !append_continuous_requirements(encoder, witness.requirements()) ||
      !append_continuous_work_limits(encoder, witness.work_limits()) ||
      !append_continuous_bounds(encoder, witness.bounds()) ||
      !encoder.append_string(witness.certifier_profile_id()))
    {
      return std::nullopt;
    }
    auto digest = encoder.finish();
    if (!digest.has_value()) {
      return std::nullopt;
    }
    return GlobalSplineContinuousWitnessContentId{std::move(*digest)};
  } catch (...) {
    return std::nullopt;
  }
}

std::optional<BaseEvidenceSnapshotContentId>
compute_base_evidence_snapshot_content_id(
  const AdmittedBaseTurnaroundEvidence & admitted) noexcept
{
  try {
    auto digest = compute_base_digest(admitted.evidence(), admitted.binding());
    if (!digest.has_value()) {
      return std::nullopt;
    }
    return BaseEvidenceSnapshotContentId{std::move(*digest)};
  } catch (...) {
    return std::nullopt;
  }
}

std::optional<DirectionalEvidenceSnapshotContentId>
compute_directional_evidence_snapshot_content_id(
  const AdmittedDirectionalTurnaroundEvidence & admitted) noexcept
{
  try {
    const auto & bindings = admitted.bindings();
    if (!bindings.next_leg.has_value()) {
      return std::nullopt;
    }
    const auto base_digest = compute_base_digest(
      admitted.base_evidence(), bindings.base);
    if (!base_digest.has_value()) {
      return std::nullopt;
    }
    CanonicalEncoder encoder{};
    if (!encoder.begin(
        kDirectionalEvidenceDomain, kDirectionalEvidenceSchemaVersion) ||
      !encoder.append_digest(*base_digest) ||
      !append_next_leg_evidence(encoder, admitted.next_leg_evidence()) ||
      !append_next_leg_binding(encoder, *bindings.next_leg))
    {
      return std::nullopt;
    }
    auto digest = encoder.finish();
    if (!digest.has_value()) {
      return std::nullopt;
    }
    return DirectionalEvidenceSnapshotContentId{std::move(*digest)};
  } catch (...) {
    return std::nullopt;
  }
}

}  // namespace racing_planning
