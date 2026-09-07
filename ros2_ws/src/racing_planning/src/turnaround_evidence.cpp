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
constexpr double kHardMinimumPassageExtentM = 1.0e-12;
constexpr double kHardMaximumPassageExtentM = 10000.0;
constexpr double kHardMaximumAbsoluteWorldCoordinateM = 1.0e9;
constexpr double kHardMaximumLengthM = 10000.0;
constexpr double kHardMaximumSpeedMps = 1000.0;
constexpr double kHardMaximumAccelerationMps2 = 10000.0;
constexpr double kHardMaximumJerkMps3 = 100000.0;
constexpr double kHardMaximumYawRateRadps = 100.0;
constexpr double kHardMaximumYawAccelerationRadps2 = 1000.0;
constexpr double kMaximumDirectionalUncertaintyRad =
  1.57079632679489661923;
constexpr double kMaximumYawUncertaintyRad = 3.14159265358979323846;
constexpr long double kPassageFrameTolerance = 1.0e-9L;

bool is_canonical_angle(const double angle_rad)
{
  return std::isfinite(angle_rad) &&
         angle_rad >= -kMaximumYawUncertaintyRad &&
         angle_rad <= kMaximumYawUncertaintyRad;
}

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

double conservative_vector_norm_upper(const std::array<double, 3> & vector)
{
  if (!finite_vector(vector)) {
    return std::numeric_limits<double>::infinity();
  }
  double scale = 0.0;
  for (const double component : vector) {
    scale = std::max(scale, std::abs(component));
  }
  if (scale == 0.0) {
    return 0.0;
  }
  double scaled_square_sum_upper = 0.0;
  for (const double component : vector) {
    const double magnitude = std::abs(component);
    if (magnitude == 0.0) {
      continue;
    }
    const double ratio_upper = magnitude == scale ? 1.0 : std::nextafter(
      magnitude / scale, std::numeric_limits<double>::infinity());
    const double square_upper = std::nextafter(
      ratio_upper * ratio_upper, std::numeric_limits<double>::infinity());
    scaled_square_sum_upper = std::nextafter(
      scaled_square_sum_upper + square_upper,
      std::numeric_limits<double>::infinity());
  }
  const double scaled_norm_upper = std::nextafter(
    std::sqrt(scaled_square_sum_upper),
    std::numeric_limits<double>::infinity());
  const double norm_upper = scale * scaled_norm_upper;
  if (!std::isfinite(norm_upper)) {
    return std::numeric_limits<double>::infinity();
  }
  return std::nextafter(
    norm_upper, std::numeric_limits<double>::infinity());
}

double nonnegative_sum_upper(const double left, const double right)
{
  if (!std::isfinite(left) || !std::isfinite(right) ||
    left < 0.0 || right < 0.0)
  {
    return std::numeric_limits<double>::infinity();
  }
  const double sum = left + right;
  if (!std::isfinite(sum)) {
    return std::numeric_limits<double>::infinity();
  }
  // Knuth TwoSum residual. If the rounded sum is below the exact sum, move it
  // outward by one representable value. Exact sums and upward-rounded sums are
  // already valid upper bounds and are left unchanged.
  const double virtual_right = sum - left;
  const double residual =
    (left - (sum - virtual_right)) + (right - virtual_right);
  return residual > 0.0 ? std::nextafter(
    sum, std::numeric_limits<double>::infinity()) : sum;
}

long double precise_dot(
  const std::array<double, 3> & left,
  const std::array<double, 3> & right)
{
  long double value = 0.0L;
  for (std::size_t axis = 0U; axis < left.size(); ++axis) {
    value += static_cast<long double>(left[axis]) *
      static_cast<long double>(right[axis]);
  }
  return value;
}

long double precise_norm_squared(const std::array<double, 3> & vector)
{
  return precise_dot(vector, vector);
}

std::array<long double, 3> precise_cross(
  const std::array<double, 3> & left,
  const std::array<double, 3> & right)
{
  return {
    static_cast<long double>(left[1]) * right[2] -
      static_cast<long double>(left[2]) * right[1],
    static_cast<long double>(left[2]) * right[0] -
      static_cast<long double>(left[0]) * right[2],
    static_cast<long double>(left[0]) * right[1] -
      static_cast<long double>(left[1]) * right[0]};
}

bool approximately_unit(const std::array<double, 3> & vector)
{
  if (!finite_vector(vector)) {
    return false;
  }
  const long double squared_norm = precise_norm_squared(vector);
  return std::isfinite(squared_norm) &&
         std::abs(squared_norm - 1.0L) <= 2.0L * kPassageFrameTolerance;
}

bool valid_passage_frame(const GuaranteedInnerPrismV1 & prism)
{
  if (!approximately_unit(prism.outbound_unit_normal) ||
    !approximately_unit(prism.aperture_unit_axis_u) ||
    !approximately_unit(prism.aperture_unit_axis_v))
  {
    return false;
  }
  if (std::abs(precise_dot(
      prism.outbound_unit_normal, prism.aperture_unit_axis_u)) >
    kPassageFrameTolerance ||
    std::abs(precise_dot(
      prism.outbound_unit_normal, prism.aperture_unit_axis_v)) >
    kPassageFrameTolerance ||
    std::abs(precise_dot(
      prism.aperture_unit_axis_u, prism.aperture_unit_axis_v)) >
    kPassageFrameTolerance)
  {
    return false;
  }
  const auto cross = precise_cross(
    prism.aperture_unit_axis_u, prism.aperture_unit_axis_v);
  long double handedness = 0.0L;
  for (std::size_t axis = 0U; axis < prism.outbound_unit_normal.size(); ++axis) {
    handedness += cross[axis] *
      static_cast<long double>(prism.outbound_unit_normal[axis]);
  }
  return std::isfinite(handedness) &&
         handedness >= 1.0L - 4.0L * kPassageFrameTolerance;
}

bool passage_vertices_are_representable(
  const GuaranteedInnerPrismV1 & prism,
  const double maximum_absolute_world_coordinate_m)
{
  const std::array<double, 2> normal_offsets{
    prism.normal_min_offset_m, prism.normal_max_offset_m};
  const std::array<double, 2> axis_u_offsets{
    prism.axis_u_min_offset_m, prism.axis_u_max_offset_m};
  const std::array<double, 2> axis_v_offsets{
    prism.axis_v_min_offset_m, prism.axis_v_max_offset_m};
  std::array<std::array<double, 3>, 8> vertices{};
  std::size_t vertex_count = 0U;
  for (const double normal_offset : normal_offsets) {
    for (const double axis_u_offset : axis_u_offsets) {
      for (const double axis_v_offset : axis_v_offsets) {
        std::array<double, 3> vertex{};
        for (std::size_t axis = 0U; axis < vertex.size(); ++axis) {
          const long double coordinate =
            static_cast<long double>(prism.center_m[axis]) +
            static_cast<long double>(normal_offset) *
            static_cast<long double>(prism.outbound_unit_normal[axis]) +
            static_cast<long double>(axis_u_offset) *
            static_cast<long double>(prism.aperture_unit_axis_u[axis]) +
            static_cast<long double>(axis_v_offset) *
            static_cast<long double>(prism.aperture_unit_axis_v[axis]);
          if (!std::isfinite(coordinate) ||
            std::abs(coordinate) >
            static_cast<long double>(maximum_absolute_world_coordinate_m))
          {
            return false;
          }
          vertex[axis] = static_cast<double>(coordinate);
          if (!std::isfinite(vertex[axis])) {
            return false;
          }
        }
        for (std::size_t previous = 0U; previous < vertex_count; ++previous) {
          if (vertices[previous] == vertex) {
            return false;
          }
        }
        vertices[vertex_count] = vertex;
        ++vertex_count;
      }
    }
  }
  if (vertex_count != vertices.size()) {
    return false;
  }
  std::array<double, 3> normal_edge{};
  std::array<double, 3> axis_u_edge{};
  std::array<double, 3> axis_v_edge{};
  for (std::size_t axis = 0U; axis < normal_edge.size(); ++axis) {
    normal_edge[axis] = vertices[4][axis] - vertices[0][axis];
    axis_u_edge[axis] = vertices[2][axis] - vertices[0][axis];
    axis_v_edge[axis] = vertices[1][axis] - vertices[0][axis];
  }
  if (!finite_vector(normal_edge) || !finite_vector(axis_u_edge) ||
    !finite_vector(axis_v_edge))
  {
    return false;
  }
  const auto rounded_cross = precise_cross(axis_u_edge, axis_v_edge);
  long double rounded_determinant = 0.0L;
  for (std::size_t axis = 0U; axis < normal_edge.size(); ++axis) {
    rounded_determinant +=
      static_cast<long double>(normal_edge[axis]) * rounded_cross[axis];
  }
  return std::isfinite(rounded_determinant) && rounded_determinant > 0.0L;
}

bool same_source(
  const EvidenceSourceIdentity & left,
  const EvidenceSourceIdentity & right)
{
  return left.source_instance_id == right.source_instance_id &&
         left.revision == right.revision;
}

bool structurally_valid_half_space(const ConvexHalfSpace & half_space)
{
  const double normal_norm = std::hypot(
    half_space.normal[0], half_space.normal[1], half_space.normal[2]);
  return finite_vector(half_space.normal) && std::isfinite(normal_norm) &&
         normal_norm > 0.0 &&
         std::isfinite(half_space.maximum_projection_m);
}

bool stamp_is_structurally_valid(
  const EvidenceStamp & stamp, const double maximum_validity_span_s)
{
  const long double validity_span_s =
    static_cast<long double>(stamp.valid_until_s) -
    static_cast<long double>(stamp.valid_from_s);
  return stamp.world_frame_epoch != 0U &&
         stamp.monotonic_time_epoch != 0U &&
         stamp.source.source_instance_id != 0U &&
         stamp.source.revision != 0U &&
         std::isfinite(stamp.valid_from_s) &&
         std::isfinite(stamp.valid_until_s) &&
         stamp.valid_from_s < stamp.valid_until_s &&
         std::isfinite(validity_span_s) && validity_span_s > 0.0L &&
         validity_span_s <=
         static_cast<long double>(maximum_validity_span_s);
}

bool geometry_coverage_contains_stamp(
  const GeometryCoverageInterval & coverage,
  const EvidenceStamp & stamp,
  const double maximum_validity_span_s)
{
  const long double coverage_span_s =
    static_cast<long double>(coverage.guaranteed_until_s) -
    static_cast<long double>(coverage.guaranteed_from_s);
  return coverage.model ==
           GeometryTemporalModel::FixedWorldForEntireIntervalV1 &&
         coverage.monotonic_time_epoch != 0U &&
         coverage.monotonic_time_epoch == stamp.monotonic_time_epoch &&
         std::isfinite(coverage.guaranteed_from_s) &&
         std::isfinite(coverage.guaranteed_until_s) &&
         coverage.guaranteed_from_s < coverage.guaranteed_until_s &&
         std::isfinite(coverage_span_s) && coverage_span_s > 0.0L &&
         coverage_span_s <=
         static_cast<long double>(maximum_validity_span_s) &&
         coverage.guaranteed_from_s <= stamp.valid_from_s &&
         stamp.valid_until_s <= coverage.guaranteed_until_s;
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

PlanningEvidenceBinding base_binding(const TurnaroundPlanningEvidence & evidence)
{
  PlanningEvidenceBinding binding{};
  binding.initial_vehicle_state_stamp = evidence.vehicle.stamp;
  binding.terminal_passage_stamp = evidence.terminal_passage.stamp;
  binding.terminal_passage_geometry_coverage =
    evidence.terminal_passage.geometry_coverage;
  binding.locked_passage_id = evidence.terminal_passage.locked_passage_id;
  binding.free_space_stamp = evidence.free_space.stamp;
  binding.free_space_geometry_coverage = evidence.free_space.geometry_coverage;
  binding.motion_envelope_stamp = evidence.motion_envelope.stamp;
  binding.vehicle_instance_id = evidence.motion_envelope.vehicle_instance_id;
  binding.closed_loop_configuration_id =
    evidence.motion_envelope.closed_loop_configuration_id;
  binding.operating_mode_id = evidence.motion_envelope.operating_mode_id;
  return binding;
}

}  // namespace

TurnaroundEvidenceValidator::TurnaroundEvidenceValidator(
  EvidenceValidationConfig config)
: config_(std::move(config))
{
  const double coordinate_successor = std::nextafter(
    config_.maximum_absolute_world_coordinate_m,
    std::numeric_limits<double>::infinity());
  const long double coordinate_ulp =
    static_cast<long double>(coordinate_successor) -
    static_cast<long double>(config_.maximum_absolute_world_coordinate_m);
  constexpr long double kMinimumExtentUlpFactor = 16.0L;
  if (!std::isfinite(config_.maximum_vehicle_state_age_s) ||
    config_.maximum_vehicle_state_age_s <= 0.0 ||
    !std::isfinite(config_.minimum_environment_remaining_validity_s) ||
    config_.minimum_environment_remaining_validity_s <= 0.0 ||
    !std::isfinite(config_.minimum_directional_remaining_validity_s) ||
    config_.minimum_directional_remaining_validity_s <= 0.0 ||
    !std::isfinite(config_.maximum_evidence_validity_span_s) ||
    config_.maximum_evidence_validity_span_s <= 0.0 ||
    config_.minimum_environment_remaining_validity_s >
    config_.maximum_evidence_validity_span_s ||
    config_.minimum_directional_remaining_validity_s >
    config_.maximum_evidence_validity_span_s ||
    config_.maximum_evidence_validity_span_s >
    kHardMaximumEvidenceValiditySpanS ||
    config_.maximum_corridor_count == 0U ||
    config_.maximum_corridor_count > kHardMaximumCorridorCount ||
    config_.maximum_total_half_spaces == 0U ||
    config_.maximum_total_half_spaces > kHardMaximumTotalHalfSpaces ||
    !std::isfinite(config_.minimum_passage_extent_m) ||
    config_.minimum_passage_extent_m <
    kHardMinimumPassageExtentM ||
    !std::isfinite(config_.maximum_passage_extent_m) ||
    config_.maximum_passage_extent_m <= 0.0 ||
    config_.minimum_passage_extent_m >=
    config_.maximum_passage_extent_m ||
    config_.maximum_passage_extent_m > kHardMaximumPassageExtentM ||
    !std::isfinite(config_.maximum_absolute_world_coordinate_m) ||
    config_.maximum_absolute_world_coordinate_m <= 0.0 ||
    config_.maximum_absolute_world_coordinate_m >
    kHardMaximumAbsoluteWorldCoordinateM ||
    !std::isfinite(coordinate_successor) ||
    !std::isfinite(coordinate_ulp) || coordinate_ulp <= 0.0L ||
    static_cast<long double>(config_.minimum_passage_extent_m) <=
    kMinimumExtentUlpFactor * coordinate_ulp ||
    !std::isfinite(
      config_.maximum_trusted_braking_deceleration_m_s2) ||
    config_.maximum_trusted_braking_deceleration_m_s2 <= 0.0 ||
    config_.maximum_trusted_braking_deceleration_m_s2 >
    kHardMaximumAccelerationMps2)
  {
    throw std::invalid_argument("turnaround evidence validation configuration is invalid");
  }
}

EvidenceCheck TurnaroundEvidenceValidator::check(
  const TurnaroundPlanningEvidence & evidence,
  const EvidenceValidationContext & context) const
{
  const auto valid_source_identity = [](const EvidenceSourceIdentity & source) {
      return source.source_instance_id != 0U && source.revision != 0U;
    };
  const auto within_passage_extent = [this](const double value) {
      const double magnitude = std::abs(value);
      return std::isfinite(value) &&
             magnitude >= config_.minimum_passage_extent_m &&
             magnitude <= config_.maximum_passage_extent_m;
    };
  const auto coordinate_ball_within_limit = [this](
      const std::array<double, 3> & center,
      const double radius) {
      if (!std::isfinite(radius) || radius < 0.0) {
        return false;
      }
      return std::all_of(
        center.begin(), center.end(),
        [this, radius](const double coordinate) {
          return std::isfinite(coordinate) &&
                 nonnegative_sum_upper(std::abs(coordinate), radius) <=
                 config_.maximum_absolute_world_coordinate_m;
        });
    };
  const auto & passage = evidence.terminal_passage;
  const auto & prism = passage.guaranteed_inner;
  const auto & separator = passage.separator;
  const auto & envelope = evidence.motion_envelope;
  const double corridor_erosion_radius_m = nonnegative_sum_upper(
    nonnegative_sum_upper(
      envelope.airframe_bounding_radius_m,
      envelope.maximum_position_tracking_error_m),
    evidence.free_space.boundary_uncertainty_m);
  if (context.world_frame_epoch == 0U ||
    context.monotonic_time_epoch == 0U ||
    !valid_source_identity(context.current_vehicle) ||
    !valid_source_identity(context.current_terminal_passage) ||
    !valid_source_identity(context.current_free_space) ||
    !valid_source_identity(context.current_motion_envelope) ||
    context.active_vehicle_instance_id == 0U ||
    context.active_closed_loop_configuration_id == 0U ||
    context.active_operating_mode_id == 0U ||
    !std::isfinite(context.now_s) ||
    evidence.vehicle.vehicle_instance_id == 0U ||
    !finite_state(evidence.vehicle.state) ||
    !std::isfinite(evidence.vehicle.position_uncertainty_m) ||
    evidence.vehicle.position_uncertainty_m < 0.0 ||
    !coordinate_ball_within_limit(
      evidence.vehicle.state.position,
      evidence.vehicle.position_uncertainty_m) ||
    !std::isfinite(evidence.vehicle.speed_uncertainty_m_s) ||
    evidence.vehicle.speed_uncertainty_m_s < 0.0 ||
    !std::isfinite(evidence.vehicle.acceleration_uncertainty_m_s2) ||
    evidence.vehicle.acceleration_uncertainty_m_s2 < 0.0 ||
    !is_canonical_angle(evidence.vehicle.yaw_rad) ||
    !std::isfinite(evidence.vehicle.yaw_rate_rad_s) ||
    !std::isfinite(evidence.vehicle.yaw_uncertainty_rad) ||
    evidence.vehicle.yaw_uncertainty_rad < 0.0 ||
    evidence.vehicle.yaw_uncertainty_rad > kMaximumYawUncertaintyRad ||
    !std::isfinite(evidence.vehicle.yaw_rate_uncertainty_rad_s) ||
    evidence.vehicle.yaw_rate_uncertainty_rad_s < 0.0 ||
    !std::isfinite(evidence.vehicle.sample_time_s) ||
    !coordinate_ball_within_limit(
      prism.center_m, separator.maximum_center_position_error_m) ||
    !valid_passage_frame(prism) ||
    !within_passage_extent(prism.normal_min_offset_m) ||
    !within_passage_extent(prism.normal_max_offset_m) ||
    !within_passage_extent(prism.axis_u_min_offset_m) ||
    !within_passage_extent(prism.axis_u_max_offset_m) ||
    !within_passage_extent(prism.axis_v_min_offset_m) ||
    !within_passage_extent(prism.axis_v_max_offset_m) ||
    prism.normal_min_offset_m >= 0.0 ||
    prism.normal_max_offset_m <= 0.0 ||
    prism.axis_u_min_offset_m >= 0.0 ||
    prism.axis_u_max_offset_m <= 0.0 ||
    prism.axis_v_min_offset_m >= 0.0 ||
    prism.axis_v_max_offset_m <= 0.0 ||
    !std::isfinite(separator.maximum_center_position_error_m) ||
    separator.maximum_center_position_error_m < 0.0 ||
    separator.maximum_center_position_error_m >
    config_.maximum_passage_extent_m ||
    !std::isfinite(separator.maximum_outbound_normal_error_rad) ||
    separator.maximum_outbound_normal_error_rad < 0.0 ||
    separator.maximum_outbound_normal_error_rad >=
    kMaximumDirectionalUncertaintyRad ||
    passage.locked_passage_id == 0U ||
    evidence.free_space.parent_locked_passage_id == 0U ||
    evidence.free_space.parent_terminal_passage_source_instance_id == 0U ||
    evidence.free_space.parent_terminal_passage_revision == 0U ||
    !std::isfinite(evidence.free_space.boundary_uncertainty_m) ||
    evidence.free_space.boundary_uncertainty_m < 0.0 ||
    envelope.vehicle_instance_id == 0U ||
    envelope.closed_loop_configuration_id == 0U ||
    envelope.operating_mode_id == 0U ||
    !std::isfinite(envelope.maximum_certified_trajectory_duration_s) ||
    envelope.maximum_certified_trajectory_duration_s <= 0.0 ||
    envelope.maximum_certified_trajectory_duration_s >
    kHardMaximumEvidenceValiditySpanS ||
    !std::isfinite(envelope.maximum_certified_speed_m_s) ||
    envelope.maximum_certified_speed_m_s <= 0.0 ||
    envelope.maximum_certified_speed_m_s > kHardMaximumSpeedMps ||
    !std::isfinite(envelope.maximum_certified_acceleration_m_s2) ||
    envelope.maximum_certified_acceleration_m_s2 <= 0.0 ||
    envelope.maximum_certified_acceleration_m_s2 >
    kHardMaximumAccelerationMps2 ||
    !std::isfinite(envelope.maximum_certified_jerk_m_s3) ||
    envelope.maximum_certified_jerk_m_s3 <= 0.0 ||
    envelope.maximum_certified_jerk_m_s3 > kHardMaximumJerkMps3 ||
    !std::isfinite(envelope.maximum_certified_yaw_rate_rad_s) ||
    envelope.maximum_certified_yaw_rate_rad_s <= 0.0 ||
    envelope.maximum_certified_yaw_rate_rad_s > kHardMaximumYawRateRadps ||
    !std::isfinite(envelope.maximum_certified_yaw_acceleration_rad_s2) ||
    envelope.maximum_certified_yaw_acceleration_rad_s2 <= 0.0 ||
    envelope.maximum_certified_yaw_acceleration_rad_s2 >
    kHardMaximumYawAccelerationRadps2 ||
    !std::isfinite(envelope.airframe_bounding_radius_m) ||
    envelope.airframe_bounding_radius_m <= 0.0 ||
    envelope.airframe_bounding_radius_m > kHardMaximumLengthM ||
    !std::isfinite(envelope.maximum_position_tracking_error_m) ||
    envelope.maximum_position_tracking_error_m < 0.0 ||
    envelope.maximum_position_tracking_error_m > kHardMaximumLengthM ||
    corridor_erosion_radius_m >
    config_.maximum_absolute_world_coordinate_m ||
    !std::isfinite(envelope.maximum_speed_tracking_error_m_s) ||
    envelope.maximum_speed_tracking_error_m_s < 0.0 ||
    envelope.maximum_speed_tracking_error_m_s > kHardMaximumSpeedMps ||
    !std::isfinite(envelope.maximum_acceleration_tracking_error_m_s2) ||
    envelope.maximum_acceleration_tracking_error_m_s2 < 0.0 ||
    envelope.maximum_acceleration_tracking_error_m_s2 >
    kHardMaximumAccelerationMps2 ||
    !std::isfinite(envelope.maximum_yaw_tracking_error_rad) ||
    envelope.maximum_yaw_tracking_error_rad < 0.0 ||
    envelope.maximum_yaw_tracking_error_rad > kMaximumYawUncertaintyRad ||
    !std::isfinite(envelope.maximum_yaw_rate_tracking_error_rad_s) ||
    envelope.maximum_yaw_rate_tracking_error_rad_s < 0.0 ||
    envelope.maximum_yaw_rate_tracking_error_rad_s >
    kHardMaximumYawRateRadps ||
    envelope.guaranteed_braking_model !=
    GuaranteedBrakingModel::ScalarSpeedPathLengthBoundV1 ||
    !std::isfinite(envelope.maximum_actuation_delay_s) ||
    envelope.maximum_actuation_delay_s < 0.0 ||
    envelope.maximum_actuation_delay_s >
    envelope.maximum_certified_trajectory_duration_s ||
    !std::isfinite(envelope.maximum_brake_build_up_s) ||
    envelope.maximum_brake_build_up_s < 0.0 ||
    envelope.maximum_brake_build_up_s >
    envelope.maximum_certified_trajectory_duration_s ||
    nonnegative_sum_upper(
      envelope.maximum_actuation_delay_s,
      envelope.maximum_brake_build_up_s) >
    envelope.maximum_certified_trajectory_duration_s ||
    !std::isfinite(
      envelope.maximum_forward_acceleration_before_braking_m_s2) ||
    envelope.maximum_forward_acceleration_before_braking_m_s2 < 0.0 ||
    envelope.maximum_forward_acceleration_before_braking_m_s2 >
    envelope.maximum_certified_acceleration_m_s2 ||
    !std::isfinite(envelope.guaranteed_braking_deceleration_m_s2) ||
    envelope.guaranteed_braking_deceleration_m_s2 <= 0.0 ||
    envelope.guaranteed_braking_deceleration_m_s2 >
    envelope.maximum_certified_acceleration_m_s2 ||
    envelope.guaranteed_braking_deceleration_m_s2 >
    config_.maximum_trusted_braking_deceleration_m_s2 ||
    envelope.maximum_speed_tracking_error_m_s >
    envelope.maximum_certified_speed_m_s ||
    envelope.maximum_acceleration_tracking_error_m_s2 >
    envelope.maximum_certified_acceleration_m_s2 ||
    envelope.maximum_yaw_rate_tracking_error_rad_s >
    envelope.maximum_certified_yaw_rate_rad_s ||
    !stamp_is_structurally_valid(
      evidence.vehicle.stamp, config_.maximum_evidence_validity_span_s) ||
    !stamp_is_structurally_valid(
      evidence.terminal_passage.stamp,
      config_.maximum_evidence_validity_span_s) ||
    !geometry_coverage_contains_stamp(
      evidence.terminal_passage.geometry_coverage,
      evidence.terminal_passage.stamp,
      config_.maximum_evidence_validity_span_s) ||
    !stamp_is_structurally_valid(
      evidence.free_space.stamp,
      config_.maximum_evidence_validity_span_s) ||
    !geometry_coverage_contains_stamp(
      evidence.free_space.geometry_coverage,
      evidence.free_space.stamp,
      config_.maximum_evidence_validity_span_s) ||
    !stamp_is_structurally_valid(
      evidence.motion_envelope.stamp,
      config_.maximum_evidence_validity_span_s) ||
    evidence.free_space.corridors.empty())
  {
    return make_check(
      EvidenceCheckStatus::InvalidInput, EvidenceCheckReason::InvalidEvidence);
  }

  const long double passage_normal_span =
    static_cast<long double>(prism.normal_max_offset_m) -
    static_cast<long double>(prism.normal_min_offset_m);
  const long double passage_axis_u_span =
    static_cast<long double>(prism.axis_u_max_offset_m) -
    static_cast<long double>(prism.axis_u_min_offset_m);
  const long double passage_axis_v_span =
    static_cast<long double>(prism.axis_v_max_offset_m) -
    static_cast<long double>(prism.axis_v_min_offset_m);
  const long double maximum_passage_span =
    2.0L * static_cast<long double>(config_.maximum_passage_extent_m);
  if (!std::isfinite(passage_normal_span) ||
    !std::isfinite(passage_axis_u_span) ||
    !std::isfinite(passage_axis_v_span) ||
    passage_normal_span <= 0.0L || passage_normal_span > maximum_passage_span ||
    passage_axis_u_span <= 0.0L || passage_axis_u_span > maximum_passage_span ||
    passage_axis_v_span <= 0.0L || passage_axis_v_span > maximum_passage_span)
  {
    return make_check(
      EvidenceCheckStatus::InvalidInput, EvidenceCheckReason::InvalidEvidence);
  }
  if (!passage_vertices_are_representable(
      prism, config_.maximum_absolute_world_coordinate_m))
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
      if (!structurally_valid_half_space(half_space))
      {
        return make_check(
          EvidenceCheckStatus::InvalidInput, EvidenceCheckReason::InvalidEvidence);
      }
    }
  }

  const auto & vehicle_stamp = evidence.vehicle.stamp;
  if (vehicle_stamp.world_frame_epoch != context.world_frame_epoch ||
    evidence.terminal_passage.stamp.world_frame_epoch !=
    vehicle_stamp.world_frame_epoch ||
    evidence.free_space.stamp.world_frame_epoch !=
    vehicle_stamp.world_frame_epoch ||
    evidence.motion_envelope.stamp.world_frame_epoch !=
    vehicle_stamp.world_frame_epoch)
  {
    return make_check(
      EvidenceCheckStatus::StaleOrMismatchedBase,
      EvidenceCheckReason::BaseFrameMismatch);
  }
  if (vehicle_stamp.monotonic_time_epoch != context.monotonic_time_epoch ||
    evidence.terminal_passage.stamp.monotonic_time_epoch !=
    vehicle_stamp.monotonic_time_epoch ||
    evidence.free_space.stamp.monotonic_time_epoch !=
    vehicle_stamp.monotonic_time_epoch ||
    evidence.motion_envelope.stamp.monotonic_time_epoch !=
    vehicle_stamp.monotonic_time_epoch)
  {
    return make_check(
      EvidenceCheckStatus::StaleOrMismatchedBase,
      EvidenceCheckReason::BaseClockMismatch);
  }
  if (!same_source(vehicle_stamp.source, context.current_vehicle) ||
    !same_source(
      evidence.terminal_passage.stamp.source, context.current_terminal_passage) ||
    !same_source(evidence.free_space.stamp.source, context.current_free_space) ||
    !same_source(
      evidence.motion_envelope.stamp.source,
      context.current_motion_envelope))
  {
    return make_check(
      EvidenceCheckStatus::StaleOrMismatchedBase,
      EvidenceCheckReason::BaseRevisionMismatch);
  }
  if (evidence.free_space.parent_locked_passage_id !=
    evidence.terminal_passage.locked_passage_id ||
    evidence.free_space.parent_terminal_passage_source_instance_id !=
    evidence.terminal_passage.stamp.source.source_instance_id ||
    evidence.free_space.parent_terminal_passage_revision !=
    evidence.terminal_passage.stamp.source.revision ||
    evidence.vehicle.vehicle_instance_id != envelope.vehicle_instance_id ||
    envelope.vehicle_instance_id != context.active_vehicle_instance_id ||
    envelope.closed_loop_configuration_id !=
    context.active_closed_loop_configuration_id ||
    envelope.operating_mode_id != context.active_operating_mode_id)
  {
    return make_check(
      EvidenceCheckStatus::StaleOrMismatchedBase,
      EvidenceCheckReason::BaseAssociationMismatch);
  }

  const double certified_speed_use = nonnegative_sum_upper(
    nonnegative_sum_upper(
      conservative_vector_norm_upper(evidence.vehicle.state.velocity),
      evidence.vehicle.speed_uncertainty_m_s),
    envelope.maximum_speed_tracking_error_m_s);
  const double certified_acceleration_use = nonnegative_sum_upper(
    nonnegative_sum_upper(
      conservative_vector_norm_upper(evidence.vehicle.state.acceleration),
      evidence.vehicle.acceleration_uncertainty_m_s2),
    envelope.maximum_acceleration_tracking_error_m_s2);
  const double certified_yaw_rate_use = nonnegative_sum_upper(
    nonnegative_sum_upper(
      std::abs(evidence.vehicle.yaw_rate_rad_s),
      evidence.vehicle.yaw_rate_uncertainty_rad_s),
    envelope.maximum_yaw_rate_tracking_error_rad_s);
  if (!std::isfinite(certified_speed_use) ||
    !std::isfinite(certified_acceleration_use) ||
    !std::isfinite(certified_yaw_rate_use) ||
    certified_speed_use > envelope.maximum_certified_speed_m_s ||
    certified_acceleration_use >
    envelope.maximum_certified_acceleration_m_s2 ||
    certified_yaw_rate_use > envelope.maximum_certified_yaw_rate_rad_s)
  {
    return make_check(
      EvidenceCheckStatus::StaleOrMismatchedBase,
      EvidenceCheckReason::BaseAssociationMismatch);
  }

  PlanningEvidenceBinding binding = base_binding(evidence);
  const double base_valid_until_s = std::min({
    evidence.terminal_passage.stamp.valid_until_s,
    evidence.free_space.stamp.valid_until_s,
    evidence.motion_envelope.stamp.valid_until_s});
  const long double base_remaining_validity_s =
    static_cast<long double>(base_valid_until_s) -
    static_cast<long double>(context.now_s);
  if (!std::isfinite(base_remaining_validity_s) ||
    !stamp_is_current(vehicle_stamp, context.now_s) ||
    !stamp_is_current(evidence.terminal_passage.stamp, context.now_s) ||
    !stamp_is_current(evidence.free_space.stamp, context.now_s) ||
    !stamp_is_current(evidence.motion_envelope.stamp, context.now_s) ||
    base_remaining_validity_s <
    static_cast<long double>(
      config_.minimum_environment_remaining_validity_s))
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

  const auto admit_base = [&evidence, &binding](EvidenceCheck result) {
      result.bindings.base = binding;
      result.admitted_base = AdmittedBaseTurnaroundEvidence{
        static_cast<const BaseTurnaroundPlanningEvidence &>(evidence), binding};
      return result;
    };

  if (!evidence.next_leg) {
    return admit_base(make_check(
      EvidenceCheckStatus::ReadyForStopCandidateOnly,
      EvidenceCheckReason::NextLegMissing));
  }

  const auto & preview = *evidence.next_leg;
  if (!coordinate_ball_within_limit(
      preview.passage_center_m, preview.center_uncertainty_m) ||
    !is_canonical_angle(preview.approach_heading_rad) ||
    !std::isfinite(preview.heading_uncertainty_rad) ||
    preview.heading_uncertainty_rad < 0.0 ||
    preview.heading_uncertainty_rad >=
    kMaximumDirectionalUncertaintyRad ||
    preview.parent_locked_passage_id == 0U ||
    preview.parent_terminal_passage_source_instance_id == 0U ||
    preview.parent_terminal_passage_revision == 0U ||
    preview.unique_hypothesis_id == 0U ||
    !stamp_is_structurally_valid(
      preview.stamp, config_.maximum_evidence_validity_span_s) ||
    !geometry_coverage_contains_stamp(
      preview.geometry_coverage,
      preview.stamp,
      config_.maximum_evidence_validity_span_s))
  {
    return admit_base(make_check(
      EvidenceCheckStatus::ReadyForStopCandidateOnly,
      EvidenceCheckReason::NextLegInvalid));
  }
  if (preview.stamp.world_frame_epoch != vehicle_stamp.world_frame_epoch) {
    return admit_base(make_check(
      EvidenceCheckStatus::ReadyForStopCandidateOnly,
      EvidenceCheckReason::NextLegFrameMismatch));
  }
  if (preview.stamp.monotonic_time_epoch != vehicle_stamp.monotonic_time_epoch) {
    return admit_base(make_check(
      EvidenceCheckStatus::ReadyForStopCandidateOnly,
      EvidenceCheckReason::NextLegClockMismatch));
  }
  if (preview.parent_locked_passage_id !=
    evidence.terminal_passage.locked_passage_id ||
    preview.parent_terminal_passage_source_instance_id !=
    evidence.terminal_passage.stamp.source.source_instance_id ||
    preview.parent_terminal_passage_revision !=
    evidence.terminal_passage.stamp.source.revision)
  {
    return admit_base(make_check(
      EvidenceCheckStatus::ReadyForStopCandidateOnly,
      EvidenceCheckReason::NextLegParentMismatch));
  }
  if (!context.current_next_leg ||
    !same_source(preview.stamp.source, context.current_next_leg->source) ||
    preview.unique_hypothesis_id != context.current_next_leg->hypothesis_id)
  {
    return admit_base(make_check(
      EvidenceCheckStatus::ReadyForStopCandidateOnly,
      EvidenceCheckReason::NextLegRevisionMismatch));
  }

  const double directional_valid_until_s = std::min(
    base_valid_until_s, preview.stamp.valid_until_s);
  const long double directional_remaining_validity_s =
    static_cast<long double>(directional_valid_until_s) -
    static_cast<long double>(context.now_s);
  if (!std::isfinite(directional_remaining_validity_s) ||
    !stamp_is_current(preview.stamp, context.now_s) ||
    directional_remaining_validity_s <
    static_cast<long double>(config_.minimum_directional_remaining_validity_s))
  {
    return admit_base(make_check(
      EvidenceCheckStatus::ReadyForStopCandidateOnly,
      EvidenceCheckReason::NextLegStale));
  }

  EvidenceCheck result = admit_base(make_check(
    EvidenceCheckStatus::ReadyForDirectionalCandidate,
    EvidenceCheckReason::None));
  result.bindings.next_leg = NextLegEvidenceBinding{
    preview.stamp, preview.geometry_coverage, preview.unique_hypothesis_id};
  result.admitted_directional = AdmittedDirectionalTurnaroundEvidence{
    static_cast<const BaseTurnaroundPlanningEvidence &>(evidence),
    preview,
    result.bindings};
  return result;
}

}  // namespace racing_planning
