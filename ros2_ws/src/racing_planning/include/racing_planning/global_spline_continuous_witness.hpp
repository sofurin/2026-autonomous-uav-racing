#pragma once

#include "racing_planning/global_quintic_bspline_trajectory.hpp"
#include "racing_planning/quintic_segment.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>
#include <vector>

namespace racing_planning
{

enum class GlobalSplineContinuousStatus : std::uint8_t
{
  ContinuousRangeWitnessBuilt,
  InvalidInput,
  BoundaryMismatch,
  UnsupportedRepresentationProfile,
  UnsupportedNumericEnvironment,
  DurationLimitNotProven,
  KinematicConsistencyNotProven,
  DynamicsLimitsNotProven,
  CorridorContainmentNotProven,
  WorkBudgetExceeded,
  ResourceLimit,
  NumericalEnclosureFailure,
};

struct GlobalSplineContinuousRequirements
{
  // These limits apply only to the named mathematical trajectory fields. They
  // do not prove sampled-command, sample/hold, controller, or vehicle limits.
  double maximum_trajectory_duration_s{0.0};
  double maximum_translational_speed_m_s{0.0};
  double maximum_translational_acceleration_m_s2{0.0};
  double maximum_stored_acceleration_field_rate_m_s3{0.0};
  double maximum_ideal_position_jerk_m_s3{0.0};
  double maximum_yaw_rate_rad_s{0.0};
  double maximum_yaw_acceleration_rad_s2{0.0};
  // Stored derivative-spline versus ideal derivative-spline residual limits.
  // They do not include instantaneous evaluator, sample/hold, tracking, or
  // controller error.
  double maximum_velocity_consistency_error_m_s{0.0};
  double maximum_acceleration_consistency_error_m_s2{0.0};
  double maximum_yaw_rate_consistency_error_rad_s{0.0};
  double maximum_yaw_acceleration_consistency_error_rad_s2{0.0};
  double corridor_clearance_m{0.0};
};

struct GlobalSplineContinuousWorkLimits
{
  std::size_t maximum_span_count{16U};
  std::size_t maximum_corridor_count{16U};
  std::size_t maximum_total_half_spaces{256U};
  std::size_t maximum_span_corridor_checks{256U};
  std::size_t maximum_half_space_projections{4096U};
};

// Public hard implementation caps let callers distinguish invalid proof work
// configurations from candidate-local work-budget exhaustion.
inline constexpr std::size_t kGlobalSplineContinuousHardMaximumSpanCount = 32U;
inline constexpr std::size_t kGlobalSplineContinuousHardMaximumCorridorCount =
  16U;
inline constexpr std::size_t
  kGlobalSplineContinuousHardMaximumTotalHalfSpaces = 256U;
inline constexpr std::size_t
  kGlobalSplineContinuousHardMaximumSpanCorridorChecks = 512U;
inline constexpr std::size_t
  kGlobalSplineContinuousHardMaximumHalfSpaceProjections = 8192U;

std::string_view global_spline_continuous_certifier_profile_id() noexcept;

struct GlobalSplineContinuousBounds
{
  double maximum_returned_velocity_field_norm_m_s{0.0};
  double maximum_ideal_velocity_field_norm_m_s{0.0};
  double maximum_returned_acceleration_field_norm_m_s2{0.0};
  double maximum_ideal_acceleration_field_norm_m_s2{0.0};
  double maximum_stored_acceleration_field_rate_norm_m_s3{0.0};
  double maximum_ideal_position_jerk_norm_m_s3{0.0};
  double maximum_returned_yaw_rate_field_abs_rad_s{0.0};
  double maximum_ideal_yaw_rate_field_abs_rad_s{0.0};
  double maximum_returned_yaw_acceleration_field_abs_rad_s2{0.0};
  double maximum_ideal_yaw_acceleration_field_abs_rad_s2{0.0};
  // Stored derivative-spline versus ideal derivative control-hull residuals.
  // These do not include instantaneous evaluator, sample/hold, or tracking
  // error and therefore cannot be used as an execution-error budget alone.
  double maximum_velocity_consistency_error_m_s{0.0};
  double maximum_acceleration_consistency_error_m_s2{0.0};
  double maximum_yaw_rate_consistency_error_rad_s{0.0};
  double maximum_yaw_acceleration_consistency_error_rad_s2{0.0};
};

struct GlobalSplineContinuousResult;

// Mathematical corridor/dynamics witness for one immutable global spline.
// This proof product carries no evidence freshness, ordered-passage, braking,
// adoption, selector, controller, or execution authority.
class GlobalSplineContinuousWitness final
{
public:
  GlobalSplineContinuousWitness(const GlobalSplineContinuousWitness &) = default;
  GlobalSplineContinuousWitness & operator=(
    const GlobalSplineContinuousWitness &) = default;
  GlobalSplineContinuousWitness(GlobalSplineContinuousWitness &&) noexcept = default;
  GlobalSplineContinuousWitness & operator=(
    GlobalSplineContinuousWitness &&) noexcept = default;

  const GlobalQuinticBsplineTrajectory & trajectory() const noexcept;
  const QuinticKnot & required_start() const noexcept;
  const QuinticKnot & required_terminal() const noexcept;
  const std::vector<std::vector<ConvexHalfSpace>> &
  corridor_union() const noexcept;
  const std::vector<std::size_t> & assigned_corridor_indices() const noexcept;
  const GlobalSplineContinuousRequirements & requirements() const noexcept;
  const GlobalSplineContinuousWorkLimits & work_limits() const noexcept;
  const GlobalSplineContinuousBounds & bounds() const noexcept;
  std::string_view certifier_profile_id() const noexcept;

private:
  friend GlobalSplineContinuousResult check_global_spline_continuous_witness(
    const GlobalQuinticBsplineTrajectory & trajectory,
    const QuinticKnot & required_start,
    const QuinticKnot & required_terminal,
    const std::vector<std::vector<ConvexHalfSpace>> & corridor_union,
    GlobalSplineContinuousRequirements requirements,
    GlobalSplineContinuousWorkLimits work_limits);

  GlobalSplineContinuousWitness(
    GlobalQuinticBsplineTrajectory trajectory,
    QuinticKnot required_start,
    QuinticKnot required_terminal,
    std::vector<std::vector<ConvexHalfSpace>> corridor_union,
    std::vector<std::size_t> assigned_corridor_indices,
    GlobalSplineContinuousRequirements requirements,
    GlobalSplineContinuousWorkLimits work_limits,
    GlobalSplineContinuousBounds bounds);

  GlobalQuinticBsplineTrajectory trajectory_;
  QuinticKnot required_start_{};
  QuinticKnot required_terminal_{};
  std::vector<std::vector<ConvexHalfSpace>> corridor_union_{};
  std::vector<std::size_t> assigned_corridor_indices_{};
  GlobalSplineContinuousRequirements requirements_{};
  GlobalSplineContinuousWorkLimits work_limits_{};
  GlobalSplineContinuousBounds bounds_{};
};

struct GlobalSplineContinuousResult
{
  GlobalSplineContinuousStatus status{
    GlobalSplineContinuousStatus::InvalidInput};
  std::size_t spans_checked{0U};
  std::size_t span_corridor_checks{0U};
  std::size_t half_space_projections{0U};
  std::optional<GlobalSplineContinuousWitness> witness{};
};

// Every rejection is local to this candidate and proof budget. An accepted
// witness proves returned-position corridor containment and the fields and
// relationships enumerated by GlobalSplineContinuousBounds. It does not bound
// unwrapped yaw angle itself. A null sample must cause the future executor to
// fail-stop. No status is evidence that the requested route is infeasible, and
// this function never authorizes execution.
GlobalSplineContinuousResult check_global_spline_continuous_witness(
  const GlobalQuinticBsplineTrajectory & trajectory,
  const QuinticKnot & required_start,
  const QuinticKnot & required_terminal,
  const std::vector<std::vector<ConvexHalfSpace>> & corridor_union,
  GlobalSplineContinuousRequirements requirements,
  GlobalSplineContinuousWorkLimits work_limits = {});

}  // namespace racing_planning
