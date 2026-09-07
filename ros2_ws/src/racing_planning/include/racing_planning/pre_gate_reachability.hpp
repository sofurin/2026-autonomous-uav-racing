#pragma once

#include "racing_planning/piecewise_quintic_trajectory.hpp"
#include "racing_planning/quintic_segment.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace racing_planning
{

enum class PreGateReachabilityStatus : std::uint8_t
{
  // A bounded mathematical witness only. This does not prove passage topology,
  // bind trusted evidence, certify tracking/braking, or authorize execution.
  WitnessAccepted,
  InvalidInput,
  BoundaryMismatch,
  JoinContinuityRejected,
  DynamicsWitnessRejected,
  CorridorWitnessRejected,
  WorkBudgetExceeded,
  NumericalFailure,
};

inline constexpr std::size_t kHardMaximumPreGatePieceCount = 32U;
inline constexpr std::size_t kHardMaximumPreGateCorridorCount = 16U;
inline constexpr std::size_t kHardMaximumPreGateTotalHalfSpaces = 256U;
inline constexpr std::size_t kHardMaximumPreGatePieceCorridorChecks = 512U;
inline constexpr std::size_t kHardMaximumPreGateHalfSpaceProjections = 8192U;

struct PreGateReachabilityLimits
{
  double maximum_trajectory_duration_s{0.0};
  double maximum_translational_speed_m_s{0.0};
  double maximum_translational_acceleration_m_s2{0.0};
  double maximum_translational_jerk_m_s3{0.0};
  double maximum_yaw_rate_rad_s{0.0};
  double maximum_yaw_acceleration_rad_s2{0.0};
  // A later evidence certifier must derive all physical limits and this
  // clearance from the admitted motion/airframe/tracking/geometry evidence.
  double corridor_clearance_m{0.0};
  std::size_t maximum_piece_count{16U};
  std::size_t maximum_corridor_count{16U};
  std::size_t maximum_total_half_spaces{256U};
  std::size_t maximum_piece_corridor_checks{256U};
  std::size_t maximum_half_space_projections{4096U};
};

struct PreGateContinuousBounds
{
  double maximum_speed_m_s{0.0};
  double maximum_acceleration_m_s2{0.0};
  double maximum_jerk_m_s3{0.0};
  double maximum_yaw_rate_rad_s{0.0};
  double maximum_yaw_acceleration_rad_s2{0.0};
};

struct PreGateReachabilityResult;

// Tests one supplied trajectory witness. Rejection is not proof that no
// trajectory exists, and WorkBudgetExceeded is explicitly an unknown result.
// Required boundaries name the sampler-realized polynomial endpoints, not the
// construction-request knot metadata. Every piece must be continuously
// contained in at least one convex member. Evidence capture residuals belong
// to a later evidence-bound certifier.
PreGateReachabilityResult check_pre_gate_reachability(
  const CanonicalPiecewiseTrajectory & trajectory,
  const QuinticKnot & required_start,
  const QuinticKnot & required_crossing,
  const std::vector<std::vector<ConvexHalfSpace>> & corridor_union,
  const PreGateReachabilityLimits & limits);

// Non-forgeable mathematical proof product. It binds the exact canonical
// polynomial, selected per-piece corridors, clearance/limits and outward
// bounds checked in one call. It still carries no evidence provenance, lease,
// adoption proof, or execution authority.
class PreGateReachabilityWitness final
{
public:
  PreGateReachabilityWitness(const PreGateReachabilityWitness &) = default;
  PreGateReachabilityWitness & operator=(
    const PreGateReachabilityWitness &) = default;
  PreGateReachabilityWitness(PreGateReachabilityWitness &&) noexcept = default;
  PreGateReachabilityWitness & operator=(
    PreGateReachabilityWitness &&) noexcept = default;

  const CanonicalPiecewiseTrajectory & trajectory() const noexcept;
  const std::vector<std::vector<ConvexHalfSpace>> &
  assigned_corridors() const noexcept;
  const PreGateReachabilityLimits & limits() const noexcept;
  const PreGateContinuousBounds & bounds() const noexcept;

private:
  friend PreGateReachabilityResult check_pre_gate_reachability(
    const CanonicalPiecewiseTrajectory & trajectory,
    const QuinticKnot & required_start,
    const QuinticKnot & required_crossing,
    const std::vector<std::vector<ConvexHalfSpace>> & corridor_union,
    const PreGateReachabilityLimits & limits);

  PreGateReachabilityWitness(
    CanonicalPiecewiseTrajectory trajectory,
    std::vector<std::vector<ConvexHalfSpace>> assigned_corridors,
    PreGateReachabilityLimits limits,
    PreGateContinuousBounds bounds);

  CanonicalPiecewiseTrajectory trajectory_;
  std::vector<std::vector<ConvexHalfSpace>> assigned_corridors_{};
  PreGateReachabilityLimits limits_{};
  PreGateContinuousBounds bounds_{};
};

struct PreGateReachabilityResult
{
  PreGateReachabilityStatus status{
    PreGateReachabilityStatus::InvalidInput};
  PreGateContinuousBounds bounds{};
  std::size_t pieces_checked{0U};
  std::size_t piece_corridor_checks{0U};
  std::size_t half_space_projections{0U};
  // Downstream safety code must consume this bound object, never the diagnostic
  // status/bounds fields by themselves.
  std::optional<PreGateReachabilityWitness> witness{};
};

}  // namespace racing_planning
