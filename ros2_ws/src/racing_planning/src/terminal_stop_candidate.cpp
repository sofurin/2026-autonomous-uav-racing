#include "racing_planning/terminal_stop_candidate.hpp"

#include <array>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace racing_planning
{
namespace
{

bool nominal_terminal_position(
  const GuaranteedInnerPrismV1 & passage,
  const double outbound_distance_m,
  std::array<double, 3> & position)
{
  const long double maximum =
    static_cast<long double>(std::numeric_limits<double>::max());
  for (std::size_t axis = 0U; axis < position.size(); ++axis) {
    const long double component =
      static_cast<long double>(passage.center_m[axis]) +
      static_cast<long double>(outbound_distance_m) *
      static_cast<long double>(passage.outbound_unit_normal[axis]);
    if (!std::isfinite(component) || std::abs(component) > maximum) {
      return false;
    }
    position[axis] = static_cast<double>(component);
    if (!std::isfinite(position[axis])) {
      return false;
    }
  }
  // A strictly positive nominal distance that disappears completely in the
  // execution scalar cannot define an inspectable candidate endpoint.
  return position != passage.center_m;
}

TerminalStopCandidateBuildResult failure(
  const TerminalStopCandidateBuildStatus status)
{
  return {status, std::nullopt};
}

}  // namespace

UncertifiedTerminalStopCandidate::UncertifiedTerminalStopCandidate(
  const AdmittedBaseTurnaroundEvidence & admitted_base,
  CanonicalPiecewiseTrajectory trajectory)
: admitted_base_(admitted_base), trajectory_(std::move(trajectory)) {}

const AdmittedBaseTurnaroundEvidence &
UncertifiedTerminalStopCandidate::admitted_base() const noexcept
{
  return admitted_base_;
}

const CanonicalPiecewiseTrajectory &
UncertifiedTerminalStopCandidate::trajectory() const noexcept
{
  return trajectory_;
}

TerminalStopCandidateBuildResult
build_uncertified_terminal_stop_candidate(
  const AdmittedBaseTurnaroundEvidence & admitted_base,
  const TerminalStopCandidateRequest & request)
{
  if (!std::isfinite(request.nominal_outbound_stop_distance_m) ||
    request.nominal_outbound_stop_distance_m <= 0.0 ||
    !std::isfinite(request.duration_s) ||
    request.duration_s < kMinimumQuinticDurationS)
  {
    return failure(TerminalStopCandidateBuildStatus::InvalidRequest);
  }

  const auto & evidence = admitted_base.evidence();
  const double maximum_duration =
    evidence.motion_envelope.maximum_certified_trajectory_duration_s;
  if (request.duration_s > maximum_duration) {
    return failure(
      TerminalStopCandidateBuildStatus::
      RequestedDurationOutsideAdmittedDomain);
  }

  std::array<double, 3> terminal_position{};
  if (!nominal_terminal_position(
      evidence.terminal_passage.guaranteed_inner,
      request.nominal_outbound_stop_distance_m,
      terminal_position))
  {
    return failure(
      TerminalStopCandidateBuildStatus::
      NominalEndpointNumericallyUnrepresentable);
  }

  QuinticKnot start{};
  start.translation = evidence.vehicle.state;
  start.yaw.unwrapped_yaw_rad = evidence.vehicle.yaw_rad;
  start.yaw.yaw_rate_rad_s = evidence.vehicle.yaw_rate_rad_s;
  // VehicleStateEvidence V1 has no yaw-acceleration measurement. Zero is only
  // the baseline candidate convention and receives no dynamics authority.
  start.yaw.yaw_acceleration_rad_s2 = 0.0;

  QuinticKnot finish{};
  finish.translation.position = terminal_position;
  finish.yaw.unwrapped_yaw_rad = evidence.vehicle.yaw_rad;

  const CanonicalTrajectoryBuildLimits build_limits{
    1U, maximum_duration};
  auto built = CanonicalPiecewiseTrajectory::create(
    std::vector<QuinticKnot>{start, finish},
    std::vector<double>{request.duration_s},
    build_limits);
  if (built.status != CanonicalTrajectoryBuildStatus::Ready ||
    !built.trajectory.has_value())
  {
    return failure(
      TerminalStopCandidateBuildStatus::CanonicalConstructionFailed);
  }

  UncertifiedTerminalStopCandidate candidate{
    admitted_base, std::move(*built.trajectory)};
  return {
    TerminalStopCandidateBuildStatus::UncertifiedCandidateBuilt,
    std::optional<UncertifiedTerminalStopCandidate>{std::move(candidate)}};
}

}  // namespace racing_planning
