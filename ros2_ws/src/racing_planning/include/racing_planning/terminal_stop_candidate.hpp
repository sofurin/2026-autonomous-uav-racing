#pragma once

#include "racing_planning/piecewise_quintic_trajectory.hpp"
#include "racing_planning/turnaround_evidence.hpp"

#include <cstdint>
#include <optional>

namespace racing_planning
{

struct TerminalStopCandidateRequest
{
  // Nominal distance from the admitted passage center along its actual binary
  // outbound normal. Positive distance alone proves neither crossing nor free
  // space behind the passage.
  double nominal_outbound_stop_distance_m{0.0};
  // Exact duration requested for the single-piece baseline candidate.
  double duration_s{0.0};
};

enum class TerminalStopCandidateBuildStatus : std::uint8_t
{
  // A polynomial proposal only. It has no corridor, passage, dynamics,
  // braking, freshness, lease, adoption, or execution witness.
  UncertifiedCandidateBuilt,
  InvalidRequest,
  RequestedDurationOutsideAdmittedDomain,
  NominalEndpointNumericallyUnrepresentable,
  // Construction failure is not a proof of mathematical infeasibility.
  CanonicalConstructionFailed,
};

struct TerminalStopCandidateBuildResult;

// Preview-free value object that binds the exact admitted base snapshot to the
// exact canonical proposal. Its name deliberately prevents downstream code
// from mistaking successful construction for safety certification.
class UncertifiedTerminalStopCandidate final
{
public:
  UncertifiedTerminalStopCandidate(
    const UncertifiedTerminalStopCandidate &) = default;
  UncertifiedTerminalStopCandidate & operator=(
    const UncertifiedTerminalStopCandidate &) = default;
  UncertifiedTerminalStopCandidate(
    UncertifiedTerminalStopCandidate &&) noexcept = default;
  UncertifiedTerminalStopCandidate & operator=(
    UncertifiedTerminalStopCandidate &&) noexcept = default;

  const AdmittedBaseTurnaroundEvidence & admitted_base() const noexcept;
  const CanonicalPiecewiseTrajectory & trajectory() const noexcept;

private:
  friend TerminalStopCandidateBuildResult
  build_uncertified_terminal_stop_candidate(
    const AdmittedBaseTurnaroundEvidence & admitted_base,
    const TerminalStopCandidateRequest & request);

  UncertifiedTerminalStopCandidate(
    const AdmittedBaseTurnaroundEvidence & admitted_base,
    CanonicalPiecewiseTrajectory trajectory);

  AdmittedBaseTurnaroundEvidence admitted_base_;
  CanonicalPiecewiseTrajectory trajectory_;
};

struct TerminalStopCandidateBuildResult
{
  TerminalStopCandidateBuildStatus status{
    TerminalStopCandidateBuildStatus::InvalidRequest};
  std::optional<UncertifiedTerminalStopCandidate> candidate{};
};

TerminalStopCandidateBuildResult
build_uncertified_terminal_stop_candidate(
  const AdmittedBaseTurnaroundEvidence & admitted_base,
  const TerminalStopCandidateRequest & request);

}  // namespace racing_planning
