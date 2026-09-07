#pragma once

#include "racing_planning/piecewise_quintic_trajectory.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <string_view>
#include <vector>

namespace racing_planning
{

// Backend-neutral boundary-value problem for an untrusted minimum-jerk
// coefficient generator. Translation fixes only interior positions; endpoint
// PVA comes from start/terminal. Yaw uses explicit PVA knots on the same clock.
struct MinimumJerkCandidateRequest
{
  QuinticKnot start{};
  QuinticKnot terminal{};
  std::vector<std::array<double, 3>> interior_positions_m{};
  std::vector<YawState> interior_yaw_states{};
  std::vector<double> piece_durations_s{};
};

enum class MinimumJerkCandidateBuildStatus : std::uint8_t
{
  // Coefficients were generated and normalized into the canonical motion
  // object. This is not a continuity, corridor, dynamics, braking, evidence,
  // adoption, lease, or execution certificate.
  UncertifiedCandidateBuilt,
  InvalidRequest,
  ResourceLimit,
  // Covers the private solve, coefficient conversion, and yaw adaptation.
  // It is not proof that the requested path is infeasible.
  NumericalAdaptationFailure,
  CanonicalValidationFailed,
};

struct MinimumJerkCandidateBuildResult;

// Identifies both the project-owned numeric policy and its pinned upstream
// solver. This is available even when a build fails so diagnostics never need
// to infer which implementation was attempted from a missing candidate.
std::string_view minimum_jerk_generator_profile_id() noexcept;

class UncertifiedMinimumJerkCandidate final
{
public:
  UncertifiedMinimumJerkCandidate(
    const UncertifiedMinimumJerkCandidate &) = default;
  UncertifiedMinimumJerkCandidate & operator=(
    const UncertifiedMinimumJerkCandidate &) = default;
  UncertifiedMinimumJerkCandidate(
    UncertifiedMinimumJerkCandidate &&) noexcept = default;
  UncertifiedMinimumJerkCandidate & operator=(
    UncertifiedMinimumJerkCandidate &&) noexcept = default;

  const CanonicalPiecewiseTrajectory & trajectory() const noexcept;
  std::string_view generator_profile_id() const noexcept;

private:
  friend MinimumJerkCandidateBuildResult
  build_uncertified_minimum_jerk_candidate(
    const MinimumJerkCandidateRequest & request,
    CanonicalTrajectoryBuildLimits limits);

  explicit UncertifiedMinimumJerkCandidate(
    CanonicalPiecewiseTrajectory trajectory);

  CanonicalPiecewiseTrajectory trajectory_;
};

struct MinimumJerkCandidateBuildResult
{
  MinimumJerkCandidateBuildStatus status{
    MinimumJerkCandidateBuildStatus::InvalidRequest};
  std::optional<UncertifiedMinimumJerkCandidate> candidate{};
};

// The current implementation adapts the fixed MINCO_S3NU core named in
// ADR-004 behind this project-owned API. Any generated candidate must still
// pass the independent continuous certifiers before it can be adopted. The V1
// private numeric domain also rejects represented piece-duration ratios above
// 32; that quality gate is not an infeasibility proof.
MinimumJerkCandidateBuildResult build_uncertified_minimum_jerk_candidate(
  const MinimumJerkCandidateRequest & request,
  CanonicalTrajectoryBuildLimits limits = {});

}  // namespace racing_planning
