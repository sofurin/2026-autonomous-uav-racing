#pragma once

#include "racing_planning/global_quintic_bspline_trajectory.hpp"
#include "racing_planning/minimum_jerk_candidate.hpp"

#include <cstdint>
#include <optional>
#include <string_view>

namespace racing_planning
{

enum class GlobalSplineMinimumJerkBuildStatus : std::uint8_t
{
  UncertifiedCandidateBuilt,
  InvalidRequest,
  ResourceLimit,
  // Quality/adaptation failures and numerical failures are unknown outcomes,
  // never proof that the requested route is physically infeasible.
  LegacyQualityGateRejected,
  NumericalFinalizationFailure,
  // Reserved for an internal invariant mismatch while assembling the fixed
  // global representation. This is also not an infeasibility result.
  GlobalAssemblyFailed,
};

struct GlobalSplineMinimumJerkBuildResult;

// Identifies the project-owned global finalizer and its pinned legacy MINCO
// quality gate. It remains available when a build fails.
std::string_view global_spline_minimum_jerk_generator_profile_id() noexcept;

// V2 keeps the fixed MINCO implementation as a compatibility and quality gate,
// then independently finalizes the request into one structural C4/C2 global
// spline. This remains an uncertified candidate, not flight authority.
class UncertifiedGlobalSplineMinimumJerkCandidate final
{
public:
  UncertifiedGlobalSplineMinimumJerkCandidate(
    const UncertifiedGlobalSplineMinimumJerkCandidate &) = default;
  UncertifiedGlobalSplineMinimumJerkCandidate & operator=(
    const UncertifiedGlobalSplineMinimumJerkCandidate &) = default;
  UncertifiedGlobalSplineMinimumJerkCandidate(
    UncertifiedGlobalSplineMinimumJerkCandidate &&) noexcept = default;
  UncertifiedGlobalSplineMinimumJerkCandidate & operator=(
    UncertifiedGlobalSplineMinimumJerkCandidate &&) noexcept = default;

  const GlobalQuinticBsplineTrajectory & trajectory() const noexcept;
  std::string_view generator_profile_id() const noexcept;

private:
  friend GlobalSplineMinimumJerkBuildResult
  build_uncertified_global_spline_minimum_jerk_candidate(
    const MinimumJerkCandidateRequest & request,
    CanonicalTrajectoryBuildLimits limits);

  explicit UncertifiedGlobalSplineMinimumJerkCandidate(
    GlobalQuinticBsplineTrajectory trajectory);

  GlobalQuinticBsplineTrajectory trajectory_;
};

struct GlobalSplineMinimumJerkBuildResult
{
  GlobalSplineMinimumJerkBuildStatus status{
    GlobalSplineMinimumJerkBuildStatus::InvalidRequest};
  std::optional<UncertifiedGlobalSplineMinimumJerkCandidate> candidate{};
};

GlobalSplineMinimumJerkBuildResult
build_uncertified_global_spline_minimum_jerk_candidate(
  const MinimumJerkCandidateRequest & request,
  CanonicalTrajectoryBuildLimits limits = {});

}  // namespace racing_planning
