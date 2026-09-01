#pragma once

#include "racing_planning/global_spline_minimum_jerk_candidate.hpp"
#include "racing_planning/serpentine_gate_selector.hpp"

#include <cstdint>
#include <optional>

namespace racing_planning
{

// Deterministic timing policy for a diagnostic rolling request. These limits
// bound request construction only; they are not dynamics, braking, corridor,
// tracking, freshness, adoption, or execution limits.
struct RollingMincoShadowPolicy final
{
  double nominal_speed_m_s{0.0};
  double minimum_piece_duration_s{0.0};
  double maximum_piece_duration_s{0.0};
  double maximum_total_duration_s{0.0};
  double post_terminal_stop_distance_m{0.0};
};

// Stable diagnostic outcomes. No failure means that the requested motion is
// physically infeasible, and no success grants trajectory or vehicle authority.
enum class RollingMincoShadowBuildStatus : std::uint8_t
{
  UncertifiedCandidateBuilt = 0U,
  InvalidPrefix = 1U,
  InvalidEventTimeStart = 2U,
  InvalidCourseHeading = 3U,
  InvalidPolicy = 4U,
  TotalDurationLimitExceeded = 5U,
  BackendRequestRejected = 6U,
  ResourceLimit = 7U,
  MincoQualityGateRejected = 8U,
  NumericalFinalizationFailure = 9U,
  GlobalAssemblyFailed = 10U,
  InternalFailure = 11U,
};

struct RollingMincoShadowBuildResult;

// Binds one sealed rolling prefix and its generated request to the existing
// global MINCO V2 output. Every layer remains explicitly uncertified and
// shadow-only. This type carries no corridor/braking/freshness certificate,
// evidence lease, adoption token, controller setpoint, or execution authority.
class UncertifiedRollingMincoShadowCandidate final
{
public:
  UncertifiedRollingMincoShadowCandidate(
    const UncertifiedRollingMincoShadowCandidate &) = default;
  UncertifiedRollingMincoShadowCandidate & operator=(
    const UncertifiedRollingMincoShadowCandidate &) = default;
  UncertifiedRollingMincoShadowCandidate(
    UncertifiedRollingMincoShadowCandidate &&) noexcept = default;
  UncertifiedRollingMincoShadowCandidate & operator=(
    UncertifiedRollingMincoShadowCandidate &&) noexcept = default;

  // Retains snapshot provenance and the bounded per-gate logical slot,
  // source-local track ID, and geometry revision used by this request.
  const OrderedFreshGatePrefix & source_prefix() const noexcept;
  const MinimumJerkCandidateRequest & request() const noexcept;
  const UncertifiedGlobalSplineMinimumJerkCandidate &
  uncertified_minco_candidate() const noexcept;

private:
  friend RollingMincoShadowBuildResult
  build_uncertified_rolling_minco_shadow_candidate(
    const OrderedFreshGatePrefix & source_prefix,
    const QuinticKnot & event_time_start,
    double course_heading_rad,
    RollingMincoShadowPolicy policy) noexcept;

  UncertifiedRollingMincoShadowCandidate(
    OrderedFreshGatePrefix source_prefix,
    MinimumJerkCandidateRequest request,
    UncertifiedGlobalSplineMinimumJerkCandidate minco_candidate);

  OrderedFreshGatePrefix source_prefix_;
  MinimumJerkCandidateRequest request_;
  UncertifiedGlobalSplineMinimumJerkCandidate minco_candidate_;
};

struct RollingMincoShadowBuildResult final
{
  RollingMincoShadowBuildStatus status{
    RollingMincoShadowBuildStatus::InvalidPrefix};
  // Populated exactly when the global MINCO backend was called, including a
  // backend rejection. This keeps shadow telemetry from guessing whether a
  // ResourceLimit happened while forming the request or inside MINCO.
  std::optional<GlobalSplineMinimumJerkBuildStatus> backend_status{};
  std::optional<UncertifiedRollingMincoShadowCandidate> candidate{};
};

// event_time_start is asserted by the caller to describe the same event time
// and frame as source_prefix. QuinticKnot contains no timestamp, so this pure
// core cannot independently establish that assertion. The course heading is
// lifted to the equivalent unwrapped angle nearest event_time_start.yaw.
//
// For K in [1, 3], the request has K gate-center interior positions and K+1
// pieces. Each duration is clamp(distance / nominal_speed, min, max). The
// terminal point is post_terminal_stop_distance_m beyond the last gate along
// the course heading, with zero translation/yaw velocity and acceleration.
RollingMincoShadowBuildResult
build_uncertified_rolling_minco_shadow_candidate(
  const OrderedFreshGatePrefix & source_prefix,
  const QuinticKnot & event_time_start,
  double course_heading_rad,
  RollingMincoShadowPolicy policy) noexcept;

}  // namespace racing_planning
