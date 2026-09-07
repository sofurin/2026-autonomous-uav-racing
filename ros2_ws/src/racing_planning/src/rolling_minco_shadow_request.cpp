#include "racing_planning/rolling_minco_shadow_request.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <new>
#include <utility>

namespace racing_planning
{
namespace
{

bool finite_vector(const std::array<double, 3> & values) noexcept
{
  return std::all_of(
    values.begin(), values.end(), [](const double value) {
      return std::isfinite(value);
    });
}

bool valid_knot(const QuinticKnot & knot) noexcept
{
  return finite_vector(knot.translation.position) &&
         finite_vector(knot.translation.velocity) &&
         finite_vector(knot.translation.acceleration) &&
         std::isfinite(knot.yaw.unwrapped_yaw_rad) &&
         std::isfinite(knot.yaw.yaw_rate_rad_s) &&
         std::isfinite(knot.yaw.yaw_acceleration_rad_s2);
}

bool valid_prefix(const OrderedFreshGatePrefix & prefix) noexcept
{
  if (prefix.tracker_source_instance() == 0U ||
    prefix.world_frame_epoch() == 0U ||
    prefix.monotonic_clock_epoch() == 0U || prefix.batch_revision() == 0U ||
    !std::isfinite(prefix.snapshot_time_s()) || prefix.gate_count() == 0U ||
    prefix.gate_count() > OrderedFreshGatePrefix::kMaximumGateCount ||
    prefix.stop_reason() == OrderedFreshGatePrefixStopReason::InternalPlanInvariant)
  {
    return false;
  }
  for (std::size_t index = 0U; index < prefix.gate_count(); ++index) {
    const auto & gate = prefix.gates()[index];
    if (gate.track.id == 0U || gate.track.geometry_revision == 0U ||
      !finite_vector(gate.track.center))
    {
      return false;
    }
  }
  return true;
}

bool valid_policy(const RollingMincoShadowPolicy & policy) noexcept
{
  const bool finite = std::isfinite(policy.nominal_speed_m_s) &&
    std::isfinite(policy.minimum_piece_duration_s) &&
    std::isfinite(policy.maximum_piece_duration_s) &&
    std::isfinite(policy.maximum_total_duration_s) &&
    std::isfinite(policy.post_terminal_stop_distance_m);
  return finite && policy.nominal_speed_m_s > 0.0 &&
         policy.minimum_piece_duration_s >= kMinimumQuinticDurationS &&
         policy.maximum_piece_duration_s >= policy.minimum_piece_duration_s &&
         policy.maximum_total_duration_s >= policy.minimum_piece_duration_s &&
         policy.post_terminal_stop_distance_m > 0.0;
}

double nearest_unwrapped_heading(
  const double course_heading_rad, const double reference_yaw_rad) noexcept
{
  const double two_pi = 2.0 * std::acos(-1.0);
  return reference_yaw_rad +
         std::remainder(course_heading_rad - reference_yaw_rad, two_pi);
}

std::optional<double> distance_between(
  const std::array<double, 3> & left,
  const std::array<double, 3> & right) noexcept
{
  const double dx = right[0U] - left[0U];
  const double dy = right[1U] - left[1U];
  const double dz = right[2U] - left[2U];
  if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) {
    return std::nullopt;
  }
  const double distance = std::hypot(dx, dy, dz);
  if (!std::isfinite(distance)) {
    return std::nullopt;
  }
  return distance;
}

RollingMincoShadowBuildResult failure(
  const RollingMincoShadowBuildStatus status,
  const std::optional<GlobalSplineMinimumJerkBuildStatus>
  backend_status = std::nullopt) noexcept
{
  return {status, backend_status, std::nullopt};
}

RollingMincoShadowBuildStatus map_backend_status(
  const GlobalSplineMinimumJerkBuildStatus status) noexcept
{
  switch (status) {
    case GlobalSplineMinimumJerkBuildStatus::UncertifiedCandidateBuilt:
      return RollingMincoShadowBuildStatus::UncertifiedCandidateBuilt;
    case GlobalSplineMinimumJerkBuildStatus::InvalidRequest:
      return RollingMincoShadowBuildStatus::BackendRequestRejected;
    case GlobalSplineMinimumJerkBuildStatus::ResourceLimit:
      return RollingMincoShadowBuildStatus::ResourceLimit;
    case GlobalSplineMinimumJerkBuildStatus::LegacyQualityGateRejected:
      return RollingMincoShadowBuildStatus::MincoQualityGateRejected;
    case GlobalSplineMinimumJerkBuildStatus::NumericalFinalizationFailure:
      return RollingMincoShadowBuildStatus::NumericalFinalizationFailure;
    case GlobalSplineMinimumJerkBuildStatus::GlobalAssemblyFailed:
      return RollingMincoShadowBuildStatus::GlobalAssemblyFailed;
  }
  return RollingMincoShadowBuildStatus::InternalFailure;
}

}  // namespace

const OrderedFreshGatePrefix &
UncertifiedRollingMincoShadowCandidate::source_prefix() const noexcept
{
  return source_prefix_;
}

const MinimumJerkCandidateRequest &
UncertifiedRollingMincoShadowCandidate::request() const noexcept
{
  return request_;
}

const UncertifiedGlobalSplineMinimumJerkCandidate &
UncertifiedRollingMincoShadowCandidate::uncertified_minco_candidate() const noexcept
{
  return minco_candidate_;
}

UncertifiedRollingMincoShadowCandidate::UncertifiedRollingMincoShadowCandidate(
  OrderedFreshGatePrefix source_prefix,
  MinimumJerkCandidateRequest request,
  UncertifiedGlobalSplineMinimumJerkCandidate minco_candidate)
: source_prefix_(std::move(source_prefix)),
  request_(std::move(request)),
  minco_candidate_(std::move(minco_candidate))
{
}

RollingMincoShadowBuildResult
build_uncertified_rolling_minco_shadow_candidate(
  const OrderedFreshGatePrefix & source_prefix,
  const QuinticKnot & event_time_start,
  const double course_heading_rad,
  const RollingMincoShadowPolicy policy) noexcept
{
  if (!valid_prefix(source_prefix)) {
    return failure(RollingMincoShadowBuildStatus::InvalidPrefix);
  }
  if (!valid_knot(event_time_start)) {
    return failure(RollingMincoShadowBuildStatus::InvalidEventTimeStart);
  }
  if (!std::isfinite(course_heading_rad)) {
    return failure(RollingMincoShadowBuildStatus::InvalidCourseHeading);
  }
  if (!valid_policy(policy)) {
    return failure(RollingMincoShadowBuildStatus::InvalidPolicy);
  }

  try {
    const double unwrapped_heading = nearest_unwrapped_heading(
      course_heading_rad, event_time_start.yaw.unwrapped_yaw_rad);
    if (!std::isfinite(unwrapped_heading)) {
      return failure(RollingMincoShadowBuildStatus::InvalidCourseHeading);
    }

    MinimumJerkCandidateRequest request{};
    request.start = event_time_start;
    request.interior_positions_m.reserve(source_prefix.gate_count());
    request.interior_yaw_states.reserve(source_prefix.gate_count());
    request.piece_durations_s.reserve(source_prefix.gate_count() + 1U);

    double total_duration_s = 0.0;
    auto previous_position = event_time_start.translation.position;
    const auto append_piece_duration =
      [&policy, &request, &total_duration_s](const double distance_m) ->
      std::optional<RollingMincoShadowBuildStatus> {
        const double raw_duration_s = distance_m / policy.nominal_speed_m_s;
        if (!std::isfinite(raw_duration_s)) {
          return RollingMincoShadowBuildStatus::InvalidPolicy;
        }
        const double duration_s = std::clamp(
          raw_duration_s, policy.minimum_piece_duration_s,
          policy.maximum_piece_duration_s);
        if (!std::isfinite(duration_s)) {
          return RollingMincoShadowBuildStatus::InvalidPolicy;
        }
        if (duration_s > policy.maximum_total_duration_s - total_duration_s) {
          return RollingMincoShadowBuildStatus::TotalDurationLimitExceeded;
        }
        request.piece_durations_s.push_back(duration_s);
        total_duration_s += duration_s;
        return std::nullopt;
      };

    for (std::size_t index = 0U; index < source_prefix.gate_count(); ++index) {
      const auto & gate_center = source_prefix.gates()[index].track.center;
      const auto distance_m = distance_between(previous_position, gate_center);
      if (!distance_m.has_value()) {
        return failure(RollingMincoShadowBuildStatus::BackendRequestRejected);
      }
      const auto duration_failure = append_piece_duration(*distance_m);
      if (duration_failure.has_value()) {
        return failure(*duration_failure);
      }
      request.interior_positions_m.push_back(gate_center);
      request.interior_yaw_states.push_back({unwrapped_heading, 0.0, 0.0});
      previous_position = gate_center;
    }

    const double heading_x = std::cos(unwrapped_heading);
    const double heading_y = std::sin(unwrapped_heading);
    std::array<double, 3> terminal_position{{
      previous_position[0U] +
      policy.post_terminal_stop_distance_m * heading_x,
      previous_position[1U] +
      policy.post_terminal_stop_distance_m * heading_y,
      previous_position[2U]}};
    if (!finite_vector(terminal_position)) {
      return failure(RollingMincoShadowBuildStatus::BackendRequestRejected);
    }
    const auto stop_distance_m = distance_between(previous_position, terminal_position);
    if (!stop_distance_m.has_value()) {
      return failure(RollingMincoShadowBuildStatus::BackendRequestRejected);
    }
    const auto duration_failure = append_piece_duration(*stop_distance_m);
    if (duration_failure.has_value()) {
      return failure(*duration_failure);
    }
    request.terminal = {{terminal_position, {}, {}}, {unwrapped_heading, 0.0, 0.0}};

    CanonicalTrajectoryBuildLimits limits{};
    limits.maximum_piece_count = source_prefix.gate_count() + 1U;
    limits.maximum_total_duration_s = policy.maximum_total_duration_s;
    auto backend = build_uncertified_global_spline_minimum_jerk_candidate(
      request, limits);
    const auto mapped_status = map_backend_status(backend.status);
    if (mapped_status != RollingMincoShadowBuildStatus::UncertifiedCandidateBuilt) {
      return failure(mapped_status, backend.status);
    }
    if (!backend.candidate.has_value()) {
      return failure(RollingMincoShadowBuildStatus::InternalFailure);
    }

    UncertifiedRollingMincoShadowCandidate candidate{
      source_prefix, std::move(request), std::move(*backend.candidate)};
    return {
      RollingMincoShadowBuildStatus::UncertifiedCandidateBuilt,
      backend.status,
      std::optional<UncertifiedRollingMincoShadowCandidate>{std::move(candidate)}};
  } catch (const std::bad_alloc &) {
    return failure(RollingMincoShadowBuildStatus::ResourceLimit);
  } catch (...) {
    return failure(RollingMincoShadowBuildStatus::InternalFailure);
  }
}

}  // namespace racing_planning
