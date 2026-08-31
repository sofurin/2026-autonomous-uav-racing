#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace racing_planning
{

inline constexpr double kMinimumQuinticDurationS = 1.0e-6;

struct TrajectoryState
{
  std::array<double, 3> position{};
  std::array<double, 3> velocity{};
  std::array<double, 3> acceleration{};
};

struct ScalarBounds
{
  double minimum{0.0};
  double maximum{0.0};
};

struct ConvexHalfSpace
{
  // A point is inside when dot(normal, position) <= maximum_projection_m.
  std::array<double, 3> normal{};
  double maximum_projection_m{0.0};
};

enum class DurationSearchStatus : std::uint8_t
{
  CandidateFound,
  NoCandidateWithinBudget,
};

struct DurationSearchResult
{
  DurationSearchStatus status{DurationSearchStatus::NoCandidateWithinBudget};
  double duration_s{0.0};
  std::size_t evaluations{0U};
};

// This is a deterministic bounded candidate search, not an infeasibility
// proof. NoCandidateWithinBudget must fail closed or be retried by a complete
// optimizer; it must never be reported as mathematically infeasible.
DurationSearchResult search_constrained_quintic_duration(
  const TrajectoryState & start, const TrajectoryState & finish,
  double initial_duration_s, double max_speed_m_s,
  double max_acceleration_m_s2);

// Compatibility wrapper for existing fail-closed callers. Throws when the
// bounded search returns no candidate, without claiming that no solution exists.
double constrained_quintic_duration(
  const TrajectoryState & start, const TrajectoryState & finish,
  double initial_duration_s, double max_speed_m_s,
  double max_acceleration_m_s2);

class QuinticSegment
{
public:
  QuinticSegment(
    const TrajectoryState & start, const TrajectoryState & finish,
    double duration_s);

  TrajectoryState sample(double time_s) const;
  double duration() const;

  // Conservative bounds over the entire continuous segment, not samples.
  // derivative_order 0, 1, and 2 correspond to position, velocity, and
  // acceleration. Orders through the polynomial degree (5) are supported.
  ScalarBounds projected_derivative_bounds(
    const std::array<double, 3> & direction,
    std::size_t derivative_order) const;
  double conservative_derivative_norm_bound(
    std::size_t derivative_order) const;
  bool is_contained_in_convex_corridor(
    const std::vector<ConvexHalfSpace> & half_spaces,
    double clearance_m) const;

private:
  // Position control points in the degree-five Bernstein basis over normalized
  // time u in [0, 1]. The same representation is sampled and certified.
  std::array<std::array<double, 6>, 3> control_points_{};
  double duration_s_{0.0};
};

}  // namespace racing_planning
