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
  using PositionBernsteinControlPoints =
    std::array<std::array<double, 6>, 3>;

  QuinticSegment(
    const TrajectoryState & start, const TrajectoryState & finish,
    double duration_s);

  // Low-level exact import for certifying an already-canonical polynomial.
  // This creates one segment only and does not claim continuity with any
  // adjacent segment.
  static QuinticSegment from_position_bernstein(
    const PositionBernsteinControlPoints & control_points,
    double duration_s);

  TrajectoryState sample(double time_s) const;
  std::array<double, 3> sample_derivative(
    double time_s, std::size_t derivative_order) const;
  // Compares this segment's end derivative with the following segment's
  // start derivative as exact rational values of the stored IEEE-754
  // coefficients and durations. No floating evaluation or tolerance is used.
  bool exact_endpoint_derivative_matches(
    const QuinticSegment & following,
    std::size_t derivative_order) const;
  double duration() const;
  const PositionBernsteinControlPoints &
  position_bernstein_control_points() const noexcept;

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
  struct RawBernsteinTag {};

  QuinticSegment(
    const PositionBernsteinControlPoints & control_points,
    double duration_s, RawBernsteinTag);

  // Position control points in the degree-five Bernstein basis over normalized
  // time u in [0, 1]. The same representation is sampled and certified.
  PositionBernsteinControlPoints control_points_{};
  double duration_s_{0.0};
};

}  // namespace racing_planning
