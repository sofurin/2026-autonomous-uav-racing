#pragma once

#include "racing_planning/quintic_segment.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace racing_planning
{

namespace detail
{
class CanonicalTrajectoryAssembler;
}  // namespace detail

struct YawState
{
  // Yaw is an unwrapped continuous lift. Do not canonicalize each piece into
  // [-pi, pi], because doing so would introduce artificial discontinuities.
  double unwrapped_yaw_rad{0.0};
  double yaw_rate_rad_s{0.0};
  double yaw_acceleration_rad_s2{0.0};
};

struct QuinticKnot
{
  TrajectoryState translation{};
  YawState yaw{};
};

struct CanonicalTrajectorySample
{
  TrajectoryState translation{};
  YawState yaw{};
};

struct QuinticPieceCoefficients
{
  // Position and yaw use the normalized degree-five Bernstein basis over the
  // same local interval. These coefficients are the representation consumed
  // by sampling and by later continuous certifiers.
  double start_time_s{0.0};
  double end_time_s{0.0};
  double duration_s{0.0};
  std::array<std::array<double, 6>, 3> position_bernstein_m{};
  std::array<double, 6> yaw_bernstein_rad{};
};

enum class CanonicalTrajectoryBuildStatus : std::uint8_t
{
  Ready,
  InvalidInput,
  ResourceLimit,
  NumericallyUnrepresentable,
};

struct CanonicalTrajectoryBuildLimits
{
  // These finite positive limits bound construction work; they do not prove
  // that a trajectory is dynamically or spatially safe.
  std::size_t maximum_piece_count{16U};
  double maximum_total_duration_s{60.0};
};

struct CanonicalTrajectoryBuildResult;

// Backend-independent value object built from shared PVA/yaw knots. Raw
// independent pieces are intentionally not accepted, and translation/yaw use
// one clock. This is not a collision certificate, evidence lease, adoption
// proof, or flight authorization.
class CanonicalPiecewiseTrajectory final
{
public:
  CanonicalPiecewiseTrajectory(const CanonicalPiecewiseTrajectory &) = default;
  CanonicalPiecewiseTrajectory & operator=(
    const CanonicalPiecewiseTrajectory &) = default;
  CanonicalPiecewiseTrajectory(CanonicalPiecewiseTrajectory &&) noexcept = default;
  CanonicalPiecewiseTrajectory & operator=(
    CanonicalPiecewiseTrajectory &&) noexcept = default;

  static CanonicalTrajectoryBuildResult create(
    const std::vector<QuinticKnot> & knots,
    const std::vector<double> & piece_durations_s,
    CanonicalTrajectoryBuildLimits limits = {});

  double duration_s() const noexcept;
  std::size_t piece_count() const noexcept;
  const QuinticPieceCoefficients & piece(std::size_t index) const;
  // Construction-request metadata. Floating coefficient realization can make
  // endpoint derivatives differ by a few ulps; safety code must use the
  // realized accessors below and prove any capture residual separately.
  const QuinticKnot & start_knot() const noexcept;
  const QuinticKnot & terminal_knot() const noexcept;
  // Exact boundary values emitted by sample_at() in the execution scalar.
  QuinticKnot realized_start_knot() const noexcept;
  QuinticKnot realized_terminal_knot() const noexcept;

  // Domain: [0, duration_s()]. Interior pieces are half-open, and an exact
  // join belongs to the following piece. Invalid or out-of-range times fail.
  std::optional<CanonicalTrajectorySample> sample_at(
    double local_time_s) const noexcept;

private:
  friend class detail::CanonicalTrajectoryAssembler;

  CanonicalPiecewiseTrajectory(
    std::vector<QuinticKnot> knots,
    std::vector<QuinticPieceCoefficients> pieces,
    double total_duration_s);

  std::vector<QuinticKnot> knots_{};
  std::vector<QuinticPieceCoefficients> pieces_{};
  double total_duration_s_{0.0};
};

struct CanonicalTrajectoryBuildResult
{
  CanonicalTrajectoryBuildStatus status{
    CanonicalTrajectoryBuildStatus::InvalidInput};
  std::optional<CanonicalPiecewiseTrajectory> trajectory{};
};

}  // namespace racing_planning
