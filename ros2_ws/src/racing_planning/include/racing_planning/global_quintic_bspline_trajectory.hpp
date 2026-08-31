#pragma once

#include "racing_planning/piecewise_quintic_trajectory.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>
#include <vector>

namespace racing_planning
{

enum class GlobalQuinticBsplineBuildStatus : std::uint8_t
{
  Ready,
  InvalidInput,
  ResourceLimit,
  NumericallyUnrepresentable,
};

struct GlobalQuinticBsplineBuildResult;

// The profile names the stored-field/evaluator numeric contract. The runtime
// query additionally checks the current rounding and gradual-underflow mode;
// construction and sampling fail closed when that environment is unsupported.
std::string_view global_quintic_bspline_representation_profile_id() noexcept;
bool global_quintic_bspline_numeric_environment_supported() noexcept;

// Backend-independent, non-rational degree-five B-spline value object.
// Translation and yaw share break times, but use knot multiplicities that
// structurally provide C4 translation and C2 yaw continuity at internal
// breaks. This representation alone is not a corridor, dynamics, adoption,
// or execution certificate.
class GlobalQuinticBsplineTrajectory final
{
public:
  using TranslationControlPoint = std::array<double, 3>;

  GlobalQuinticBsplineTrajectory(
    const GlobalQuinticBsplineTrajectory &) = default;
  GlobalQuinticBsplineTrajectory & operator=(
    const GlobalQuinticBsplineTrajectory &) = default;
  GlobalQuinticBsplineTrajectory(
    GlobalQuinticBsplineTrajectory &&) noexcept = default;
  GlobalQuinticBsplineTrajectory & operator=(
    GlobalQuinticBsplineTrajectory &&) noexcept = default;

  static GlobalQuinticBsplineBuildResult create(
    const std::vector<double> & break_times_s,
    const std::vector<TranslationControlPoint> & translation_control_points_m,
    const std::vector<double> & yaw_control_points_rad);

  std::size_t piece_count() const noexcept;
  double duration_s() const noexcept;
  double break_time_s(std::size_t index) const;
  const std::vector<TranslationControlPoint> &
  translation_control_points_m() const noexcept;
  const std::vector<TranslationControlPoint> &
  translation_velocity_control_points_m_s() const noexcept;
  const std::vector<TranslationControlPoint> &
  translation_acceleration_control_points_m_s2() const noexcept;
  const std::vector<double> & yaw_control_points_rad() const noexcept;
  const std::vector<double> & yaw_rate_control_points_rad_s() const noexcept;
  const std::vector<double> &
  yaw_acceleration_control_points_rad_s2() const noexcept;

  // Domain: [0, duration_s()]. At an exact internal break, evaluation uses
  // the following knot span. Position and yaw use the original global control
  // nets. The returned derivative fields use the fixed, stored binary64
  // derivative control nets exposed above; they are part of this profile and
  // are not silently recomputed by a consumer. A later certifier must enclose
  // these actual fields and their consistency error, not only an ideal real-
  // arithmetic derivative. Every stored field remains one global function.
  std::optional<CanonicalTrajectorySample> sample_at(
    double local_time_s) const noexcept;

  QuinticKnot realized_start_knot() const noexcept;
  QuinticKnot realized_terminal_knot() const noexcept;
  std::string_view representation_profile_id() const noexcept;

private:
  GlobalQuinticBsplineTrajectory(
    std::vector<double> break_times_s,
    std::vector<TranslationControlPoint> translation_control_points_m,
    std::vector<double> yaw_control_points_rad,
    std::vector<double> translation_knots_s,
    std::vector<double> yaw_knots_s,
    std::vector<TranslationControlPoint> translation_velocity_controls_m_s,
    std::vector<TranslationControlPoint> translation_acceleration_controls_m_s2,
    std::vector<double> yaw_rate_controls_rad_s,
    std::vector<double> yaw_acceleration_controls_rad_s2,
    QuinticKnot realized_start_knot,
    QuinticKnot realized_terminal_knot);

  std::vector<double> break_times_s_{};
  std::vector<TranslationControlPoint> translation_control_points_m_{};
  std::vector<double> yaw_control_points_rad_{};
  std::vector<double> translation_knots_s_{};
  std::vector<double> yaw_knots_s_{};
  std::vector<TranslationControlPoint> translation_velocity_controls_m_s_{};
  std::vector<TranslationControlPoint>
  translation_acceleration_controls_m_s2_{};
  std::vector<double> yaw_rate_controls_rad_s_{};
  std::vector<double> yaw_acceleration_controls_rad_s2_{};
  QuinticKnot realized_start_knot_{};
  QuinticKnot realized_terminal_knot_{};
};

struct GlobalQuinticBsplineBuildResult
{
  GlobalQuinticBsplineBuildStatus status{
    GlobalQuinticBsplineBuildStatus::InvalidInput};
  std::optional<GlobalQuinticBsplineTrajectory> trajectory{};
};

}  // namespace racing_planning
