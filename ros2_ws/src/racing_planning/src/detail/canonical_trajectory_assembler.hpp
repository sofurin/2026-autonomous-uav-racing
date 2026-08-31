#pragma once

#include "racing_planning/piecewise_quintic_trajectory.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace racing_planning::detail
{

// The only private bridge by which a coefficient backend can populate the
// canonical value object. This checks representation invariants, not physical
// safety or exact join continuity; those remain independent proof obligations.
class CanonicalTrajectoryAssembler final
{
public:
  static std::optional<CanonicalPiecewiseTrajectory> assemble(
    std::vector<QuinticKnot> knots,
    std::vector<QuinticPieceCoefficients> pieces,
    const double total_duration_s)
  {
    if (pieces.empty() || knots.size() != pieces.size() + 1U ||
      !std::isfinite(total_duration_s) || total_duration_s <= 0.0 ||
      !std::all_of(knots.begin(), knots.end(), finite_knot))
    {
      return std::nullopt;
    }

    for (std::size_t index = 0U; index < pieces.size(); ++index) {
      const auto & piece = pieces[index];
      if (!finite_piece(piece) ||
        piece.duration_s < kMinimumQuinticDurationS ||
        piece.duration_s != piece.end_time_s - piece.start_time_s)
      {
        return std::nullopt;
      }
      if (index == 0U) {
        if (piece.start_time_s != 0.0) {
          return std::nullopt;
        }
      } else if (pieces[index - 1U].end_time_s != piece.start_time_s) {
        return std::nullopt;
      }
    }
    if (pieces.back().end_time_s != total_duration_s) {
      return std::nullopt;
    }

    return CanonicalPiecewiseTrajectory{
      std::move(knots), std::move(pieces), total_duration_s};
  }

private:
  static bool finite_vector(const std::array<double, 3> & values)
  {
    return std::all_of(
      values.begin(), values.end(),
      [](const double value) {return std::isfinite(value);});
  }

  static bool finite_knot(const QuinticKnot & knot)
  {
    return finite_vector(knot.translation.position) &&
           finite_vector(knot.translation.velocity) &&
           finite_vector(knot.translation.acceleration) &&
           std::isfinite(knot.yaw.unwrapped_yaw_rad) &&
           std::isfinite(knot.yaw.yaw_rate_rad_s) &&
           std::isfinite(knot.yaw.yaw_acceleration_rad_s2);
  }

  static bool finite_derivatives(
    const std::array<double, 6> & controls, const double duration_s)
  {
    std::array<long double, 6> work{};
    for (std::size_t index = 0U; index < controls.size(); ++index) {
      if (!std::isfinite(controls[index])) {
        return false;
      }
      work[index] = static_cast<long double>(controls[index]);
    }

    std::size_t count = work.size();
    long double scale = 1.0L;
    const long double maximum =
      static_cast<long double>(std::numeric_limits<double>::max());
    for (std::size_t order = 0U; order <= 5U; ++order) {
      for (std::size_t index = 0U; index < count; ++index) {
        const long double derivative = scale * work[index];
        if (!std::isfinite(derivative) || std::abs(derivative) > maximum) {
          return false;
        }
      }
      if (order == 5U) {
        break;
      }
      for (std::size_t index = 0U; index + 1U < count; ++index) {
        work[index] = work[index + 1U] - work[index];
      }
      --count;
      scale *= static_cast<long double>(5U - order) /
        static_cast<long double>(duration_s);
    }
    return true;
  }

  static bool finite_piece(const QuinticPieceCoefficients & piece)
  {
    if (!std::isfinite(piece.start_time_s) ||
      !std::isfinite(piece.end_time_s) ||
      !std::isfinite(piece.duration_s) ||
      piece.end_time_s <= piece.start_time_s)
    {
      return false;
    }
    for (const auto & axis : piece.position_bernstein_m) {
      if (!finite_derivatives(axis, piece.duration_s)) {
        return false;
      }
    }
    return finite_derivatives(piece.yaw_bernstein_rad, piece.duration_s);
  }
};

}  // namespace racing_planning::detail
