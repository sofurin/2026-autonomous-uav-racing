#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace racing_perception_cpp {

// Every hypothesis must describe the same gate and the same 2-D plane.
// Opening sizes are physical clear-aperture bounds, not outer frame sizes.
// center_error_m is expressed along this opening's rotated local axes.
struct PassageHypothesis {
  Eigen::Vector2d center{Eigen::Vector2d::Zero()};
  double opening_width_m = 0.0;
  double opening_height_m = 0.0;
  double angle_rad = 0.0;
  Eigen::Vector2d center_error_m{Eigen::Vector2d::Zero()};
};

// Axis-aligned conservative body envelope in the common gate plane. The caller
// must include attitude/projection effects in these dimensions. This is not
// automatically the vehicle's unprojected physical width and height.
struct PassageFootprint {
  double width_m = 0.0;
  double height_m = 0.0;
  Eigen::Vector2d tracking_error_m{Eigen::Vector2d::Zero()};
  double safety_margin_m = 0.0;
};

struct PassageRegion {
  std::vector<Eigen::Vector2d> vertices;
  Eigen::Vector2d target{Eigen::Vector2d::Zero()};
};

// Conditional geometric feasibility only. Does not certify the supplied
// hypotheses, error bounds, free space, association or swept flight path.
inline std::optional<PassageRegion> common_passage_region(
    const std::vector<PassageHypothesis> &hypotheses,
    const PassageFootprint &footprint, const Eigen::Vector2d &preferred) {
  const auto nonnegative = [](const Eigen::Vector2d &value) {
    return value.allFinite() && (value.array() >= 0.0).all();
  };
  if (hypotheses.empty() || !preferred.allFinite() ||
      !std::isfinite(footprint.width_m) || footprint.width_m <= 0.0 ||
      !std::isfinite(footprint.height_m) || footprint.height_m <= 0.0 ||
      !nonnegative(footprint.tracking_error_m) ||
      !std::isfinite(footprint.safety_margin_m) || footprint.safety_margin_m <= 0.0)
    return std::nullopt;

  const Eigen::Vector2d body_half =
      Eigen::Vector2d(0.5 * footprint.width_m, 0.5 * footprint.height_m) +
      footprint.tracking_error_m;
  if (!body_half.allFinite()) return std::nullopt;
  // Translate to the first centre to avoid area cancellation at world offsets.
  const Eigen::Vector2d origin = hypotheses.front().center;
  struct HalfPlane {
    Eigen::Vector2d normal;
    Eigen::Vector2d center;
    double radius;
    double distance(const Eigen::Vector2d &point) const {
      return normal.dot(point - center) - radius;
    }
  };
  std::vector<HalfPlane> planes;
  std::vector<Eigen::Vector2d> polygon;
  for (const auto &hypothesis : hypotheses) {
    if (!hypothesis.center.allFinite() ||
        !std::isfinite(hypothesis.opening_width_m) || hypothesis.opening_width_m <= 0.0 ||
        !std::isfinite(hypothesis.opening_height_m) || hypothesis.opening_height_m <= 0.0 ||
        !std::isfinite(hypothesis.angle_rad) || !nonnegative(hypothesis.center_error_m))
      return std::nullopt;
    const Eigen::Vector2d center = hypothesis.center - origin;
    if (!center.allFinite()) return std::nullopt;
    const double cosine = std::cos(hypothesis.angle_rad);
    const double sine = std::sin(hypothesis.angle_rad);
    const Eigen::Vector2d axis_x(cosine, sine), axis_y(-sine, cosine);
    // Support of the common-plane body/error box on each opening axis.
    const double shrink_x = axis_x.cwiseAbs().dot(body_half) +
        footprint.safety_margin_m + hypothesis.center_error_m.x();
    const double shrink_y = axis_y.cwiseAbs().dot(body_half) +
        footprint.safety_margin_m + hypothesis.center_error_m.y();
    // Roundoff guard shrinks, rather than enlarges, the physical feasible set.
    const double guard = 64.0 * std::numeric_limits<double>::epsilon() *
        std::max({1.0, center.cwiseAbs().maxCoeff(), hypothesis.opening_width_m,
                  hypothesis.opening_height_m, shrink_x, shrink_y});
    const double half_x = 0.5 * hypothesis.opening_width_m - shrink_x - guard;
    const double half_y = 0.5 * hypothesis.opening_height_m - shrink_y - guard;
    if (!std::isfinite(half_x) || !std::isfinite(half_y) || half_x <= 0.0 || half_y <= 0.0)
      return std::nullopt;
    if (polygon.empty()) {
      polygon = {center - half_x * axis_x - half_y * axis_y,
                 center + half_x * axis_x - half_y * axis_y,
                 center + half_x * axis_x + half_y * axis_y,
                 center - half_x * axis_x + half_y * axis_y};
    }
    planes.push_back({axis_x, center, half_x});
    planes.push_back({-axis_x, center, half_x});
    planes.push_back({axis_y, center, half_y});
    planes.push_back({-axis_y, center, half_y});
  }

  // Convex polygon clipping by every half-plane. Never drop a disagreeing model.
  for (const auto &plane : planes) {
    std::vector<Eigen::Vector2d> clipped;
    Eigen::Vector2d previous = polygon.back();
    double previous_distance = plane.distance(previous);
    for (const auto &current : polygon) {
      const double distance = plane.distance(current);
      if (!std::isfinite(distance) || !std::isfinite(previous_distance))
        return std::nullopt;
      const bool inside = distance <= 0.0, previous_inside = previous_distance <= 0.0;
      if (inside != previous_inside) {
        const double denominator = previous_distance - distance;
        if (!std::isfinite(denominator) || denominator == 0.0) return std::nullopt;
        const double fraction = std::clamp(previous_distance / denominator, 0.0, 1.0);
        const Eigen::Vector2d intersection = previous + fraction * (current - previous);
        if (!intersection.allFinite()) return std::nullopt;
        clipped.push_back(intersection);
      }
      if (inside) clipped.push_back(current);
      previous = current;
      previous_distance = distance;
    }
    if (clipped.size() < 3) return std::nullopt;
    polygon = std::move(clipped);
  }
  double twice_area = 0.0;
  for (size_t i = 0; i < polygon.size(); ++i) {
    const auto &a = polygon[i];
    const auto &b = polygon[(i + 1) % polygon.size()];
    twice_area += a.x() * b.y() - a.y() * b.x();
  }
  // A line, point or numerically vanishing patch does not provide a corridor.
  if (!std::isfinite(twice_area) || twice_area <= 2e-12) return std::nullopt;
  const Eigen::Vector2d requested = preferred - origin;
  if (!requested.allFinite()) return std::nullopt;
  const bool already_inside = std::all_of(planes.begin(), planes.end(),
      [&](const HalfPlane &plane) { return plane.distance(requested) <= 0.0; });
  Eigen::Vector2d target = requested;
  if (!already_inside) {
    double best_distance = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < polygon.size(); ++i) {
      const auto &start = polygon[i];
      const Eigen::Vector2d edge = polygon[(i + 1) % polygon.size()] - start;
      const double length_squared = edge.squaredNorm();
      if (!std::isfinite(length_squared)) return std::nullopt;
      const double fraction = length_squared > 0.0
          ? std::clamp((requested - start).dot(edge) / length_squared, 0.0, 1.0) : 0.0;
      const Eigen::Vector2d candidate = start + fraction * edge;
      const double distance = (candidate - requested).squaredNorm();
      if (!std::isfinite(distance)) return std::nullopt;
      if (distance < best_distance) {
        best_distance = distance;
        target = candidate;
      }
    }
  }
  PassageRegion result;
  for (const auto &point : polygon) {
    const Eigen::Vector2d vertex = point + origin;
    if (!vertex.allFinite()) return std::nullopt;
    result.vertices.push_back(vertex);
  }
  result.target = already_inside ? preferred : (target + origin).eval();
  if (!result.target.allFinite()) return std::nullopt;
  return result;
}

} // namespace racing_perception_cpp
