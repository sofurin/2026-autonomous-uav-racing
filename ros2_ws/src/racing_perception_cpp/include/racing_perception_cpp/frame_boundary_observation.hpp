#pragma once

#include "racing_perception_cpp/circular_ring_geometry.hpp"
#include <array>
#include <optional>

namespace racing_perception_cpp {
enum FrameImageEdge : unsigned { FrameLeft=1, FrameRight=2, FrameTop=4, FrameBottom=8 };

// Current measured structure, not an aperture centre, gate identity, free-space
// region, motion command, or permission to cross. An absent supported side is
// unknown; only image_contact_mask records actual sensor-edge contact.
struct FrameBoundaryObservation {
  Eigen::Vector3d plane_origin{Eigen::Vector3d::Zero()};
  Eigen::Vector3d plane_normal{Eigen::Vector3d::Zero()};
  unsigned supported_side_mask=0;
  unsigned image_contact_mask=0;
  double plane_rms_m=0.;
};

namespace frame_boundary_detail {
inline double quantile(std::vector<double> values, double fraction) {
  const size_t index = static_cast<size_t>(fraction * (values.size() - 1));
  std::nth_element(values.begin(), values.begin() + index, values.end());
  return values[index];
}

// Fit a boundary strip using occupied longitudinal bins, rather than letting
// a dense corner dominate a point-wise fit. A short post cap is not a beam.
inline bool supports_side(const std::vector<Eigen::Vector2d> &points,
                          int transverse, double edge, double band,
                          double start, double end) {
  const int longitudinal = 1 - transverse;
  std::array<std::vector<double>, 10> bins;
  for (const auto &p : points) {
    if (std::abs(p[transverse] - edge) > band ||
        p[longitudinal] < start || p[longitudinal] > end) continue;
    const int bin = std::min(9, static_cast<int>(10 * (p[longitudinal] - start) / (end - start)));
    bins[bin].push_back(p[transverse]);
  }
  std::vector<Eigen::Vector2d> samples;
  int first = -1, last = -1;
  for (int i = 0; i < 10; ++i) {
    if (bins[i].size() < 3) continue;
    if (quantile(bins[i], .9) - quantile(bins[i], .1) > .18) continue;
    if (first < 0) first = i;
    last = i;
    samples.emplace_back(start + (i + .5) * (end - start) / 10., quantile(bins[i], .5));
  }
  if (samples.size() < 6 || last - first + 1 > static_cast<int>(samples.size()) + 1 ||
      (last - first) * (end - start) / 10. < .30) return false;
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  for (const auto &p : samples) mean += p;
  mean /= samples.size();
  double xx = 0., xy = 0.;
  for (const auto &p : samples) {
    const Eigen::Vector2d d = p - mean;
    xx += d.x() * d.x(); xy += d.x() * d.y();
  }
  if (xx <= 0.) return false;
  const double slope = xy / xx;
  double residual = 0.;
  for (const auto &p : samples) {
    const double error = p.y() - mean.y() - slope * (p.x() - mean.x());
    residual += error * error;
  }
  return std::abs(slope) <= .25 && std::sqrt(residual / samples.size()) <= .035;
}
} // namespace frame_boundary_detail

// Upright, approximately front-facing structure in optical coordinates.
// Input must be one current depth cluster. No cross-frame or nominal-size
// completion is performed. Contact means measured points within 8 pixels of
// the sensor edge (supports stride-6 depth sampling), not proof of a lost side.
inline std::optional<FrameBoundaryObservation> observe_frame_boundaries(
    const std::vector<Eigen::Vector3d> &points, const CameraIntrinsics &camera,
    int width, int height) {
  using namespace frame_boundary_detail;
  if (points.size() < 120 || width < 32 || height < 32 ||
      !std::isfinite(camera.fx) || camera.fx <= 0. ||
      !std::isfinite(camera.fy) || camera.fy <= 0. ||
      !std::isfinite(camera.cx) || !std::isfinite(camera.cy)) return std::nullopt;
  FrameBoundaryObservation result;
  std::array<int, 4> contact{};
  for (const auto &p : points) {
    if (!p.allFinite() || p.z() <= 0.) return std::nullopt;
    const double u = camera.fx * p.x() / p.z() + camera.cx;
    const double v = camera.fy * p.y() / p.z() + camera.cy;
    if (!std::isfinite(u) || !std::isfinite(v) || u < -.5 || u > width - .5 ||
        v < -.5 || v > height - .5) return std::nullopt;
    contact[0] += u <= 8.; contact[1] += u >= width - 9.;
    contact[2] += v <= 8.; contact[3] += v >= height - 9.;
    result.plane_origin += p;
  }
  result.plane_origin /= points.size();
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const auto &p : points) {
    const Eigen::Vector3d d = p - result.plane_origin;
    covariance += d * d.transpose();
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance / points.size());
  if (solver.info() != Eigen::Success) return std::nullopt;
  result.plane_rms_m = std::sqrt(std::max(0., solver.eigenvalues()[0]));
  if (result.plane_rms_m > .03) return std::nullopt;
  result.plane_normal = solver.eigenvectors().col(0);
  if (result.plane_normal.z() > 0.) result.plane_normal = -result.plane_normal;
  if (-result.plane_normal.z() < .7) return std::nullopt;
  const auto ring = estimate_circular_ring(points);
  if (ring && ring->has_consistent_angular_radius) return std::nullopt;
  const Eigen::Vector3d right =
      (Eigen::Vector3d::UnitX() - result.plane_normal.x() * result.plane_normal).normalized();
  const Eigen::Vector3d down = right.cross(result.plane_normal);
  std::vector<Eigen::Vector2d> local;
  std::vector<double> xs, ys;
  for (const auto &p : points) {
    const Eigen::Vector3d d = p - result.plane_origin;
    local.emplace_back(d.dot(right), d.dot(down));
    xs.push_back(local.back().x()); ys.push_back(local.back().y());
  }
  const double left = quantile(xs, .01), right_edge = quantile(xs, .99);
  const double top = quantile(ys, .01), bottom = quantile(ys, .99);
  const double span_x = right_edge - left, span_y = bottom - top;
  if (span_x < .4 || span_y < .4) return std::nullopt;
  size_t interior = 0;
  for (const auto &p : local)
    if (p.x() > left + .25 * span_x && p.x() < right_edge - .25 * span_x &&
        p.y() > top + .25 * span_y && p.y() < bottom - .25 * span_y) ++interior;
  if (interior > .15 * points.size()) return std::nullopt;
  const double band_x = std::min(.18, .25 * span_x);
  const double band_y = std::min(.18, .25 * span_y);
  if (supports_side(local, 0, left, band_x, top, bottom)) result.supported_side_mask |= FrameLeft;
  if (supports_side(local, 0, right_edge, band_x, top, bottom)) result.supported_side_mask |= FrameRight;
  if (supports_side(local, 1, top, band_y, left, right_edge)) result.supported_side_mask |= FrameTop;
  if (supports_side(local, 1, bottom, band_y, left, right_edge)) result.supported_side_mask |= FrameBottom;
  if (!(result.supported_side_mask & (FrameLeft | FrameRight)) ||
      !(result.supported_side_mask & (FrameTop | FrameBottom))) return std::nullopt;
  for (int i = 0; i < 4; ++i)
    if (contact[i] >= 3) result.image_contact_mask |= 1u << i;
  return result;
}
} // namespace racing_perception_cpp
