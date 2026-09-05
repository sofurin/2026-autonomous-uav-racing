#pragma once

#include "racing_perception_cpp/square_frame_geometry.hpp"
#include "racing_perception_cpp/circular_ring_geometry.hpp"

namespace racing_perception_cpp {

struct FrameContinuationContext {
  Obstacle reference;
  CameraIntrinsics sensor_camera;
  int sensor_width = 0;
  int sensor_height = 0;
};

inline std::array<double, 4> frame_preserving_roi(
    const std::array<double, 4> &base, const Obstacle &reference,
    const CameraIntrinsics &camera, int width, int height) {
  if (width <= 0 || height <= 0 || !reference.center.allFinite() ||
      !reference.normal.allFinite() || !reference.axis_x.allFinite() ||
      reference.normal.norm() < 1e-6 || reference.axis_x.norm() < 1e-6 ||
      !std::isfinite(reference.width) || !std::isfinite(reference.height) ||
      reference.width <= 0.0 || reference.height <= 0.0)
    return base;
  const auto axis_x = reference.axis_x.normalized().eval();
  const auto axis_y = reference.normal.cross(axis_x).normalized().eval();
  double u_min = std::numeric_limits<double>::infinity(), v_min = u_min;
  double u_max = -u_min, v_max = -u_min;
  for (double x_sign : {-1.0, 1.0}) {
    for (double y_sign : {-1.0, 1.0}) {
      const Eigen::Vector3d corner = reference.center +
          0.5 * x_sign * reference.width * axis_x +
          0.5 * y_sign * reference.height * axis_y;
      if (!corner.allFinite() || corner.z() <= 0.0) return {0.0, 1.0, 0.0, 1.0};
      const double u = camera.fx * corner.x() / corner.z() + camera.cx;
      const double v = camera.fy * corner.y() / corner.z() + camera.cy;
      u_min = std::min(u_min, u); u_max = std::max(u_max, u);
      v_min = std::min(v_min, v); v_max = std::max(v_max, v);
    }
  }
  // Expand the configured ROI with motion margin. Never shrink its existing
  // coverage: a close gate may require the full sensor image.
  const double pad_x = std::max(16.0, 0.10 * (u_max - u_min));
  const double pad_y = std::max(16.0, 0.10 * (v_max - v_min));
  return {std::min(base[0], std::clamp((u_min - pad_x) / width, 0.0, 1.0)),
          std::max(base[1], std::clamp((u_max + pad_x) / width, 0.0, 1.0)),
          std::min(base[2], std::clamp((v_min - pad_y) / height, 0.0, 1.0)),
          std::max(base[3], std::clamp((v_max + pad_y) / height, 0.0, 1.0))};
}

inline std::optional<Obstacle> continue_clipped_square_frame(
    const std::vector<Eigen::Vector3d> &points,
    const Obstacle &confirmed_full_reference,
    const CameraIntrinsics &camera, int image_width, int image_height,
    const DetectorConfig &config) {
  const auto &reference = confirmed_full_reference;
  if (reference.kind != ObstacleKind::SquareFrame || reference.partial ||
      !reference.center.allFinite() || !reference.normal.allFinite() ||
      !reference.axis_x.allFinite() || !std::isfinite(reference.width) ||
      !std::isfinite(reference.height) || reference.width <= 0.0 ||
      reference.height <= 0.0 || reference.normal.norm() < 1e-6 ||
      reference.axis_x.norm() < 1e-6 || !std::isfinite(camera.fx) ||
      !std::isfinite(camera.fy) || !std::isfinite(camera.cx) ||
      !std::isfinite(camera.cy) || camera.fx <= 0.0 || camera.fy <= 0.0 ||
      config.expected_opening_width_m <= 0.0 ||
      config.expected_opening_height_m <= 0.0 ||
      image_width <= 0 || image_height <= 0)
    return std::nullopt;

  // The current plane and axes still come from fresh depth. The reference
  // contributes only the measured full-frame dimensions and orientation;
  // it must not replay its old center as a new observation.
  const auto partial = estimate_partial_square_frame(
      points, config.expected_opening_width_m, config.expected_opening_height_m,
      config.max_plane_rms_m, config.min_partial_frame_post_length_m,
      config.min_partial_frame_crossbar_coverage);
  if (!partial || -partial->normal.z() < config.min_facing_normal_z ||
      partial->normal.dot(reference.normal.normalized()) < 0.94 ||
      std::abs(partial->axis_x.dot(reference.axis_x.normalized())) < 0.94)
    return std::nullopt;
  const auto ring = estimate_circular_ring(
      points, config.min_ring_points, config.min_ring_radius_m,
      config.max_ring_radius_m, config.min_ring_score, config.max_plane_rms_m,
      config.max_ring_radial_rms_m, config.min_ring_angular_coverage,
      config.max_ring_kurtosis);
  if (ring && ring->has_consistent_angular_radius)
    return std::nullopt;

  const Eigen::Vector3d axis_x = partial->axis_x.normalized();
  Eigen::Vector3d axis_y = partial->normal.cross(axis_x).normalized();
  if (axis_y.y() < 0.0)
    axis_y = -axis_y;
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  size_t finite_count = 0;
  for (const auto &point : points)
    if (point.allFinite()) { origin += point; ++finite_count; }
  if (finite_count < 20)
    return std::nullopt;
  origin /= static_cast<double>(finite_count);
  std::vector<double> xs, ys;
  std::vector<Eigen::Vector3d> cloud;
  xs.reserve(finite_count); ys.reserve(finite_count); cloud.reserve(finite_count);
  for (const auto &point : points) {
    if (!point.allFinite()) continue;
    cloud.push_back(point);
    xs.push_back((point - origin).dot(axis_x));
    ys.push_back((point - origin).dot(axis_y));
  }
  const auto quantile = [](std::vector<double> values, double fraction) {
    const size_t index = static_cast<size_t>((values.size() - 1) * fraction);
    std::nth_element(values.begin(), values.begin() + index, values.end());
    return values[index];
  };
  const double left = quantile(xs, 0.01), right = quantile(xs, 0.99);
  const double width = right - left, x_mid = 0.5 * (left + right);
  if (width < 0.85 * reference.width || width > 1.15 * reference.width)
    return std::nullopt;

  // In a one-crossbar view, points away from the posts must describe one
  // narrow horizontal band with distributed support, not a solid panel.
  std::vector<double> bar_y;
  std::array<int, 8> bar_bins{};
  std::array<std::vector<size_t>, 2> posts;
  const double post_band = std::max(0.025, 0.08 * width);
  for (size_t i = 0; i < xs.size(); ++i) {
    if (std::abs(xs[i] - x_mid) < 0.35 * width) {
      bar_y.push_back(ys[i]);
      const int bin = std::clamp(static_cast<int>(
          ((xs[i] - x_mid) / (0.70 * width) + 0.5) * 8), 0, 7);
      ++bar_bins[bin];
    }
    if (std::abs(xs[i] - left) < post_band) posts[0].push_back(i);
    if (std::abs(xs[i] - right) < post_band) posts[1].push_back(i);
  }
  if (bar_y.size() < 12 ||
      std::count_if(bar_bins.begin(), bar_bins.end(),
                    [](int count) { return count >= 2; }) < 6)
    return std::nullopt;
  const double bar_low = quantile(bar_y, 0.05);
  const double bar_high = quantile(bar_y, 0.95);
  const double bar_thickness = bar_high - bar_low;
  if (bar_thickness > std::max(0.12, 0.20 * reference.height))
    return std::nullopt;
  for (const auto &post : posts) {
    if (post.size() < 8) return std::nullopt;
    std::vector<double> post_y;
    for (size_t index : post) post_y.push_back(ys[index]);
    if (quantile(post_y, 0.95) - quantile(post_y, 0.05) <
        config.min_partial_frame_post_length_m)
      return std::nullopt;
  }

  std::optional<Obstacle> continuation;
  for (bool upper_missing : {true, false}) {
    const double y_mid = upper_missing
        ? bar_high - 0.5 * reference.height
        : bar_low + 0.5 * reference.height;
    const Eigen::Vector3d center = origin + x_mid * axis_x + y_mid * axis_y;
    // Even the missing bar's inner edge must lie beyond the actual sensor
    // boundary, not just outside a software ROI. Check both inner-span ends.
    const double inner_edge_y = y_mid + (upper_missing ? -1.0 : 1.0) *
        (0.5 * reference.height - bar_thickness - 0.02);
    bool outside = true;
    for (double side : {-0.35, 0.35}) {
      const Eigen::Vector3d edge = origin +
          (x_mid + side * width) * axis_x + inner_edge_y * axis_y;
      if (!edge.allFinite() || edge.z() <= 0.0) { outside = false; break; }
      const double v = camera.fy * edge.y() / edge.z() + camera.cy;
      outside = outside && (upper_missing ? v < -3.0 : v > image_height + 2.0);
    }
    if (!outside) continue;
    // Both observed posts must actually reach that image boundary. Without
    // this evidence, an interior U-shaped support cannot claim view clipping.
    for (const auto &post : posts) {
      int boundary_points = 0;
      for (size_t index : post) {
        const auto &point = cloud[index];
        if (point.z() <= 0.0) continue;
        const double u = camera.fx * point.x() / point.z() + camera.cx;
        const double v = camera.fy * point.y() / point.z() + camera.cy;
        if (u >= 0 && u < image_width &&
            (upper_missing ? v <= 12.0 : v >= image_height - 13.0))
          ++boundary_points;
      }
      if (boundary_points < 2) outside = false;
    }
    if (!outside) continue;
    size_t interior = 0;
    for (size_t i = 0; i < xs.size(); ++i)
      if (std::abs(xs[i] - x_mid) < width / 4.0 &&
          std::abs(ys[i] - y_mid) < reference.height / 4.0)
        ++interior;
    if (interior > 0.05 * xs.size()) continue;
    if (continuation) return std::nullopt; // Ambiguous completion direction.
    Obstacle result{ObstacleKind::SquareFrame, center, partial->normal,
                    partial->plane_rms, partial->frame_score,
                    static_cast<int>(finite_count), width, reference.height,
                    0.0, true};
    result.axis_x = axis_x;
    result.guidance_confidence = std::min(0.65, partial->frame_score);
    continuation = result;
  }
  return continuation;
}

} // namespace racing_perception_cpp
