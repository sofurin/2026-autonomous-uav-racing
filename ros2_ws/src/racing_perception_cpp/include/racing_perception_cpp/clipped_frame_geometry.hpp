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

// These are physical outer dimensions, not a reduced passage envelope.
// A caller must supply the model explicitly; this API does not certify it.
struct KnownFrameDimensions {
  double outer_width_m = 0.0;
  double outer_height_m = 0.0;
};

// A current-depth pose conditional on the supplied size model. In particular,
// modeled_height_m is not a measurement of the unseen full frame. This type
// cannot enter the legacy target lock or typed observation batch implicitly.
struct ModeledFrameEstimate {
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal{Eigen::Vector3d::Zero()};
  Eigen::Vector3d axis_x{Eigen::Vector3d::Zero()};
  double measured_width_m = 0.0;
  double modeled_height_m = 0.0;
  double plane_rms = 0.0;
  double quality = 0.0;
  bool upper_missing = false;
};

enum class FrameClippingEvidence {
  NotEvaluated,
  Clipped,
  InViewUnresolved,
  InvalidProjection,
  BoundarySupportInsufficient,
  InteriorOccupied,
  PostDirectionUnsupported
};

// Optional evidence for a joint size assessment. Index 0 is upper-missing,
// index 1 lower-missing. An in-view candidate retains a CONDITIONAL location
// from the same observed bar; it neither confirms a frame nor refutes a size.
// Every candidate has current two-post boundary support and passes the frame's
// interior-occupancy test. This is not a free-space or collision certificate.
struct ModeledFrameEvidence {
  std::array<FrameClippingEvidence, 2> visibility{};
  std::array<std::optional<ModeledFrameEstimate>, 2> candidates;
  bool ambiguous_direction = false;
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

inline std::optional<ModeledFrameEstimate> estimate_modeled_clipped_frame(
    const std::vector<Eigen::Vector3d> &points,
    const KnownFrameDimensions &model,
    const CameraIntrinsics &camera, int image_width, int image_height,
    const DetectorConfig &config, ModeledFrameEvidence *evidence = nullptr) {
  if (evidence) *evidence = {};
  if (!std::isfinite(model.outer_width_m) ||
      !std::isfinite(model.outer_height_m) || model.outer_width_m <= 0.0 ||
      model.outer_height_m <= 0.0 ||
      model.outer_width_m < config.min_frame_size_m ||
      model.outer_width_m > config.max_frame_size_m ||
      model.outer_height_m < config.min_frame_size_m ||
      model.outer_height_m > config.max_frame_size_m || !std::isfinite(camera.fx) ||
      !std::isfinite(camera.fy) || !std::isfinite(camera.cx) ||
      !std::isfinite(camera.cy) || camera.fx <= 0.0 || camera.fy <= 0.0 ||
      config.expected_opening_width_m <= 0.0 ||
      config.expected_opening_height_m <= 0.0 ||
      image_width <= 0 || image_height <= 0)
    return std::nullopt;

  // Plane, axes and visible edges come entirely from current depth. The
  // supplied model contributes size only; no past pose is required.
  const auto partial = estimate_partial_square_frame(
      points, config.expected_opening_width_m, config.expected_opening_height_m,
      config.max_plane_rms_m, config.min_partial_frame_post_length_m,
      config.min_partial_frame_crossbar_coverage);
  if (!partial || -partial->normal.z() < config.min_facing_normal_z)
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
  if (width < 0.85 * model.outer_width_m || width > 1.15 * model.outer_width_m)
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
  if (bar_thickness > std::max(0.12, 0.20 * model.outer_height_m))
    return std::nullopt;
  std::array<double, 2> post_low{}, post_high{};
  for (size_t side = 0; side < posts.size(); ++side) {
    const auto &post = posts[side];
    if (post.size() < 8) return std::nullopt;
    std::vector<double> post_y;
    for (size_t index : post) post_y.push_back(ys[index]);
    post_low[side] = quantile(post_y, 0.05);
    post_high[side] = quantile(post_y, 0.95);
    if (post_high[side] - post_low[side] < config.min_partial_frame_post_length_m)
      return std::nullopt;
  }

  std::optional<ModeledFrameEstimate> continuation;
  for (bool upper_missing : {true, false}) {
    const size_t direction = upper_missing ? 0 : 1;
    bool direction_supported = true;
    for (size_t side = 0; side < posts.size(); ++side) {
      // Exclude the observed beam thickness from usable post length. Both
      // posts must extend predominantly toward the proposed missing beam.
      // Short extensions on the other side may be support legs; they do not
      // reverse the aperture. Quantiles suppress isolated depth outliers.
      const double above = bar_low - post_low[side];
      const double below = post_high[side] - bar_high;
      const double toward = upper_missing ? above : below;
      const double away = upper_missing ? below : above;
      if (toward < config.min_partial_frame_post_length_m || toward <= away)
        direction_supported = false;
    }
    if (!direction_supported) {
      if (evidence) evidence->visibility[direction] = FrameClippingEvidence::PostDirectionUnsupported;
      continue;
    }
    const double y_mid = upper_missing
        ? bar_high - 0.5 * model.outer_height_m
        : bar_low + 0.5 * model.outer_height_m;
    const Eigen::Vector3d center = origin + x_mid * axis_x + y_mid * axis_y;
    // Even the missing bar's inner edge must lie beyond the actual sensor
    // boundary, not just outside a software ROI. Check both inner-span ends.
    const double inner_edge_y = y_mid + (upper_missing ? -1.0 : 1.0) *
        (0.5 * model.outer_height_m - bar_thickness - 0.02);
    bool outside = true;
    bool projection_valid = center.allFinite();
    for (double side : {-0.35, 0.35}) {
      const Eigen::Vector3d edge = origin +
          (x_mid + side * width) * axis_x + inner_edge_y * axis_y;
      if (!edge.allFinite() || edge.z() <= 0.0) { projection_valid = false; break; }
      const double v = camera.fy * edge.y() / edge.z() + camera.cy;
      if (!std::isfinite(v)) { projection_valid = false; break; }
      outside = outside && (upper_missing ? v < -3.0 : v > image_height + 2.0);
    }
    if (!projection_valid) {
      if (evidence) evidence->visibility[direction] = FrameClippingEvidence::InvalidProjection;
      continue;
    }
    // Both observed posts must actually reach that image boundary. Without
    // this evidence, an interior U-shaped support cannot claim view clipping.
    bool boundary_supported = true;
    for (const auto &post : posts) {
      int boundary_points = 0;
      for (size_t index : post) {
        const auto &point = cloud[index];
        if (point.z() <= 0.0) continue;
        const double u = camera.fx * point.x() / point.z() + camera.cx;
        const double v = camera.fy * point.y() / point.z() + camera.cy;
        if (std::isfinite(u) && std::isfinite(v) && u >= 0 && u < image_width &&
            (upper_missing ? v <= 12.0 : v >= image_height - 13.0))
          ++boundary_points;
      }
      if (boundary_points < 2) boundary_supported = false;
    }
    if (!boundary_supported) {
      if (evidence) evidence->visibility[direction] =
          FrameClippingEvidence::BoundarySupportInsufficient;
      continue;
    }
    size_t interior = 0;
    for (size_t i = 0; i < xs.size(); ++i)
      if (std::abs(xs[i] - x_mid) < width / 4.0 &&
          std::abs(ys[i] - y_mid) < model.outer_height_m / 4.0)
        ++interior;
    if (interior > 0.05 * xs.size()) {
      if (evidence) evidence->visibility[direction] = FrameClippingEvidence::InteriorOccupied;
      continue;
    }
    ModeledFrameEstimate result{center, partial->normal, axis_x, width,
                               model.outer_height_m, partial->plane_rms,
                               partial->frame_score, upper_missing};
    if (evidence) {
      evidence->candidates[direction] = result;
      evidence->visibility[direction] = outside ? FrameClippingEvidence::Clipped
                                              : FrameClippingEvidence::InViewUnresolved;
    }
    // Preserve the strict single-model contract used by legacy detection.
    // Only a joint assessment with an independently supported clipping model
    // may retain the in-view candidate as a size uncertainty hypothesis.
    if (!outside) continue;
    if (continuation) {
      if (evidence) evidence->ambiguous_direction = true;
      return std::nullopt;
    }
    continuation = result;
  }
  return continuation;
}

inline std::optional<Obstacle> continue_clipped_square_frame(
    const std::vector<Eigen::Vector3d> &points,
    const Obstacle &confirmed_full_reference,
    const CameraIntrinsics &camera, int image_width, int image_height,
    const DetectorConfig &config) {
  const auto &reference = confirmed_full_reference;
  if (reference.kind != ObstacleKind::SquareFrame || reference.partial ||
      !reference.center.allFinite() || !reference.normal.allFinite() ||
      !reference.axis_x.allFinite() || reference.normal.norm() < 1e-6 ||
      reference.axis_x.norm() < 1e-6)
    return std::nullopt;
  const auto estimate = estimate_modeled_clipped_frame(
      points, {reference.width, reference.height}, camera, image_width,
      image_height, config);
  if (!estimate || estimate->normal.dot(reference.normal.normalized()) < 0.94 ||
      std::abs(estimate->axis_x.dot(reference.axis_x.normalized())) < 0.94)
    return std::nullopt;
  const auto finite_count = std::count_if(points.begin(), points.end(),
      [](const Eigen::Vector3d &point) { return point.allFinite(); });
  Obstacle result{ObstacleKind::SquareFrame, estimate->center, estimate->normal,
                  estimate->plane_rms, estimate->quality,
                  static_cast<int>(finite_count), estimate->measured_width_m,
                  estimate->modeled_height_m, 0.0, true};
  result.axis_x = estimate->axis_x;
  result.guidance_confidence = std::min(0.65, estimate->quality);
  return result;
}

} // namespace racing_perception_cpp
