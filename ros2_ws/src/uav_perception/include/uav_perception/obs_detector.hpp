#pragma once

/// @file obs_detector.hpp
/// @brief Top-level obstacle-frame detector: depth → clusters → estimates.

#include "uav_perception/depth_geometry.hpp"
#include "uav_perception/euclidean_clustering.hpp"
#include "uav_perception/square_frame_geometry.hpp"
#include "uav_perception/types.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>
#include <vector>

namespace uav_perception {

// ----------------------------------------------------------------
// frame_matches_prior — check estimate against camera-facing / course priors
// ----------------------------------------------------------------
inline std::tuple<bool, double, double> frame_matches_prior(
    const SquareFrameEstimate& estimate, const DetectorConfig& config) {
  if (config.min_facing_normal_z < 0.0 || config.min_facing_normal_z > 1.0)
    throw std::invalid_argument("min_facing_normal_z must be between zero and one");

  // facing check: normal must point toward camera (−Z in optical frame)
  if (-estimate.normal.z() < config.min_facing_normal_z)
    return {false, 0.0, 0.0};

  const double ew = config.expected_opening_width_m;
  const double eh = config.expected_opening_height_m;
  if (ew <= 0.0 && eh <= 0.0) return {true, 0.0, 1.0};
  if (ew <= 0.0 || eh <= 0.0)
    throw std::invalid_argument(
        "expected opening width and height must both be positive");
  if (config.max_aspect_ratio_log_error <= 0.0)
    throw std::invalid_argument("max aspect-ratio error must be positive");
  if (config.min_outer_opening_scale < 0.0)
    throw std::invalid_argument("min_outer_opening_scale cannot be negative");

  const double expected_large = std::max(ew, eh);
  const double expected_small = std::min(ew, eh);
  if (config.min_outer_opening_scale > 0.0) {
    if (estimate.width < expected_large * config.min_outer_opening_scale)
      return {false, 0.0, 0.0};
    if (estimate.height < expected_small * config.min_outer_opening_scale)
      return {false, 0.0, 0.0};
  }

  const double expected_ratio = expected_large / expected_small;
  const double measured_ratio = estimate.width / estimate.height;
  const double aspect_error = std::abs(std::log(measured_ratio / expected_ratio));
  if (aspect_error > config.max_aspect_ratio_log_error)
    return {false, aspect_error, 0.0};

  const double quality =
      std::exp(-aspect_error / config.max_aspect_ratio_log_error);
  return {true, aspect_error, quality};
}

// ----------------------------------------------------------------
// detect_obstacle_frames — full pipeline entry point
// ----------------------------------------------------------------
inline std::vector<ObstacleFrameDetection> detect_obstacle_frames(
    const Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic>& depth,
    const CameraIntrinsics& intrinsics, const DetectorConfig& config = {}) {
  // 1. Depth → point cloud
  auto [points, pixels] = depth_to_point_cloud(
      depth, intrinsics, config.min_depth_m, config.max_depth_m,
      config.pixel_stride);

  // 2. Euclidean clustering
  auto clusters =
      euclidean_cluster_indices(points, config.cluster_tolerance_m,
                                config.min_cluster_points,
                                config.max_cluster_points);

  // 3. For each cluster, estimate a passable obstacle frame.
  std::vector<ObstacleFrameDetection> detections;
  for (const auto& cluster : clusters) {
    std::vector<Eigen::Vector3d> cluster_points;
    cluster_points.reserve(cluster.size());
    for (int idx : cluster) cluster_points.push_back(points[idx]);

    auto estimate = estimate_square_frame(cluster_points, config.min_frame_size_m,
                                         config.max_frame_size_m,
                                         config.min_frame_score,
                                         config.max_plane_rms_m);
    if (!estimate) continue;

    auto [accepted, aspect_error, prior_quality] =
        frame_matches_prior(*estimate, config);
    if (!accepted) continue;

    double score = estimate->frame_score *
                   std::log1p(static_cast<double>(cluster.size())) /
                   (1.0 + 10.0 * estimate->plane_rms);
    score *= prior_quality;

    detections.push_back(
        {*estimate, static_cast<int>(cluster.size()), score, aspect_error});
  }

  // Sort by score descending
  std::sort(detections.begin(), detections.end(),
            [](const ObstacleFrameDetection& a, const ObstacleFrameDetection& b) {
              return a.score > b.score;
            });

  return detections;
}

}  // namespace uav_perception
