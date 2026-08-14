#pragma once

/// @file depth_geometry.hpp
/// @brief Depth-image to 3D point-cloud projection and ROI cropping.

#include "uav_perception/types.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

namespace uav_perception {

// ----------------------------------------------------------------
// crop_depth_roi — crop a depth image while preserving intrinsics
// ----------------------------------------------------------------
inline std::pair<Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic>,
                 CameraIntrinsics>
crop_depth_roi(const Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic>& depth,
               const CameraIntrinsics& intrinsics, double x_min_frac, double x_max_frac,
               double y_min_frac, double y_max_frac) {
  if (x_min_frac < 0.0 || x_max_frac <= x_min_frac || x_max_frac > 1.0)
    throw std::invalid_argument("horizontal ROI fractions must satisfy 0 <= min < max <= 1");
  if (y_min_frac < 0.0 || y_max_frac <= y_min_frac || y_max_frac > 1.0)
    throw std::invalid_argument("vertical ROI fractions must satisfy 0 <= min < max <= 1");

  const int width = static_cast<int>(depth.cols());
  const int height = static_cast<int>(depth.rows());
  const int x_min = static_cast<int>(std::floor(width * x_min_frac));
  const int x_max = static_cast<int>(std::ceil(width * x_max_frac));
  const int y_min = static_cast<int>(std::floor(height * y_min_frac));
  const int y_max = static_cast<int>(std::ceil(height * y_max_frac));

  CameraIntrinsics cropped_intrinsics = intrinsics;
  cropped_intrinsics.cx -= x_min;
  cropped_intrinsics.cy -= y_min;

  return {depth.block(y_min, x_min, y_max - y_min, x_max - x_min),
          cropped_intrinsics};
}

// ----------------------------------------------------------------
// depth_to_point_cloud — project depth image into camera frame
// ----------------------------------------------------------------
inline std::pair<std::vector<Eigen::Vector3d>,
                 std::vector<Eigen::Vector2i>>
depth_to_point_cloud(const Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic>& depth,
                     const CameraIntrinsics& intrinsics, double min_depth_m = 0.30,
                     double max_depth_m = 5.00, int pixel_stride = 1) {
  if (intrinsics.fx <= 0.0 || intrinsics.fy <= 0.0)
    throw std::invalid_argument("focal lengths must be positive");
  if (min_depth_m < 0.0 || max_depth_m <= min_depth_m)
    throw std::invalid_argument("depth limits must be non-negative and increasing");
  if (pixel_stride < 1)
    throw std::invalid_argument("pixel_stride must be at least one");

  const int height = static_cast<int>(depth.rows());
  const int width = static_cast<int>(depth.cols());
  std::vector<Eigen::Vector3d> points;
  std::vector<Eigen::Vector2i> pixels;

  const double fx = intrinsics.fx;
  const double fy = intrinsics.fy;
  const double cx = intrinsics.cx;
  const double cy = intrinsics.cy;

  for (int v = 0; v < height; v += pixel_stride) {
    for (int u = 0; u < width; u += pixel_stride) {
      const double z = static_cast<double>(depth(v, u)) * 0.001;
      if (!std::isfinite(z) || z < min_depth_m || z > max_depth_m) continue;

      const double x = (static_cast<double>(u) - cx) * z / fx;
      const double y = (static_cast<double>(v) - cy) * z / fy;

      points.push_back(Eigen::Vector3d(x, y, z));
      pixels.push_back(Eigen::Vector2i(u, v));
    }
  }

  return {points, pixels};
}

}  // namespace uav_perception
