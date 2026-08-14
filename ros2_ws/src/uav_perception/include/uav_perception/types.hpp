#pragma once

/// @file types.hpp
/// @brief Shared data structures for the obstacle-frame perception pipeline.

#include <Eigen/Dense>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace uav_perception {

// ============================================================
// Camera geometry
// ============================================================
struct CameraIntrinsics {
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
};

// ============================================================
// Obstacle-frame estimate
// ============================================================
struct SquareFrameEstimate {
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal{Eigen::Vector3d::UnitZ()};
  double width = 0.0;
  double height = 0.0;
  double plane_rms = 0.0;
  double frame_score = 0.0;
};

// ============================================================
// Detector configuration
// ============================================================
struct DetectorConfig {
  double min_depth_m = 0.50;
  double max_depth_m = 4.00;
  int pixel_stride = 1;
  double cluster_tolerance_m = 0.08;
  int min_cluster_points = 50;
  int max_cluster_points = 50000;
  double min_frame_size_m = 0.40;
  double max_frame_size_m = 2.50;
  double min_frame_score = 0.32;
  double max_plane_rms_m = 0.08;
  double expected_opening_width_m = 0.0;
  double expected_opening_height_m = 0.0;
  double max_aspect_ratio_log_error = 0.35;
  double min_outer_opening_scale = 0.0;
  double min_facing_normal_z = 0.50;
};

// ============================================================
// Detection result
// ============================================================
struct ObstacleFrameDetection {
  SquareFrameEstimate estimate;
  int cluster_size = 0;
  double score = 0.0;
  double aspect_ratio_log_error = 0.0;
};

// ============================================================
// Tracker types
// ============================================================
struct TrackerConfig {
  double smoothing_alpha = 0.35;
  double max_center_jump_m = 0.45;
  int min_confirmations = 3;
  double timeout_s = 0.7;
};

struct TargetLockConfig {
  double max_horizontal_jump_m = 0.35;
  double max_vertical_jump_m = 0.75;
  double max_depth_jump_m = 0.35;
};

struct TrackState {
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};
  int confirmations = 0;
  bool confirmed = false;
};

// ============================================================
// Passage / Guidance types
// ============================================================
struct PassageEnvelope {
  double opening_width_m = 0.0;
  double opening_height_m = 0.0;
  double airframe_width_m = 0.0;
  double airframe_height_m = 0.0;
  double safety_margin_m = 0.0;

  double safe_half_width_m() const {
    return (opening_width_m - airframe_width_m) / 2.0 - safety_margin_m;
  }
  double safe_half_height_m() const {
    return (opening_height_m - airframe_height_m) / 2.0 - safety_margin_m;
  }
  bool is_passable() const {
    return safe_half_width_m() > 0.0 && safe_half_height_m() > 0.0;
  }
  bool contains_center_error(double h, double v) const {
    return is_passable() && std::abs(h) <= safe_half_width_m() &&
           std::abs(v) <= safe_half_height_m();
  }
};

struct GuidanceState {
  double horizontal_error_m = 0.0;
  double vertical_error_m = 0.0;
  double forward_distance_m = 0.0;
  bool centered = false;
};

}  // namespace uav_perception
