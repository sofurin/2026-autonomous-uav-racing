#pragma once

/// @file types.hpp
/// @brief Shared data structures for the obstacle-frame perception pipeline.

#include <Eigen/Dense>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace racing_perception_cpp {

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
  bool partial = false;
  // Measured in-plane axis associated with width. Its sign is arbitrary until
  // serialized, where the batch contract canonicalizes it in camera frame.
  Eigen::Vector3d axis_x{Eigen::Vector3d::UnitX()};
};

// ============================================================
// Circular-ring (annulus) estimate
// ============================================================
struct CircularRingEstimate {
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal{Eigen::Vector3d::UnitZ()};
  double radius = 0.0;
  double plane_rms = 0.0;
  double radial_rms = 0.0;
  double frame_score = 0.0;
  double angular_coverage = 0.0;
  // Independent circular-shape evidence: well-sampled angular sectors have
  // similar median radii, even when a thick annulus has flat radial errors.
  bool has_consistent_angular_radius = false;
  // NaN means too few well-sampled sectors to assess angular variation.
  double angular_radius_spread_ratio = std::numeric_limits<double>::quiet_NaN();
  // Fraction of 36 sectors with enough points and consistent median radius,
  // available only with strong circularity and no central return in this
  // cluster. Zero means unavailable. This is shape evidence, not clearance.
  double annular_support_score = 0.0;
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
  // Independent width/height lower bounds on the measured outer frame,
  // expressed as a multiple of the expected opening.  A value of 0 falls
  // back to min_outer_opening_scale.  Needed because the frame's cross-bars
  // are thicker than its posts, so the outer frame's width:height ratio
  // differs from the opening's ratio.
  double min_outer_opening_width_scale = 0.0;
  double min_outer_opening_height_scale = 0.0;
  double min_facing_normal_z = 0.50;
  double min_partial_frame_post_length_m = 0.20;
  double min_partial_frame_crossbar_coverage = 0.60;

  // Circular-ring (annulus) detection, ported from the racing_perception
  // circle detector (multi-gate-runtime-3490c05).  The rear ring is a
  // camera-facing annulus behind the front square; a true ring's points sit on
  // a single radius, so radial_rms separates it from the square frame's border
  // (whose radius spans a wide band) and a filled disc's interior.  frame_score
  // is the fraction of points on the ring band (edge band = max(0.02, 0.08R)).
  // angular_coverage is the occupied fraction of 36 polar-angle bins (rejects
  // partial arcs).  Values reflect the real pipe ring measured from a D435 bag
  // (radial_rms 0.11-0.15 m, edge score 0.25-0.55).
  int min_ring_points = 100;
  double min_ring_radius_m = 0.35;
  double max_ring_radius_m = 1.00;
  double min_ring_score = 0.25;
  double max_ring_radial_rms_m = 0.15;
  double min_ring_angular_coverage = 0.50;
  // Rectangular-frame exclusion: a near-square frame's border can fit a circle
  // within max_ring_radial_rms_m, so the ring channel rejects it by the shape
  // of its radial-error distribution — its four edges sit at four distinct
  // radii, giving a strongly negative excess kurtosis, whereas a true annulus
  // under sensor noise is near-Gaussian (kurtosis ≈ 0).  More negative is more
  // permissive (a value far below -1.75 effectively disables the gate).
  double max_ring_kurtosis = -0.75;
  // Spatial association used only to collapse square/ring aliases produced
  // when one physical frame is fragmented into adjacent depth clusters.
  double cross_shape_alias_horizontal_m = 0.25;
  double cross_shape_alias_vertical_m = 0.25;
  double cross_shape_alias_depth_m = 0.25;
};

// ============================================================
// Unified obstacle (shape-agnostic detection result)
// ============================================================
enum class ObstacleKind { SquareFrame, CircularRing };

struct Obstacle {
  ObstacleKind kind = ObstacleKind::SquareFrame;
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal{Eigen::Vector3d::UnitZ()};
  double plane_rms = 0.0;
  double quality = 0.0; // frame_score (square); strongest supported ring score
  int cluster_size = 0;
  double width = 0.0;  // SquareFrame only
  double height = 0.0; // SquareFrame only
  double radius = 0.0; // CircularRing only
  bool partial = false;
  // Control-facing confidence may combine independent geometry evidence.
  // NaN means "use quality", preserving the existing behaviour for partial
  // squares, rings, and manually constructed test obstacles.
  // An explicit zero on a partial square retains structural evidence without
  // claiming a usable opening center; it must not renew target association.
  double guidance_confidence = std::numeric_limits<double>::quiet_NaN();
  // SquareFrame only: measured in-plane width axis. CircularRing roll is
  // generated deterministically from the camera frame when serialized.
  Eigen::Vector3d axis_x{Eigen::Vector3d::UnitX()};
  bool has_consistent_angular_radius = false;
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
  // Minimum detector quality for a new target association.  This is
  // deliberately independent from the confidence needed for guidance.
  double min_initial_quality = 0.18;
  // Partial square estimates cannot acquire a new target unless explicitly
  // enabled.  A confirmed identity may still use a spatially admissible
  // partial estimate as a continuation when the full frame leaves the FOV.
  bool allow_partial_targets = false;
};

struct TargetSelection {
  int index = -1;
  bool restart_confirmation = false;
};

struct TrackState {
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};
  int confirmations = 0;
  bool confirmed = false;
  // A retained confirmed identity is not evidence that this input was used.
  bool observation_accepted = false;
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

// Circular-ring passage: the safe window is a disc, not a rectangle.  The
// opening radius is taken from the measured ring radius (the ring is a thin
// annulus, so its fitted-circle radius is the opening radius), the airframe
// radius is half the diagonal of the rectangular body, and the margin is
// subtracted radially.
struct RingPassageEnvelope {
  double opening_radius_m = 0.0;
  double airframe_radius_m = 0.0;
  double safety_margin_m = 0.0;

  double safe_half_radius_m() const {
    return opening_radius_m - airframe_radius_m - safety_margin_m;
  }
  bool is_passable() const { return safe_half_radius_m() > 0.0; }
  bool contains_center_error(double h, double v) const {
    return is_passable() && std::hypot(h, v) <= safe_half_radius_m();
  }
};

struct GuidanceState {
  double horizontal_error_m = 0.0;
  double vertical_error_m = 0.0;
  double forward_distance_m = 0.0;
  bool centered = false;
};

} // namespace racing_perception_cpp
