#pragma once

/// @file obs_detector.hpp
/// @brief Top-level obstacle-frame detector: depth → clusters → estimates.

#include "racing_perception_cpp/circular_ring_geometry.hpp"
#include "racing_perception_cpp/clipped_frame_geometry.hpp"
#include "racing_perception_cpp/clipped_ring_geometry.hpp"
#include "racing_perception_cpp/depth_geometry.hpp"
#include "racing_perception_cpp/euclidean_clustering.hpp"
#include "racing_perception_cpp/obs_guidance.hpp"
#include "racing_perception_cpp/square_frame_geometry.hpp"
#include "racing_perception_cpp/types.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <initializer_list>
#include <optional>
#include <tuple>
#include <vector>

namespace racing_perception_cpp {

struct DetectorTiming {
  double point_cloud_ms = 0.0;
  double clustering_ms = 0.0;
  double square_ms = 0.0;
  double ring_ms = 0.0;
  size_t point_count = 0;
  size_t cluster_count = 0;
};

inline bool use_shared_full_frame_lookahead(
    bool target_locked, std::optional<ObstacleKind> locked_kind,
    bool circle_detection_enabled, bool run_lookahead) {
  return target_locked && locked_kind == ObstacleKind::SquareFrame &&
         circle_detection_enabled && run_lookahead;
}

// ----------------------------------------------------------------
// frame_matches_prior — check estimate against camera-facing / course priors
// ----------------------------------------------------------------
inline std::tuple<bool, double, double>
frame_matches_prior(const SquareFrameEstimate &estimate,
                    const DetectorConfig &config) {
  if (config.min_facing_normal_z < 0.0 || config.min_facing_normal_z > 1.0)
    throw std::invalid_argument(
        "min_facing_normal_z must be between zero and one");

  // facing check: normal must point toward camera (−Z in optical frame)
  if (-estimate.normal.z() < config.min_facing_normal_z)
    return {false, 0.0, 0.0};

  const double ew = config.expected_opening_width_m;
  const double eh = config.expected_opening_height_m;
  if (ew <= 0.0 && eh <= 0.0)
    return {true, 0.0, 1.0};
  if (ew <= 0.0 || eh <= 0.0)
    throw std::invalid_argument(
        "expected opening width and height must both be positive");
  if (config.max_aspect_ratio_log_error <= 0.0)
    throw std::invalid_argument("max aspect-ratio error must be positive");
  if (config.min_outer_opening_scale < 0.0)
    throw std::invalid_argument("min_outer_opening_scale cannot be negative");

  const double expected_large = std::max(ew, eh);
  const double expected_small = std::min(ew, eh);
  // The outer frame's width and height scale independently from the opening:
  // the cross-bars are thicker than the posts, so a single shared scale is
  // either too loose on width (admitting narrow background clutter) or too
  // loose on height (admitting the lower half of the frame).
  const double w_scale = config.min_outer_opening_width_scale > 0.0
                             ? config.min_outer_opening_width_scale
                             : config.min_outer_opening_scale;
  const double h_scale = config.min_outer_opening_height_scale > 0.0
                             ? config.min_outer_opening_height_scale
                             : config.min_outer_opening_scale;
  if (w_scale > 0.0 && estimate.width < expected_large * w_scale)
    return {false, 0.0, 0.0};
  if (h_scale > 0.0 && estimate.height < expected_small * h_scale)
    return {false, 0.0, 0.0};

  const double expected_ratio = expected_large / expected_small;
  const double measured_ratio = estimate.width / estimate.height;
  const double aspect_error =
      std::abs(std::log(measured_ratio / expected_ratio));
  if (aspect_error > config.max_aspect_ratio_log_error)
    return {false, aspect_error, 0.0};

  const double quality =
      std::exp(-aspect_error / config.max_aspect_ratio_log_error);
  return {true, aspect_error, quality};
}

// ----------------------------------------------------------------
// Per-cluster detectors — estimate one Obstacle from a point cluster
// ----------------------------------------------------------------
inline std::optional<Obstacle>
detect_square_frame(const std::vector<Eigen::Vector3d> &points,
                    const DetectorConfig &config) {
  auto estimate = estimate_square_frame(
      points, config.min_frame_size_m, config.max_frame_size_m,
      config.min_frame_score, config.max_plane_rms_m);
  if (estimate) {
    const auto [prior_ok, unused_aspect_error, prior_quality] =
        frame_matches_prior(*estimate, config);
    (void)unused_aspect_error;
    if (prior_ok) {
      Obstacle obstacle{ObstacleKind::SquareFrame,
                        estimate->center,
                        estimate->normal,
                        estimate->plane_rms,
                        estimate->frame_score,
                        static_cast<int>(points.size()),
                        estimate->width,
                        estimate->height,
                        0.0,
                        false};
      obstacle.axis_x = estimate->axis_x;
      obstacle.guidance_confidence = full_frame_guidance_confidence(
          estimate->frame_score, prior_quality);
      return obstacle;
    }
  }

  if (config.expected_opening_width_m > 0.0 &&
      config.expected_opening_height_m > 0.0) {
    auto partial = estimate_partial_square_frame(
        points, config.expected_opening_width_m,
        config.expected_opening_height_m, config.max_plane_rms_m,
        config.min_partial_frame_post_length_m,
        config.min_partial_frame_crossbar_coverage);
    if (partial && -partial->normal.z() >= config.min_facing_normal_z) {
      Obstacle obstacle{ObstacleKind::SquareFrame,
                        partial->center,
                        partial->normal,
                        partial->plane_rms,
                        partial->frame_score,
                        static_cast<int>(points.size()),
                        partial->width,
                        partial->height,
                        0.0,
                        true};
      obstacle.axis_x = partial->axis_x;
      // If the visible extent already exceeds the opening model, the fitter
      // did not complete a missing edge: its center is only a bounding-box
      // midpoint (also produced by a lower crossbar plus support legs).
      // Keep that structural hypothesis for diagnostics/foreground ordering,
      // but do not use it as an aperture center, even for an existing lock.
      if (partial->height > config.expected_opening_height_m)
        obstacle.guidance_confidence = 0.0;
      return obstacle;
    }
  }
  return std::nullopt;
}

inline std::optional<Obstacle>
detect_circular_ring(const std::vector<Eigen::Vector3d> &points,
                     const DetectorConfig &config) {
  auto estimate = estimate_circular_ring(
      points, config.min_ring_points, config.min_ring_radius_m,
      config.max_ring_radius_m, config.min_ring_score, config.max_plane_rms_m,
      config.max_ring_radial_rms_m, config.min_ring_angular_coverage,
      config.max_ring_kurtosis);
  if (!estimate)
    return std::nullopt;

  // facing check: normal must point toward camera (−Z in optical frame)
  if (-estimate->normal.z() < config.min_facing_normal_z)
    return std::nullopt;

  // The tolerant ring fit can accept a cropped course frame. Require strong
  // three-sided structure AND the configured rectangular course prior before
  // considering a veto. A near-field ring clipped by the image can satisfy
  // both. Preserve the ring only with majority annular support that is at
  // least as strong as the rectangle, using the SAME metric residual band.
  // Do not compare detector qualities: their default bands are different.
  // This applies to circle-only passes too, but never creates a square pose.
  if (config.expected_opening_width_m > 0.0 &&
      config.expected_opening_height_m > 0.0) {
    constexpr double kMinRectangularVetoScore = 0.32;
    // A clipped thick frame can pass the kurtosis test as well. Broadly
    // sampled, strongly varying sector radii contradict a circular opening.
    // Leave a gap from the positive 0.18 bound for ambiguous measurements.
    if (std::isfinite(estimate->angular_radius_spread_ratio) &&
        estimate->angular_radius_spread_ratio > 0.22)
      return std::nullopt;
    const auto structure = estimate_square_frame(
        points, config.min_frame_size_m, config.max_frame_size_m,
        std::max(kMinRectangularVetoScore, config.min_frame_score),
        config.max_plane_rms_m, 0.05, 12, true);
    if (structure && structure->partial &&
        std::get<0>(frame_matches_prior(*structure, config))) {
      // Match estimate_square_frame's edge band and finite-point denominator.
      const double band =
          std::max(0.02, 0.06 * std::min(structure->width, structure->height));
      int finite_count = 0;
      int annulus_support = 0;
      for (const auto &point : points) {
        if (!point.allFinite())
          continue;
        ++finite_count;
        const Eigen::Vector3d offset = point - estimate->center;
        const Eigen::Vector3d planar =
            offset - offset.dot(estimate->normal) * estimate->normal;
        if (std::abs(planar.norm() - estimate->radius) <= band)
          ++annulus_support;
      }
      // Beating a weak rectangle score alone is not positive ring evidence:
      // thick straight bars can yield 42% annular vs 40% rectangular support.
      // The exception to the structural veto needs an actual majority too.
      if (finite_count == 0 || annulus_support <= finite_count / 2 ||
          structure->frame_score >
              static_cast<double>(annulus_support) / finite_count)
        return std::nullopt;
    }
  }

  // Use the stronger measured shape support, retaining the raw thin-band fit
  // gate above. Neither score is a calibrated pose probability or clearance.
  Obstacle result{ObstacleKind::CircularRing,
                  estimate->center,
                  estimate->normal,
                  estimate->plane_rms,
                  std::max(estimate->frame_score, estimate->annular_support_score),
                  static_cast<int>(points.size()),
                  0.0,
                  0.0,
                  estimate->radius};
  result.has_consistent_angular_radius = estimate->has_consistent_angular_radius;
  return result;
}

// ----------------------------------------------------------------
// Detector registry — add a new obstacle by registering a detector here
// ----------------------------------------------------------------
using DetectorFn = std::optional<Obstacle> (*)(
    const std::vector<Eigen::Vector3d> &, const DetectorConfig &);
struct ObstacleDetector {
  ObstacleKind kind;
  DetectorFn detect;
};

inline const std::vector<ObstacleDetector> &detector_registry() {
  static const std::vector<ObstacleDetector> registry = {
      {ObstacleKind::SquareFrame, &detect_square_frame},
      {ObstacleKind::CircularRing, &detect_circular_ring},
  };
  return registry;
}

// The primary result remains one physical obstacle per cluster. If a full
// square hides a ring that independently passed the original ring detector,
// retain that exact observation ONLY for continuation of an existing circle
// identity. It is not a second batch candidate or evidence for new acquisition.
inline std::optional<Obstacle>
arbitrate_cluster_hypotheses(
    const std::vector<Obstacle> &hypotheses,
    std::optional<Obstacle> *ring_continuation = nullptr) {
  if (ring_continuation)
    ring_continuation->reset();
  if (hypotheses.empty())
    return std::nullopt;

  const auto full_square = std::find_if(
      hypotheses.begin(), hypotheses.end(), [](const Obstacle &obstacle) {
        return obstacle.kind == ObstacleKind::SquareFrame && !obstacle.partial;
      });
  const auto ring = std::find_if(
      hypotheses.begin(), hypotheses.end(), [](const Obstacle &obstacle) {
        return obstacle.kind == ObstacleKind::CircularRing;
      });
  if (full_square != hypotheses.end()) {
    // A wide, clipped ring can also satisfy the recovered four-bar model.
    // Prefer independently measured circularity over that ambiguous fit;
    // quality scores from the two detectors use different residual bands.
    if (ring != hypotheses.end() && ring->has_consistent_angular_radius)
      return *ring;
    if (ring_continuation && ring != hypotheses.end())
      *ring_continuation = *ring;
    return *full_square;
  }
  const auto partial_square = std::find_if(
      hypotheses.begin(), hypotheses.end(), [](const Obstacle &obstacle) {
        return obstacle.kind == ObstacleKind::SquareFrame && obstacle.partial;
      });
  if (ring != hypotheses.end() && partial_square != hypotheses.end())
    return *ring;

  return *std::max_element(
      hypotheses.begin(), hypotheses.end(),
      [](const Obstacle &a, const Obstacle &b) { return a.quality < b.quality; });
}

inline std::vector<Obstacle> suppress_cross_shape_aliases(
    const std::vector<Obstacle> &obstacles, double max_horizontal_delta_m,
    double max_vertical_delta_m, double max_depth_delta_m) {
  if (max_horizontal_delta_m <= 0.0 || max_vertical_delta_m <= 0.0 ||
      max_depth_delta_m <= 0.0)
    throw std::invalid_argument("cross-shape alias thresholds must be positive");

  std::vector<Obstacle> filtered;
  for (const auto &obstacle : obstacles) {
    if (obstacle.kind == ObstacleKind::CircularRing) {
      const bool aliases_square =
          std::any_of(obstacles.begin(), obstacles.end(),
                      [&obstacle, max_horizontal_delta_m,
                       max_vertical_delta_m,
                       max_depth_delta_m](const Obstacle &candidate) {
                        if (candidate.kind != ObstacleKind::SquareFrame ||
                            candidate.partial)
                          return false;
                        const Eigen::Vector3d delta =
                            (obstacle.center - candidate.center).cwiseAbs();
                        return delta.x() <= max_horizontal_delta_m &&
                               delta.y() <= max_vertical_delta_m &&
                               delta.z() <= max_depth_delta_m;
                      });
      if (aliases_square)
        continue;
    }
    filtered.push_back(obstacle);
  }
  std::sort(filtered.begin(), filtered.end(),
            [](const Obstacle &a, const Obstacle &b) {
              return a.center.z() < b.center.z();
            });
  return filtered;
}

// Reconnect small depth gaps only among unresolved frame components. Existing
// circles and complete frames cannot donate points to a different aperture.
// The larger connectivity radius proposes a union; the normal four-side fit,
// course priors and shape arbitration must still validate that union.
inline void recover_fragmented_square_frames(
    const std::vector<Eigen::Vector3d> &points,
    const std::vector<std::vector<int>> &clusters,
    const DetectorConfig &config,
    std::vector<std::optional<Obstacle>> &observations,
    DetectorTiming *timing) {
  const bool has_partial = std::any_of(
      observations.begin(), observations.end(), [](const auto &observation) {
        return observation && observation->kind == ObstacleKind::SquareFrame &&
               observation->partial;
      });
  const double bridge_tolerance = std::min(0.12, 1.5 * config.cluster_tolerance_m);
  if (!has_partial || clusters.size() < 2 ||
      bridge_tolerance <= config.cluster_tolerance_m)
    return;

  using Clock = std::chrono::steady_clock;
  const auto clustering_started = Clock::now();
  std::vector<Eigen::Vector3d> unresolved_points;
  std::vector<size_t> owners;
  for (size_t cluster = 0; cluster < clusters.size(); ++cluster) {
    const auto &observation = observations[cluster];
    if (observation && (observation->kind != ObstacleKind::SquareFrame ||
                        !observation->partial))
      continue;
    for (int index : clusters[cluster]) {
      unresolved_points.push_back(points[index]);
      owners.push_back(cluster);
    }
  }
  const auto components = euclidean_cluster_indices(
      unresolved_points, bridge_tolerance, config.min_cluster_points,
      config.max_cluster_points);
  if (timing)
    timing->clustering_ms += 1000.0 * std::chrono::duration<double>(
        Clock::now() - clustering_started).count();

  for (const auto &component : components) {
    std::vector<size_t> source_clusters;
    for (int index : component)
      source_clusters.push_back(owners[index]);
    std::sort(source_clusters.begin(), source_clusters.end());
    source_clusters.erase(std::unique(source_clusters.begin(), source_clusters.end()),
                          source_clusters.end());
    if (source_clusters.size() < 2 ||
        std::none_of(source_clusters.begin(), source_clusters.end(),
                     [&](size_t source) { return observations[source].has_value(); }))
      continue;

    const auto square_started = Clock::now();
    std::vector<Eigen::Vector3d> merged_points;
    merged_points.reserve(component.size());
    for (int index : component)
      merged_points.push_back(unresolved_points[index]);
    const auto square = detect_square_frame(merged_points, config);
    if (timing)
      timing->square_ms += 1000.0 * std::chrono::duration<double>(
          Clock::now() - square_started).count();
    if (!square || square->partial)
      continue;

    const auto ring_started = Clock::now();
    const auto ring = detect_circular_ring(merged_points, config);
    if (timing)
      timing->ring_ms += 1000.0 * std::chrono::duration<double>(
          Clock::now() - ring_started).count();
    if (ring && ring->has_consistent_angular_radius)
      continue;

    // Replace only the participating unresolved observations, so neither
    // their old partial centers nor duplicates survive next to the full fit.
    for (size_t source : source_clusters)
      observations[source].reset();
    observations[source_clusters.front()] = *square;
  }
}

// ----------------------------------------------------------------
// detect_obstacles — depth → clusters → Obstacles (nearest-first)
// ----------------------------------------------------------------
inline std::vector<Obstacle> detect_obstacles(
    const Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic> &depth,
    const CameraIntrinsics &intrinsics, const DetectorConfig &config = {},
    std::initializer_list<ObstacleKind> enabled_kinds = {
        ObstacleKind::SquareFrame, ObstacleKind::CircularRing},
    DetectorTiming *timing = nullptr,
    std::vector<Obstacle> *ring_continuations = nullptr,
    const FrameContinuationContext *frame_continuation = nullptr,
    const RingContinuationContext *ring_context = nullptr) {
  if (ring_continuations)
    ring_continuations->clear();
  using Clock = std::chrono::steady_clock;
  const auto point_cloud_started = Clock::now();
  // 1. Depth → point cloud
  auto [points, pixels] =
      depth_to_point_cloud(depth, intrinsics, config.min_depth_m,
                           config.max_depth_m, config.pixel_stride);
  const auto clustering_started = Clock::now();
  if (timing) {
    timing->point_cloud_ms +=
        1000.0 * std::chrono::duration<double>(clustering_started -
                                               point_cloud_started)
                     .count();
    timing->point_count += points.size();
  }

  // 2. Euclidean clustering
  auto clusters = euclidean_cluster_indices(points, config.cluster_tolerance_m,
                                            config.min_cluster_points,
                                            config.max_cluster_points);
  const auto detection_started = Clock::now();
  if (timing) {
    timing->clustering_ms +=
        1000.0 * std::chrono::duration<double>(detection_started -
                                               clustering_started)
                     .count();
    timing->cluster_count += clusters.size();
  }

  // 3. Run each enabled detector over every cluster, then emit at most one
  // physical obstacle per cluster.
  std::vector<std::optional<Obstacle>> observations;
  observations.reserve(clusters.size());
  for (const auto &cluster : clusters) {
    std::vector<Eigen::Vector3d> cluster_points;
    cluster_points.reserve(cluster.size());
    for (int idx : cluster)
      cluster_points.push_back(points[idx]);

    std::vector<Obstacle> hypotheses;
    for (const auto &detector : detector_registry()) {
      if (std::find(enabled_kinds.begin(), enabled_kinds.end(),
                    detector.kind) == enabled_kinds.end())
        continue;
      const auto shape_started = Clock::now();
      auto obstacle = detector.detect(cluster_points, config);
      if (timing) {
        const double elapsed_ms =
            1000.0 *
            std::chrono::duration<double>(Clock::now() - shape_started).count();
        if (detector.kind == ObstacleKind::SquareFrame)
          timing->square_ms += elapsed_ms;
        else
          timing->ring_ms += elapsed_ms;
      }
      if (obstacle)
        hypotheses.push_back(*obstacle);
    }
    std::optional<Obstacle> ring_continuation;
    observations.push_back(arbitrate_cluster_hypotheses(
        hypotheses, ring_continuations ? &ring_continuation : nullptr));
    if (ring_continuation)
      ring_continuations->push_back(*ring_continuation);
  }

  if (std::find(enabled_kinds.begin(), enabled_kinds.end(),
                ObstacleKind::SquareFrame) != enabled_kinds.end())
    recover_fragmented_square_frames(points, clusters, config, observations, timing);

  if (ring_context && std::find(enabled_kinds.begin(),enabled_kinds.end(),
      ObstacleKind::CircularRing)!=enabled_kinds.end()) {
    const auto started=Clock::now();
    const auto& ref=ring_context->reference;
    std::vector<Eigen::Vector3d> support;
    std::vector<size_t> owners;
    for(size_t i=0;i<clusters.size();++i) {
      const auto& observation=observations[i];
      // An independently measured complete rectangle or a different strong
      // circle cannot donate points to a continuation hypothesis.
      if(observation && !observation->partial &&
          (observation->kind==ObstacleKind::SquareFrame ||
           observation->has_consistent_angular_radius))continue;
      size_t compatible=0;
      for(int index:clusters[i]) {
        const Eigen::Vector3d delta=points[index]-ref.center;
        const double plane=delta.dot(ref.normal);
        const double radius=(delta-plane*ref.normal).norm();
        if(std::abs(plane)<.12 && radius>.5*ref.radius && radius<1.4*ref.radius)
          ++compatible;
      }
      if(compatible<50 || compatible<.9*clusters[i].size())continue;
      owners.push_back(i);
      for(int index:clusters[i])support.push_back(points[index]);
    }
    if(auto continuation=continue_clipped_ring(support,ref,ring_context->camera,
        ring_context->width,ring_context->height,config)) {
      for(size_t i:owners)observations[i].reset();
      if(!owners.empty())observations[owners.front()]=*continuation;
      if(ring_continuations)ring_continuations->erase(std::remove_if(
        ring_continuations->begin(),ring_continuations->end(),[&](const auto& o){
          return (o.center-ref.center).norm()<ref.radius;
        }),ring_continuations->end());
    }
    if(timing)timing->ring_ms+=1000.*std::chrono::duration<double>(Clock::now()-started).count();
  }

  if (frame_continuation) {
    const auto continuation_started = Clock::now();
    for (size_t i = 0; i < observations.size(); ++i) {
      if (!observations[i] || observations[i]->kind != ObstacleKind::SquareFrame ||
          !observations[i]->partial)
        continue;
      std::vector<Eigen::Vector3d> cluster_points;
      cluster_points.reserve(clusters[i].size());
      for (int index : clusters[i]) cluster_points.push_back(points[index]);
      if (auto continuation = continue_clipped_square_frame(
              cluster_points, frame_continuation->reference,
              frame_continuation->sensor_camera, frame_continuation->sensor_width,
              frame_continuation->sensor_height, config))
        observations[i] = *continuation;
    }
    if (timing)
      timing->square_ms += 1000.0 * std::chrono::duration<double>(
          Clock::now() - continuation_started).count();
  }

  std::vector<Obstacle> obstacles;
  for (const auto &observation : observations)
    if (observation)
      obstacles.push_back(*observation);

  return suppress_cross_shape_aliases(
      obstacles, config.cross_shape_alias_horizontal_m,
      config.cross_shape_alias_vertical_m, config.cross_shape_alias_depth_m);
}

} // namespace racing_perception_cpp
