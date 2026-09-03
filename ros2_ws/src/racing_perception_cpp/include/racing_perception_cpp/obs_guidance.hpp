#pragma once

/// @file obs_guidance.hpp
/// @brief Compute guidance errors for safe obstacle-frame passage.

#include "racing_perception_cpp/types.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>

namespace racing_perception_cpp {

struct ObservationValidity {
  bool valid = false;
  bool guidance_valid = false;
};

inline ObservationValidity observation_validity(bool target_selected,
                                                 bool track_confirmed,
                                                 bool confidence_sufficient) {
  return {target_selected,
          target_selected && track_confirmed && confidence_sufficient};
}

// Detector geometry and target association have a lower quality gate than
// guidance/control.  A geometrically plausible frame may be worth tracking
// while its confidence is still too low to steer through it safely.
inline bool is_target_candidate_eligible(const Obstacle &obstacle,
                                          double min_quality) {
  return std::isfinite(min_quality) && min_quality >= 0.0 &&
         min_quality <= 1.0 && obstacle.center.allFinite() &&
         obstacle.center.z() > 0.0 && std::isfinite(obstacle.quality) &&
         obstacle.quality >= min_quality;
}

inline double full_frame_guidance_confidence(double frame_score,
                                             double geometry_prior_quality) {
  return std::clamp(0.5 * frame_score + 0.5 * geometry_prior_quality, 0.0,
                    1.0);
}

inline double obstacle_guidance_confidence(const Obstacle &obstacle) {
  return std::isfinite(obstacle.guidance_confidence)
             ? obstacle.guidance_confidence
             : obstacle.quality;
}

inline bool is_guidance_eligible(const Obstacle &obstacle,
                                 double min_confidence) {
  const double confidence = obstacle_guidance_confidence(obstacle);
  return std::isfinite(confidence) && confidence >= min_confidence;
}

// Use the fitted ring radius only when it is finite and inside the same
// detector bounds that admitted the observation.  Invalid or out-of-range
// measurements keep the configured nominal radius, preserving the previous
// conservative behavior for ambiguous samples.
inline double effective_ring_opening_radius(double nominal_radius_m,
                                            double measured_radius_m,
                                            double min_radius_m,
                                            double max_radius_m) {
  const bool bounds_valid = std::isfinite(min_radius_m) &&
                            std::isfinite(max_radius_m) &&
                            min_radius_m > 0.0 && max_radius_m >= min_radius_m;
  const bool measured_valid = std::isfinite(measured_radius_m) &&
                              bounds_valid &&
                              measured_radius_m >= min_radius_m &&
                              measured_radius_m <= max_radius_m;
  return measured_valid ? measured_radius_m : nominal_radius_m;
}

// Coordinate convention (D435 optical frame): +X right, +Y down, +Z forward
// (away from the camera, i.e. the measured depth).  Guidance outputs follow it:
//   horizontal_error_m  = lateral (X) offset of the frame center from the
//   optics vertical_error_m    = vertical (Y) offset (positive downward on the
//   image) forward_distance_m  = depth (Z) from the camera to the frame, always
//   >= 0
// Consumers may rely on forward_distance_m >= 0 and use it as the crossing
// distance; any other Z sign indicates a coordinate-system mismatch and should
// reject the sample rather than silently invert it.
inline GuidanceState evaluate_guidance(const Eigen::Vector3d &frame_center,
                                       double body_cx, double body_cy,
                                       const PassageEnvelope &envelope) {
  const double h_err = frame_center.x() - body_cx;
  const double v_err = frame_center.y() - body_cy;
  return {h_err, v_err, frame_center.z(),
          envelope.contains_center_error(h_err, v_err)};
}

// Same convention as evaluate_guidance, but the centered test uses a circular
// disc around the optics axis instead of a rectangle.
inline GuidanceState
evaluate_ring_guidance(const Eigen::Vector3d &ring_center, double body_cx,
                       double body_cy, const RingPassageEnvelope &envelope) {
  const double h_err = ring_center.x() - body_cx;
  const double v_err = ring_center.y() - body_cy;
  return {h_err, v_err, ring_center.z(),
          envelope.contains_center_error(h_err, v_err)};
}

} // namespace racing_perception_cpp
