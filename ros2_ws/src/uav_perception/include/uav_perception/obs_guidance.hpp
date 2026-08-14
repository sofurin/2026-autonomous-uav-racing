#pragma once

/// @file obs_guidance.hpp
/// @brief Compute guidance errors for safe obstacle-frame passage.

#include "uav_perception/types.hpp"

#include <Eigen/Dense>

namespace uav_perception {

inline GuidanceState evaluate_guidance(const Eigen::Vector3d& frame_center,
                                       double body_cx, double body_cy,
                                       const PassageEnvelope& envelope) {
  const double h_err = frame_center.x() - body_cx;
  const double v_err = frame_center.y() - body_cy;
  return {h_err, v_err, frame_center.z(),
          envelope.contains_center_error(h_err, v_err)};
}

}  // namespace uav_perception
