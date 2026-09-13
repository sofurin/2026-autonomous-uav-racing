#pragma once

#include "racing_perception_cpp/types.hpp"

namespace racing_perception_cpp {

struct DepthFrameProposals {
  std::vector<Obstacle> candidates;
  bool overflow = false;
};

// Same-image supplementary full rectangles. Image morphology proposes a ROI;
// only original measured depth points may support its pose and four sides.
DepthFrameProposals detect_depth_frame_proposals(
    const Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic> &depth,
    const CameraIntrinsics &camera, const DetectorConfig &config);

// Complete existing observations take precedence. This function is for the
// scene batch only; it does not mutate the legacy target/tracker inputs.
std::vector<Obstacle> merge_depth_frame_proposals(
    const std::vector<Obstacle> &existing, const DepthFrameProposals &supplement);

} // namespace racing_perception_cpp
