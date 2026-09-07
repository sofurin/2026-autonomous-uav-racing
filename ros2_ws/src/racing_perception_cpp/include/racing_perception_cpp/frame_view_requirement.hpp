#pragma once
#include "racing_perception_cpp/frame_boundary_tracker.hpp"

namespace racing_perception_cpp {
enum class FrameViewRequirement { Unavailable, CompleteBoundary, Horizontal, Vertical, Both };
struct FrameViewAssessment {
  FrameViewRequirement requirement = FrameViewRequirement::Unavailable;
  unsigned supported = 0, unknown = 0, image_contact = 0;
};
// A coverage requirement in image axes. It does not select a motion direction,
// infer which side is physically outside the sensor, or authorize crossing.
inline FrameViewAssessment assess_frame_view(
    const BoundaryTrackBatch &batch, const BoundaryTrackResult &result) {
  if (result.status != BoundaryTrackStatus::Observed || !result.hypothesis_id ||
      !result.current_index || *result.current_index >= batch.candidates.size()) return {};
  const auto &observation = batch.candidates[*result.current_index].optical;
  const unsigned supported = observation.supported_side_mask;
  if ((supported & ~15u) || (observation.image_contact_mask & ~15u) ||
      !(supported & (FrameLeft | FrameRight)) || !(supported & (FrameTop | FrameBottom))) return {};
  const unsigned unknown = 15u ^ supported;
  const bool horizontal = unknown & (FrameLeft | FrameRight);
  const bool vertical = unknown & (FrameTop | FrameBottom);
  const auto requirement = horizontal && vertical ? FrameViewRequirement::Both :
      horizontal ? FrameViewRequirement::Horizontal : vertical ? FrameViewRequirement::Vertical :
      FrameViewRequirement::CompleteBoundary;
  return {requirement, supported, unknown, observation.image_contact_mask};
}
} // namespace racing_perception_cpp
