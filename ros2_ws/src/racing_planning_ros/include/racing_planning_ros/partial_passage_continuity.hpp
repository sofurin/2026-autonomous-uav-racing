#pragma once

#include "racing_planning_ros/openvins_event_state_parser.hpp"
#include "racing_planning_ros/world_passage_region.hpp"
#include <racing_interfaces/msg/partial_passage_assessment.hpp>
#include <Eigen/Geometry>
#include <memory>
#include <optional>
#include <vector>

namespace racing_planning_ros {

enum class PartialPassageContinuityStatus { Waiting, Consistent, Rejected, IdentityChanged, Stale };

// Diagnostic consistency thresholds, NOT calibrated error bounds or authority
// to acquire a GateTrack. The original anchor never rolls with the camera.
struct PartialPassageContinuityConfig {
  unsigned required_samples = 3;
  double minimum_span_s = 0.15;
  double maximum_gap_s = 0.3;
  double maximum_age_s = 0.5;
  double maximum_anchor_shift_m = 0.3;
  double maximum_anchor_rotation_rad = 0.2;
};

// Compatibility name while existing consumers migrate to the common model.
using WorldPartialPassage=WorldPassageRegion;

// Pure source/geometry conversion, with no target identity or confirmation state.
bool valid_partial_passage_profile(const racing_interfaces::msg::PartialPassageAssessment & assessment);
bool valid_partial_passage_absence(const racing_interfaces::msg::PartialPassageAssessment & assessment);
std::optional<WorldPassageRegion> convert_partial_passage_geometry(
    const racing_interfaces::msg::PartialPassageAssessment & assessment,
    const SealedOpenVinsEventState & state);

struct PartialPassageContinuityResult {
  PartialPassageContinuityStatus status = PartialPassageContinuityStatus::Rejected;
  // Valid support samples; confirmed support may span a bounded NO_REGION gap.
  // Public count is zero during absence, even while private support survives.
  unsigned consecutive_samples = 0;
  // Present only for Consistent; path/clearance checks remain unperformed.
  std::optional<WorldPartialPassage> geometry;
};

class PartialPassageContinuity {
public:
  explicit PartialPassageContinuity(PartialPassageContinuityConfig config = {});
  ~PartialPassageContinuity();
  // External mission epoch authority calls this. A repeated epoch is a no-op.
  // A mission restart in the same epoch uses restart(); source ordering survives.
  void set_epoch(uint32_t epoch);
  void restart();
  // Clear consecutive evidence but retain the identity anchor and source order.
  void invalidate();
  // A fresh, ordered, fully cleared NO_REGION message hides current geometry.
  // Only already-confirmed support can survive the bounded gap from the last
  // valid observation. Empty messages never renew that observation's lifetime.
  PartialPassageContinuityResult observe_no_region(
    const racing_interfaces::msg::PartialPassageAssessment & assessment,
    double now_source_s, double now_steady_s);
  PartialPassageContinuityResult update(
    const racing_interfaces::msg::PartialPassageAssessment & assessment,
    const SealedOpenVinsEventState & state, double now_source_s, double now_steady_s);
  PartialPassageContinuityResult poll(double now_source_s, double now_steady_s);
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace racing_planning_ros
