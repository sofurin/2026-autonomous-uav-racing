#pragma once
#include "racing_px4_control/planner_crossing.hpp"
#include <Eigen/Geometry>
#include <deque>

namespace racing_px4_control {
struct PreviewDetection {
  PlannerObservation gate;
  unsigned shape{0};
  double quality{0.};
  bool partial{false};
};
// Evidence collector for diagnostic lookahead, not a mission gate selector.
class ForwardGatePreviewTracker {
public:
  void reset(double not_before_s) { samples_.clear();confirmed_.reset();candidate_.reset();anchor_.reset();partial_samples_.clear();partial_candidate_.reset();last_partial_source_=not_before_s;last_source_=not_before_s; }
  void observe(std::uint32_t current_epoch,const std::array<double,3>& current_center,
    double yaw,double source_s,double now_s,const std::vector<PreviewDetection>& batch,unsigned expected_shape=1);
  void observe_partial(const PlannerObservation& observation,double now_s);
  std::optional<PlannerObservation> confirmed(double now_s) const;
  // Two consistent views can guide a bounded approach, never gate passage.
  std::optional<PlannerObservation> approach_candidate(double now_s) const;
private:
  std::uint32_t epoch_{0};
  unsigned expected_shape_{1};
  double last_source_{-1.};
  std::uint64_t next_id_{1ULL<<63};
  std::deque<PlannerObservation> samples_;
  std::optional<PlannerObservation> confirmed_;
  std::optional<PlannerObservation> candidate_, anchor_, partial_candidate_;
  std::deque<PlannerObservation> partial_samples_;
  double last_partial_source_{-1.};
};
}
