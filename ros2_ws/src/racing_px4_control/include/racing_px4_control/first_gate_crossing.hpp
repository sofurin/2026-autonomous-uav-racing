#pragma once
#include "racing_px4_control/planner_crossing.hpp"
namespace racing_px4_control {
struct FirstGateCrossingRequest {
  std::uint64_t id{0};
  bool approach_only{false};
  double active_seam_s{-1.};
  PlannerObservation observation;
  racing_planning::TrajectoryState start;
  double yaw{0.}, requested_s{0.}, activation_s{0.};
  PlannerCrossingPolicy policy;
  ControllerCrossingEnvelope reference;
};
// Experimental controller trial; does not certify an unmeasured aperture.
PlannerCrossingResult prepare_first_gate_crossing(const FirstGateCrossingRequest& request);
}
