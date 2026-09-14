#pragma once
#include "racing_px4_control/planner_crossing.hpp"

namespace racing_px4_control {
// Candidate for diagnostics or the explicit remembered-gate trial. A result
// alone does not authorize activation; the controller checks the live seam.
struct StoppingTailPreview {
  std::optional<racing_planning::GlobalSplineContinuousWitness> witness;
  double seam_elapsed_s{0.};
  double observation_age_at_seam_s{0.};
  bool observation_fresh_at_seam{false};
  std::string reason;
  std::optional<ApertureCrossingSelection> crossing;
};
StoppingTailPreview prepare_stopping_tail_preview(
  const racing_planning::GlobalSplineContinuousWitness& active,
  const PlannerObservation& current_gate, const PlannerObservation& next_gate,
  double active_elapsed_s, double lead_s, double now_s,
  const PlannerCrossingPolicy& policy, bool approach_only=false);
PlannerCrossingResult build_candidate_gate_approach(
  const PlannerObservation& current_gate,const PlannerObservation& candidate,
  const racing_planning::TrajectoryState& start,double yaw,double now_s,
  const PlannerCrossingPolicy& policy);
}
