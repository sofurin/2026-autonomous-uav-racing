#pragma once
#include "racing_px4_control/planner_crossing.hpp"

namespace racing_px4_control {
// Diagnostic only. A successful candidate does not authorize a flight handoff.
struct StoppingTailPreview {
  std::optional<racing_planning::GlobalSplineContinuousWitness> witness;
  double seam_elapsed_s{0.};
  double observation_age_at_seam_s{0.};
  bool observation_fresh_at_seam{false};
  std::string reason;
};
StoppingTailPreview prepare_stopping_tail_preview(
  const racing_planning::GlobalSplineContinuousWitness& active,
  const PlannerObservation& current_gate, const PlannerObservation& next_gate,
  double active_elapsed_s, double lead_s, double now_s,
  const PlannerCrossingPolicy& policy);
}
