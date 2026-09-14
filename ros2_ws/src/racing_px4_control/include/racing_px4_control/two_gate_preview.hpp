#pragma once
#include "racing_px4_control/planner_crossing.hpp"
namespace racing_px4_control {
// Offline/diagnostic product only; not accepted by MissionController's executor.
struct TwoGatePreview {
  std::optional<racing_planning::GlobalSplineContinuousWitness> witness;
  std::array<double,2> gate_times_s{};
  std::string reason;
};
TwoGatePreview build_two_gate_preview(const std::array<PlannerObservation,2>& gates,
  const racing_planning::TrajectoryState& start,double yaw,double now_s,
  const PlannerCrossingPolicy& policy);
// Same diagnostic route-envelope model for a moving start and one future gate.
PlannerCrossingResult build_forward_gate_preview(const PlannerObservation& gate,
  const racing_planning::TrajectoryState& start,double yaw,double now_s,
  const PlannerCrossingPolicy& policy);
}
