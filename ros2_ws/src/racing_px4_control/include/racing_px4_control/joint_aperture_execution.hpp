#pragma once
#include "racing_px4_control/planner_crossing.hpp"
namespace racing_px4_control {
struct JointAperturePlan {
  racing_planning::GlobalSplineContinuousWitness witness;
  std::vector<PlannerObservation> gates;
  std::vector<std::uint8_t> shapes;
  std::vector<double> crossing_times_s, clearance_m;
  double valid_until_s;
};
struct JointApertureResult {
  std::optional<JointAperturePlan> plan;
  std::string reason;
};
// Consume the exact producer spline, without fitting samples or rebuilding
// separate stopping trajectories. Admission covers every gate and all spans.
JointApertureResult check_joint_aperture_execution(
  const racing_planning::GlobalQuinticBsplineTrajectory&,
  const std::vector<PlannerObservation>&,const std::vector<std::uint8_t>&,
  std::uint32_t epoch,double now_s,const PlannerCrossingPolicy&);
}
