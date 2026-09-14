#pragma once
#include "racing_px4_control/planner_crossing.hpp"
namespace racing_px4_control {
struct JointExtensionStart {
  racing_planning::TrajectoryState translation;
  double yaw{0.},active_seam_s{0.};
  std::uint64_t active_generation{0};
};
struct JointAperturePlan {
  racing_planning::GlobalSplineContinuousWitness witness;
  std::vector<PlannerObservation> gates;
  std::vector<std::uint8_t> shapes;
  std::vector<double> crossing_times_s, clearance_m;
  double valid_until_s;
  std::optional<JointExtensionStart> extension;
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
JointApertureResult build_joint_aperture_extension(
  const JointExtensionStart&,const std::vector<PlannerObservation>&,
  const std::vector<std::uint8_t>&,std::uint32_t epoch,double now_s,
  const PlannerCrossingPolicy&);
}
