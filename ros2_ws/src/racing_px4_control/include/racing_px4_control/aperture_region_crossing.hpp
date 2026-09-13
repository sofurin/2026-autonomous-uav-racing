#pragma once
#include "racing_px4_control/planner_crossing.hpp"
namespace racing_px4_control {
inline ControllerCrossingEnvelope aperture_execution_envelope(const ApertureCrossingSelection& s) {
  ControllerCrossingEnvelope e;e.center=s.plane_center;e.terminal=s.terminal;
  for(int i=0;i<3;++i)e.direction[i]=-s.normal[i];return e;
}
// Conditional aperture-slab check, not a free-space/obstacle-map certificate.
bool aperture_region_admitted(const PlannerObservation&,const PlannerCrossingPolicy&);
bool aperture_path_admitted(const PlannerObservation&,const PlannerCrossingPolicy&,
  const racing_planning::GlobalQuinticBsplineTrajectory&);
std::optional<double> aperture_path_clearance(const PlannerObservation&,const PlannerCrossingPolicy&,
  const racing_planning::GlobalQuinticBsplineTrajectory&);
PlannerCrossingResult build_aperture_region_crossing(const PlannerObservation&,
  const racing_planning::TrajectoryState&,double yaw,std::uint32_t epoch,double now_s,
  const PlannerCrossingPolicy&,bool continuation);
}
