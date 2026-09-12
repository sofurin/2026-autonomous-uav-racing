#include "racing_px4_control/first_gate_crossing.hpp"
#include <cmath>
#include <algorithm>
#include <vector>
namespace racing_px4_control {
PlannerCrossingResult prepare_first_gate_crossing(const FirstGateCrossingRequest& r) {
  if(!explicit_planner_route(r.policy) || r.observation.epoch!=0 ||
    !r.observation.complete_frame || !std::isfinite(r.activation_s) ||
    !std::isfinite(r.requested_s) || r.activation_s<r.requested_s ||
    r.activation_s-r.observation.source_time_s>r.policy.maximum_age_s)
    return {std::nullopt,"first_gate_observation_not_admitted"};
  // Reuse dynamic-start trajectory generation, not the old settled admission.
  auto result=build_planner_crossing(r.observation,r.start,r.yaw,0,r.requested_s,
    r.policy,&r.reference,true);
  if(!result.witness || r.policy.independent_aperture) return result;
  const auto& path=result.witness->trajectory();
  // Forward motion after any brief initial recovery must be monotone. A
  // negative derivative control is permitted only when its complete support
  // ends within one second, while the entire recovery remains before the gate.
  // Thus the later center knot is still the first crossing of the gate plane.
  std::vector<double> velocity_knots(5,0.);
  for(std::size_t i=1;i<path.piece_count();++i)
    velocity_knots.push_back(path.break_time_s(i));
  velocity_knots.insert(velocity_knots.end(),5,path.duration_s());
  double recovery_end=0.;
  const auto& velocities=path.translation_velocity_control_points_m_s();
  for(std::size_t i=0;i<velocities.size();++i) {
    double forward=0.;for(int axis=0;axis<3;++axis)
      forward+=velocities[i][axis]*r.reference.direction[axis];
    if(!std::isfinite(forward)) return {std::nullopt,"first_gate_forward_motion_not_proven"};
    if(forward < -1e-8) recovery_end=std::max(recovery_end,velocity_knots[i+5]);
  }
  if(recovery_end>1.) return {std::nullopt,"first_gate_forward_motion_not_proven"};
  if(recovery_end>0.) {
    std::vector<double> position_knots(6,0.);
    for(std::size_t i=1;i<path.piece_count();++i)
      position_knots.push_back(path.break_time_s(i));
    position_knots.insert(position_knots.end(),6,path.duration_s());
    const auto& positions=path.translation_control_points_m();
    for(std::size_t i=0;i<positions.size();++i) {
      if(position_knots[i]>=recovery_end || position_knots[i+6]<=0.) continue;
      double ahead=0.;for(int axis=0;axis<3;++axis)
        ahead+=(r.observation.target[axis]-positions[i][axis])*r.reference.direction[axis];
      if(!std::isfinite(ahead) || ahead<.25)
        return {std::nullopt,"first_gate_recovery_before_plane_not_proven"};
    }
  }
  bool crosses_center=false;
  for(std::size_t i=1;i<path.piece_count();++i) {
    const auto at=path.sample_at(path.break_time_s(i));
    if(!at) continue;
    double error=0.,forward=0.;
    for(int axis=0;axis<3;++axis) {
      error+=std::pow(at->translation.position[axis]-r.observation.target[axis],2);
      forward+=at->translation.velocity[axis]*r.reference.direction[axis];
    }
    if(error<1e-8 && forward>.05) crosses_center=true;
  }
  if(!crosses_center) return {std::nullopt,"first_gate_center_crossing_not_proven"};
  result.reason="first_gate_climbing_path_ready";
  return result;
}
}
