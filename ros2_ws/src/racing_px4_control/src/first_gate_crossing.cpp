#include "racing_px4_control/first_gate_crossing.hpp"
#include <cmath>
namespace racing_px4_control {
PlannerCrossingResult prepare_first_gate_crossing(const FirstGateCrossingRequest& r) {
  if(!r.policy.allow_controller_aligned_trial || r.observation.epoch!=0 ||
    !r.observation.complete_frame || !std::isfinite(r.activation_s) ||
    !std::isfinite(r.requested_s) || r.activation_s<r.requested_s ||
    r.activation_s-r.observation.source_time_s>r.policy.maximum_age_s)
    return {std::nullopt,"first_gate_observation_not_admitted"};
  // Reuse dynamic-start trajectory generation, not the old settled admission.
  auto result=build_planner_crossing(r.observation,r.start,r.yaw,0,r.requested_s,
    r.policy,&r.reference,true);
  if(!result.witness) return result;
  const auto& path=result.witness->trajectory();
  // Nonnegative forward derivative control points bound the whole curve.
  // Combined with an interior knot at the gate and positive crossing speed,
  // this excludes an earlier crossing of the plane outside the gate center.
  for(const auto& velocity:path.translation_velocity_control_points_m_s()) {
    double forward=0.;for(int i=0;i<3;++i)forward+=velocity[i]*r.reference.direction[i];
    if(!std::isfinite(forward) || forward < -1e-8)
      return {std::nullopt,"first_gate_forward_motion_not_proven"};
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
