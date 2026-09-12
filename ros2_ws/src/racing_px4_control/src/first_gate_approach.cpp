#include "racing_px4_control/first_gate_approach.hpp"
#include "racing_px4_control/planner_spline_refinement.hpp"
#include <racing_planning/global_spline_minimum_jerk_candidate.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
namespace racing_px4_control {
PlannerCrossingResult prepare_first_gate_approach(const FirstGateCrossingRequest& r) {
  using V=Eigen::Vector3d;
  const auto vec=[](const auto& a){return V(a.data());};
  const auto array=[](const V& a){return std::array<double,3>{a.x(),a.y(),a.z()};};
  const auto reject=[](const char* reason){return PlannerCrossingResult{{},reason};};
  const auto& policy=r.policy;
  const auto& cue=r.observation;
  const auto& start=r.start;
  const double yaw=r.yaw;
  if(!valid_planner_policy(policy) || !policy.allow_controller_aligned_trial ||
    policy.tracking_allowance_m>=.90 ||
    !r.id || cue.epoch!=0 || !cue.track_id || !cue.complete_frame ||
    !std::isfinite(r.requested_s) || !std::isfinite(r.activation_s) ||
    !std::isfinite(cue.source_time_s) || !std::isfinite(yaw) ||
    r.activation_s<r.requested_s || cue.source_time_s>r.requested_s ||
    r.activation_s-cue.source_time_s>policy.maximum_age_s)
    return reject("invalid_first_gate_approach_request");
  const V head=vec(start.position),center=vec(cue.target),normal=vec(cue.normal),forward=-normal;
  const double vmax=policy.maximum_speed_m_s-planner_feedback_speed_reserve(policy);
  const double amax=policy.maximum_acceleration_m_s2*2./3.;
  if(!head.allFinite() || !center.allFinite() || !normal.allFinite() ||
    !vec(start.velocity).allFinite() || !vec(start.acceleration).allFinite() ||
    std::abs(normal.norm()-1.)>1e-6 || vec(start.velocity).norm()>vmax ||
    vec(start.acceleration).norm()>amax || vec(start.velocity).dot(forward)<-.05 ||
    forward.dot(V(std::cos(yaw),std::sin(yaw),0.))<std::cos(.20))
    return reject("first_gate_approach_geometry_or_dynamics");
  const double standoff=cue.minimum_view_standoff_m.value_or(.90);
  if(!std::isfinite(standoff) || standoff<.90)return reject("invalid_first_gate_view_distance");
  if((head-center).dot(normal)<std::max(1.,standoff+.05)) return reject("first_gate_approach_too_close");
  const V horizontal_normal(normal.x(),normal.y(),0.);
  V end=center+standoff*horizontal_normal/horizontal_normal.squaredNorm();
  // Preserve acquisition height while limiting this unconfirmed motion. The
  // plane bound below applies to every refined spline control point.
  const double dz=end.z()-head.z();
  if(std::abs(dz)>=1.2) return reject("first_gate_approach_height_outside_budget");
  V horizontal=end-head;horizontal.z()=0.;
  const double horizontal_budget=std::sqrt(1.2*1.2-dz*dz);
  if(horizontal.norm()>horizontal_budget) {
    horizontal*=horizontal_budget/horizontal.norm();end=head+horizontal+V(0.,0.,dz);
  }
  if((end-head).dot(forward)<.05) return reject("first_gate_approach_too_short");
  const V low=head.cwiseMin(end)-V::Constant(.12),high=head.cwiseMax(end)+V::Constant(.12);
  racing_planning::MinimumJerkCandidateRequest request;
  request.start.translation=start;request.start.yaw.unwrapped_yaw_rad=yaw;
  request.terminal.translation.position=array(end);request.terminal.yaw.unwrapped_yaw_rad=yaw;
  racing_planning::GlobalSplineContinuousRequirements limits;
  limits.maximum_trajectory_duration_s=policy.maximum_duration_s;
  limits.maximum_translational_speed_m_s=vmax;limits.maximum_translational_acceleration_m_s2=amax;
  limits.maximum_stored_acceleration_field_rate_m_s3=3.;limits.maximum_ideal_position_jerk_m_s3=3.;
  limits.maximum_yaw_rate_rad_s=.1;limits.maximum_yaw_acceleration_rad_s2=.1;
  limits.maximum_velocity_consistency_error_m_s=1e-7;limits.maximum_acceleration_consistency_error_m_s2=1e-7;
  limits.maximum_yaw_rate_consistency_error_rad_s=1e-7;limits.maximum_yaw_acceleration_consistency_error_rad_s2=1e-7;
  const auto same=[&](const auto& a,const auto& b) {
    return (vec(a.translation.position)-vec(b.translation.position)).norm()<1e-7 &&
      (vec(a.translation.velocity)-vec(b.translation.velocity)).norm()<1e-7 &&
      (vec(a.translation.acceleration)-vec(b.translation.acceleration)).norm()<1e-7 &&
      std::abs(a.yaw.unwrapped_yaw_rad-b.yaw.unwrapped_yaw_rad)<1e-7 &&
      std::abs(a.yaw.yaw_rate_rad_s-b.yaw.yaw_rate_rad_s)<1e-7 &&
      std::abs(a.yaw.yaw_acceleration_rad_s2-b.yaw.yaw_acceleration_rad_s2)<1e-7;
  };
  const auto certify=[&]() -> std::optional<racing_planning::GlobalSplineContinuousWitness> {
    auto built=racing_planning::build_uncertified_global_spline_minimum_jerk_candidate(request);
    if(!built.candidate) return std::nullopt;
    auto path=refine_planner_spline(built.candidate->trajectory(),8);if(!path)return std::nullopt;
    bool inside=true;V bound_low=head,bound_high=head;
    for(const auto& cp:path->translation_control_points_m()) {
      const V point=vec(cp);bound_low=bound_low.cwiseMin(point);bound_high=bound_high.cwiseMax(point);
      if((point-head).dot(forward)<-.05-1e-10 || (point-center).dot(normal)<standoff-1e-10 ||
        (point.array()<low.array()).any() || (point.array()>high.array()).any()) inside=false;
    }
    if(!inside || !same(path->realized_start_knot(),request.start) ||
      !same(path->realized_terminal_knot(),request.terminal)) return std::nullopt;
    std::vector<racing_planning::ConvexHalfSpace> box;
    for(int axis=0;axis<3;++axis) {
      const V unit=V::Unit(axis);
      box.push_back({array(unit),bound_high[axis]+1e-6});box.push_back({array(-unit),-bound_low[axis]+1e-6});
    }
    auto checked=racing_planning::check_global_spline_continuous_witness(
      *path,path->realized_start_knot(),path->realized_terminal_knot(),{box},limits);
    return std::move(checked.witness);
  };
  // Search a finite ascending timing grid, retaining the first feasible
  // duration. Every candidate preserves the measured initial PVA and ends at
  // rest; no new detection is needed to execute the resulting stopping path.
  const double base=std::max(.4,(end-head).norm()/vmax);
  for(int i=0;i<=80;++i) {
    const double duration=base*(1.+.05*i);
    if(duration>policy.maximum_duration_s) break;
    request.piece_durations_s={duration};
    auto witness=certify();
    if(witness) return {std::move(witness),"first_gate_approach_ready"};
  }
  // A single quintic couples the vertical braking time to the full horizontal
  // approach time. Give the measured climb an earlier interior position while
  // retaining the exact same route, plane, PVA and continuous dynamic checks.
  if(std::abs(start.velocity[2])>.10) {
    // Even instantaneous use of the entire acceleration budget cannot stop
    // this component within less than v^2/(2*a). Reject impossible boxes
    // before enumerating timing candidates; jerk limits only add distance.
    for(int axis=0;axis<3;++axis) {
      const double velocity=start.velocity[axis];
      const double available=velocity<0.?head[axis]-low[axis]:high[axis]-head[axis];
      if(velocity*velocity>2.*amax*available+1e-10)
        return reject("first_gate_approach_not_proven");
    }
    const V horizontal_forward(std::cos(yaw),std::sin(yaw),0.);
    for(int i=0;i<=60;++i) {
      const double duration=base*(1.+.10*i);
      if(duration>policy.maximum_duration_s) break;
      for(double recovery:{.6,.8,1.,1.2}) {
        if(recovery>=duration-.4) continue;
        for(double fraction:{.6,.7}) for(double advance:{.05,.15,.3}) {
          const V middle=head+fraction*recovery*vec(start.velocity)+advance*horizontal_forward;
          request.interior_positions_m={array(middle)};
          request.interior_yaw_states={request.start.yaw};
          request.piece_durations_s={recovery,duration-recovery};
          auto witness=certify();
          if(witness) return {std::move(witness),"first_gate_approach_ready"};
        }
      }
    }
  }
  return reject("first_gate_approach_not_proven");
}
}
