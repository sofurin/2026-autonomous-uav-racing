#include "racing_px4_control/stopping_tail_preview.hpp"
#include "racing_px4_control/planner_spline_refinement.hpp"
#include <racing_planning/global_spline_minimum_jerk_candidate.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace racing_px4_control {
PlannerCrossingResult build_candidate_gate_approach(
    const PlannerObservation& current,const PlannerObservation& cue,
    const racing_planning::TrajectoryState& start,double yaw,double now,
    const PlannerCrossingPolicy& policy) {
  using V=Eigen::Vector3d;
  const auto vec=[](const auto& a){return V(a.data());};
  const auto array=[](const V& a){return std::array<double,3>{a.x(),a.y(),a.z()};};
  const auto reject=[](const char* reason){return PlannerCrossingResult{{},reason};};
  if(!valid_planner_policy(policy) || !policy.allow_controller_aligned_trial ||
    !std::isfinite(now) || !std::isfinite(yaw) || current.epoch!=0 || cue.epoch!=1 ||
    !current.track_id || !cue.track_id || current.track_id==cue.track_id || !cue.complete_frame ||
    !std::isfinite(cue.source_time_s) || now<cue.source_time_s ||
    now-cue.source_time_s>policy.maximum_age_s)
    return reject("invalid_candidate_approach_request");
  const V head=vec(start.position),center=vec(cue.target),normal=vec(cue.normal);
  const V cleared=vec(current.target),forward=-vec(current.normal);
  const double vmax=policy.maximum_speed_m_s-planner_feedback_speed_reserve(policy);
  const double amax=policy.maximum_acceleration_m_s2*2./3.;
  if(!head.allFinite() || !center.allFinite() || !normal.allFinite() ||
    !cleared.allFinite() || !forward.allFinite() || !vec(start.velocity).allFinite() ||
    !vec(start.acceleration).allFinite() || std::abs(normal.norm()-1.)>1e-6 ||
    std::abs(forward.norm()-1.)>1e-6 || vec(start.velocity).norm()>vmax ||
    vec(start.acceleration).norm()>amax || vec(start.velocity).dot(forward)<.10 ||
    (-normal).dot(forward)<std::cos(.35) ||
    (-normal).dot(V(std::cos(yaw),std::sin(yaw),0.))<std::cos(.20))
    return reject("candidate_approach_geometry_or_dynamics");
  const V separation=center-cleared;
  const double spacing=separation.dot(forward);
  if(spacing<1. || spacing>4. || (separation-spacing*forward).norm()>1. ||
    (head-cleared).dot(forward)<.25 || (head-center).dot(normal)<1.0)
    return reject("candidate_approach_spacing");
  // Stop before the candidate, not through it. Cap this unconfirmed move at
  // 1.2 m, even when the observed gate lies farther away. Neither these route
  // bounds nor the trial's arena checks certify unknown physical free space.
  V end=center+.90*normal;
  const V movement=end-head;
  if(movement.norm()>1.2) end=head+movement*(1.2/movement.norm());
  if((end-head).dot(forward)<.10) return reject("candidate_approach_too_short");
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
  const double base=std::max(.5,(end-head).norm()/vmax);
  for(int i=0;i<=30;++i) {
    const double duration=base*(1.+.10*i);
    if(duration>policy.maximum_duration_s) break;
    request.piece_durations_s={duration};
    auto built=racing_planning::build_uncertified_global_spline_minimum_jerk_candidate(request);
    if(!built.candidate) continue;
    auto path=refine_planner_spline(built.candidate->trajectory());if(!path)continue;
    bool inside=true;V bound_low=head,bound_high=head;
    for(const auto& cp:path->translation_control_points_m()) {
      const V point=vec(cp);bound_low=bound_low.cwiseMin(point);bound_high=bound_high.cwiseMax(point);
      if((point-cleared).dot(forward)<.25-1e-10 || (point-center).dot(normal)<.90-1e-10 ||
        (point.array()<low.array()).any() || (point.array()>high.array()).any()) inside=false;
    }
    for(const auto& velocity:path->translation_velocity_control_points_m_s())
      if(vec(velocity).dot(forward)<-1e-10) inside=false;
    if(!inside || !same(path->realized_start_knot(),request.start) ||
      !same(path->realized_terminal_knot(),request.terminal)) continue;
    std::vector<racing_planning::ConvexHalfSpace> box;
    for(int axis=0;axis<3;++axis) {
      const V unit=V::Unit(axis);
      box.push_back({array(unit),bound_high[axis]+1e-6});box.push_back({array(-unit),-bound_low[axis]+1e-6});
    }
    auto checked=racing_planning::check_global_spline_continuous_witness(
      *path,path->realized_start_knot(),path->realized_terminal_knot(),{box},limits);
    if(checked.witness) return {std::move(checked.witness),"candidate_gate_approach_ready"};
  }
  return reject("candidate_approach_not_proven");
}
}
