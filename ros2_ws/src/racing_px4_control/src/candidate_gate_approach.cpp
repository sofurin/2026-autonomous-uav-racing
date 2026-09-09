#include "racing_px4_control/stopping_tail_preview.hpp"
#include "racing_px4_control/planner_spline_refinement.hpp"
#include <racing_planning/global_spline_minimum_jerk_candidate.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>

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
    !std::isfinite(now) || !std::isfinite(yaw) || current.epoch==std::numeric_limits<std::uint32_t>::max() || cue.epoch!=current.epoch+1 || cue.epoch>=policy.maximum_gate_count ||
    !current.track_id || !cue.track_id || current.track_id==cue.track_id ||
    (!cue.complete_frame && !valid_partial_approach_observation(cue,now)) ||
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
  // A pitched gate normal must not offset the acquisition height: it can
  // leave the camera below the gate, as seen in the 22:32 flight analysis.
  // Intersect the standoff plane with the gate-center height instead.
  const V horizontal_normal(normal.x(),normal.y(),0.);
  V end=center+.90*horizontal_normal/horizontal_normal.squaredNorm();
  // Spend the bounded displacement on height first. Scaling all three axes
  // together otherwise leaves the same height error for stopped visual search.
  const double dz=end.z()-head.z();
  if(std::abs(dz)>=1.2) return reject("candidate_approach_height_outside_budget");
  V horizontal=end-head;horizontal.z()=0.;
  const double horizontal_budget=std::sqrt(1.2*1.2-dz*dz);
  if(horizontal.norm()>horizontal_budget) {
    horizontal*=horizontal_budget/horizontal.norm();
    end=head+horizontal+V(0.,0.,dz);
  }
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
  const auto certify=[&]() -> std::optional<racing_planning::GlobalSplineContinuousWitness> {
    auto built=racing_planning::build_uncertified_global_spline_minimum_jerk_candidate(request);
    if(!built.candidate) return std::nullopt;
    auto path=refine_planner_spline(built.candidate->trajectory(),8);if(!path)return std::nullopt;
    bool inside=true;V bound_low=head,bound_high=head;
    for(const auto& cp:path->translation_control_points_m()) {
      const V point=vec(cp);bound_low=bound_low.cwiseMin(point);bound_high=bound_high.cwiseMax(point);
      if((point-cleared).dot(forward)<.25-1e-10 || (point-center).dot(normal)<.90-1e-10 ||
        (point.array()<low.array()).any() || (point.array()>high.array()).any()) inside=false;
    }
    for(const auto& velocity:path->translation_velocity_control_points_m_s())
      if(vec(velocity).dot(forward)<-1e-10) inside=false;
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
  const double base=std::max(.5,(end-head).norm()/vmax);
  std::optional<racing_planning::GlobalSplineContinuousWitness> baseline;
  for(int i=0;i<=30;++i) {
    const double duration=base*(1.+.10*i);
    if(duration>policy.maximum_duration_s) break;
    request.piece_durations_s={duration};
    baseline=certify();if(baseline)break;
  }
  const auto has_acquisition_motion=[&](const auto& path) {
    for(double t=0.;t<path.duration_s();t+=.005) {
      const auto sample=path.sample_at(t);
      if(std::abs(sample->translation.position[2]-center.z())<=.10)
        return vec(sample->translation.velocity).dot(forward)>=.20;
    }
    return false;
  };
  // Do not replace an already flowing baseline with a longer timing variant.
  if(baseline && has_acquisition_motion(baseline->trajectory()))
    return {std::move(baseline),"candidate_gate_approach_ready"};
  // Prefer reaching acquisition height with motion left for fresh evidence.
  // The .10 m band and .20 m/s target rank candidates only; the mission still
  // requires fresh perception and a separately certified crossing at adoption.
  // This is a bounded timing search, not a certificate of camera visibility.
  if(baseline && std::abs(dz)>.15) {
    const double original_duration=baseline->trajectory().duration_s();
    for(double stretch:{1.,1.15,1.30}) {
      const double duration=original_duration*stretch;
      if(duration>policy.maximum_duration_s) break;
      for(double tf:{.60,.65,.70}) for(double hf:{.6,.7,.8}) for(double zf:{.75,.85}) {
        V middle=head+hf*(end-head);middle.z()=head.z()+zf*dz;
        request.interior_positions_m={array(middle)};request.interior_yaw_states={request.start.yaw};
        request.piece_durations_s={duration*tf,duration*(1.-tf)};
        auto candidate=certify();if(!candidate)continue;
        if(has_acquisition_motion(candidate->trajectory()))
          return {std::move(candidate),"candidate_gate_approach_ready"};
      }
    }
  }
  if(baseline) return {std::move(baseline),"candidate_gate_approach_ready"};

  return reject("candidate_approach_not_proven");
}
}
