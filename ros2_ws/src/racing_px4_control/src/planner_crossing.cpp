#include "racing_px4_control/trial_gate_geometry.hpp"
#include "racing_px4_control/aperture_region_crossing.hpp"
#include "racing_px4_control/planner_crossing.hpp"
#include "racing_px4_control/body_envelope_support.hpp"
#include "racing_px4_control/planner_spline_refinement.hpp"
#include <racing_planning/global_spline_minimum_jerk_candidate.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace racing_px4_control {
namespace {
using V=Eigen::Vector3d;
V vec(const std::array<double,3>& p) { return V(p.data()); }
std::array<double,3> array(const V& p) { return {p.x(),p.y(),p.z()}; }
bool positive(double x) { return std::isfinite(x) && x>0.; }
bool matches(const racing_planning::QuinticKnot& a,const racing_planning::QuinticKnot& b) {
  return (vec(a.translation.position)-vec(b.translation.position)).norm()<1e-7 &&
    (vec(a.translation.velocity)-vec(b.translation.velocity)).norm()<1e-7 &&
    (vec(a.translation.acceleration)-vec(b.translation.acceleration)).norm()<1e-7 &&
    std::abs(a.yaw.unwrapped_yaw_rad-b.yaw.unwrapped_yaw_rad)<1e-7 &&
    std::abs(a.yaw.yaw_rate_rad_s-b.yaw.yaw_rate_rad_s)<1e-7 &&
    std::abs(a.yaw.yaw_acceleration_rad_s2-b.yaw.yaw_acceleration_rad_s2)<1e-7;
}
// Convex-hull lower bound on the stored velocity field, through the first
// break beyond the gate plane. Terminal braking after that interval is allowed.
bool keeps_forward_speed(const racing_planning::GlobalQuinticBsplineTrajectory& path,
    const V& center,const V& direction,double floor) {
  double horizon=0.;
  for(std::size_t i=1;i<=path.piece_count();++i) {
    const auto at=path.sample_at(path.break_time_s(i));
    if(!at) return false;
    if((vec(at->translation.position)-center).dot(direction)>=0.) {
      horizon=path.break_time_s(i);break;
    }
  }
  if(horizon<=0.) return false;
  // Differentiating the clamped degree-five position spline removes its
  // first/last knots. Velocity basis i has support [knots[i],knots[i+5]].
  std::vector<double> knots(5,0.);
  for(std::size_t i=1;i<path.piece_count();++i) knots.push_back(path.break_time_s(i));
  knots.insert(knots.end(),5,path.duration_s());
  const auto& controls=path.translation_velocity_control_points_m_s();
  for(std::size_t i=0;i<controls.size();++i)
    if(knots[i]<horizon && knots[i+5]>0. && vec(controls[i]).dot(direction)<floor+1e-7)
      return false;
  return true;
}
}
bool valid_planner_policy(const PlannerCrossingPolicy& p)
{
  return valid_body_envelope_policy(p) && !(p.independent_aperture && p.allow_controller_aligned_trial) &&
    (!p.independent_aperture || (positive(p.aperture_slab_half_depth_m) && p.aperture_slab_half_depth_m<p.post_distance_m)) && p.maximum_gate_count>0 && p.maximum_gate_count<=64 && positive(p.maximum_age_s) && positive(p.maximum_speed_m_s) &&
    positive(p.maximum_acceleration_m_s2) && positive(p.maximum_duration_s) &&
    positive(p.post_distance_m) && positive(p.tracking_allowance_m) &&
    std::isfinite(p.tracking_full_speed_fraction) && std::isfinite(p.tracking_hold_fraction) &&
    p.tracking_full_speed_fraction>=0. && p.tracking_full_speed_fraction<p.tracking_hold_fraction &&
    p.tracking_hold_fraction<1. && (!p.cross_track_feedback ||
      ((p.allow_controller_aligned_trial || p.independent_aperture) && positive(p.cross_track_gain_s_inv)));
}
PlannerCrossingResult build_planner_crossing(
  const PlannerObservation & input, const racing_planning::TrajectoryState & start,
  double yaw, std::uint32_t epoch, double now_s, const PlannerCrossingPolicy & p,
  const ControllerCrossingEnvelope * reference, const bool continuation)
{
  auto reject=[](const char* reason) { return PlannerCrossingResult{std::nullopt,reason}; };
  if(p.independent_aperture)return build_aperture_region_crossing(input,start,yaw,epoch,now_s,p,continuation);
  auto o=input;
  const bool trial=p.allow_controller_aligned_trial;
  if (continuation && !trial) return reject("continuation_requires_trial");
  if (trial && !reference) return reject("controller_reference_missing");
  if (!trial && !p.geometry_verified) return reject("geometry_not_verified");
  if (epoch>=p.maximum_gate_count || o.epoch!=epoch || !o.track_id) return reject("wrong_target_epoch");
  if (!valid_planner_policy(p))
    return reject("invalid_limits");
  const double nominal_speed_limit=p.maximum_speed_m_s-planner_feedback_speed_reserve(p);
  const double age=now_s-o.source_time_s;
  if (!std::isfinite(age) || age<0. || age>p.maximum_age_s) return reject("stale_observation");
  if (!trial && (!o.complete_frame || !o.error_region_checked || !o.error_region_nonempty))
    return reject("passage_margin_unproven");
  if (!trial) for (double x : {o.center_error_m,o.normal_error_rad,o.in_plane_error_rad})
    if (!std::isfinite(x) || x<0. || x>.3) return reject("unknown_pose_error");
  if(trial && reference && epoch==0 && o.measured_center) {
    const auto target=controller_trial_gate_target(o,*reference);
    if(!target)return reject("controller_trial_target_outside_observed_region");
    o.target=*target;
  }
  const V target=vec(o.target), normal=vec(o.normal), head=vec(start.position);
  if (!target.allFinite() || !normal.allFinite() || !head.allFinite() ||
      !vec(start.velocity).allFinite() || !vec(start.acceleration).allFinite() ||
      !std::isfinite(yaw) || std::abs(normal.norm()-1.)>1e-6 ||
      (!trial && (o.polygon.size()<3 || o.polygon.size()>32))) return reject("invalid_geometry");
  const double ahead=(head-target).dot(normal);
  if (ahead<.25 || ahead>2.2 ||
      vec(start.velocity).norm()>(continuation ? nominal_speed_limit : .2))
    return reject("start_not_settled_before_gate");
  const bool reverse_recovery=continuation && vec(start.velocity).dot(-normal)<0.;
  // Small takeoff drift can be recovered by a checked trajectory. Larger
  // retreat still fails admission; this does not change the original tube.
  if (continuation && (vec(start.velocity).dot(-normal)<-.05-1e-9 ||
      vec(start.acceleration).norm()>p.maximum_acceleration_m_s2*(2./3.)))
    return reject("continuation_start_outside_limits");
  const V terminal=trial ? vec(reference->terminal) : target-p.post_distance_m*normal;
  std::vector<racing_planning::ConvexHalfSpace> corridor;
  if (trial) {
    const V center=vec(reference->center),direction=vec(reference->direction);
    if (!center.allFinite() || !direction.allFinite() || !terminal.allFinite() ||
        std::abs(direction.norm()-1.)>1e-6 || (center-target).norm()>.10 ||
        direction.dot(-normal)<std::cos(.20))
      return reject("controller_reference_disagreement");
    const V departure=terminal-center;
    if (departure.dot(direction)<.25 || departure.norm()>1.0 ||
        (departure-departure.dot(direction)*direction).norm()>.05)
      return reject("controller_departure_invalid");
    // A bound on deviation from the already admitted controller crossing.
    // This mathematical tube is deliberately NOT called physical free space.
    const V u=direction.unitOrthogonal(),v=direction.cross(u);
    for (const V axis : {u,v}) {
      const double low=std::min({axis.dot(head),axis.dot(center),axis.dot(terminal)})-.04;
      const double high=std::max({axis.dot(head),axis.dot(center),axis.dot(terminal)})+.04;
      if (axis.dot(target)<low || axis.dot(target)>high)
        return reject("trial_target_outside_controller_tube");
      corridor.push_back({array(axis),high});
      corridor.push_back({array(-axis),-low});
    }
  } else {
  // An aperture tube is conditional on the measured static gate and free
  // approach/departure space. It is not an obstacle-map certificate.
  double radius=0.;
  for (const auto& a:o.polygon) {
    const V v=vec(a);
    if (!v.allFinite() || std::abs((v-target).dot(normal))>1e-6)
      return reject("nonplanar_polygon");
    radius=std::max(radius,(v-target).norm());
  }
  const double margin=o.center_error_m+p.tracking_allowance_m+
    (radius+std::max(ahead,p.post_distance_m))*(o.normal_error_rad+o.in_plane_error_rad);
  for (std::size_t i=0;i<o.polygon.size();++i) {
    const V a=vec(o.polygon[i]), b=vec(o.polygon[(i+1)%o.polygon.size()]);
    V out=(b-a).cross(normal);
    if (out.norm()<1e-8) return reject("degenerate_polygon");
    out.normalize();
    for (const auto& v:o.polygon)
      if (out.dot(vec(v)-a)>1e-7) return reject("nonconvex_polygon");
    const double limit=out.dot(a)-margin;
    if (out.dot(target)>=limit || out.dot(head)>=limit)
      return reject("eroded_corridor_empty_or_start_outside");
    corridor.push_back({array(out),limit});
  }
  }
  corridor.push_back({array(normal),normal.dot(head)+.05});
  corridor.push_back({array(-normal),(-normal).dot(terminal)+.05});
  racing_planning::MinimumJerkCandidateRequest request;
  request.start.translation=start;
  request.start.yaw.unwrapped_yaw_rad=yaw;
  request.terminal.translation.position=array(terminal);
  request.terminal.yaw.unwrapped_yaw_rad=yaw;
  request.interior_positions_m={o.target};
  request.interior_yaw_states={request.start.yaw};
  const double entry=(target-head).norm()/nominal_speed_limit;
  const double exit=(terminal-target).norm()/nominal_speed_limit;
  std::vector<double> durations{std::max(.5,entry),std::max(.5,exit)};
  if (trial) {
    // A stop-to-stop quintic has nonuniform speed. Allocate the gate time
    // using its progress law, rather than assuming constant-speed segments.
    const double fraction=entry/(entry+exit);
    double low=0.,high=1.;
    for(int i=0;i<40;++i) {
      const double u=(low+high)*.5;
      const double progress=u*u*u*(10.+u*(-15.+6.*u));
      if(progress<fraction) low=u;else high=u;
    }
    const double u=(low+high)*.5,total=std::max(1.,entry+exit);
    durations={total*u,total*(1.-u)};
  }
  racing_planning::GlobalSplineContinuousRequirements limits;
  limits.maximum_trajectory_duration_s=p.maximum_duration_s;
  limits.maximum_translational_speed_m_s=nominal_speed_limit;
  // Leave acceleration capacity for smooth changes of the execution clock.
  limits.maximum_translational_acceleration_m_s2=p.maximum_acceleration_m_s2*(2./3.);
  limits.maximum_stored_acceleration_field_rate_m_s3=3.;
  limits.maximum_ideal_position_jerk_m_s3=3.;
  limits.maximum_yaw_rate_rad_s=.1;
  limits.maximum_yaw_acceleration_rad_s2=.1;
  limits.maximum_velocity_consistency_error_m_s=1e-7;
  limits.maximum_acceleration_consistency_error_m_s2=1e-7;
  limits.maximum_yaw_rate_consistency_error_rad_s=1e-7;
  limits.maximum_yaw_acceleration_consistency_error_rad_s2=1e-7;
  int last_status=-1;
  const auto candidate_at=[&](double scale) ->
    std::optional<racing_planning::GlobalSplineContinuousWitness> {
    request.piece_durations_s=durations;
    double duration=0.;for(auto& d:request.piece_durations_s) { d*=scale;duration+=d; }
    if (duration>p.maximum_duration_s) return std::nullopt;
    auto built=racing_planning::build_uncertified_global_spline_minimum_jerk_candidate(request);
    if (!built.candidate) return std::nullopt;
    auto refined=trial ? refine_planner_spline(built.candidate->trajectory()) :
      std::optional<racing_planning::GlobalQuinticBsplineTrajectory>(built.candidate->trajectory());
    if(!refined) return std::nullopt;
    const auto& trajectory=*refined;
    if(reverse_recovery) {
      // Permit only small initial drift, confined to the existing 5 cm rear
      // tube. Prove that every velocity control whose support extends beyond
      // one second is forward: recovery cannot turn into sustained retreat.
      std::vector<double> velocity_knots(5,0.);
      for(std::size_t i=1;i<trajectory.piece_count();++i)
        velocity_knots.push_back(trajectory.break_time_s(i));
      velocity_knots.insert(velocity_knots.end(),5,trajectory.duration_s());
      const auto& velocities=trajectory.translation_velocity_control_points_m_s();
      for(std::size_t i=0;i<velocities.size();++i)
        if(velocity_knots[i+5]>1. && vec(velocities[i]).dot(-normal)<-1e-8)
          return std::nullopt;
    }
    const auto actual_start=trajectory.realized_start_knot();
    const auto actual_end=trajectory.realized_terminal_knot();
    if (!matches(actual_start,request.start) || !matches(actual_end,request.terminal)) return std::nullopt;
    auto proof_corridor=corridor;
    if (trial) {
      // The existing certifier uses axis boxes; those boxes overestimate an
      // oblique tube. Check its convex control hull directly with a 1 um
      // inward numerical margin, then certify dynamics and an enclosing box.
      V low=vec(trajectory.translation_control_points_m().front()),high=low;
      bool inside=true;
      for(const auto& point:trajectory.translation_control_points_m()) {
        const V v=vec(point);low=low.cwiseMin(v);high=high.cwiseMax(v);
        for(const auto& plane:corridor)
          if (vec(plane.normal).dot(v)>plane.maximum_projection_m-1e-6) inside=false;
      }
      if(!inside) { last_status=8;return std::nullopt; }
      proof_corridor.clear();
      for(int i=0;i<3;++i) {
        V axis=V::Unit(i);
        proof_corridor.push_back({array(axis),high[i]+1e-6});
        proof_corridor.push_back({array(-axis),-low[i]+1e-6});
      }
    }
    auto checked=racing_planning::check_global_spline_continuous_witness(
      trajectory,actual_start,actual_end,{proof_corridor},limits);
    last_status=static_cast<int>(checked.status);
    return std::move(checked.witness);
  };
  const double gate_fraction=durations[0]/(durations[0]+durations[1]);
  const auto recover_flow=[&](double maximum_duration) ->
    std::optional<racing_planning::GlobalSplineContinuousWitness> {
    if(!continuation) return std::nullopt;
    const V direction=vec(reference->direction),center=vec(reference->center);
    const double initial_forward=vec(start.velocity).dot(direction);
    const V transverse_velocity=vec(start.velocity)-initial_forward*direction;
    const bool forward_braking=vec(start.acceleration).dot(direction)<-.10;
    // A height/lateral approach can need settling even at nearly constant
    // forward speed. Do not gate its recovery family on forward braking.
    if(initial_forward<=.10 || (!forward_braking && transverse_velocity.norm()<.10))
      return std::nullopt;
    const double floor=std::min(.20,.80*initial_forward);
    const double recovery_time=vec(start.acceleration).norm()/3.;
    // Bounded search with the same PVA, tube and continuous dynamics checks.
    // Also useful when the two-piece family has no valid candidate: failure
    // of one timing family does not prove that this corridor is infeasible.
    for(int family=0;family<2;++family) {
      if(family==0 && !forward_braking) continue;
      if(family==1 && transverse_velocity.norm()<.10) continue;
      const std::array<double,5> stretches=family==0 ?
        std::array<double,5>{1.85,1.90,1.95,2.0,2.05} :
        std::array<double,5>{1.65,1.75,1.85,1.95,2.05};
      for(double stretch:stretches) {
        const double total=(entry+exit)*stretch;
        if(total>maximum_duration) continue;
        for(double factor:{2.5,2.0,1.5}) {
          // The second family gives lateral/height motion time to settle
          // before the gate. Its knot proposes partial transverse braking;
          // it never changes the actual initial velocity or acceleration.
          const double recovery=family==0 ?
            std::clamp(recovery_time*factor,.15,.60) :
            std::clamp(transverse_velocity.norm()/limits.maximum_translational_acceleration_m_s2*factor,.30,1.);
          if(total-recovery<1.) continue;
          const V movement=recovery*vec(start.velocity)+.25*recovery*recovery*vec(start.acceleration);
          const V transverse=movement-movement.dot(direction)*direction;
          const V point=head+movement-(family==1 ? .25 : 0.)*transverse;
          if((target-point).dot(direction)<.25 || (point-head).dot(direction)<=0.) continue;
          request.interior_positions_m={array(point),o.target};
          request.interior_yaw_states={request.start.yaw,request.start.yaw};
          const std::array<double,5> offsets=family==0 ?
            std::array<double,5>{0.,.01,.02,.03,.04} :
            std::array<double,5>{-.12,-.08,-.04,0.,.04};
          for(double offset:offsets) {
            const double fraction=std::clamp(gate_fraction+offset,.20,.80);
            durations={recovery,(total-recovery)*fraction,(total-recovery)*(1.-fraction)};
            auto flowing=candidate_at(1.);
            if(flowing && keeps_forward_speed(flowing->trajectory(),center,direction,floor))
              return flowing;
          }
        }
      }
    }
    return std::nullopt;
  };
  double previous_scale=0.;
  for (double scale=1.;scale<=5.;scale*=1.2) {
    auto best=candidate_at(scale);
    if (best) {
      // Refine only the bracket we actually checked. Every accepted shorter
      // candidate must pass the same geometry, PVA and continuous limits.
      // Nonzero initial derivatives mean this is not a global time optimum.
      double low=previous_scale,high=scale;
      if(low>0.) for(int i=0;i<8;++i) {
        const double middle=.5*(low+high);
        auto shorter=candidate_at(middle);
        if(shorter) {high=middle;best=std::move(shorter);} else low=middle;
      }
      if(continuation) {
        const V direction=vec(reference->direction),center=vec(reference->center);
        const double floor=std::min(.20,.80*vec(start.velocity).dot(direction));
        if(!keeps_forward_speed(best->trajectory(),center,direction,floor)) {
          auto flowing=recover_flow(best->trajectory().duration_s());
          if(flowing) return {std::move(flowing),"controller_aligned_trial_flowing_continuation"};
        }
      }
      return {std::move(best),trial ? "controller_aligned_trial_ready" : "ready"};
    }
    previous_scale=scale;
  }
  // A climbing or slightly reversing start needs different early braking
  // from a stationary start. The stop-to-stop gate-time ratio can overshoot
  // the same narrow route tube. Search timings, not looser limits.
  if(continuation && std::abs(vec(start.velocity).dot(vec(reference->direction)))<=.10 &&
    (vec(start.velocity).norm()>.10 || reverse_recovery)) {
    std::optional<racing_planning::GlobalSplineContinuousWitness> best;
    const double base=entry+exit;
    for(double fraction:{.35,.40,.45,.50,.55,.60,.65,.70,.75}) {
      durations={base*fraction,base*(1.-fraction)};
      for(double scale=1.;scale<=3.6;scale+=.15) {
        if(best && base*scale>=best->trajectory().duration_s()) continue;
        auto candidate=candidate_at(scale);
        if(!candidate) continue;
        bool forward=true;
        for(const auto& velocity:candidate->trajectory().translation_velocity_control_points_m_s())
          if(!reverse_recovery &&
            vec(velocity).dot(vec(reference->direction))< -1e-8) forward=false;
        if(forward) best=std::move(candidate);
      }
    }
    if(!best) {
      // Give the initial drift/climb an interior braking point before the gate.
      // Its PVA is still solved globally and checked against the original tube.
      const V direction=vec(reference->direction);
      for(double recovery:{.4,.6,.8,1.}) for(double advance:{.05,.10,.15,.20}) {
        const V point=head+.65*recovery*vec(start.velocity)+advance*direction;
        if((target-point).dot(direction)<.25) continue;
        request.interior_positions_m={array(point),o.target};
        request.interior_yaw_states={request.start.yaw,request.start.yaw};
        for(double fraction:{.45,.55,.65}) for(double stretch:{1.5,1.8,2.1,2.4,2.7}) {
          const double total=base*stretch;
          if(total<=recovery+1. || (best && total>=best->trajectory().duration_s()))continue;
          durations={recovery,(total-recovery)*fraction,(total-recovery)*(1.-fraction)};
          auto candidate=candidate_at(1.);
          if(!candidate)continue;
          bool forward=true;
          for(const auto& velocity:candidate->trajectory().translation_velocity_control_points_m_s())
            if(!reverse_recovery && vec(velocity).dot(direction)< -1e-8)forward=false;
          if(forward)best=std::move(candidate);
        }
      }
    }
    if(best) return {std::move(best),reverse_recovery ?
      "controller_aligned_trial_reverse_drift_recovery" :
      "controller_aligned_trial_climbing_timing_recovery"};
  }
  const int original_status=last_status;
  auto flowing=recover_flow(p.maximum_duration_s);
  if(flowing) return {std::move(flowing),"controller_aligned_trial_flowing_continuation"};
  return {std::nullopt,"continuous_limits_not_proven:"+std::to_string(original_status)};
}
}
