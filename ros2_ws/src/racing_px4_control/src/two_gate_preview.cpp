#include "racing_px4_control/two_gate_preview.hpp"
#include "racing_px4_control/planner_spline_refinement.hpp"
#include <racing_planning/global_spline_minimum_jerk_candidate.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>

namespace racing_px4_control {
namespace {
using V=Eigen::Vector3d;
V vec(const std::array<double,3>& a) {return V(a.data());}
std::array<double,3> array(const V& a) {return {a.x(),a.y(),a.z()};}
TwoGatePreview build_preview_path(const std::vector<PlannerObservation>& g,
  const racing_planning::TrajectoryState& start,double yaw,double now,
  const PlannerCrossingPolicy& p)
{
  auto reject=[](std::string reason) {return TwoGatePreview{{},{},std::move(reason)};};
  if(!valid_planner_policy(p) || !p.allow_controller_aligned_trial || !std::isfinite(now) ||
    !std::isfinite(yaw) || !vec(start.position).allFinite() ||
    !vec(start.velocity).allFinite() || !vec(start.acceleration).allFinite())
    return reject("invalid_preview_request");
  const double vmax=p.maximum_speed_m_s-planner_feedback_speed_reserve(p);
  if(vec(start.velocity).norm()>vmax || vec(start.acceleration).norm()>p.maximum_acceleration_m_s2*2./3.)
    return reject("start_outside_dynamics");
  for(const auto& o:g) {
    if(o.epoch>=p.maximum_gate_count || !o.track_id || !o.complete_frame || !vec(o.target).allFinite() ||
      !vec(o.normal).allFinite() || std::abs(vec(o.normal).norm()-1.)>1e-6 ||
      !std::isfinite(o.source_time_s) || now<o.source_time_s || now-o.source_time_s>p.maximum_age_s)
      return reject("invalid_or_stale_gate");
  }
  if(g.size()==2 && (g[0].epoch==std::numeric_limits<std::uint32_t>::max() ||
    g[1].epoch!=g[0].epoch+1 || g[0].track_id==g[1].track_id))
    return reject("gate_order_or_identity_invalid");
  const V forward(std::cos(yaw),std::sin(yaw),0.);
  for(const auto& gate:g) if((-vec(gate.normal)).dot(forward)<std::cos(.20))
    return reject("unsupported_turn");
  const V a=vec(start.position),b=vec(g.front().target);
  const double ahead=(b-a).dot(forward);
  if(ahead<.25 || ahead>4. || (b-a).dot(-vec(g.front().normal))<.25)
    return reject("unsupported_gate_spacing");
  if(g.size()==1 && ((b-a)-ahead*forward).norm()>1.)
    return reject("unsupported_gate_offset");
  if(g.size()==2) {
    const V delta=vec(g[1].target)-b;const double spacing=delta.dot(forward);
    if(spacing<1. || spacing>4. || (delta-spacing*forward).norm()>1. ||
      delta.dot(-vec(g[0].normal))<.5 || delta.dot(-vec(g[1].normal))<.5)
      return reject("unsupported_gate_spacing");
  }
  const V end=vec(g.back().target)-p.post_distance_m*vec(g.back().normal);
  if(p.post_distance_m<.25 || p.post_distance_m>1.) return reject("invalid_stopping_distance");
  std::vector<V> points{a};
  for(const auto& gate:g) points.push_back(vec(gate.target));
  points.push_back(end);
  // These are mathematical route envelopes in controller coordinates. They
  // neither measure physical apertures nor certify unknown inter-gate space.
  V low=points[0],high=points[0];
  for(const auto& point:points) {low=low.cwiseMin(point);high=high.cwiseMax(point);}
  low-=V::Constant(.12);high+=V::Constant(.12);
  std::vector<racing_planning::ConvexHalfSpace> box;
  for(int j=0;j<3;++j) {V axis=V::Unit(j);box.push_back({array(axis),high[j]});box.push_back({array(-axis),-low[j]});}
  const std::vector<std::vector<racing_planning::ConvexHalfSpace>> corridors{box};
  racing_planning::MinimumJerkCandidateRequest request;
  request.start.translation=start;request.start.yaw.unwrapped_yaw_rad=yaw;
  request.terminal.translation.position=array(end);request.terminal.yaw.unwrapped_yaw_rad=yaw;
  for(const auto& gate:g) {
    request.interior_positions_m.push_back(gate.target);
    request.interior_yaw_states.push_back(request.start.yaw);
  }
  std::vector<double> base;
  for(std::size_t i=1;i<points.size();++i)
    base.push_back(std::max(.5,(points[i]-points[i-1]).norm()/vmax));
  racing_planning::GlobalSplineContinuousRequirements limits;
  limits.maximum_trajectory_duration_s=p.maximum_duration_s;
  limits.maximum_translational_speed_m_s=vmax;
  limits.maximum_translational_acceleration_m_s2=p.maximum_acceleration_m_s2*2./3.;
  limits.maximum_stored_acceleration_field_rate_m_s3=3.;limits.maximum_ideal_position_jerk_m_s3=3.;
  limits.maximum_yaw_rate_rad_s=.1;limits.maximum_yaw_acceleration_rad_s2=.1;
  limits.maximum_velocity_consistency_error_m_s=1e-7;limits.maximum_acceleration_consistency_error_m_s2=1e-7;
  limits.maximum_yaw_rate_consistency_error_rad_s=1e-7;limits.maximum_yaw_acceleration_consistency_error_rad_s2=1e-7;
  TwoGatePreview best;best.reason="no_checked_candidate";
  int generated=0,ordered_count=0,last_status=-1;
  // Bounded duration search: retain only independently checked candidates.
  // Fixed endpoint PVA means neither feasibility nor time is monotone in T.
  const std::vector<double> entry_ratios=vec(start.velocity).norm()>.01 ?
    std::vector<double>{.5,.75,1.,1.25} : std::vector<double>{1.};
  for(double entry_ratio:entry_ratios) for(double ratio:{.6,.8,1.,1.2})
    for(double scale=1.;scale<=3.6;scale+=.15) {
    request.piece_durations_s=base;
    for(auto& t:request.piece_durations_s)t*=scale;
    request.piece_durations_s[0]*=entry_ratio;request.piece_durations_s[1]*=ratio;
    double duration=0.;for(double t:request.piece_durations_s)duration+=t;
    if(duration>p.maximum_duration_s || (best.witness && duration>=best.witness->trajectory().duration_s())) continue;
    auto built=racing_planning::build_uncertified_global_spline_minimum_jerk_candidate(request);
    if(!built.candidate) continue;
    ++generated;
    auto refined=refine_planner_spline(built.candidate->trajectory());if(!refined) continue;
    const std::array<double,2> times{request.piece_durations_s[0],
      g.size()==2 ? request.piece_durations_s[0]+request.piece_durations_s[1] : 0.};
    bool ordered=true;
    const auto& controls=refined->translation_control_points_m();
    // Screen the derivative control polygon for reversal. This floating-point
    // check is not an interval-certified ordered-passage witness.
    for(std::size_t i=1;i<controls.size();++i) for(const auto& gate:g)
      if((vec(controls[i])-vec(controls[i-1])).dot(-vec(gate.normal))<-1e-10) ordered=false;
    for(std::size_t i=0;i<g.size();++i) {
      auto knot=refined->sample_at(times[i]);
      if(!knot || (vec(knot->translation.position)-vec(g[i].target)).norm()>1e-7 ||
        vec(knot->translation.velocity).dot(-vec(g[i].normal))<.3) ordered=false;
    }
    if(!ordered) continue;
    ++ordered_count;
    const auto& actual_start=refined->realized_start_knot();
    const auto& actual_end=refined->realized_terminal_knot();
    const auto same=[](const auto& a,const auto& b) {
      return (vec(a.translation.position)-vec(b.translation.position)).norm()<1e-7 &&
        (vec(a.translation.velocity)-vec(b.translation.velocity)).norm()<1e-7 &&
        (vec(a.translation.acceleration)-vec(b.translation.acceleration)).norm()<1e-7 &&
        std::abs(a.yaw.unwrapped_yaw_rad-b.yaw.unwrapped_yaw_rad)<1e-7 &&
        std::abs(a.yaw.yaw_rate_rad_s-b.yaw.yaw_rate_rad_s)<1e-7 &&
        std::abs(a.yaw.yaw_acceleration_rad_s2-b.yaw.yaw_acceleration_rad_s2)<1e-7;
    };
    if(!same(actual_start,request.start) || !same(actual_end,request.terminal)) continue;
    auto checked=racing_planning::check_global_spline_continuous_witness(
      *refined,actual_start,actual_end,corridors,limits);
    last_status=static_cast<int>(checked.status);
    if(checked.witness) best={std::move(checked.witness),times,"forward_preview_ready"};
  }
  if(!best.witness) best.reason+=" generated="+std::to_string(generated)+" ordered="+std::to_string(ordered_count)+" check="+std::to_string(last_status);
  return best;
}
}
TwoGatePreview build_two_gate_preview(const std::array<PlannerObservation,2>& gates,
  const racing_planning::TrajectoryState& start,double yaw,double now,
  const PlannerCrossingPolicy& policy)
{
  auto result=build_preview_path({gates.begin(),gates.end()},start,yaw,now,policy);
  if(result.witness) result.reason="two_gate_preview_ready";
  return result;
}
PlannerCrossingResult build_forward_gate_preview(const PlannerObservation& gate,
  const racing_planning::TrajectoryState& start,double yaw,double now,
  const PlannerCrossingPolicy& policy)
{
  if(policy.independent_aperture)return build_planner_crossing(gate,start,yaw,gate.epoch,now,policy,nullptr,true);
  auto result=build_preview_path({gate},start,yaw,now,policy);
  return {std::move(result.witness),std::move(result.reason)};
}
}
