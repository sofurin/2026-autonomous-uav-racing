#include "racing_px4_control/aperture_region_crossing.hpp"
#include "racing_px4_control/trial_gate_geometry.hpp"
#include "racing_px4_control/planner_spline_refinement.hpp"
#include <racing_planning/global_spline_minimum_jerk_candidate.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
namespace racing_px4_control {
namespace {
using V=Eigen::Vector3d;
V vec(const std::array<double,3>& p){return V(p.data());}
std::array<double,3> array(const V& p){return {p.x(),p.y(),p.z()};}
struct Region {V center,normal;std::vector<V> vertices;std::vector<racing_planning::ConvexHalfSpace> edges;};
std::optional<Region> region(const PlannerObservation& o,const PlannerCrossingPolicy& p) {
  if(!p.independent_aperture || !p.geometry_verified || !valid_planner_policy(p) ||
     !o.complete_frame || !o.error_region_checked || !o.error_region_nonempty ||
     !o.measured_center || o.polygon.empty() || !inside_nominal_gate_region(o,o.polygon.front()))return {};
  for(double x:{o.center_error_m,o.normal_error_rad,o.in_plane_error_rad})
    if(!std::isfinite(x) || x<0. || x>.3)return {};
  const auto& budget=o.nominal_budget;
  if(budget.version!=1 || !std::isfinite(budget.body_width_m) || budget.body_width_m<=0. ||
     !std::isfinite(budget.body_height_m) || budget.body_height_m<=0. ||
     !std::isfinite(budget.tracking_error_m) || budget.tracking_error_m<0. ||
     !std::isfinite(budget.safety_margin_m) || budget.safety_margin_m<0.)return {};
  Region r;r.center=vec(*o.measured_center);r.normal=vec(o.normal);
  double radius=0.,signed_area=0.;
  for(std::size_t i=0;i<o.polygon.size();++i) {
    const V a=vec(o.polygon[i]),b=vec(o.polygon[(i+1)%o.polygon.size()]);
    r.vertices.push_back(a);radius=std::max(radius,(a-r.center).norm());
    signed_area+=(a-r.center).cross(b-r.center).dot(r.normal);
  }
  // Tracking is a total execution requirement. Credit only the explicit
  // embedded amount, without ever expanding the nominal polygon. Center and
  // angle bounds remain fully reserved; their ownership is not in this ledger.
  const double tracking_topup=std::max(0.,p.tracking_allowance_m-budget.tracking_error_m);
  const double margin=o.center_error_m+tracking_topup+
    (radius+p.aperture_slab_half_depth_m)*(o.normal_error_rad+o.in_plane_error_rad)+1e-5;
  for(std::size_t i=0;i<o.polygon.size();++i) {
    const V a=vec(o.polygon[i]),b=vec(o.polygon[(i+1)%o.polygon.size()]);
    const V out=(signed_area>0.?1.:-1.)*(b-a).cross(r.normal).normalized();
    const double limit=out.dot(a)-margin;r.edges.push_back({array(out),limit});
    std::vector<V> clipped;
    for(std::size_t j=0;j<r.vertices.size();++j) {
      const V x=r.vertices[j],y=r.vertices[(j+1)%r.vertices.size()];
      const double dx=out.dot(x)-limit,dy=out.dot(y)-limit;
      if(dx<=0.)clipped.push_back(x);
      if((dx<0. && dy>0.) || (dx>0. && dy<0.))clipped.push_back(x+(y-x)*(dx/(dx-dy)));
    }
    r.vertices=std::move(clipped);if(r.vertices.size()<3)return {};
  }
  return r;
}
V closest(const Region& r,V point) {
  point-=r.normal*(point-r.center).dot(r.normal);
  bool inside=true;for(const auto& e:r.edges)if(vec(e.normal).dot(point)>e.maximum_projection_m)inside=false;
  if(inside)return point;
  V best=r.vertices.front();double distance=(best-point).squaredNorm();
  for(std::size_t i=0;i<r.vertices.size();++i) {
    const V a=r.vertices[i],edge=r.vertices[(i+1)%r.vertices.size()]-a;
    if(edge.squaredNorm()<1e-16)continue;
    const V q=a+std::clamp((point-a).dot(edge)/edge.squaredNorm(),0.,1.)*edge;
    if((q-point).squaredNorm()<distance){best=q;distance=(q-point).squaredNorm();}
  }
  return best;
}
bool slab_admitted(const Region& r,const PlannerCrossingPolicy& p,
    const racing_planning::GlobalQuinticBsplineTrajectory& path) {
  auto points=path.translation_control_points_m();
  if(points.size()!=path.piece_count()+5)return false;
  // Extract per-span Bezier controls by exact knot insertion. Merely using the
  // six active B-spline controls overestimates the hull across several spans.
  std::vector<double> knots(6,0.);
  for(std::size_t i=1;i<path.piece_count();++i)knots.push_back(path.break_time_s(i));
  knots.insert(knots.end(),6,path.duration_s());
  for(std::size_t i=1;i<path.piece_count();++i)
    for(int repeat=0;repeat<4;++repeat)planner_refinement_detail::insert(path.break_time_s(i),knots,points);
  bool slab_seen=false;
  // On each nonzero knot span the degree-five spline is a convex combination
  // of these six controls. If its hull can touch the gate slab, its complete
  // projected hull must fit the eroded aperture. This bounds between samples.
  for(std::size_t span=0;span<path.piece_count();++span) {
    double low=1e30,high=-1e30;
    for(std::size_t k=5*span;k<5*span+6;++k) {
      const double d=(vec(points[k])-r.center).dot(r.normal);
      low=std::min(low,d);high=std::max(high,d);
    }
    if(low>p.aperture_slab_half_depth_m || high< -p.aperture_slab_half_depth_m)continue;
    slab_seen=true;
    for(std::size_t k=5*span;k<5*span+6;++k)for(const auto& e:r.edges)
      if(vec(e.normal).dot(vec(points[k]))>e.maximum_projection_m+1e-8)return false;
    const double duration=path.break_time_s(span+1)-path.break_time_s(span);
    for(std::size_t k=5*span;k<5*span+5;++k)
      if((5./duration)*(vec(points[k+1])-vec(points[k])).dot(-r.normal)<-1e-8)return false;
  }
  return slab_seen && (vec(path.realized_start_knot().translation.position)-r.center).dot(r.normal)>p.aperture_slab_half_depth_m &&
    (vec(path.realized_terminal_knot().translation.position)-r.center).dot(r.normal)<-p.aperture_slab_half_depth_m;
}
}
bool aperture_region_admitted(const PlannerObservation& o,const PlannerCrossingPolicy& p) {
  return region(o,p).has_value();
}
bool aperture_path_admitted(const PlannerObservation& o,const PlannerCrossingPolicy& p,
    const racing_planning::GlobalQuinticBsplineTrajectory& path) {
  const auto r=region(o,p);return r && slab_admitted(*r,p,path);
}
PlannerCrossingResult build_aperture_region_crossing(const PlannerObservation& o,
    const racing_planning::TrajectoryState& start,double yaw,std::uint32_t epoch,double now,
    const PlannerCrossingPolicy& p,bool continuation) {
  const auto reject=[](const char* reason){return PlannerCrossingResult{{},reason,{}};};
  if(!valid_planner_policy(p))return reject("aperture_invalid_policy");
  if(!o.track_id || o.epoch!=epoch || epoch>=p.maximum_gate_count)return reject("aperture_wrong_identity");
  if(!std::isfinite(now) || !std::isfinite(o.source_time_s) || now<o.source_time_s || now-o.source_time_s>p.maximum_age_s)
    return reject("aperture_stale_observation");
  const auto r=region(o,p);if(!r)return reject("aperture_geometry_or_error_budget_unproven");
  const V head=vec(start.position),velocity=vec(start.velocity),acceleration=vec(start.acceleration),forward=-r->normal;
  const double vmax=p.maximum_speed_m_s-planner_feedback_speed_reserve(p),amax=p.maximum_acceleration_m_s2*2./3.;
  const double ahead=(r->center-head).dot(forward);
  if(!head.allFinite() || !velocity.allFinite() || !acceleration.allFinite() || !std::isfinite(yaw) ||
     ahead<=p.aperture_slab_half_depth_m+.05 || ahead>4. || velocity.norm()>(continuation?vmax:.2) ||
     acceleration.norm()>amax || velocity.dot(forward)<-.05 ||
     forward.dot(V(std::cos(yaw),std::sin(yaw),0.))<std::cos(.35))
    return reject("aperture_start_outside_limits");
  V centroid=V::Zero();for(const auto& q:r->vertices)centroid+=q;centroid/=r->vertices.size();
  const double eta=ahead/std::max(.3,velocity.dot(forward));
  const V preferred=closest(*r,head+std::min(eta,2.)*velocity);
  // Compare the current-motion projection with an interior blend and centroid.
  // No legacy center/tube is involved. This finite search is not a global optimum.
  std::vector<V> targets{preferred,.85*preferred+.15*centroid,centroid};
  int last_dynamic=-1;unsigned slab_rejections=0;
  PlannerCrossingResult best;best.reason="aperture_no_certified_candidate";double best_time=p.maximum_duration_s+1.;
  for(const V& target:targets) {
    const V terminal=target+p.post_distance_m*forward;
    const double entry=(target-head).norm(),exit=p.post_distance_m;
    double lo=0.,hi=1.;for(int i=0;i<32;++i){double u=(lo+hi)*.5;
      if(u*u*u*(10.+u*(-15.+6.*u))<entry/(entry+exit))lo=u;else hi=u;}
    const double fraction=(lo+hi)*.5;
    const double base=std::max(1.,(entry+exit)/vmax);
    for(int timing=0;timing<12;++timing) {
      const double total=base*std::pow(1.15,timing);if(total>=best_time || total>p.maximum_duration_s)break;
      racing_planning::MinimumJerkCandidateRequest request;
      request.start.translation=start;request.start.yaw.unwrapped_yaw_rad=yaw;
      request.terminal.translation.position=array(terminal);request.terminal.yaw.unwrapped_yaw_rad=yaw;
      request.interior_positions_m={array(target)};request.interior_yaw_states={request.start.yaw};
      request.piece_durations_s={total*fraction,total*(1.-fraction)};
      const auto built=racing_planning::build_uncertified_global_spline_minimum_jerk_candidate(request);
      if(!built.candidate)continue;
      auto path=refine_planner_spline(built.candidate->trajectory(),8);
      if(!path || !slab_admitted(*r,p,*path)){++slab_rejections;continue;}
      const auto crossing=path->sample_at(total*fraction);
      if(!crossing || (vec(crossing->translation.position)-target).norm()>1e-7 ||
         vec(crossing->translation.velocity).dot(forward)<=.05)continue;
      const auto actual_start=path->realized_start_knot().translation;
      const auto actual_end=path->realized_terminal_knot().translation;
      if((vec(actual_start.position)-head).norm()>1e-7 || (vec(actual_start.velocity)-velocity).norm()>1e-7 ||
         (vec(actual_start.acceleration)-acceleration).norm()>1e-7 || (vec(actual_end.position)-terminal).norm()>1e-7 ||
         vec(actual_end.velocity).norm()>1e-7 || vec(actual_end.acceleration).norm()>1e-7)continue;
      V low=head,high=head;for(const auto& cp:path->translation_control_points_m()) {low=low.cwiseMin(vec(cp));high=high.cwiseMax(vec(cp));}
      std::vector<racing_planning::ConvexHalfSpace> box;
      for(int axis=0;axis<3;++axis){const V unit=V::Unit(axis);box.push_back({array(unit),high[axis]+1e-6});box.push_back({array(-unit),-low[axis]+1e-6});}
      racing_planning::GlobalSplineContinuousRequirements limits;
      limits.maximum_trajectory_duration_s=p.maximum_duration_s;limits.maximum_translational_speed_m_s=vmax;
      limits.maximum_translational_acceleration_m_s2=amax;limits.maximum_ideal_position_jerk_m_s3=3.;
      limits.maximum_stored_acceleration_field_rate_m_s3=3.;limits.maximum_yaw_rate_rad_s=.1;limits.maximum_yaw_acceleration_rad_s2=.1;
      limits.maximum_velocity_consistency_error_m_s=limits.maximum_acceleration_consistency_error_m_s2=1e-7;
      limits.maximum_yaw_rate_consistency_error_rad_s=limits.maximum_yaw_acceleration_consistency_error_rad_s2=1e-7;
      auto checked=racing_planning::check_global_spline_continuous_witness(*path,path->realized_start_knot(),path->realized_terminal_knot(),{box},limits);
      if(!checked.witness){last_dynamic=static_cast<int>(checked.status);continue;}
      best_time=total;best={std::move(checked.witness),"independent_aperture_ready",
        ApertureCrossingSelection{array(r->center),array(target),array(r->normal),array(terminal)}};break;
    }
  }
  if(!best.witness)best.reason+=":slab="+std::to_string(slab_rejections)+":limits="+std::to_string(last_dynamic);
  return best;
}
}
