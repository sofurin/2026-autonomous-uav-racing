#include "racing_px4_control/planner_crossing.hpp"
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
}
PlannerCrossingResult build_planner_crossing(
  const PlannerObservation & o, const racing_planning::TrajectoryState & start,
  double yaw, std::uint32_t epoch, double now_s, const PlannerCrossingPolicy & p)
{
  auto reject=[](const char* reason) { return PlannerCrossingResult{std::nullopt,reason}; };
  if (!p.geometry_verified) return reject("geometry_not_verified");
  if (epoch>=3 || o.epoch!=epoch || !o.track_id) return reject("wrong_target_epoch");
  if (!positive(p.maximum_age_s) || !positive(p.maximum_speed_m_s) ||
      !positive(p.maximum_acceleration_m_s2) || !positive(p.maximum_duration_s) ||
      !positive(p.post_distance_m) || !positive(p.tracking_allowance_m))
    return reject("invalid_limits");
  const double age=now_s-o.source_time_s;
  if (!std::isfinite(age) || age<0. || age>p.maximum_age_s) return reject("stale_observation");
  if (!o.complete_frame || !o.error_region_checked || !o.error_region_nonempty)
    return reject("passage_margin_unproven");
  for (double x : {o.center_error_m,o.normal_error_rad,o.in_plane_error_rad})
    if (!std::isfinite(x) || x<0. || x>.3) return reject("unknown_pose_error");
  const V target=vec(o.target), normal=vec(o.normal), head=vec(start.position);
  if (!target.allFinite() || !normal.allFinite() || !head.allFinite() ||
      !vec(start.velocity).allFinite() || !vec(start.acceleration).allFinite() ||
      !std::isfinite(yaw) || std::abs(normal.norm()-1.)>1e-6 ||
      o.polygon.size()<3 || o.polygon.size()>32) return reject("invalid_geometry");
  const double ahead=(head-target).dot(normal);
  if (ahead<.25 || ahead>2.2 || vec(start.velocity).norm()>.2)
    return reject("start_not_settled_before_gate");
  const V terminal=target-p.post_distance_m*normal;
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
  std::vector<racing_planning::ConvexHalfSpace> corridor;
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
  corridor.push_back({array(normal),normal.dot(head)+.05});
  corridor.push_back({array(-normal),(-normal).dot(terminal)+.05});
  racing_planning::MinimumJerkCandidateRequest request;
  request.start.translation=start;
  request.start.yaw.unwrapped_yaw_rad=yaw;
  request.terminal.translation.position=array(terminal);
  request.terminal.yaw.unwrapped_yaw_rad=yaw;
  request.interior_positions_m={o.target};
  request.interior_yaw_states={request.start.yaw};
  const double entry=(target-head).norm()/p.maximum_speed_m_s;
  const double exit=p.post_distance_m/p.maximum_speed_m_s;
  racing_planning::GlobalSplineContinuousRequirements limits;
  limits.maximum_trajectory_duration_s=p.maximum_duration_s;
  limits.maximum_translational_speed_m_s=p.maximum_speed_m_s;
  limits.maximum_translational_acceleration_m_s2=p.maximum_acceleration_m_s2;
  limits.maximum_stored_acceleration_field_rate_m_s3=3.;
  limits.maximum_ideal_position_jerk_m_s3=3.;
  limits.maximum_yaw_rate_rad_s=.1;
  limits.maximum_yaw_acceleration_rad_s2=.1;
  limits.maximum_velocity_consistency_error_m_s=1e-7;
  limits.maximum_acceleration_consistency_error_m_s2=1e-7;
  limits.maximum_yaw_rate_consistency_error_rad_s=1e-7;
  limits.maximum_yaw_acceleration_consistency_error_rad_s2=1e-7;
  int last_status=-1;
  for (double scale=1.;scale<=5.;scale*=1.2) {
    request.piece_durations_s={std::max(.5,entry)*scale,std::max(.5,exit)*scale};
    if (request.piece_durations_s[0]+request.piece_durations_s[1]>p.maximum_duration_s) break;
    auto built=racing_planning::build_uncertified_global_spline_minimum_jerk_candidate(request);
    if (!built.candidate) continue;
    const auto& trajectory=built.candidate->trajectory();
    const auto actual_start=trajectory.realized_start_knot();
    const auto actual_end=trajectory.realized_terminal_knot();
    if (!matches(actual_start,request.start) || !matches(actual_end,request.terminal)) continue;
    auto checked=racing_planning::check_global_spline_continuous_witness(
      trajectory,actual_start,actual_end,{corridor},limits);
    last_status=static_cast<int>(checked.status);
    if (checked.witness) return {std::move(checked.witness),"ready"};
  }
  return {std::nullopt,"continuous_limits_not_proven:"+std::to_string(last_status)};
}
}
