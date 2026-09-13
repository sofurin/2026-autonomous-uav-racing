#include "racing_px4_control/joint_aperture_execution.hpp"
#include "racing_px4_control/aperture_region_crossing.hpp"
#include "racing_px4_control/planner_spline_refinement.hpp"
#include <Eigen/Core>
#include <set>
#include <cmath>
namespace racing_px4_control {
JointApertureResult check_joint_aperture_execution(
    const racing_planning::GlobalQuinticBsplineTrajectory& candidate,
    const std::vector<PlannerObservation>& gates,const std::vector<std::uint8_t>& shapes,
    std::uint32_t epoch,double now,const PlannerCrossingPolicy& p) {
  auto reject=[](const std::string& why){return JointApertureResult{{},why};};
  if(!p.independent_aperture || !p.geometry_verified || !valid_planner_policy(p) ||
      !std::isfinite(now) || gates.empty() || gates.size()>3 || shapes.size()!=gates.size() ||
      epoch>=p.maximum_gate_count || gates.size()>p.maximum_gate_count-epoch ||
      candidate.piece_count()!=gates.size()+1)
    return reject("joint_invalid_contract");
  auto path=refine_planner_spline(candidate,8);
  if(!path)return reject("joint_refinement_failed");
  using V=Eigen::Vector3d;
  auto v=[](const std::array<double,3>& a){return V(a.data());};
  auto array=[](const V& a){return std::array<double,3>{a.x(),a.y(),a.z()};};
  std::set<std::uint64_t> ids;
  std::vector<double> times,clearance;
  double until=std::numeric_limits<double>::infinity();
  for(std::size_t i=0;i<gates.size();++i) {
    const auto& g=gates[i];
    if(g.epoch!=epoch+i || !g.track_id || !ids.insert(g.track_id).second ||
       (shapes[i]!=1 && shapes[i]!=2) || !std::isfinite(g.source_time_s) ||
       now<g.source_time_s || now-g.source_time_s>p.maximum_age_s ||
       !g.geometry_valid_until_s || !std::isfinite(*g.geometry_valid_until_s) ||
       now+candidate.duration_s()>*g.geometry_valid_until_s)
      return reject("joint_identity_or_geometry_time_invalid");
    until=std::min(until,*g.geometry_valid_until_s);
    const double t=candidate.break_time_s(i+1);
    const auto crossing=candidate.sample_at(t);
    if(!crossing || (v(crossing->translation.position)-v(g.target)).norm()>1e-7 ||
       v(crossing->translation.velocity).dot(-v(g.normal))<=.05)
      return reject("joint_gate_knot_or_speed_invalid");
    const auto margin=aperture_path_clearance(g,p,*path);
    if(!margin)return reject("joint_gate_slab_rejected_"+std::to_string(i));
    times.push_back(t);clearance.push_back(*margin);
  }
  const auto end=path->realized_terminal_knot();
  if(v(end.translation.velocity).norm()>1e-7 || v(end.translation.acceleration).norm()>1e-7 ||
      std::abs(end.yaw.yaw_rate_rad_s)>1e-7 || std::abs(end.yaw.yaw_acceleration_rad_s2)>1e-7)
    return reject("joint_terminal_not_stopped");
  V low=v(path->realized_start_knot().translation.position),high=low;
  for(const auto& point:path->translation_control_points_m()) {
    low=low.cwiseMin(v(point));high=high.cwiseMax(v(point));
  }
  std::vector<racing_planning::ConvexHalfSpace> box;
  for(int axis=0;axis<3;++axis) {
    const V unit=V::Unit(axis);
    box.push_back({array(unit),high[axis]+1e-6});box.push_back({array(-unit),-low[axis]+1e-6});
  }
  racing_planning::GlobalSplineContinuousRequirements limits;
  limits.maximum_trajectory_duration_s=p.maximum_duration_s;
  limits.maximum_translational_speed_m_s=p.maximum_speed_m_s-planner_feedback_speed_reserve(p);
  limits.maximum_translational_acceleration_m_s2=p.maximum_acceleration_m_s2*2./3.;
  limits.maximum_ideal_position_jerk_m_s3=limits.maximum_stored_acceleration_field_rate_m_s3=3.;
  limits.maximum_yaw_rate_rad_s=limits.maximum_yaw_acceleration_rad_s2=.1;
  limits.maximum_velocity_consistency_error_m_s=limits.maximum_acceleration_consistency_error_m_s2=1e-7;
  limits.maximum_yaw_rate_consistency_error_rad_s=limits.maximum_yaw_acceleration_consistency_error_rad_s2=1e-7;
  racing_planning::GlobalSplineContinuousWorkLimits work;
  work.maximum_span_count=32;
  auto checked=racing_planning::check_global_spline_continuous_witness(*path,
    path->realized_start_knot(),end,{box},limits,work);
  if(!checked.witness)return reject("joint_dynamics_rejected_"+std::to_string(static_cast<int>(checked.status)));
  return {JointAperturePlan{std::move(*checked.witness),gates,shapes,times,clearance,until},"joint_ready"};
}
}
