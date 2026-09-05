#include "racing_planning_ros/partial_passage_minco.hpp"
#include <racing_planning/canonical_content_id.hpp>
#include <chrono>
#include <algorithm>
#include <cmath>
namespace racing_planning_ros {
namespace {
using Message = racing_interfaces::msg::PartialPassageMincoShadow;
Eigen::Vector3d vec(const geometry_msgs::msg::Point & p) { return {p.x,p.y,p.z}; }
geometry_msgs::msg::Point point(const Eigen::Vector3d & v) {
  geometry_msgs::msg::Point p; p.x=v.x(); p.y=v.y(); p.z=v.z(); return p;
}
std::array<double,3> array(const Eigen::Vector3d & v) { return {v.x(),v.y(),v.z()}; }
bool positive(double v) { return std::isfinite(v) && v>0.; }
}
racing_interfaces::msg::PartialPassageMincoShadow build_partial_passage_minco(
    const racing_interfaces::msg::PartialPassageAssessment & a,
    const PartialPassageContinuityResult & consistency,
    const SealedOpenVinsEventState & state,
    const racing_planning::RollingMincoShadowPolicy & policy) {
  Message m;
  m.header=a.header; m.header.frame_id="global";
  m.source_frame_index=a.source_frame_index; m.target_epoch=a.target_epoch;
  m.shadow_only=m.candidate_only=true; m.path_clearance_checked=false;
  m.global_minco_status=255; m.status=Message::STATUS_REJECTED;
  if(consistency.status!=PartialPassageContinuityStatus::Consistent || !consistency.geometry) {
    if(consistency.status==PartialPassageContinuityStatus::Waiting) m.status=Message::STATUS_WAITING;
    if(consistency.status==PartialPassageContinuityStatus::Stale) m.status=Message::STATUS_STALE;
    if(consistency.status==PartialPassageContinuityStatus::IdentityChanged) m.status=Message::STATUS_IDENTITY_CHANGED;
    return m;
  }
  const auto & g=*consistency.geometry;
  if(!state.valid() || state.world_header()!=g.header || a.header.stamp!=g.header.stamp ||
      a.source_frame_index!=state.source_frame_index() ||
      a.header.frame_id!=state.global_from_camera().target_from_source.child_frame_id ||
      a.status!=a.STATUS_CONDITIONAL_REGION || !a.assessment_only || a.region_candidate_count!=1 ||
      consistency.consecutive_samples<3 || g.polygon.size()<3 || g.polygon.size()>32 ||
      g.polygon.size()!=a.feasible_polygon.size() ||
      !vec(a.target_point).allFinite() || !vec(a.plane_pose.position).allFinite() ||
      !vec(a.preferred_point).allFinite() ||
      !g.center.allFinite() || !g.target.allFinite() || !g.orientation.coeffs().allFinite() ||
      std::abs(g.orientation.norm()-1.)>1e-6) return m;
  const auto & t=state.global_from_camera().target_from_source.transform;
  const Eigen::Quaterniond rotation(t.rotation.w,t.rotation.x,t.rotation.y,t.rotation.z);
  const Eigen::Vector3d translation(t.translation.x,t.translation.y,t.translation.z);
  const auto world=[&](const geometry_msgs::msg::Point & p)->Eigen::Vector3d {return rotation*vec(p)+translation;};
  const auto & aq=a.plane_pose.orientation;
  const Eigen::Quaterniond expected=rotation*Eigen::Quaterniond(aq.w,aq.x,aq.y,aq.z);
  if(!expected.coeffs().allFinite() || std::abs(expected.norm()-1.)>1e-6 ||
      expected.angularDistance(g.orientation)>1e-6 ||
      (world(a.plane_pose.position)-g.center).norm()>1e-7 ||
      (world(a.target_point)-g.target).norm()>1e-7) return m;
  const Eigen::Vector3d normal=g.orientation*Eigen::Vector3d::UnitZ();
  for(size_t i=0;i<g.polygon.size();++i) {
    const auto & p=g.polygon[i];
    if(!p.allFinite() || !vec(a.feasible_polygon[i]).allFinite() ||
        (world(a.feasible_polygon[i])-p).norm()>1e-7 ||
        std::abs((p-g.center).dot(normal))>1e-7) return m;
    const Eigen::Vector3d edge=g.polygon[(i+1)%g.polygon.size()]-p;
    if(edge.norm()<1e-9 || edge.cross(g.target-p).dot(normal)<-1e-10) return m;
  }
  const auto & head=state.shadow_head();
  const Eigen::Vector3d start(head.translation.position.data());
  if(!start.allFinite() || (start-g.center).dot(normal)<=1e-6 ||
      !positive(policy.nominal_speed_m_s) || !positive(policy.minimum_piece_duration_s) ||
      policy.minimum_piece_duration_s<racing_planning::kMinimumQuinticDurationS ||
      !positive(policy.maximum_piece_duration_s) ||
      policy.maximum_piece_duration_s<policy.minimum_piece_duration_s ||
      !positive(policy.maximum_total_duration_s) || !positive(policy.post_terminal_stop_distance_m)) return m;
  // This is a nominal knot beyond the plane, not an assertion of observed free
  // space or braking distance. The output remains candidate-only.
  const Eigen::Vector3d terminal=g.target-normal*policy.post_terminal_stop_distance_m;
  if(!terminal.allFinite()) return m;
  racing_planning::MinimumJerkCandidateRequest request;
  request.start=head; request.terminal.translation.position=array(terminal);
  request.terminal.yaw.unwrapped_yaw_rad=head.yaw.unwrapped_yaw_rad;
  request.interior_positions_m={array(g.target)};
  request.interior_yaw_states={request.terminal.yaw};
  for(double distance:{(g.target-start).norm(),policy.post_terminal_stop_distance_m}) {
    const double raw=distance/policy.nominal_speed_m_s;
    if(!positive(raw)) return m;
    request.piece_durations_s.push_back(std::clamp(raw,policy.minimum_piece_duration_s,policy.maximum_piece_duration_s));
  }
  if(request.piece_durations_s[0]+request.piece_durations_s[1]>policy.maximum_total_duration_s) return m;
  const auto begin=std::chrono::steady_clock::now();
  auto result=racing_planning::build_uncertified_global_spline_minimum_jerk_candidate(request);
  m.solver_elapsed_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-begin).count();
  m.global_minco_status=static_cast<uint8_t>(result.status); m.status=Message::STATUS_SOLVER_REJECTED;
  if(!result.candidate) return m;
  const auto & trajectory=result.candidate->trajectory();
  const auto id=racing_planning::compute_global_trajectory_content_id(trajectory);
  if(!id) return m;
  std::vector<geometry_msgs::msg::Point> samples;
  for(int i=0;i<=64;++i) {
    const double time=i<=32 ? request.piece_durations_s[0]*i/32. :
        request.piece_durations_s[0]+request.piece_durations_s[1]*(i-32)/32.;
    const auto sample=trajectory.sample_at(std::min(time,trajectory.duration_s()));
    if(!sample) return m;
    samples.push_back(point(Eigen::Vector3d(sample->translation.position.data())));
  }
  m.status=Message::STATUS_CANDIDATE_BUILT; m.header=state.world_header();
  m.support_samples=consistency.consecutive_samples; m.source_assessment=a;
  m.start_position=point(start); m.crossing_target=point(g.target); m.terminal_position=point(terminal);
  for(const auto & p:g.polygon) m.world_feasible_polygon.push_back(point(p));
  m.piece_durations_s.assign(request.piece_durations_s.begin(),request.piece_durations_s.end());
  m.generator_profile_id=std::string(result.candidate->generator_profile_id());
  m.representation_profile_id=std::string(trajectory.representation_profile_id());
  m.trajectory_content_id_sha256=id->hex();
  m.trajectory_samples.assign(samples.begin(),samples.end());
  return m;
}
}
