#include "racing_planning_ros/unified_passage_minco.hpp"
#include "racing_planning_ros/ros_event_time_token.hpp"
#include <racing_planning/canonical_content_id.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <set>

namespace racing_planning_ros {
namespace {
geometry_msgs::msg::Point point(const Eigen::Vector3d & v) {
  geometry_msgs::msg::Point p;p.x=v.x();p.y=v.y();p.z=v.z();return p;
}
std::array<double,3> array(const Eigen::Vector3d & v) {return {v.x(),v.y(),v.z()};}
bool positive(double v) {return std::isfinite(v) && v>0.;}
}
racing_interfaces::msg::UnifiedPassageShadow build_unified_passage_minco(
    const racing_interfaces::msg::PartialPassageAssessment & a,const PassageStoreResult & records,
    const SealedOpenVinsEventState & state,const racing_planning::RollingMincoShadowPolicy & policy) {
  using M=racing_interfaces::msg::UnifiedPassageShadow;
  M m;m.header=a.header;m.header.frame_id="global";m.source_frame_index=a.source_frame_index;
  m.target_epoch=a.target_epoch;m.target_id=records.target_id;m.tracked_obstacles=records.tracked_obstacles;
  m.shadow_only=m.candidate_only=true;m.path_clearance_checked=m.crossing_authorized=false;
  m.global_minco_status=255;m.status=M::STATUS_INVALID_INPUT;
  if(records.status!=PassageStoreStatus::Ready) {
    if(records.status==PassageStoreStatus::Waiting)m.status=M::STATUS_WAITING;
    if(records.status==PassageStoreStatus::Missing)m.status=M::STATUS_MISSING;
    if(records.status==PassageStoreStatus::Ambiguous)m.status=M::STATUS_AMBIGUOUS;
    if(records.status==PassageStoreStatus::Stale)m.status=M::STATUS_STALE;
    return m;
  }
  if(!state.valid() || !valid_partial_passage_profile(a) || !a.assessment_only ||
      (a.status!=a.STATUS_NO_REGION && a.status!=a.STATUS_CONDITIONAL_REGION) ||
      ros_event_time_token(a.header.stamp)!=state.exact_camera_event_time_token() ||
      a.source_frame_index!=state.source_frame_index() ||
      a.header.frame_id!=state.global_from_camera().target_from_source.child_frame_id ||
      records.prefix.empty() || records.prefix.size()>3 || !records.target_id ||
      records.prefix.front().id!=records.target_id ||
      !positive(policy.nominal_speed_m_s) || !positive(policy.minimum_piece_duration_s) ||
      policy.minimum_piece_duration_s<racing_planning::kMinimumQuinticDurationS ||
      !positive(policy.maximum_piece_duration_s) || policy.maximum_piece_duration_s<policy.minimum_piece_duration_s ||
      !positive(policy.maximum_total_duration_s) || !positive(policy.post_terminal_stop_distance_m))return m;
  racing_planning::MinimumJerkCandidateRequest request;request.start=state.shadow_head();
  const Eigen::Vector3d start(request.start.translation.position.data());
  Eigen::Vector3d previous=start;double duration=0.;std::set<uint64_t> ids;
  std::vector<racing_interfaces::msg::UnifiedPassageTrack> gates;
  auto append_duration=[&](double distance) {
    const double raw=distance/policy.nominal_speed_m_s;if(!positive(raw))return false;
    const double piece=std::clamp(raw,policy.minimum_piece_duration_s,policy.maximum_piece_duration_s);
    duration+=piece;request.piece_durations_s.push_back(piece);
    return duration<=policy.maximum_total_duration_s;
  };
  for(const auto & track:records.prefix) {
    const auto & e=track.evidence;const auto & g=e.region;
    const auto observed=ros_event_time_token(g.header.stamp);
    const auto current=ros_event_time_token(state.world_header().stamp);
    const bool historical=observed!=current;
    if(!observed || !current || observed>current || current-observed>500000000ULL ||
        g.header.frame_id!=state.world_header().frame_id ||
        (historical && (gates.empty() || e.source_mask!=1 || !g.complete_frame || e.full_source.version!=1)))return m;
    if(!valid_full_passage_source(e) || !valid_passage_opening(e) || !valid_nominal_aperture_budget(e.nominal_budget) || !track.id || !ids.insert(track.id).second || track.support_samples<3 ||
        e.source_mask<1 || e.source_mask>3 ||
        (e.shape!=1 && e.shape!=2) || e.model_key.empty() || e.model_key.size()>2048 ||
        !std::isfinite(e.quality) || e.quality<.5 || e.quality>1. ||
        !std::isfinite(e.center_error_m) || !std::isfinite(e.normal_error_rad) ||
        !std::isfinite(e.in_plane_error_rad) ||
        (e.error_region_nonempty && !e.error_region_checked) ||
        common_nominal_passage_region(g,g).status!=ConditionalRegionStatus::Nonempty)return m;
    const Eigen::Vector3d normal=g.orientation*Eigen::Vector3d::UnitZ();
    if((previous-g.center).dot(normal)<=1e-6)return m;
    for(size_t i=0;i<g.polygon.size();++i) {
      const auto & p=g.polygon[i];const Eigen::Vector3d edge=g.polygon[(i+1)%g.polygon.size()]-p;
      if(std::abs((g.target-g.center).dot(normal))>1e-7 || edge.cross(g.target-p).dot(normal)<-1e-10)return m;
    }
    if(!append_duration((g.target-previous).norm()))return m;
    request.interior_positions_m.push_back(array(g.target));
    request.interior_yaw_states.push_back(request.start.yaw);previous=g.target;
    racing_interfaces::msg::UnifiedPassageTrack out;
    out.observation_header=g.header;out.full_source=e.full_source;
    out.nominal_budget=e.nominal_budget;out.opening_region_version=e.opening_region_version;
    for(const auto& v:e.opening_region)out.opening_region.push_back(point(v));
    out.track_id=track.id;out.support_samples=track.support_samples;out.shape=e.shape;
    out.source_mask=e.source_mask;out.complete_frame=g.complete_frame;out.model_key=e.model_key;
    out.plane_pose.position=point(g.center);auto & q=out.plane_pose.orientation;
    q.w=g.orientation.w();q.x=g.orientation.x();q.y=g.orientation.y();q.z=g.orientation.z();
    out.crossing_target=point(g.target);for(const auto & v:g.polygon)out.nominal_region.push_back(point(v));
    out.center_error_m=e.center_error_m;out.normal_error_rad=e.normal_error_rad;
    out.in_plane_error_rad=e.in_plane_error_rad;out.error_region_checked=e.error_region_checked;
    out.error_region_nonempty=e.error_region_nonempty;gates.push_back(std::move(out));
  }
  const auto & last=records.prefix.back().evidence.region;
  const Eigen::Vector3d terminal=last.target-(last.orientation*Eigen::Vector3d::UnitZ())*policy.post_terminal_stop_distance_m;
  if(!terminal.allFinite() || !append_duration(policy.post_terminal_stop_distance_m))return m;
  request.terminal.translation.position=array(terminal);request.terminal.yaw=request.start.yaw;
  const auto begin=std::chrono::steady_clock::now();
  auto result=racing_planning::build_uncertified_global_spline_minimum_jerk_candidate(request);
  m.solver_elapsed_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-begin).count();
  m.global_minco_status=static_cast<uint8_t>(result.status);m.status=M::STATUS_SOLVER_REJECTED;
  if(!result.candidate)return m;
  const auto & trajectory=result.candidate->trajectory();const auto id=racing_planning::compute_global_trajectory_content_id(trajectory);
  if(!id)return m;
  std::vector<geometry_msgs::msg::Point> samples;double offset=0.;
  for(size_t piece=0;piece<request.piece_durations_s.size();++piece) {
    for(int k=(piece?1:0);k<=32;++k) {
      auto sample=trajectory.sample_at(std::min(trajectory.duration_s(),offset+request.piece_durations_s[piece]*k/32.));
      if(!sample)return m;samples.push_back(point(Eigen::Vector3d(sample->translation.position.data())));
    }offset+=request.piece_durations_s[piece];
  }
  m.status=M::STATUS_CANDIDATE_BUILT;m.header=state.world_header();m.source_assessment=a;
  m.start_position=point(start);m.terminal_position=point(terminal);
  m.planned_gates.assign(gates.begin(),gates.end());m.trajectory_samples.assign(samples.begin(),samples.end());
  m.piece_durations_s.assign(request.piece_durations_s.begin(),request.piece_durations_s.end());
  m.generator_profile_id=std::string(result.candidate->generator_profile_id());
  m.representation_profile_id=std::string(trajectory.representation_profile_id());m.trajectory_content_id_sha256=id->hex();
  m.spline_version=1;
  for(const auto& p:trajectory.translation_control_points_m())
    m.spline_translation_controls.push_back(point(Eigen::Vector3d(p.data())));
  m.spline_yaw_controls.assign(trajectory.yaw_control_points_rad().begin(),trajectory.yaw_control_points_rad().end());
  return m;
}
} // namespace racing_planning_ros
