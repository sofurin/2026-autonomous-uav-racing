#include "racing_px4_control/mission_controller.hpp"
#include <Eigen/Core>
#include <cmath>
namespace racing_px4_control {
void MissionController::submit_joint_plan(JointApertureResult result) {
  if(!config_.planner_joint_execution)return;
  if(joint_active_ && (!result.plan || !result.plan->extension))return;
  joint_pending_=std::move(result.plan);planner_status_=result.reason;
}
std::optional<JointExtensionStart> MissionController::joint_extension_start(double lead) const {
  if(!config_.planner_joint_execution || !joint_active_ || !planner_witness_ || joint_pending_ ||
      (state_!=MissionState::GateCross && state_!=MissionState::PostGateAcquire) ||
      planner_speed_scale_<1.-1e-9 || !std::isfinite(lead) || lead<.04 || lead>.15)return {};
  const double seam=planner_elapsed_s_+lead;
  const auto sample=planner_witness_->trajectory().sample_at(seam);
  if(!sample)return {};
  return JointExtensionStart{sample->translation,sample->yaw.unwrapped_yaw_rad,seam,joint_generation_};
}
bool MissionController::try_joint_plan(double now,const Telemetry& t) {
  if(!joint_pending_ ||
      (state_!=MissionState::GateSearchHold && state_!=MissionState::PostGateAcquire &&
       !(state_==MissionState::GateCross && joint_active_)) ||
      !t.armed || t.landed || !t.offboard || !position_is_fresh(t) ||
      !vio_trajectory_allows_gate_cross(t))return false;
  const auto reject=[&](const char* why){planner_status_=why;joint_pending_.reset();return false;};
  const auto& plan=*joint_pending_;const auto& path=plan.witness.trajectory();
  const bool replacing=plan.extension.has_value();
  if(replacing) {
    if(!joint_active_ || !planner_witness_ || plan.extension->active_generation!=joint_generation_ ||
        planner_speed_scale_<1.-1e-9 ||
        planner_elapsed_s_>plan.extension->active_seam_s+1e-7)
      return reject("joint_extension_seam_missed");
    const double dt=now-planner_last_update_s_;
    if(!std::isfinite(dt) || dt<0. || dt>.2)return reject("joint_extension_clock_invalid");
    if(planner_elapsed_s_+dt<plan.extension->active_seam_s)return false;
    const auto previous=planner_witness_->trajectory().sample_at(planner_elapsed_s_);
    if(!previous || std::hypot(previous->translation.position[0]-t.x,
        previous->translation.position[1]-t.y,previous->translation.position[2]-t.z)>
        config_.planner_policy.tracking_full_speed_fraction*config_.planner_policy.tracking_allowance_m ||
        vio_trajectory_speed_scale(t)<1.-1e-9)
      return reject("joint_extension_tracking_clock_not_full_speed");
    const auto remaining=joint_active_->gates.size()-joint_gate_index_;
    if(plan.gates.size()<remaining)return reject("joint_extension_loses_known_gates");
    for(std::size_t i=0;i<remaining;++i)
      if(plan.gates[i].track_id!=joint_active_->gates[joint_gate_index_+i].track_id)
        return reject("joint_extension_changes_gate_identity");
  } else if(planner_witness_)return reject("joint_missing_moving_seam");
  if(plan.gates.empty() || plan.gates.size()>effective_gate_count()-completed_gate_count_ ||
      plan.shapes.size()!=plan.gates.size() || plan.crossing_times_s.size()!=plan.gates.size() ||
      plan.clearance_m.size()!=plan.gates.size() ||
      (config_.enable_three_plus_three && completed_gate_count_<3 &&
       completed_gate_count_+plan.gates.size()>3))
    return reject("joint_mission_order_rejected");
  for(std::size_t i=0;i<plan.gates.size();++i) {
    const auto& g=plan.gates[i];
    const auto expected=config_.task_sequence.empty()?GateShape::Unknown:config_.task_sequence[completed_gate_count_+i];
    if(g.epoch!=completed_gate_count_+i || now<g.source_time_s ||
        now-g.source_time_s>config_.planner_policy.maximum_age_s ||
        now+path.duration_s()>plan.valid_until_s ||
        (expected!=GateShape::Unknown && static_cast<unsigned>(expected)!=plan.shapes[i]))
      return reject("joint_stale_or_wrong_gate_sequence");
  }
  for(const auto& p:path.translation_control_points_m())
    if(!target_within_flight_boundary(p[0],p[1],p[2]))return reject("joint_path_outside_boundary");
  const auto start=path.realized_start_knot();
  const Eigen::Vector3d measured(t.x,t.y,t.z),velocity(t.vx,t.vy,t.vz);
  // This first admission is from an established hover. Moving spline replacement
  // needs a scheduled P/V/A seam; never jump onto a delayed camera-time head.
  if(replacing) {
    const auto old=planner_witness_->trajectory().sample_at(plan.extension->active_seam_s);
    if(!old)return reject("joint_old_seam_unavailable");
    for(int k=0;k<3;++k)
      if(std::abs(old->translation.position[k]-start.translation.position[k])>1e-7 ||
          std::abs(old->translation.velocity[k]-start.translation.velocity[k])>1e-7 ||
          std::abs(old->translation.acceleration[k]-start.translation.acceleration[k])>1e-7)
        return reject("joint_extension_pva_mismatch");
    if(std::abs(old->yaw.unwrapped_yaw_rad-start.yaw.unwrapped_yaw_rad)>1e-7 ||
        std::abs(old->yaw.yaw_rate_rad_s-start.yaw.yaw_rate_rad_s)>1e-7 ||
        std::abs(old->yaw.yaw_acceleration_rad_s2-start.yaw.yaw_acceleration_rad_s2)>1e-7)
      return reject("joint_extension_yaw_mismatch");
  } else if((Eigen::Vector3d(start.translation.position.data())-measured).norm()>.04 ||
      (Eigen::Vector3d(start.translation.velocity.data())-velocity).norm()>.05 ||
      velocity.norm()>.15 || Eigen::Vector3d(start.translation.velocity.data()).norm()>.05 ||
      Eigen::Vector3d(start.translation.acceleration.data()).norm()>.05 ||
      std::abs(std::remainder(start.yaw.unwrapped_yaw_rad-t.heading,2.*std::acos(-1.)))>.05 ||
      std::abs(start.yaw.yaw_rate_rad_s)>.01)
    return reject("joint_start_seam_mismatch");
  const auto end=path.realized_terminal_knot().translation.position;
  if(replacing) {
    joint_splice_tracking_reference_=planner_witness_->trajectory().sample_at(planner_elapsed_s_)->translation;
    // Split this command interval at the exact seam, including timer jitter.
    // The remainder is advanced on the new spline by the normal executor.
    planner_last_update_s_=std::min(now,planner_last_update_s_+
      std::max(0.,plan.extension->active_seam_s-planner_elapsed_s_));
  }
  joint_active_=std::move(joint_pending_);joint_pending_.reset();joint_gate_index_=0;
  joint_frame_invalid_=false;
  ++joint_generation_;
  planner_witness_=joint_active_->witness;
  planner_elapsed_s_=0.;planner_speed_scale_=1.;
  if(!replacing) {
    planner_last_update_s_=now;planner_feedback_velocity_={};planner_feedback_acceleration_={};
  }
  gate_cross_target_x_=end[0];gate_cross_target_y_=end[1];gate_cross_target_z_=end[2];
  gate_cross_start_x_=t.x;gate_cross_start_y_=t.y;gate_cross_start_z_=t.z;
  select_joint_gate();
  transition(MissionState::GateCross,now);
  return true;
}
void MissionController::select_joint_gate() {
  const auto& g=joint_active_->gates[joint_gate_index_];
  const auto& c=*g.measured_center;
  active_gate_center_={c[0],c[1]};active_gate_center_z_=c[2];
  active_gate_route_point_=g.target;active_gate_body_clearance_m_=joint_active_->clearance_m[joint_gate_index_];
  active_gate_direction_x_=-g.normal[0];active_gate_direction_y_=-g.normal[1];active_gate_direction_z_=-g.normal[2];
  active_gate_normal_valid_=true;active_gate_lock_valid_=true;active_gate_lock_center_=active_gate_center_;
  active_gate_heading_=planner_witness_->trajectory().realized_start_knot().yaw.unwrapped_yaw_rad;
  planner_status_="joint_trajectory_executing_gate_"+std::to_string(completed_gate_count_+1);
}
bool MissionController::joint_gate_cleared(const Telemetry& t) const {
  const auto& plan=*joint_active_;const auto& g=plan.gates[joint_gate_index_];
  if(planner_elapsed_s_<plan.crossing_times_s[joint_gate_index_])return false;
  const auto sample=planner_witness_->trajectory().sample_at(planner_elapsed_s_);
  if(!sample)return false;
  const Eigen::Vector3d center(g.measured_center->data()),forward=-Eigen::Vector3d(g.normal.data());
  const double clearance=plan.clearance_m[joint_gate_index_];
  return (Eigen::Vector3d(t.x,t.y,t.z)-center).dot(forward)>clearance &&
    (Eigen::Vector3d(sample->translation.position.data())-center).dot(forward)>clearance;
}
}
