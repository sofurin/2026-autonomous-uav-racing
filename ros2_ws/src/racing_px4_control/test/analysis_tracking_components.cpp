// Standalone deterministic model; this is not a replay plant or flight proof.
// Uses real MissionController; no ROS, vehicle connection, or arming command.
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include "racing_px4_control/mission_controller.hpp"
using racing_px4_control::MissionController;
using racing_px4_control::MissionState;
using racing_px4_control::MissionConfig;
using racing_px4_control::Telemetry;
namespace {
Telemetry valid_telemetry() {
 Telemetry t{};t.position_valid=true;t.position_age_s=0.;t.landed=true;
 t.preflight_checks_pass=true;t.vio_sanity_ok=true;t.estimator_healthy=true;
 t.velocity_valid=true;t.heading_good_for_control=true;t.heading=0.;t.dead_reckoning=false;return t;
}
void advance_gate_alignment_to_align(MissionController& m,Telemetry& t){
 ASSERT_TRUE(m.start(0.));m.update(0.,t);ASSERT_EQ(m.state(),MissionState::WaitForArm);
 t.armed=true;t.landed=false;m.update(.1,t);m.update(.2,t);
 t.offboard=true;m.update(.3,t);t.z=-1.;m.update(.4,t);m.update(.5,t);
 ASSERT_EQ(m.state(),MissionState::GateAlign);
}
MissionConfig continuous_handoff_test_config(){
 MissionConfig c;c.allow_mission_start=true;c.allow_arming_command=false;
 c.enable_gate_alignment=true;c.enable_gate_crossing=true;c.enable_planner_three_gate=true;
 c.gate_count=3;c.max_horizontal_distance_m=10.;
 c.preflight_stable_s=0.;c.warmup_duration_s=0.;c.hover_duration_s=0.;c.alignment_hold_s=0.;
 c.inter_gate_settle_s=0.;c.post_gate_forward_acquire_s=0.;
 c.planner_policy.geometry_verified=false;c.planner_policy.allow_controller_aligned_trial=true;
 c.planner_continuous_handoff=true;c.planner_handoff_clearance_m=.30;
 c.gate_cross_clearance_m=.8;c.planner_policy.post_distance_m=.8;c.phase_timeout_s=30.;
 return c;
}
racing_px4_control::PlannerObservation trial_observation(unsigned epoch,double now){
 racing_px4_control::PlannerObservation o;
 o.epoch=epoch;o.track_id=epoch+1;o.source_time_s=now;o.complete_frame=true;
 o.error_region_checked=true;o.error_region_nonempty=true;
 o.center_error_m=.02;o.normal_error_rad=.02;o.in_plane_error_rad=.02;
 o.target={1.4,0.,-1.};o.normal={-1.,0.,0.};
 o.polygon={{1.4,-.4,-1.4},{1.4,-.4,-.6},{1.4,.4,-.6},{1.4,.4,-1.4}};return o;
}
}
#include <iomanip>
namespace {
struct ComponentResult {
 bool completed=false, aborted=false; double elapsed=0, maximum_error=0;
 double min_scale=1, min_scale_late=1, along=0, transverse=0;
 double correction_y=0, correction_z=0; std::string reason;
 double maximum_command_speed=0,maximum_command_acceleration=0,maximum_velocity_difference_acceleration=0;
};
ComponentResult component_model(double tau, double acceleration_ff_gain,
 double correction_window, double cross_position_p, double scale_correction=1.) {
 auto c=continuous_handoff_test_config();
 c.planner_policy.maximum_speed_m_s=1.; c.planner_policy.maximum_acceleration_m_s2=1.5;
 c.planner_policy.tracking_allowance_m=.16;
 c.planner_policy.tracking_full_speed_fraction=.6;
 c.planner_policy.tracking_hold_fraction=.9;
 c.gate_approach_standoff_m=1.4;
 c.gate_acquire_hold_s=.4;c.gate_acquire_evidence_window_s=.6;
 c.gate_acquire_min_observations=4;
#ifdef RACING_TRACKING_FEEDBACK_CANDIDATE
 c.planner_policy.cross_track_feedback=true;
#endif
 // The candidate must pass with the same published speed, acceleration and
 // hard tracking limits; relaxing the admission is not this regression's fix.
 EXPECT_DOUBLE_EQ(c.planner_policy.tracking_allowance_m,.16);
 MissionController m{c};auto t=valid_telemetry();advance_gate_alignment_to_align(m,t);
 ComponentResult r;double started=-1.;constexpr double dt=.01;
 std::array<double,3> previous_velocity{};bool previous_active=false;
 for(double now=.6;now<16.;now+=dt) {
  t.gate_guidance_valid=true;t.gate_centered=true;t.gate_guidance_age_s=0;
  t.gate_guidance_observation_sequence++;
  t.gate_forward_distance_m=1.4-t.x;t.gate_horizontal_error_m=-t.y;
  t.gate_vertical_error_m=-1.-t.z;
  t.gate_normal_valid=true;t.gate_normal_age_s=0;t.gate_normal_forward=1;
  auto observation=trial_observation(0,now);observation.target[0]=1.4;
  for(auto& vertex:observation.polygon)vertex[0]=1.4;
  m.set_planner_observation(observation);
  auto o=m.update(now,t);EXPECT_FALSE(o.request_arm);
  if(o.publish_kinematic_feedforward){
   r.maximum_command_speed=std::max(r.maximum_command_speed,std::hypot(o.target_velocity[0],o.target_velocity[1],o.target_velocity[2]));
   r.maximum_command_acceleration=std::max(r.maximum_command_acceleration,std::hypot(o.target_acceleration[0],o.target_acceleration[1],o.target_acceleration[2]));
   if(previous_active && o.planner_trajectory_active){
    r.maximum_velocity_difference_acceleration=std::max(r.maximum_velocity_difference_acceleration,
      std::hypot(o.target_velocity[0]-previous_velocity[0],o.target_velocity[1]-previous_velocity[1],o.target_velocity[2]-previous_velocity[2])/dt);
   }
   previous_velocity=o.target_velocity;
   EXPECT_LE(std::hypot(o.target_velocity[0],o.target_velocity[1],o.target_velocity[2]),1.+1e-6);
   EXPECT_LE(std::hypot(o.target_acceleration[0],o.target_acceleration[1],o.target_acceleration[2]),1.5+1e-6);
  }
  previous_active=o.planner_trajectory_active;
  if(o.planner_trajectory_active && started<0) started=now;
  if(started>=0) r.elapsed=now-started;
  if(m.state()==MissionState::AbortLanding){r.aborted=true;r.reason=m.reason();break;}
  if(m.target_epoch()>0){r.completed=true;break;}
  if(o.planner_trajectory_active) {
   r.along=o.target_x-t.x;r.transverse=std::hypot(o.target_y-t.y,o.target_z-t.z);
   r.maximum_error=std::max(r.maximum_error,std::hypot(r.along,r.transverse));
   r.min_scale=std::min(r.min_scale,o.continuous_trajectory_speed_scale);
   if(r.elapsed>1.)r.min_scale_late=std::min(r.min_scale_late,o.continuous_trajectory_speed_scale);
  }
  if(!o.publish_setpoint)continue;
  double* pos[]={&t.x,&t.y,&t.z};double* vel[]={&t.vx,&t.vy,&t.vz};
  double targets[]={o.target_x,o.target_y,o.target_z};
  for(int axis=0;axis<3;axis++){
   const double kp=axis==0?.9:cross_position_p;
   const double vcmd=kp*(targets[axis]-*pos[axis])+
    (o.publish_kinematic_feedforward?o.target_velocity[axis]:0.);
   const double aff=o.publish_kinematic_feedforward?acceleration_ff_gain*o.target_acceleration[axis]:0.;
   const double acc=std::clamp((vcmd-*vel[axis])/tau+aff,-1.5,1.5);
   *pos[axis]+=dt* *vel[axis]+.5*dt*dt*acc;*vel[axis]+=dt*acc;
  }
  // Position-only estimator updates. Inject the measured residual magnitudes in
  // transverse/higher axes after rotating the course to +X; this rotation is
  // a modelling assumption, not a recovered physical trajectory.
  const double correction_start=2.84-correction_window;
  if(started>=0 && r.elapsed>=correction_start-1e-8 && r.elapsed<2.84-1e-8){
   double h=std::min(dt,2.84-r.elapsed);
   double dy=scale_correction*.076/correction_window*h;
   double dz=scale_correction*.134/correction_window*h;
   t.y+=dy;t.z+=dz;r.correction_y+=dy;r.correction_z+=dz;
  }
 }
 return r;
}
void show_component(const ComponentResult&r,double tau,double aff,double window,double kp){
 std::cout<<std::setprecision(6)<<"component_model tau="<<tau<<" acceleration_ff_gain="<<aff
 <<" window="<<window<<" cross_kp="<<kp<<" complete="<<r.completed<<" abort="<<r.aborted
 <<" elapsed="<<r.elapsed<<" max_error="<<r.maximum_error<<" min_scale="<<r.min_scale
 <<" late_scale="<<r.min_scale_late<<" along="<<r.along<<" transverse="<<r.transverse
 <<" max_v="<<r.maximum_command_speed<<" max_a="<<r.maximum_command_acceleration
 <<" max_dv_dt="<<r.maximum_velocity_difference_acceleration<<" correction="<<r.correction_y<<","<<r.correction_z<<" reason="<<r.reason<<"\n";
}
// P and tau below are explicit plant stress assumptions, not measured PX4
// identification. Same total position updates, different temporal distribution.
TEST(TrackingComponentAnalysis, SlowVelocityResponseWithoutPositionCorrections) {
 auto r=component_model(.4,0.,1.,.3,0.);show_component(r,.4,0.,1.,.3);
 EXPECT_TRUE(r.completed)<<r.reason;EXPECT_FALSE(r.aborted);
}
TEST(TrackingComponentAnalysis, DistributedPositionCorrectionRemainsControllable) {
 auto r=component_model(.4,0.,2.84,.3);show_component(r,.4,0.,2.84,.3);
 EXPECT_TRUE(r.completed)<<r.reason;EXPECT_FALSE(r.aborted);
 EXPECT_NEAR(r.correction_y,.076,1e-8);EXPECT_NEAR(r.correction_z,.134,1e-8);
}
// RED on 6ced054. The trajectory clock reaches zero although reported position
// is ahead longitudinally, then transverse/vertical error crosses the hard guard.
// Required outcome: keep all original hard limits, correct cross track, complete
// the first gate plus .30 m clearance within 5 s in this deterministic plant.
TEST(TrackingComponentAnalysis, ConcentratedPositionCorrectionMustNotStallThenAbort) {
 auto r=component_model(.4,0.,1.,.3);show_component(r,.4,0.,1.,.3);
 EXPECT_NEAR(r.correction_y,.076,1e-8);EXPECT_NEAR(r.correction_z,.134,1e-8);
 EXPECT_FALSE(r.aborted)<<r.reason;EXPECT_TRUE(r.completed)<<r.reason;
 EXPECT_LT(r.elapsed,5.);EXPECT_LT(r.transverse,.10);
}
// These two plants completed under 6ced054. Keep them as regression boundaries
// when fixing the one-second correction case; a narrower clock must not silently
// trade these established behaviours for the single initially selected success.
TEST(TrackingComponentAnalysis, FasterCorrectionRetainsPriorCompletionEnvelope) {
 for(double tau:{.4,.6}){
  auto r=component_model(tau,0.,.5,.9);show_component(r,tau,0.,.5,.9);
  EXPECT_FALSE(r.aborted)<<"tau="<<tau<<" "<<r.reason;
  EXPECT_TRUE(r.completed)<<"tau="<<tau<<" "<<r.reason;
 }
}
// Freeze the demonstrated candidate envelope as a regression. Baseline builds
// still report outcomes so the six baseline failures remain inspectable.
TEST(TrackingComponentAnalysis, ResponseSweep) {
 for(double tau:{.2,.4,.6})for(double aff:{1.,0.})
 for(double window:{2.84,1.,.5})for(double kp:{.9,.3}){
  auto r=component_model(tau,aff,window,kp);show_component(r,tau,aff,window,kp);
#ifdef RACING_TRACKING_FEEDBACK_CANDIDATE
  EXPECT_TRUE(r.completed)<<"tau="<<tau<<" aff="<<aff<<" window="<<window<<" kp="<<kp<<" "<<r.reason;
  EXPECT_FALSE(r.aborted);
#endif
 }
}
} // namespace
