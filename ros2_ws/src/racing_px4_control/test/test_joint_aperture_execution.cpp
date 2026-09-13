#include "racing_px4_control/joint_aperture_execution.hpp"
#include "racing_px4_control/remembered_aperture.hpp"
#include "racing_px4_control/mission_controller.hpp"
#include <racing_planning/global_spline_minimum_jerk_candidate.hpp>
#include <gtest/gtest.h>
#include <cmath>
using namespace racing_px4_control;
namespace {
PlannerCrossingPolicy policy() {
  PlannerCrossingPolicy p;p.independent_aperture=p.geometry_verified=true;
  p.maximum_speed_m_s=2.;p.maximum_acceleration_m_s2=2.;
  p.maximum_duration_s=30.;p.post_distance_m=1.;return p;
}
std::vector<PlannerObservation> gates(double time=10.) {
  std::vector<PlannerObservation> out;
  for(unsigned i=0;i<3;++i) {
    PlannerObservation o;o.track_id=i+1;o.epoch=i;o.source_time_s=time;
    o.complete_frame=o.error_region_checked=o.error_region_nonempty=true;
    o.normal={-1.,0.,0.};o.center_error_m=.01;o.normal_error_rad=o.in_plane_error_rad=.001;
    const double x=2.+2.*i;o.target={x,.2,-1.};o.measured_center=std::array<double,3>{x,0.,-1.};
    o.nominal_budget={1,.4,.4,0.,.05};o.geometry_valid_until_s=time+30.;
    o.polygon={{x,-.6,-1.4},{x,.6,-1.4},{x,.6,-.6},{x,-.6,-.6}};
    out.push_back(o);
  }
  return out;
}
racing_planning::GlobalQuinticBsplineTrajectory path(int count=3) {
  racing_planning::MinimumJerkCandidateRequest r;
  r.start.translation.position={0.,.2,-1.};
  r.terminal.translation.position={2.*count+1.,.2,-1.};
  r.interior_positions_m={{2.,.2,-1.},{4.,.2,-1.},{6.,.2,-1.}};
  r.interior_positions_m.resize(count);
  r.interior_yaw_states.resize(count);r.piece_durations_s={5.,3.,3.};
  r.piece_durations_s.resize(count);r.piece_durations_s.push_back(4.);
  return racing_planning::build_uncertified_global_spline_minimum_jerk_candidate(r).candidate->trajectory();
}
}
TEST(JointApertureExecution,ExactCurvePassesThreeGatesWithNonzeroInteriorSpeed) {
  auto curve=path();auto result=check_joint_aperture_execution(curve,gates(),{1,1,2},0,10.05,policy());
  ASSERT_TRUE(result.plan)<<result.reason;
  ASSERT_EQ(result.plan->crossing_times_s.size(),3U);
  for(double t:result.plan->crossing_times_s) {
    auto s=result.plan->witness.trajectory().sample_at(t);ASSERT_TRUE(s);
    EXPECT_GT(s->translation.velocity[0],.05);
  }
  for(double t=0.;t<=15.;t+=.031) {
    auto a=curve.sample_at(t),b=result.plan->witness.trajectory().sample_at(t);
    for(int k=0;k<3;++k) {
      EXPECT_NEAR(a->translation.position[k],b->translation.position[k],1e-8);
      EXPECT_NEAR(a->translation.velocity[k],b->translation.velocity[k],1e-8);
      EXPECT_NEAR(a->translation.acceleration[k],b->translation.acceleration[k],1e-8);
    }
  }
}
TEST(JointApertureExecution,LaterMissionEpochRetainsTheSameThreeGateHorizon) {
  auto observations=gates();for(auto& g:observations){g.epoch+=3;g.track_id+=3;}
  auto p=policy();p.maximum_gate_count=6;
  EXPECT_TRUE(check_joint_aperture_execution(path(),observations,{1,1,2},3,10.05,p).plan);
  p.maximum_gate_count=5;
  EXPECT_FALSE(check_joint_aperture_execution(path(),observations,{1,1,2},3,10.05,p).plan);
}
TEST(JointApertureExecution,CurrentPartialUsesOriginalFullTimestampAndRestrictsWholePath) {
  auto observations=gates();
  for(auto& full:observations) {
    full.geometry_valid_until_s.reset();
    auto partial=full;partial.source_time_s=10.1;partial.complete_frame=false;
    for(auto& v:partial.polygon)v[1]=v[1]<0.?.1:.3;
    auto prepared=prepare_remembered_aperture(full,partial,{.005,.001,.001,40.},10.11,policy());
    ASSERT_TRUE(prepared.geometry)<<prepared.reason;full=*prepared.geometry;
    EXPECT_DOUBLE_EQ(full.source_time_s,10.);
  }
  auto accepted=check_joint_aperture_execution(path(),observations,{1,1,2},0,10.11,policy());
  ASSERT_TRUE(accepted.plan)<<accepted.reason;
  for(auto& v:observations[1].selection_polygon)v[1]+=.3;
  EXPECT_FALSE(check_joint_aperture_execution(path(),observations,{1,1,2},0,10.11,policy()).plan);
}
TEST(JointApertureExecution,SameImageFusionKeepsItsOwnFullGeometryAndRejectsDifferentImage) {
  auto full=gates().front();full.geometry_valid_until_s.reset();
  auto partial=full;partial.complete_frame=false;
  const RelativeApertureErrorBounds error{.005,.001,.001,40.};
  auto combined=prepare_same_image_aperture(full,partial,error,10.05,policy());
  ASSERT_TRUE(combined.geometry)<<combined.reason;
  EXPECT_DOUBLE_EQ(combined.geometry->source_time_s,10.);
  EXPECT_FALSE(prepare_remembered_aperture(full,partial,error,10.05,policy()).geometry);
  partial.source_time_s+=.01;
  EXPECT_FALSE(prepare_same_image_aperture(full,partial,error,10.05,policy()).geometry);
}
TEST(JointApertureExecution,RejectsUnboundOrderDynamicsExpiryAndUnknownGeometry) {
  for(int fault=0;fault<7;++fault) {
    auto o=gates();auto p=policy();
    if(fault==0)o[1].track_id=o[0].track_id;
    if(fault==1)o[1].epoch=2;
    if(fault==2)o[1].source_time_s=9.;
    if(fault==3)o[1].in_plane_error_rad=-1.;
    if(fault==4)o[1].geometry_valid_until_s=14.;
    if(fault==5)p.maximum_speed_m_s=.2;
    if(fault==6)o[1].target[1]=.4;
    EXPECT_FALSE(check_joint_aperture_execution(path(),o,{1,1,2},0,10.05,p).plan)<<fault;
  }
}
TEST(JointApertureExecution,ExtendsVisiblePrefixFromMovingPositionVelocityAndAcceleration) {
  const auto active=path();const auto state=active.sample_at(2.);
  JointExtensionStart start{state->translation,state->yaw.unwrapped_yaw_rad,2.,7};
  auto result=build_joint_aperture_extension(start,gates(),{1,1,2},0,10.05,policy());
  ASSERT_TRUE(result.plan)<<result.reason;ASSERT_TRUE(result.plan->extension);
  EXPECT_EQ(result.plan->extension->active_generation,7U);
  const auto seam=result.plan->witness.trajectory().realized_start_knot();
  for(int k=0;k<3;++k) {
    EXPECT_NEAR(seam.translation.position[k],state->translation.position[k],1e-7);
    EXPECT_NEAR(seam.translation.velocity[k],state->translation.velocity[k],1e-7);
    EXPECT_NEAR(seam.translation.acceleration[k],state->translation.acceleration[k],1e-7);
  }
}
TEST(JointApertureMission,OneCurveCountsThreeGatesWithoutVisualReacquisitionOrStateStops) {
  MissionConfig c;c.allow_mission_start=true;c.enable_gate_alignment=c.enable_gate_crossing=true;
  c.enable_planner_three_gate=true;c.planner_joint_execution=true;c.planner_policy=policy();
  c.gate_count=3;c.task_sequence={GateShape::Rectangle,GateShape::Rectangle,GateShape::Circle};
  c.gate_search_hold_mode=true;c.preflight_stable_s=c.warmup_duration_s=0.;
  c.max_horizontal_distance_m=20.;c.phase_timeout_s=40.;
  MissionController m(c);Telemetry t;
  t.position_valid=t.preflight_checks_pass=t.vio_sanity_ok=t.estimator_healthy=true;
  t.velocity_valid=t.heading_good_for_control=true;t.dead_reckoning=false;t.y=.2;
  ASSERT_TRUE(m.start(0.));m.update(0.,t);ASSERT_EQ(m.state(),MissionState::WaitForArm);
  t.armed=true;t.landed=false;m.update(.1,t);m.update(.2,t);
  t.offboard=true;m.update(.3,t);t.z=-1.;m.update(.4,t);
  ASSERT_EQ(m.state(),MissionState::GateSearchHold);
  auto plan=check_joint_aperture_execution(path(),gates(.41),{1,1,2},0,.42,policy());
  ASSERT_TRUE(plan.plan)<<plan.reason;m.submit_joint_plan(std::move(plan));
  auto output=m.update(.42,t);ASSERT_EQ(m.state(),MissionState::GateCross);
  auto reset_mission=m;
  reset_mission.set_planner_observation(std::nullopt);
  EXPECT_TRUE(reset_mission.update(.44,t).request_land);
  EXPECT_EQ(reset_mission.state(),MissionState::AbortLanding);
  unsigned previous=0;double minimum_crossing_speed=10.;
  for(int step=1;step<=800 && m.target_epoch()<3;++step) {
    t.x=output.target_x;t.y=output.target_y;t.z=output.target_z;
    t.vx=output.target_velocity[0];t.vy=output.target_velocity[1];t.vz=output.target_velocity[2];
    // No new camera observations at all after admission.
    output=m.update(.42+.02*step,t);
    ASSERT_FALSE(output.request_arm);ASSERT_FALSE(output.request_land)<<m.reason();
    if(m.target_epoch()>previous && m.target_epoch()<3) {
      EXPECT_EQ(m.target_epoch(),previous+1);
      minimum_crossing_speed=std::min(minimum_crossing_speed,std::hypot(t.vx,t.vy,t.vz));
      EXPECT_EQ(m.state(),MissionState::GateCross);
      EXPECT_TRUE(output.planner_trajectory_active);
    }
    previous=m.target_epoch();
    if(previous<3)ASSERT_EQ(m.state(),MissionState::GateCross)<<m.reason();
  }
  EXPECT_EQ(m.target_epoch(),3U);EXPECT_EQ(m.state(),MissionState::SoftDescent);
  EXPECT_GT(minimum_crossing_speed,.3);
  RecordProperty("minimum_internal_gate_clearance_speed_m_s",minimum_crossing_speed);
}
TEST(JointApertureMission,StartsWithOneVisibleGateAndExtendsTwiceWhileMoving) {
  MissionConfig c;c.allow_mission_start=true;c.enable_gate_alignment=c.enable_gate_crossing=true;
  c.enable_planner_three_gate=true;c.planner_joint_execution=true;c.planner_policy=policy();
  c.gate_count=3;c.task_sequence={GateShape::Rectangle,GateShape::Rectangle,GateShape::Circle};
  c.gate_search_hold_mode=true;c.preflight_stable_s=c.warmup_duration_s=0.;
  c.max_horizontal_distance_m=20.;c.phase_timeout_s=40.;
  MissionController m(c);Telemetry t;
  t.position_valid=t.preflight_checks_pass=t.vio_sanity_ok=t.estimator_healthy=true;
  t.velocity_valid=t.heading_good_for_control=true;t.dead_reckoning=false;t.y=.2;
  ASSERT_TRUE(m.start(0.));m.update(0.,t);t.armed=true;t.landed=false;
  m.update(.1,t);m.update(.2,t);t.offboard=true;m.update(.3,t);t.z=-1.;m.update(.4,t);
  auto visible=gates(.41);visible.resize(1);
  auto first=check_joint_aperture_execution(path(1),visible,{1},0,.42,policy());
  ASSERT_TRUE(first.plan)<<first.reason;m.submit_joint_plan(std::move(first));
  auto output=m.update(.42,t);ASSERT_EQ(m.state(),MissionState::GateCross);
  unsigned extensions=0;double now=.42;
  for(int step=1;step<=1500 && m.target_epoch()<3;++step) {
    now+=step%2?.017:.024; // Neither timing grid lands exactly on the 80 ms seam.
    t.x=output.target_x;t.y=output.target_y;t.z=output.target_z;
    t.vx=output.target_velocity[0];t.vy=output.target_velocity[1];t.vz=output.target_velocity[2];
    if(step==30 || step==60) {
      auto seam=m.joint_extension_start();ASSERT_TRUE(seam);
      auto observations=gates(now-.01);observations.resize(step==30?2:3);
      std::vector<std::uint8_t> shapes(observations.size(),1);if(step==60)shapes.back()=2;
      auto extension=build_joint_aperture_extension(*seam,observations,shapes,0,now,policy());
      ASSERT_TRUE(extension.plan)<<extension.reason;m.submit_joint_plan(std::move(extension));++extensions;
    }
    output=m.update(now,t);
    ASSERT_FALSE(output.request_arm);ASSERT_FALSE(output.request_land)<<m.reason();
    if(m.target_epoch()<3)ASSERT_EQ(m.state(),MissionState::GateCross)<<m.reason()<<" "<<m.planner_status();
  }
  EXPECT_EQ(extensions,2U);EXPECT_EQ(m.target_epoch(),3U);
  EXPECT_EQ(m.state(),MissionState::SoftDescent)<<m.planner_status();
}

TEST(JointApertureExecution,WholeCurveCanJoinGatesWithDifferentHeights) {
  auto o=gates();const double dz[]={0.,-.6,-.3};
  for(size_t i=0;i<o.size();++i) {
    o[i].target[2]+=dz[i];(*o[i].measured_center)[2]+=dz[i];
    for(auto& p:o[i].polygon)p[2]+=dz[i];
  }
  JointExtensionStart start;start.translation.position={0.,.2,-1.};
  auto result=build_joint_aperture_extension(start,o,{1,1,2},0,10.05,policy());
  ASSERT_TRUE(result.plan)<<result.reason;
  for(double t:result.plan->crossing_times_s)
    EXPECT_GT(result.plan->witness.trajectory().sample_at(t)->translation.velocity[0],.05);
}
