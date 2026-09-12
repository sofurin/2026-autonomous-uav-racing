#include "racing_px4_control/mission_controller.hpp"
#include "racing_px4_control/first_gate_crossing.hpp"
#include "racing_px4_control/first_gate_approach.hpp"
#include <gtest/gtest.h>
#include <cmath>
namespace {
using namespace racing_px4_control;
Telemetry valid_telemetry()
{
  Telemetry telemetry{};
  telemetry.position_valid = true;
  telemetry.position_age_s = 0.0;
  telemetry.landed = true;
  telemetry.heading = 0.0;
  telemetry.preflight_checks_pass = true;
  telemetry.vio_sanity_ok = true;
  telemetry.estimator_healthy = true;
  telemetry.velocity_valid = true;
  telemetry.heading_good_for_control = true;
  telemetry.dead_reckoning = false;
  return telemetry;
}

void advance_gate_search_to_takeoff(MissionController & mission, Telemetry & telemetry)
{
  ASSERT_TRUE(mission.start(0.0));
  mission.update(0.0, telemetry);
  ASSERT_EQ(mission.state(), MissionState::WaitForArm);
  telemetry.armed = true;
  telemetry.landed = false;
  mission.update(0.1, telemetry);
  ASSERT_EQ(mission.state(), MissionState::Warmup);
  mission.update(0.2, telemetry);
  ASSERT_EQ(mission.state(), MissionState::WaitForOffboard);
  telemetry.offboard = true;
  mission.update(0.3, telemetry);
  ASSERT_EQ(mission.state(), MissionState::Takeoff);
}

MissionConfig planner_trial_config() {
  MissionConfig c;c.allow_mission_start=true;c.allow_arming_command=false;
  c.enable_gate_alignment=true;c.enable_gate_crossing=true;c.enable_planner_three_gate=true;
  c.planner_policy.geometry_verified=true;c.gate_count=3;c.max_horizontal_distance_m=10.;
  c.preflight_stable_s=0.;c.warmup_duration_s=0.;c.hover_duration_s=0.;c.alignment_hold_s=0.;
  c.inter_gate_settle_s=0.;c.post_gate_forward_acquire_s=0.;return c;
}

racing_px4_control::PlannerObservation trial_observation(unsigned epoch,double now) {
  racing_px4_control::PlannerObservation o;
  o.epoch=epoch;o.track_id=epoch+1;o.source_time_s=now;o.complete_frame=true;
  o.error_region_checked=true;o.error_region_nonempty=true;
  o.center_error_m=.02;o.normal_error_rad=.02;o.in_plane_error_rad=.02;
  const double x=1.+2.*epoch;o.target={x,0.,-1.};o.normal={-1.,0.,0.};
  o.polygon={{x,-.4,-1.4},{x,-.4,-.6},{x,.4,-.6},{x,.4,-1.4}};return o;
}

MissionConfig first_gate_trial_config() {
  auto c=planner_trial_config();
  c.gate_search_hold_mode=true;c.planner_first_gate_handoff=true;
  c.planner_policy.allow_controller_aligned_trial=true;
  c.task_sequence={GateShape::Rectangle,GateShape::Rectangle,GateShape::Circle};
  c.takeoff_altitude_m=1.5;c.gate_acquire_hold_s=.06;
  c.planner_policy.maximum_speed_m_s=1.;c.planner_policy.maximum_acceleration_m_s2=1.5;
  c.planner_policy.tracking_allowance_m=.16;
  return c;
}

TEST(FirstGateEvidence,ConflictingOrMissingObservationInvalidatesAlreadyRequestedPlan) {
  for(int fault=0;fault<3;++fault) {
    SCOPED_TRACE(fault);
    auto c=first_gate_trial_config();c.gate_acquire_hold_s=.4;
    MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
    t.z=-1.;t.gate_shape=GateShape::Rectangle;t.gate_guidance_valid=true;
    t.gate_forward_distance_m=1.5;t.gate_vertical_error_m=0.;
    t.gate_guidance_observation_sequence=1;
    auto o=trial_observation(0,.32);o.target={1.5,0.,-1.};
    m.set_planner_observation(o);m.update(.32,t);
    o.source_time_s=.38;t.gate_guidance_observation_sequence=2;
    m.set_planner_observation(o);m.update(.38,t);
    auto r=m.take_first_gate_request(.38,t);ASSERT_TRUE(r);
    auto result=prepare_first_gate_crossing(*r);ASSERT_TRUE(result.witness)<<result.reason;
    // The worker may still be running when evidence becomes invalid.
    if(fault==0)m.set_planner_observation(std::nullopt);
    else {
      auto conflict=o;conflict.source_time_s=.39;
      if(fault==1)conflict.target[1]=.3;
      if(fault==2)conflict.track_id=8;
      m.set_planner_observation(conflict);
    }
    // The original gate is independently reacquired before the old activation
    // time. This must not revive an execution request from before the conflict.
    o.source_time_s=.40;t.gate_guidance_observation_sequence=3;
    m.set_planner_observation(o);m.update(.40,t);
    o.source_time_s=.44;t.gate_guidance_observation_sequence=4;
    m.set_planner_observation(o);m.update(.44,t);
    m.submit_first_gate_result(r->id,std::move(result));
    const auto output=m.update(.48,t);
    EXPECT_NE(m.state(),MissionState::GateCross)<<m.planner_status();
    EXPECT_FALSE(output.planner_trajectory_active);
    EXPECT_EQ(m.target_epoch(),0U);
  }
}

TEST(FirstGateEvidence,RepeatedGuidanceSequenceDoesNotMoveFrozenWorldAnchor) {
  auto c=first_gate_trial_config();c.gate_acquire_hold_s=.4;
  MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
  t.z=-1.;t.vx=.7;t.gate_shape=GateShape::Rectangle;t.gate_guidance_valid=true;
  t.gate_forward_distance_m=1.5;t.gate_vertical_error_m=0.;
  t.gate_guidance_observation_sequence=1;t.gate_guidance_age_s=0.;
  auto o=trial_observation(0,.32);o.target={1.5,0.,-1.};
  m.set_planner_observation(o);m.update(.32,t);
  // Another full image confirms the same world gate. The selected guidance
  // sample remains the original one: only its age and vehicle pose change.
  t.x=.7*.06;t.gate_guidance_age_s=.06;o.source_time_s=.38;
  m.set_planner_observation(o);m.update(.38,t);
  auto r=m.take_first_gate_request(.38,t);ASSERT_TRUE(r);
  auto result=prepare_first_gate_crossing(*r);ASSERT_TRUE(result.witness)<<result.reason;
  m.submit_first_gate_result(r->id,std::move(result));
  t.x=.7*.145;t.gate_guidance_age_s=.145;
  m.update(.465,t);
  // Recomputing the world point from the unchanged body-frame guidance above
  // would move it by .1015 m and falsely discard this consistent gate.
  t.x=.7*.16;t.gate_guidance_age_s=.16;t.gate_guidance_valid=false;
  const auto output=m.update(.48,t);
  EXPECT_EQ(m.state(),MissionState::GateCross)<<m.planner_status();
  EXPECT_TRUE(output.planner_trajectory_active);
  EXPECT_TRUE(output.publish_kinematic_feedforward);
}
TEST(FirstGateEvidence,ProposalChangesKeepPendingPlanButNewRegionMustAdmitItsCrossing) {
  for(bool blocked_region:{false,true}) {
    auto c=first_gate_trial_config();MissionController m{c};auto t=valid_telemetry();
    advance_gate_search_to_takeoff(m,t);
    t.z=-1.;t.gate_shape=GateShape::Rectangle;t.gate_guidance_valid=true;
    t.gate_forward_distance_m=1.;t.gate_vertical_error_m=0.;
    t.gate_guidance_observation_sequence=1;t.gate_guidance_age_s=0.;
    auto o=trial_observation(0,.32);o.measured_center=o.target;
  o.nominal_budget={1,.4,.4,0.,.05};
    m.set_planner_observation(o);m.update(.32,t);
    o.source_time_s=.38;t.gate_guidance_observation_sequence=2;
    m.set_planner_observation(o);m.update(.38,t);
    auto r=m.take_first_gate_request(.38,t);ASSERT_TRUE(r);
    auto result=prepare_first_gate_crossing(*r);ASSERT_TRUE(result.witness)<<result.reason;
    m.submit_first_gate_result(r->id,std::move(result));
    // A new proposal offset alone must not erase two-source identity evidence.
    o.source_time_s=.44;o.target[1]=.26;t.gate_guidance_observation_sequence=3;
    if(blocked_region)for(auto& p:o.polygon)p[1]+=.6;
    m.set_planner_observation(o);m.update(.44,t);
    const auto output=m.update(.48,t);
    EXPECT_EQ(m.state()==MissionState::GateCross,!blocked_region)<<m.planner_status();
    EXPECT_EQ(output.planner_trajectory_active,!blocked_region);
    if(blocked_region)EXPECT_EQ(m.planner_status(),"first_gate_plan_discarded:live_region_excludes_crossing");
  }
}

TEST(FirstGateEvidence,PendingApproachRechecksLatestMeasuredViewBeforeActivation) {
  auto c=first_gate_trial_config();c.planner_first_gate_approach=true;
  MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
  t.z=-1.;t.gate_shape=GateShape::Rectangle;t.gate_guidance_valid=true;
  t.gate_forward_distance_m=2.;t.gate_vertical_error_m=0.;
  t.gate_guidance_observation_sequence=1;t.gate_guidance_age_s=0.;
  auto o=trial_observation(0,.32);o.target[0]=2.;o.measured_center=o.target;
  for(auto& p:o.polygon)p[0]=2.;o.minimum_view_standoff_m=1.4;
  m.set_planner_observation(o);m.update(.32,t);
  auto r=m.take_first_gate_request(.32,t);ASSERT_TRUE(r);ASSERT_TRUE(r->approach_only);
  auto result=prepare_first_gate_approach(*r);ASSERT_TRUE(result.witness)<<result.reason;
  m.submit_first_gate_result(r->id,std::move(result));
  o.source_time_s=.34;o.minimum_view_standoff_m=1.7;
  m.set_planner_observation(o);m.update(.34,t);
  const auto output=m.update(.42,t);
  EXPECT_NE(m.state(),MissionState::FirstGateApproach);
  EXPECT_FALSE(output.planner_trajectory_active);
  EXPECT_EQ(m.planner_status(),"first_gate_plan_discarded:live_view_excludes_approach_endpoint");
}

TEST(FirstGateEvidence,RectangleViewJoinDoesNotDisableExistingCircleApproach) {
  auto c=first_gate_trial_config();c.planner_first_gate_approach=true;c.task_sequence[0]=GateShape::Circle;
  MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
  t.z=-1.;t.gate_shape=GateShape::Circle;t.gate_guidance_valid=true;
  t.gate_forward_distance_m=2.;t.gate_guidance_observation_sequence=1;
  auto o=trial_observation(0,.32);o.target[0]=2.;o.measured_center=o.target;
  for(auto& p:o.polygon)p[0]=2.;
  m.set_planner_observation(o);m.update(.32,t);
  auto r=m.take_first_gate_request(.32,t);ASSERT_TRUE(r)<<m.planner_status();
  EXPECT_TRUE(r->approach_only);
}

TEST(FirstGateEvidence,IndependentRouteExecutesOffCenterAndCountsPlaneCrossing) {
  auto c=first_gate_trial_config();c.planner_policy.allow_controller_aligned_trial=false;
  c.planner_policy.independent_aperture=true;c.planner_policy.geometry_verified=true;
  c.planner_continuous_handoff=true;c.planner_handoff_clearance_m=.25;
  c.planner_policy.post_distance_m=.8;c.gate_cross_max_horizontal_error_m=.12;
  MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
  t.z=-1.;t.y=.30;t.gate_shape=GateShape::Rectangle;t.gate_guidance_valid=true;
  t.gate_forward_distance_m=1.;t.gate_horizontal_error_m=-.30;
  t.gate_guidance_observation_sequence=1;t.gate_guidance_age_s=0.;
  auto o=trial_observation(0,.32);o.measured_center=o.target;
  o.nominal_budget={1,.4,.4,0.,.05};
  o.polygon={{1.,-.7,-1.5},{1.,.7,-1.5},{1.,.7,-.5},{1.,-.7,-.5}};
  m.set_planner_observation(o);m.update(.32,t);
  o.source_time_s=.38;t.gate_guidance_observation_sequence=2;
  m.set_planner_observation(o);m.update(.38,t);
  auto r=m.take_first_gate_request(.38,t);ASSERT_TRUE(r);
  auto result=prepare_first_gate_crossing(*r);ASSERT_TRUE(result.witness)<<result.reason;
  ASSERT_TRUE(result.crossing);EXPECT_NEAR(result.crossing->point[1],.30,1e-5);
  auto path=result.witness->trajectory();m.submit_first_gate_result(r->id,std::move(result));
  m.update(.48,t);ASSERT_EQ(m.state(),MissionState::GateCross)<<m.planner_status();
  t.gate_guidance_valid=false;
  for(double elapsed=.02;elapsed<path.duration_s() && m.target_epoch()==0;elapsed+=.02) {
    auto sample=path.sample_at(elapsed);ASSERT_TRUE(sample);const auto& q=sample->translation;
    t.x=q.position[0];t.y=q.position[1];t.z=q.position[2];
    t.vx=q.velocity[0];t.vy=q.velocity[1];t.vz=q.velocity[2];m.update(.48+elapsed,t);
  }
  EXPECT_EQ(m.target_epoch(),1U)<<m.planner_status();
  EXPECT_NEAR(t.y,.30,1e-5);
}

TEST(FirstGateEvidence,IndependentModeUsesPointOnlyMemoryForApproachNotCrossing) {
  auto c=first_gate_trial_config();c.planner_policy.allow_controller_aligned_trial=false;
  c.planner_policy.independent_aperture=true;c.planner_policy.geometry_verified=true;
  c.planner_continuous_handoff=true;c.planner_handoff_clearance_m=.25;c.planner_policy.post_distance_m=.8;
  c.planner_remembered_handoff=true;c.planner_candidate_approach=true;c.planner_policy.cross_track_feedback=true;
  MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
  t.z=-1.;t.gate_shape=GateShape::Rectangle;t.gate_guidance_valid=true;t.gate_forward_distance_m=1.;
  t.gate_guidance_observation_sequence=1;t.gate_guidance_age_s=0.;
  auto o=trial_observation(0,.32);o.measured_center=o.target;
  o.nominal_budget={1,.4,.4,0.,.05};
  o.polygon={{1.,-.7,-1.5},{1.,.7,-1.5},{1.,.7,-.5},{1.,-.7,-.5}};
  m.set_planner_observation(o);m.update(.32,t);o.source_time_s=.38;t.gate_guidance_observation_sequence=2;
  m.set_planner_observation(o);m.update(.38,t);auto r=m.take_first_gate_request(.38,t);ASSERT_TRUE(r);
  auto result=prepare_first_gate_crossing(*r);ASSERT_TRUE(result.witness)<<result.reason;
  auto path=result.witness->trajectory();m.submit_first_gate_result(r->id,std::move(result));m.update(.48,t);
  ASSERT_EQ(m.state(),MissionState::GateCross);t.gate_guidance_valid=false;
  std::optional<RememberedHandoffRequest> next;
  for(double elapsed=.02;elapsed<path.duration_s() && !next;elapsed+=.02) {
    const double now=.48+elapsed;auto q=path.sample_at(elapsed)->translation;
    t.x=q.position[0];t.y=q.position[1];t.z=q.position[2];t.vx=q.velocity[0];t.vy=q.velocity[1];t.vz=q.velocity[2];
    m.update(now,t);PreviewDetection d;d.shape=1;d.quality=.8;d.gate=trial_observation(1,now-.01);
    d.gate.target={3.,.3,-1.};m.observe_forward_gates(now-.01,now,{d},t);
    if(elapsed>.45)next=m.take_remembered_handoff_request(now,t);
  }
  ASSERT_TRUE(next);EXPECT_TRUE(next->approach_only);
  EXPECT_FALSE(next->next.error_region_nonempty);
}

}

TEST(FirstGateEvidence,BodyEnvelopeDoesNotHandOffBeforeTheWholeBodyClears) {
  auto c=first_gate_trial_config();c.planner_policy.allow_controller_aligned_trial=false;
  c.planner_policy.independent_aperture=true;c.planner_policy.geometry_verified=true;
  c.planner_policy.aperture_body_envelope=true;c.planner_policy.body_attitude_error_rad=.02;c.planner_policy.gate_half_thickness_m=.03;
  c.planner_continuous_handoff=true;c.planner_handoff_clearance_m=.25;
  c.planner_policy.post_distance_m=.8;c.gate_cross_max_horizontal_error_m=.12;
  MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
  t.z=-1.;t.y=.30;t.gate_shape=GateShape::Rectangle;t.gate_guidance_valid=true;
  t.gate_forward_distance_m=1.;t.gate_horizontal_error_m=-.30;
  t.gate_guidance_observation_sequence=1;t.gate_guidance_age_s=0.;
  auto o=trial_observation(0,.32);o.measured_center=o.target;
  o.nominal_budget={1,.4,.4,0.,.05};
  o.polygon={{1.,-.7,-1.5},{1.,.7,-1.5},{1.,.7,-.5},{1.,-.7,-.5}};
  o.opening_region_version=1;o.opening_polygon={{1.,-1.,-1.7},{1.,1.,-1.7},{1.,1.,-.3},{1.,-1.,-.3}};
  m.set_planner_observation(o);m.update(.32,t);
  o.source_time_s=.38;t.gate_guidance_observation_sequence=2;
  m.set_planner_observation(o);m.update(.38,t);
  auto r=m.take_first_gate_request(.38,t);ASSERT_TRUE(r);
  auto result=prepare_first_gate_crossing(*r);ASSERT_TRUE(result.witness)<<result.reason;
  ASSERT_TRUE(result.crossing);EXPECT_NEAR(result.crossing->point[1],.30,1e-5);
  const double clearance=result.crossing->body_clearance_m;ASSERT_GT(clearance,.3);
  auto path=result.witness->trajectory();m.submit_first_gate_result(r->id,std::move(result));
  m.update(.48,t);ASSERT_EQ(m.state(),MissionState::GateCross)<<m.planner_status();
  t.gate_guidance_valid=false;
  for(double elapsed=.02;elapsed<path.duration_s() && m.target_epoch()==0;elapsed+=.02) {
    auto sample=path.sample_at(elapsed);ASSERT_TRUE(sample);const auto& q=sample->translation;
    t.x=q.position[0];t.y=q.position[1];t.z=q.position[2];
    t.vx=q.velocity[0];t.vy=q.velocity[1];t.vz=q.velocity[2];m.update(.48+elapsed,t);
    if(t.x-1.<clearance)EXPECT_EQ(m.target_epoch(),0U);
  }
  EXPECT_EQ(m.target_epoch(),1U)<<m.planner_status();
  EXPECT_NEAR(t.y,.30,1e-5);
}
