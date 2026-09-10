#include "racing_px4_control/mission_controller.hpp"
#include "racing_px4_control/first_gate_crossing.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <algorithm>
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

void low_first_gate(MissionController& m,Telemetry& t,double now,unsigned sequence) {
  t.gate_shape=GateShape::Rectangle;t.gate_guidance_valid=true;
  t.gate_guidance_observation_shape=GateShape::Rectangle;
  t.gate_guidance_observation_sequence=sequence;t.gate_guidance_age_s=0.;
  t.gate_forward_distance_m=1.5-t.x;t.gate_horizontal_error_m=-t.y;
  t.gate_vertical_error_m=-1.19-t.z;
  auto o=trial_observation(0,now);o.target={1.5,0.,-1.19};
  m.set_planner_observation(o);m.update(now,t);
}
TEST(FirstGateHeightFallback,ConfirmedCrossingFailureOffersBoundedApproach) {
  auto c=first_gate_trial_config();c.planner_first_gate_approach=true;
  MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
  t.z=-.65;t.vz=-.3;
  low_first_gate(m,t,.32,1);low_first_gate(m,t,.38,2);
  auto crossing=m.take_first_gate_request(.38,t);ASSERT_TRUE(crossing);
  ASSERT_FALSE(crossing->approach_only);
  m.submit_first_gate_result(crossing->id,{std::nullopt,"continuous_limits_not_proven:8"});
  low_first_gate(m,t,.50,3);
  auto fallback=m.take_first_gate_request(.50,t);ASSERT_TRUE(fallback);
  EXPECT_TRUE(fallback->approach_only);
  EXPECT_EQ(m.target_epoch(),0U);
}
TEST(FirstGateHeightFallback,ConfirmedLowerGateCapsHeightWhileWorkerIsPending) {
  auto c=first_gate_trial_config();c.planner_first_gate_approach=true;
  MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
  t.z=-.65;t.vz=-.3;
  low_first_gate(m,t,.32,1);low_first_gate(m,t,.38,2);
  auto request=m.take_first_gate_request(.38,t);ASSERT_TRUE(request);
  // No worker result: observing a lower gate must influence the ordinary
  // climb/search target independently of whether any spline can be prepared.
  for(int i=0;i<35;++i) {
    const double now=.40+.02*i;
    t.z=-std::min(1.19,.65+.3*(now-.38));
    low_first_gate(m,t,now,3+i);
    const auto out=m.update(now,t);
    EXPECT_GE(out.target_z,-1.29) << now;
    EXPECT_NE(m.state(),MissionState::GateCross);
    EXPECT_EQ(m.target_epoch(),0U);
  }
}
TEST(FirstGateHeightFallback,DropoutRetainsStopCeilingThroughFirstGateSearch) {
  auto c=first_gate_trial_config();c.planner_first_gate_approach=true;
  MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
  t.z=-.65;t.vz=-.3;
  low_first_gate(m,t,.32,1);low_first_gate(m,t,.38,2);
  m.set_planner_observation(std::nullopt);t.gate_guidance_valid=false;
  bool reached_search=false;
  for(int i=0;i<200;++i) {
    const double now=.40+.02*i;t.gate_guidance_age_s=now-.38;
    const auto out=m.update(now,t);
    EXPECT_GE(out.target_z,-1.29-1e-9) << now;
    EXPECT_NE(m.state(),MissionState::GateCross);EXPECT_EQ(m.target_epoch(),0U);
    reached_search=reached_search || m.state()==MissionState::GateSearchHold;
    const double step=std::clamp(out.target_z-t.z,-.006,.006);
    t.z+=step;t.vz=step/.02;
  }
  EXPECT_TRUE(reached_search);
}
TEST(FirstGateHeightFallback,MissingGateDoesNotCapNormalTakeoff) {
  auto c=first_gate_trial_config();c.planner_first_gate_approach=true;
  MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
  t.z=-.65;t.vz=-.3;
  for(double now:{.32,.5,.7,.9}) {
    const auto out=m.update(now,t);
    EXPECT_NEAR(out.target_z,-1.5,1e-9);
    EXPECT_EQ(m.state(),MissionState::Takeoff);
  }
}
TEST(FirstGateHeightFallback,ResetOrConflictingGateCannotRetainOldHeightCap) {
  for(int fault=0;fault<3;++fault) {
    SCOPED_TRACE(fault);
    auto c=first_gate_trial_config();c.planner_first_gate_approach=true;
    MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
    t.z=-.65;t.vz=-.3;
    low_first_gate(m,t,.32,1);low_first_gate(m,t,.38,2);
    EXPECT_GE(m.update(.39,t).target_z,-1.29);
    if(fault==0) {
      m.set_planner_observation(std::nullopt);m.invalidate_next_gate_hint(.40);
      t.gate_guidance_valid=false;t.gate_guidance_observation_sequence=0;
    } else if(fault==1) {
      auto wrong=trial_observation(0,.40);wrong.track_id=99;wrong.target={1.5,.4,-1.8};
      m.set_planner_observation(wrong);t.gate_guidance_valid=false;
    } else {
      t.gate_shape=GateShape::Circle;t.gate_guidance_observation_shape=GateShape::Circle;
      ++t.gate_guidance_observation_sequence;
    }
    const auto out=m.update(.42,t);
    EXPECT_NEAR(out.target_z,-1.5,1e-9);
    EXPECT_EQ(m.target_epoch(),0U);
  }
}
TEST(FirstGateHeightFallback,FastClimbUsesBrakingRoomWithoutReopeningBlindAscent) {
  auto c=first_gate_trial_config();c.planner_first_gate_approach=true;
  MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
  t.z=-.95;t.vz=-1.01;
  low_first_gate(m,t,.32,1);low_first_gate(m,t,.38,2);
  // Measured upward momentum needs more than the gate+.10 default margin.
  // Do not pretend an immediate stop at the gate height is dynamically possible.
  auto out=m.update(.40,t);EXPECT_NEAR(out.target_z,-1.5,1e-8);
  t.z=-1.05;t.vz=-.45;low_first_gate(m,t,.44,3);
  out=m.update(.46,t);EXPECT_GE(out.target_z,-1.29-1e-9);
  // Once momentum decreases the ceiling tightens; dropout cannot raise it.
  t.gate_guidance_valid=false;t.gate_guidance_age_s=.6;m.set_planner_observation(std::nullopt);
  out=m.update(.60,t);EXPECT_GE(out.target_z,-1.29-1e-9);
}

TEST(FirstGateHeightFallback,AlignmentDropoutRetainsCeiling) {
  auto c=first_gate_trial_config();c.planner_first_gate_approach=true;
  c.gate_alignment_reacquire_timeout_s=.2;c.gate_search_vertical_rate_m_s=.15;
  c.gate_reacquire_vertical_half_span_m=.3;
  MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
  t.z=-.65;t.vz=-.3;
  low_first_gate(m,t,.32,1);low_first_gate(m,t,.38,2);
  t.z=-1.25;t.vz=0.;
  double now=.40;
  for(unsigned i=3;i<50 && m.state()!=MissionState::GateAlign;++i,now+=.02)
    low_first_gate(m,t,now,i);
  ASSERT_EQ(m.state(),MissionState::GateAlign);
  m.set_planner_observation(std::nullopt);t.gate_guidance_valid=false;
  bool searched=false;
  for(int i=0;i<200;++i,now+=.02) {
    t.gate_guidance_age_s=10.;
    auto out=m.update(now,t);
    if(m.state()==MissionState::GateSearchHold) {
      searched=true;EXPECT_GE(out.target_z,-1.29-1e-9);
    }
  }
  EXPECT_TRUE(searched);
}

}
