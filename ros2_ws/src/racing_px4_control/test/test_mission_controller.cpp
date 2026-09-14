#include "racing_px4_control/first_gate_approach.hpp"
#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <random>
#include <sstream>

#include "racing_px4_control/mission_controller.hpp"
#include "data/low_takeoff_214010.hpp"
#include "racing_px4_control/first_gate_crossing.hpp"

namespace
{
using racing_px4_control::MissionConfig;
using racing_px4_control::MissionController;
using racing_px4_control::MissionOutput;
using racing_px4_control::MissionState;
using racing_px4_control::GateShape;
using racing_px4_control::ArenaVertex;
using racing_px4_control::parse_gate_task_sequence;
using racing_px4_control::parse_arena_polygon;
using racing_px4_control::Telemetry;
using racing_px4_control::EstimatorResetCounters;
using racing_px4_control::RelocalizationTracker;
using racing_px4_control::RcLandingSwitch;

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

void advance_gate_alignment_to_align(
  MissionController & mission, Telemetry & telemetry, const double takeoff_altitude_m = 1.0)
{
  const double home_z = telemetry.z;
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
  telemetry.z = home_z - takeoff_altitude_m;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::Hover);
  mission.update(0.5, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);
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

racing_px4_control::FirstGateCrossingRequest climbing_first_gate_request() {
  racing_px4_control::FirstGateCrossingRequest r;
  r.id=1;r.requested_s=1.;r.activation_s=1.1;
  r.observation.epoch=0;r.observation.track_id=1;r.observation.source_time_s=1.;
  r.observation.complete_frame=true;r.observation.target={1.5,0.,-1.};
  r.observation.normal={-1.,0.,0.};
  r.start.position={0.,0.,-.7};r.start.velocity={0.,0.,-.3};
  r.policy.allow_controller_aligned_trial=true;
  r.policy.maximum_speed_m_s=1.;r.policy.maximum_acceleration_m_s2=1.5;
  r.reference.center=r.observation.target;r.reference.direction={1.,0.,0.};
  r.reference.terminal={2.,0.,-1.};
  return r;
}
TEST(FirstGateCrossing, BuildsPassageFromClimbingStateWithoutSettledAdmission) {
  const auto request=climbing_first_gate_request();
  const auto result=racing_px4_control::prepare_first_gate_crossing(request);
  ASSERT_TRUE(result.witness) << result.reason;
  const auto first=result.witness->trajectory().sample_at(0.);
  ASSERT_TRUE(first);
  EXPECT_NEAR(first->translation.velocity[2],-.3,1e-7);
  EXPECT_NEAR(first->translation.position[2],-.7,1e-7);
  EXPECT_GT(result.witness->trajectory().realized_terminal_knot().translation.position[0],1.5);
}
TEST(FirstGateCrossing, RejectsPartialStaleOrWrongEpochWithoutTrialAuthority) {
  for(int fault=0;fault<4;++fault) {
    auto r=climbing_first_gate_request();
    if(fault==0)r.observation.complete_frame=false;
    if(fault==1)r.observation.source_time_s=0.;
    if(fault==2)r.observation.epoch=1;
    if(fault==3)r.policy.allow_controller_aligned_trial=false;
    EXPECT_FALSE(racing_px4_control::prepare_first_gate_crossing(r).witness);
  }
}

TEST(MissionController, DefaultsDoNotPermitArming)
{
  MissionController mission{MissionConfig{}};
  EXPECT_FALSE(mission.start(0.0));
  EXPECT_EQ(mission.state(), MissionState::Standby);
}

TEST(MissionController, ParsesQualificationTaskSequenceAliases)
{
  const auto sequence = parse_gate_task_sequence("obs1, obs2, rectangle, circle");

  ASSERT_EQ(sequence.size(), 4U);
  EXPECT_EQ(sequence[0], GateShape::Rectangle);
  EXPECT_EQ(sequence[1], GateShape::Circle);
  EXPECT_EQ(sequence[2], GateShape::Rectangle);
  EXPECT_EQ(sequence[3], GateShape::Circle);
  EXPECT_THROW(parse_gate_task_sequence("obs3"), std::invalid_argument);

  const auto polygon = parse_arena_polygon(
    std::vector<double>{-1.0, -2.0, 3.0, -2.0, 3.0, 2.0});
  ASSERT_EQ(polygon.size(), 3U);
  EXPECT_DOUBLE_EQ(polygon[1].forward_m, 3.0);
  EXPECT_DOUBLE_EQ(polygon[1].right_m, -2.0);
  EXPECT_THROW(
    parse_arena_polygon(std::vector<double>{0.0, 0.0, 1.0, 1.0}),
    std::invalid_argument);
  EXPECT_THROW(
    parse_arena_polygon(std::vector<double>{0.0, 0.0, 1.0, 0.0, 1.0}),
    std::invalid_argument);
  EXPECT_EQ(parse_arena_polygon(std::string{"[]"}).size(), 0U);
  EXPECT_EQ(
    parse_arena_polygon(std::string{"[-1,-2, 3,-2, 3,2]"}).size(), 3U);
  EXPECT_THROW(
    parse_arena_polygon(std::string{"[0,0, invalid,0, 1,1]"}),
    std::invalid_argument);
}

TEST(MissionController, ManualArmingCanBeRequiredForHardwareFlight)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = false;
  config.warmup_duration_s = 0.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  ASSERT_TRUE(mission.start(0.0));
  mission.update(0.0, telemetry);
  auto output = mission.update(0.1, telemetry);
  ASSERT_EQ(mission.state(), MissionState::WaitForOffboard);
  EXPECT_TRUE(output.request_offboard);

  telemetry.offboard = true;
  output = mission.update(0.2, telemetry);
  ASSERT_EQ(mission.state(), MissionState::WaitForArm);
  EXPECT_FALSE(output.request_arm);

  telemetry.armed = true;
  telemetry.landed = false;
  output = mission.update(0.3, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_TRUE(output.publish_setpoint);
}

TEST(MissionController, RelocalizationTrackerCoalescesResetCountersPerSample)
{
  RelocalizationTracker tracker{};
  tracker.update(EstimatorResetCounters{10, 20, 30, 40, 50}, false);
  EXPECT_EQ(tracker.count(), 0U);

  tracker.update(EstimatorResetCounters{11, 21, 31, 41, 51}, true);
  EXPECT_EQ(tracker.count(), 1U);

  tracker.update(EstimatorResetCounters{13, 22, 32, 42, 52}, true);
  EXPECT_EQ(tracker.count(), 3U);

  tracker.update(EstimatorResetCounters{15, 24, 34, 44, 54}, false);
  tracker.update(EstimatorResetCounters{15, 24, 34, 44, 54}, true);
  EXPECT_EQ(tracker.count(), 3U);
  tracker.reset_count();
  EXPECT_EQ(tracker.count(), 0U);
  tracker.update(EstimatorResetCounters{16, 25, 35, 45, 55}, true);
  EXPECT_EQ(tracker.count(), 1U);

  RelocalizationTracker wrapping{};
  wrapping.update(EstimatorResetCounters{255, 255, 255, 255, 255}, true);
  wrapping.update(EstimatorResetCounters{0, 0, 0, 0, 0}, true);
  EXPECT_EQ(wrapping.count(), 1U);
}

TEST(RcLandingSwitch, RequiresSafePositionAndOnlyTriggersOncePerToggle)
{
  RcLandingSwitch landing_switch{-0.5, 0.5};

  // Starting the process with the switch already down must never initiate landing.
  EXPECT_FALSE(landing_switch.update(-1.0, true, false));
  EXPECT_FALSE(landing_switch.update(-1.0, true, true));

  // A down selection made on the ground must remain latched through takeoff.
  EXPECT_FALSE(landing_switch.update(1.0, true, false));
  EXPECT_FALSE(landing_switch.update(-1.0, true, false));
  EXPECT_FALSE(landing_switch.update(-1.0, true, true));

  // Return up to safe, then a fresh in-flight down toggle triggers once.
  EXPECT_FALSE(landing_switch.update(1.0, true, true));
  EXPECT_TRUE(landing_switch.update(-1.0, true, true));
  EXPECT_FALSE(landing_switch.update(-1.0, true, true));
}

TEST(RcLandingSwitch, IgnoresInvalidRcFrames)
{
  RcLandingSwitch landing_switch{-0.5, 0.5};

  EXPECT_FALSE(landing_switch.update(1.0, true, true));
  EXPECT_FALSE(landing_switch.update(-1.0, false, true));
  EXPECT_TRUE(landing_switch.update(-1.0, true, true));
}

TEST(MissionController, OperatorLandingUsesExistingSoftDescentProfile)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.gate_search_hold_mode = true;
  config.warmup_duration_s = 0.0;
  config.preflight_stable_s = 0.0;
  config.planned_descent_rate_m_s = 0.15;
  config.land_handoff_height_m = 0.10;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.x = 1.25;
  telemetry.y = -0.40;
  telemetry.z = -1.10;
  telemetry.heading = 0.75;

  auto output = mission.request_operator_land(1.0, telemetry);
  ASSERT_EQ(mission.state(), MissionState::SoftDescent);
  EXPECT_TRUE(output.publish_setpoint);
  EXPECT_FALSE(output.request_land);
  EXPECT_DOUBLE_EQ(output.target_x, telemetry.x);
  EXPECT_DOUBLE_EQ(output.target_y, telemetry.y);
  EXPECT_DOUBLE_EQ(output.target_z, telemetry.z);
  EXPECT_DOUBLE_EQ(output.target_yaw, telemetry.heading);

  output = mission.update(2.0, telemetry);
  EXPECT_NEAR(output.target_z, -0.95, 1e-9);
  EXPECT_DOUBLE_EQ(output.target_x, 1.25);
  EXPECT_DOUBLE_EQ(output.target_y, -0.40);
}

TEST(MissionController, OperatorLandingIsIgnoredUntilActuallyAirborne)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  ASSERT_TRUE(mission.start(0.0));
  mission.update(0.0, telemetry);
  const auto state_before = mission.state();
  const auto output = mission.request_operator_land(0.1, telemetry);

  EXPECT_EQ(mission.state(), state_before);
  EXPECT_FALSE(output.request_land);
}

TEST(MissionController, OperatorLandingFallsBackToPx4LandWithoutValidPosition)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.gate_search_hold_mode = true;
  config.warmup_duration_s = 0.0;
  config.preflight_stable_s = 0.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.position_valid = false;
  const auto output = mission.request_operator_land(1.0, telemetry);

  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  EXPECT_TRUE(output.request_land);
}

TEST(MissionController, CompletesNominalMissionInNed)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 1.0;
  config.hover_duration_s = 5.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  ASSERT_TRUE(mission.start(0.0));
  auto output = mission.update(0.0, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Warmup);
  EXPECT_TRUE(output.publish_setpoint);

  output = mission.update(1.1, telemetry);
  EXPECT_EQ(mission.state(), MissionState::WaitForOffboard);
  EXPECT_TRUE(output.request_offboard);

  telemetry.offboard = true;
  output = mission.update(1.2, telemetry);
  EXPECT_EQ(mission.state(), MissionState::WaitForArm);
  EXPECT_TRUE(output.request_arm);

  telemetry.armed = true;
  telemetry.landed = false;
  output = mission.update(1.3, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_NEAR(output.target_z, -1.0, 1e-6);

  telemetry.z = -1.0;
  output = mission.update(2.0, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Hover);

  output = mission.update(7.1, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Forward);
  EXPECT_NEAR(output.target_x, 1.0, 1e-6);
  EXPECT_NEAR(output.target_y, 0.0, 1e-6);

  telemetry.x = 1.0;
  output = mission.update(7.2, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Return);
  EXPECT_NEAR(output.target_x, 0.0, 1e-6);

  telemetry.x = 0.0;
  output = mission.update(7.3, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Landing);
  EXPECT_TRUE(output.request_land);

  telemetry.landed = true;
  telemetry.armed = false;
  mission.update(8.0, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Complete);
}

TEST(MissionController, ForwardUsesCapturedHeading)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  telemetry.x = 4.0;
  telemetry.y = -3.0;
  telemetry.z = 0.2;
  telemetry.heading = M_PI_2;

  ASSERT_TRUE(mission.start(0.0));
  mission.update(0.0, telemetry);
  mission.update(0.1, telemetry);
  telemetry.offboard = true;
  mission.update(0.2, telemetry);
  telemetry.armed = true;
  telemetry.landed = false;
  mission.update(0.3, telemetry);
  telemetry.z = -0.8;
  mission.update(0.4, telemetry);
  const auto output = mission.update(0.5, telemetry);

  ASSERT_EQ(mission.state(), MissionState::Forward);
  EXPECT_NEAR(output.target_x, 4.0, 1e-6);
  EXPECT_NEAR(output.target_y, -2.0, 1e-6);
}

TEST(MissionController, StalePositionWhileArmedRequestsLanding)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  ASSERT_TRUE(mission.start(0.0));
  mission.update(0.0, telemetry);
  mission.update(0.1, telemetry);
  telemetry.offboard = true;
  mission.update(0.2, telemetry);
  telemetry.armed = true;
  telemetry.landed = false;
  mission.update(0.3, telemetry);
  telemetry.position_age_s = config.position_timeout_s + 0.1;

  const auto output = mission.update(0.4, telemetry);
  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  EXPECT_TRUE(output.request_land);
}

TEST(MissionController, GeofenceViolationWhileArmedRequestsLanding)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  ASSERT_TRUE(mission.start(0.0));
  mission.update(0.0, telemetry);
  mission.update(0.1, telemetry);
  telemetry.offboard = true;
  mission.update(0.2, telemetry);
  telemetry.armed = true;
  telemetry.landed = false;
  mission.update(0.3, telemetry);
  telemetry.x = config.max_horizontal_distance_m + 0.1;

  const auto output = mission.update(0.4, telemetry);
  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  EXPECT_TRUE(output.request_land);
}

TEST(MissionController, AbortLandingPreservesTheFirstFailureReason)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  ASSERT_TRUE(mission.start(0.0));
  mission.update(0.0, telemetry);
  mission.update(0.1, telemetry);
  telemetry.offboard = true;
  mission.update(0.2, telemetry);
  telemetry.armed = true;
  telemetry.landed = false;
  mission.update(0.3, telemetry);

  telemetry.x = config.max_horizontal_distance_m + 0.1;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::AbortLanding);
  ASSERT_EQ(mission.reason(), "mission safety boundary exceeded");

  telemetry.vio_sanity_ok = false;
  const auto output = mission.update(0.5, telemetry);
  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  EXPECT_EQ(mission.reason(), "mission safety boundary exceeded");
  EXPECT_TRUE(output.request_land);
}

TEST(MissionController, NonPositiveRadialLimitDisablesOnlyHorizontalBoundary)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.max_horizontal_distance_m = 0.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  ASSERT_TRUE(mission.start(0.0));
  mission.update(0.0, telemetry);
  mission.update(0.1, telemetry);
  telemetry.offboard = true;
  mission.update(0.2, telemetry);
  telemetry.armed = true;
  telemetry.landed = false;
  mission.update(0.3, telemetry);

  telemetry.x = 100.0;
  mission.update(0.4, telemetry);
  EXPECT_NE(mission.state(), MissionState::AbortLanding);

  telemetry.z = -(config.max_altitude_m + 0.1);
  const auto output = mission.update(0.5, telemetry);
  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  EXPECT_TRUE(output.request_land);
}

TEST(MissionController, AbortBeforeArmingNeverRequestsLand)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  ASSERT_TRUE(mission.start(0.0));
  mission.update(0.0, telemetry);

  const auto output = mission.abort(0.1, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Aborted);
  EXPECT_FALSE(output.request_land);
}

TEST(MissionController, GateAlignmentWaitsForRcArmBeforeRequestingOffboard)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = false;
  config.enable_gate_alignment = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  ASSERT_TRUE(mission.start(0.0));
  auto output = mission.update(0.0, telemetry);
  ASSERT_EQ(mission.state(), MissionState::WaitForArm);
  EXPECT_FALSE(output.request_offboard);
  EXPECT_FALSE(output.request_arm);

  output = mission.update(10.0, telemetry);
  EXPECT_EQ(mission.state(), MissionState::WaitForArm);
  EXPECT_FALSE(output.request_offboard);

  telemetry.armed = true;
  telemetry.landed = false;
  output = mission.update(10.1, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Warmup);
  EXPECT_FALSE(output.request_offboard);

  output = mission.update(11.2, telemetry);
  EXPECT_EQ(mission.state(), MissionState::WaitForOffboard);
  EXPECT_TRUE(output.request_offboard);

  telemetry.offboard = true;
  output = mission.update(11.3, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_TRUE(output.publish_setpoint);
}

TEST(MissionController, GateSearchTransitionsToAlignmentAtConfirmedGate)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = false;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 1.6;
  config.gate_search_min_altitude_m = 0.3;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -0.65;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  const auto output = mission.update(0.4, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_TRUE(output.publish_setpoint);
  EXPECT_NEAR(output.target_x, 0.0, 1e-6);
  EXPECT_NEAR(output.target_y, 0.0, 1e-6);
  EXPECT_NEAR(output.target_z, -0.65, 1e-6);
  EXPECT_FALSE(output.request_land);

  telemetry.z = -0.70;
  telemetry.gate_guidance_valid = false;
  const auto held = mission.update(0.5, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_NEAR(held.target_z, -0.65, 1e-6);
}

TEST(MissionController, FirstGateTakeoffHoldsSafeAltitudeWhileConfirmingGuidance)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.gate_search_min_altitude_m = 1.0;
  config.gate_acquire_hold_s = 0.4;
  config.gate_acquire_evidence_window_s = 0.6;
  config.gate_acquire_min_observations = 4;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.5;
  telemetry.z = -0.99;
  const auto below_minimum = mission.update(0.35, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_NEAR(below_minimum.target_z, -1.5, 1e-6);

  telemetry.z = -1.06;
  const auto candidate = mission.update(0.4, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_TRUE(candidate.publish_setpoint);
  EXPECT_NEAR(candidate.target_z, -1.06, 1e-6);
  EXPECT_NEAR(candidate.target_x, 0.0, 1e-6);
  EXPECT_NEAR(candidate.target_y, 0.0, 1e-6);
  EXPECT_NEAR(candidate.target_yaw, 0.0, 1e-6);

  mission.update(0.5, telemetry);
  mission.update(0.6, telemetry);
  // Four observations over the recorded 0.398 s window still do not satisfy
  // the existing 0.4 s confirmation hold, but must not command a climb away.
  const auto still_confirming = mission.update(0.798, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_NEAR(still_confirming.target_z, -1.06, 1e-6);

  mission.update(0.81, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

void follow_capture_reference(const MissionOutput & output, Telemetry & telemetry)
{
  telemetry.x = output.target_x;
  telemetry.y = output.target_y;
  if (output.publish_kinematic_feedforward) {
    telemetry.z = output.target_z;
    telemetry.vx = output.target_velocity[0];
    telemetry.vy = output.target_velocity[1];
    telemetry.vz = output.target_velocity[2];
  } else {
    // Position-only lift-off must not teleport the test aircraft to its target.
    telemetry.vz = std::clamp((output.target_z - telemetry.z) / .02, -.3, .3);
    telemetry.z += telemetry.vz * .02;
    telemetry.vx = telemetry.vy = 0.;
  }
}

double climb_to_first_gate_view(MissionController & mission, Telemetry & telemetry)
{
  advance_gate_search_to_takeoff(mission, telemetry);
  for (int tick = 1; tick < 600; ++tick) {
    const double now = .3 + tick * .02;
    const auto output = mission.update(now, telemetry);
    follow_capture_reference(output, telemetry);
    if (telemetry.z <= -.90) {return now;}
  }
  ADD_FAILURE() << "did not reach first gate view";
  return 0.;
}

MissionOutput step_first_gate_view(
  MissionController & mission, Telemetry & telemetry, double & now, const double center_z = -1.21)
{
  now += .02;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.;
  telemetry.gate_forward_distance_m = 2.;
  telemetry.gate_vertical_error_m = center_z - telemetry.z;
  ++telemetry.gate_guidance_observation_sequence;
  const auto output = mission.update(now, telemetry);
  follow_capture_reference(output, telemetry);
  return output;
}

TEST(MissionController, RecordedLowTakeoffKeepsLegacyClimbUntilCaptureStarts)
{
  MissionConfig config{};
  config.allow_mission_start = config.enable_gate_alignment = config.gate_search_hold_mode = true;
  config.preflight_stable_s = config.warmup_duration_s = 0.;
  config.takeoff_altitude_m = 1.5;
  MissionController legacy{config};
  config.smooth_first_gate_capture = true;
  MissionController candidate{config};
  auto telemetry = valid_telemetry();
  advance_gate_search_to_takeoff(legacy, telemetry);
  telemetry = valid_telemetry();
  advance_gate_search_to_takeoff(candidate, telemetry);
  for (const auto & sample : low_takeoff_samples) {
    SCOPED_TRACE(sample.t);
    telemetry.x = sample.x; telemetry.y = sample.y; telemetry.z = sample.z;
    telemetry.vx = sample.vx; telemetry.vy = sample.vy; telemetry.vz = sample.vz;
    telemetry.landed = sample.landed;
    const auto previous = legacy.update(.3 + sample.t, telemetry);
    const auto fixed = candidate.update(.3 + sample.t, telemetry);
    ASSERT_EQ(candidate.state(), MissionState::Takeoff) << candidate.reason();
    ASSERT_NE(candidate.planner_status(), "first_gate_tracking_braking");
    EXPECT_FALSE(fixed.request_land);
    EXPECT_FALSE(fixed.publish_kinematic_feedforward);
    EXPECT_DOUBLE_EQ(fixed.target_z, previous.target_z);
    EXPECT_DOUBLE_EQ(fixed.target_x, previous.target_x);
    EXPECT_DOUBLE_EQ(fixed.target_y, previous.target_y);
  }
}

TEST(MissionController, BasicLiftOffStillHonorsFlightSafetyAndTimeout)
{
  for (int fault = 0; fault < 3; ++fault) {
    MissionConfig config{};
    config.allow_mission_start = config.enable_gate_alignment = config.gate_search_hold_mode = true;
    config.smooth_first_gate_capture = true;
    config.preflight_stable_s = config.warmup_duration_s = 0.;
    config.phase_timeout_s = 3.;
    MissionController mission{config};
    auto telemetry = valid_telemetry();
    advance_gate_search_to_takeoff(mission, telemetry);
    telemetry.z = -.1;
    if (fault == 0) {telemetry.vio_sanity_ok = false;}
    if (fault == 1) {telemetry.position_valid = false;}
    const auto output = mission.update(fault == 2 ? 3.31 : .4, telemetry);
    EXPECT_TRUE(output.request_land);
    EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  }
}

TEST(MissionController, InitialClimbToleratesLiftoffDelayAndPersistentResponseLag)
{
  for (const double delay : {.8, 1.5}) {
    MissionConfig config{};
    config.allow_mission_start = config.enable_gate_alignment = config.gate_search_hold_mode = true;
    config.smooth_first_gate_capture = true;
    config.preflight_stable_s = config.warmup_duration_s = 0.;
    config.takeoff_altitude_m = 1.5;
    MissionController mission{config};
    auto telemetry = valid_telemetry();
    advance_gate_search_to_takeoff(mission, telemetry);
    MissionOutput command = mission.update(.3, telemetry);
    double reached_at = 0.;
    for (int tick = 1; tick <= 600; ++tick) {
      const double elapsed = tick * .02;
      // A deliberately simple, non-ideal plant: motor delay, acceleration
      // limit and velocity response lag. This is not a PX4 flight simulator.
      telemetry.landed = elapsed < delay;
      if (!telemetry.landed) {
        const double feedforward = command.publish_kinematic_feedforward ? command.target_velocity[2] : 0.;
        const double wanted = std::clamp(1.2 * (command.target_z - telemetry.z) + feedforward, -.65, .65);
        telemetry.vz += std::clamp((wanted - telemetry.vz) * .02 / .35, -.9 * .02, .9 * .02);
        telemetry.z += telemetry.vz * .02;
      }
      command = mission.update(.3 + elapsed, telemetry);
      ASSERT_FALSE(command.request_land) << mission.reason();
      ASSERT_NE(mission.planner_status(), "first_gate_tracking_braking");
      if (mission.state() == MissionState::GateSearchHold) {reached_at = elapsed; break;}
    }
    EXPECT_GT(reached_at, delay);
    EXPECT_LT(reached_at, 10.);
    EXPECT_LE(telemetry.z, -1.45);
  }
}

TEST(MissionController, DelayedLiftoffStillHandsMeasuredClimbToFirstGateCapture)
{
  for (const double delay : {.8, 1.5}) {
    MissionConfig config{};
    config.allow_mission_start = config.enable_gate_alignment = config.gate_search_hold_mode = true;
    config.smooth_first_gate_capture = true;
    config.preflight_stable_s = config.warmup_duration_s = 0.;
    config.takeoff_altitude_m = 1.5;
    config.gate_acquire_hold_s = .4;
    MissionController mission{config};
    auto telemetry = valid_telemetry();
    advance_gate_search_to_takeoff(mission, telemetry);
    MissionOutput command = mission.update(.3, telemetry);
    double reached_at = 0.;
    bool captured = false;
    for (int tick = 1; tick <= 600; ++tick) {
      const double elapsed = tick * .02;
      // A deliberately simple, non-ideal plant: motor delay, acceleration
      // limit and velocity response lag. This is not a PX4 flight simulator.
      telemetry.landed = elapsed < delay;
      if (!telemetry.landed) {
        const double feedforward = command.publish_kinematic_feedforward ? command.target_velocity[2] : 0.;
        const double wanted = std::clamp(1.2 * (command.target_z - telemetry.z) + feedforward, -.65, .65);
        telemetry.vz += std::clamp((wanted - telemetry.vz) * .02 / .35, -.9 * .02, .9 * .02);
        telemetry.z += telemetry.vz * .02;
      }
      telemetry.gate_guidance_valid = telemetry.z <= -.90;
      telemetry.gate_guidance_age_s = telemetry.gate_guidance_valid ? 0. : 1.;
      telemetry.gate_forward_distance_m = 2.;
      telemetry.gate_vertical_error_m = -1.21 - telemetry.z;
      if (telemetry.gate_guidance_valid) {++telemetry.gate_guidance_observation_sequence;}
      command = mission.update(.3 + elapsed, telemetry);
      captured = captured || mission.planner_status() == "first_gate_capture_executing";
      EXPECT_GE(telemetry.z, -config.max_altitude_m);

      ASSERT_FALSE(command.request_land) << mission.reason();

      if (mission.state() == MissionState::GateAlign) {reached_at = elapsed; break;}
    }
    EXPECT_GT(reached_at, delay);
    EXPECT_LT(reached_at, 10.);
    EXPECT_TRUE(captured);
    EXPECT_NEAR(telemetry.z, -1.21, .12);
  }
}

TEST(MissionController, FirstGateCaptureDoesNotFreezeHeightFromOneFrame)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.smooth_first_gate_capture = true;
  config.preflight_stable_s = config.warmup_duration_s = 0.;
  config.takeoff_altitude_m = 1.5;
  config.gate_acquire_hold_s = .4;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  double now = climb_to_first_gate_view(mission, telemetry);
  step_first_gate_view(mission, telemetry, now, -1.0);  // One incorrect height.
  EXPECT_NE(mission.planner_status(), "first_gate_capture_executing");
  for (int i = 0; i < 2; ++i) {
    step_first_gate_view(mission, telemetry, now);
    EXPECT_NE(mission.planner_status(), "first_gate_capture_executing");
  }
  step_first_gate_view(mission, telemetry, now);
  step_first_gate_view(mission, telemetry, now);
  EXPECT_EQ(mission.planner_status(), "first_gate_capture_executing");
}

TEST(MissionController, FirstGateCaptureBrakesReferenceWhileAircraftLagsThenResumes)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.smooth_first_gate_capture = true;
  config.preflight_stable_s = config.warmup_duration_s = 0.;
  config.takeoff_altitude_m = 1.5;
  config.gate_acquire_hold_s = .4;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  advance_gate_search_to_takeoff(mission, telemetry);
  MissionOutput output{};
  double stalled_since = -1.;
  double peak_error = 0.;
  for (int tick = 1; tick < 700; ++tick) {
    const double now = .3 + tick * .02;
    if (mission.planner_status() == "first_gate_capture_executing" &&
      telemetry.z <= -.96 && stalled_since < 0.) {stalled_since = now;}
    const bool stalled = stalled_since >= 0. && now - stalled_since < 3.;
    if (!stalled) {
      follow_capture_reference(output, telemetry);
    } else {telemetry.vz = 0.;}
    telemetry.gate_guidance_valid = telemetry.z <= -.9;
    telemetry.gate_forward_distance_m = 2.;
    telemetry.gate_vertical_error_m = -1.21 - telemetry.z;
    const auto previous = output;
    output = mission.update(now, telemetry);
    ASSERT_NE(mission.state(), MissionState::AbortLanding) << mission.reason();
    if (stalled) {
      peak_error = std::max(peak_error, std::abs(output.target_z - telemetry.z));
      EXPECT_LT(std::abs(output.target_z - previous.target_z), .025);
      EXPECT_LT(std::abs(output.target_velocity[2] - previous.target_velocity[2]), .04);
    }
    if (mission.state() == MissionState::GateAlign) {break;}
  }
  EXPECT_GT(stalled_since, 0.);
  EXPECT_LT(peak_error, .23);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_NEAR(output.target_z, -1.21, .015);
}

TEST(MissionController, FirstGateCaptureDoesNotCountRepeatedObservationAsHeightEvidence)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = config.gate_search_hold_mode = config.smooth_first_gate_capture = true;
  config.preflight_stable_s = config.warmup_duration_s = 0.;
  config.takeoff_altitude_m = 1.5;
  config.gate_acquire_hold_s = .4;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  double now = climb_to_first_gate_view(mission, telemetry);
  step_first_gate_view(mission, telemetry, now);
  for (int tick = 0; tick < 5; ++tick) {
    now += .02;
    telemetry.gate_vertical_error_m = -1.21 - telemetry.z;
    // Even with fresh callback ages, one event identity cannot count thrice.
    follow_capture_reference(mission.update(now, telemetry), telemetry);
    EXPECT_NE(mission.planner_status(), "first_gate_capture_executing");
  }
  for (int tick = 0; tick < 3; ++tick) {step_first_gate_view(mission, telemetry, now);}
  EXPECT_EQ(mission.planner_status(), "first_gate_capture_executing");
}

TEST(MissionController, FirstGateTrackingBrakePreservesPositionVelocityAndAccelerationAtSeam)
{
  for (const double vio_ratio : {0., .65}) {
    MissionConfig config{};
    config.allow_mission_start = true;
    config.enable_gate_alignment = config.gate_search_hold_mode = config.smooth_first_gate_capture = true;
    config.preflight_stable_s = config.warmup_duration_s = 0.;
    config.takeoff_altitude_m = 1.5;
    MissionController mission{config};
    auto telemetry = valid_telemetry();
    telemetry.vio_prediction_error_ratio = vio_ratio;
    double now = climb_to_first_gate_view(mission, telemetry);
    for (int i = 0; i < 4; ++i) {step_first_gate_view(mission, telemetry, now);}
    ASSERT_EQ(mission.planner_status(), "first_gate_capture_executing");
    const auto before = mission.update(now, telemetry);
    telemetry.z += .16;
    telemetry.vz = 0.;
    const auto braking = mission.update(now, telemetry);
    ASSERT_EQ(mission.planner_status(), "first_gate_tracking_braking");
    EXPECT_NEAR(braking.target_z, before.target_z, 1e-9);
    EXPECT_NEAR(braking.target_velocity[2], before.target_velocity[2], 1e-9);
    EXPECT_NEAR(braking.target_acceleration[2], before.target_acceleration[2], 1e-9);
  }
}

TEST(MissionController, FirstGateCaptureRejectsOverspeedWithoutThrowingFromUpdate)
{
  MissionConfig config{};
  config.enable_continuous_gate_trajectory = true;
  config.allow_mission_start = true;
  config.enable_gate_alignment = config.gate_search_hold_mode = config.smooth_first_gate_capture = true;
  config.preflight_stable_s = config.warmup_duration_s = 0.;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  ASSERT_TRUE(mission.start(0.));
  mission.update(0., telemetry);
  telemetry.armed = true;
  telemetry.landed = false;
  mission.update(.1, telemetry);
  mission.update(.2, telemetry);
  telemetry.offboard = true;
  telemetry.vz = -1.2;
  MissionOutput output;
  ASSERT_NO_THROW(output = mission.update(.3, telemetry));
  EXPECT_TRUE(output.request_land);
  EXPECT_EQ(mission.reason(), "takeoff trajectory boundary invalid");
}

TEST(MissionController, FirstGateCapturePreservesClimbAndReachesObservedHeight)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.smooth_first_gate_capture = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.gate_acquire_hold_s = 0.4;
  config.gate_acquire_evidence_window_s = 0.6;
  config.gate_acquire_min_observations = 4;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  double now = climb_to_first_gate_view(mission, telemetry);
  const double first_view = now;
  MissionOutput output{};
  for (int i = 0; i < 4; ++i) {output = step_first_gate_view(mission, telemetry, now);}
  ASSERT_TRUE(output.publish_kinematic_feedforward);
  ASSERT_EQ(mission.planner_status(), "first_gate_capture_executing");
  EXPECT_LT(output.target_velocity[2], -.05);
  double previous_z = output.target_z;
  double align_time = 0.0;
  for (int tick = 1; tick <= 200; ++tick) {
    output = step_first_gate_view(mission, telemetry, now);
    ASSERT_NE(mission.state(), MissionState::AbortLanding);
    EXPECT_LE(output.target_z, previous_z + 1e-6);
    EXPECT_GE(output.target_z, -1.24);
    EXPECT_LE(std::abs(output.target_velocity[2]), config.gate_trajectory_max_speed_m_s);
    EXPECT_LE(std::abs(output.target_acceleration[2]), config.gate_trajectory_max_acceleration_m_s2);
    if (mission.state() == MissionState::GateAlign) {
      EXPECT_NEAR(output.target_z, -1.21, 0.015);
      EXPECT_NEAR(telemetry.vz, 0.0, 0.025);
      align_time = now;
      break;
    }
    previous_z = output.target_z;
  }
  EXPECT_GT(align_time - first_view, 0.4);
  EXPECT_LT(align_time - first_view, 2.4);
}

TEST(MissionController, FirstGateCaptureDropoutFinishesFrozenMotionWithoutAuthorizingCrossing)
{
  for (const bool recover : {false, true}) {
    MissionConfig config{};
    config.allow_mission_start = true;
    config.enable_gate_alignment = true;
    config.gate_search_hold_mode = true;
    config.smooth_first_gate_capture = true;
    config.preflight_stable_s = config.warmup_duration_s = 0.0;
    config.takeoff_altitude_m = 1.5;
    config.gate_acquire_hold_s = 0.4;
    config.gate_acquire_dropout_grace_s = 0.15;
    config.gate_acquire_evidence_window_s = 0.6;
    config.gate_acquire_min_observations = 4;
    MissionController mission{config};
    auto telemetry = valid_telemetry();
    double now = climb_to_first_gate_view(mission, telemetry);
    MissionOutput output{};
    for (int i = 0; i < 4; ++i) {output = step_first_gate_view(mission, telemetry, now);}
    const double captured_at = now;
    ASSERT_TRUE(output.publish_kinematic_feedforward);
    for (int tick = 1; tick <= 250 && mission.state() == MissionState::Takeoff; ++tick) {
      telemetry.z = output.target_z;
      telemetry.vz = output.target_velocity[2];
      // Long enough to discard the acquisition candidate; a returning gate
      // must accumulate new evidence while the frozen trajectory finishes.
      telemetry.gate_guidance_valid = recover && tick > 30;
      telemetry.gate_guidance_age_s = telemetry.gate_guidance_valid ? 0.0 : tick * 0.02;
      telemetry.gate_vertical_error_m = -1.21 - telemetry.z;
      const auto previous = output;
      output = mission.update(captured_at + tick * 0.02, telemetry);
      EXPECT_LT(std::abs(output.target_z - previous.target_z), 0.025);
      EXPECT_GE(output.target_z, -1.24);
      EXPECT_NE(mission.state(), MissionState::GateCross);
      EXPECT_FALSE(output.request_land);
    }
    EXPECT_EQ(mission.state(), recover ? MissionState::GateAlign : MissionState::GateSearchHold);
    EXPECT_NEAR(output.target_z, -1.21, 0.015);
  }
}

TEST(MissionController, FirstGateCaptureCannotBypassTimeoutOrFreshEvidence)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.smooth_first_gate_capture = true;
  config.preflight_stable_s = config.warmup_duration_s = 0.0;
  config.phase_timeout_s = 6.0;
  config.gate_acquire_hold_s = 0.4;
  config.task_sequence = {GateShape::Rectangle};
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  double now = climb_to_first_gate_view(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_vertical_error_m = -0.31;
  telemetry.gate_forward_distance_m = 2.;
  telemetry.gate_shape = GateShape::Circle;
  const auto wrong_shape = mission.update(now += .02, telemetry);
  follow_capture_reference(wrong_shape, telemetry);
  EXPECT_NE(mission.planner_status(), "first_gate_capture_executing");
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  telemetry.gate_shape = GateShape::Rectangle;
  telemetry.gate_guidance_age_s = 0.8;
  follow_capture_reference(mission.update(now += .02, telemetry), telemetry);
  EXPECT_NE(mission.planner_status(), "first_gate_capture_executing");
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  telemetry.gate_guidance_age_s = 0.0;
  for (int i = 0; i < 4; ++i) {step_first_gate_view(mission, telemetry, now);}
  // A stuck vehicle cannot remain in capture indefinitely.
  EXPECT_TRUE(mission.update(6.31, telemetry).request_land);
  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
}

TEST(MissionController, FirstGateCaptureRejectsUnboundedBrakingAndInvalidConfiguration)
{
  MissionConfig config{};
  config.enable_continuous_gate_trajectory = true;
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.smooth_first_gate_capture = true;
  config.preflight_stable_s = config.warmup_duration_s = 0.0;
  config.max_altitude_m = 1.3;
  config.gate_acquire_hold_s = 0.4;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  double now = climb_to_first_gate_view(mission, telemetry);
  for (int i = 0; i < 4; ++i) {step_first_gate_view(mission, telemetry, now, -1.15);}
  ASSERT_EQ(mission.planner_status(), "first_gate_capture_executing");
  telemetry.z = -0.4;
  telemetry.vz = -0.8;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_forward_distance_m = 2.0;
  telemetry.gate_vertical_error_m = -0.3;
  const auto output = mission.update(now + .02, telemetry);
  EXPECT_TRUE(output.request_land);  // Large pose jump must not create a new reference seam.
  EXPECT_EQ(mission.state(), MissionState::AbortLanding);

  config.gate_trajectory_max_speed_m_s = 0.0;
  EXPECT_THROW(MissionController{config}, std::invalid_argument);
  config.gate_trajectory_max_speed_m_s = 1.0;
  config.gate_search_min_altitude_m = 1.4;
  EXPECT_THROW(MissionController{config}, std::invalid_argument);
}

TEST(MissionController, FirstGateTakeoffResumesClimbAfterCandidateLoss)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.gate_search_min_altitude_m = 1.0;
  config.gate_acquire_hold_s = 0.4;
  config.gate_acquire_dropout_grace_s = 0.15;
  config.gate_acquire_evidence_window_s = 0.6;
  config.gate_acquire_min_observations = 4;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.06;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.5;
  mission.update(0.4, telemetry);
  mission.update(0.5, telemetry);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.08;
  const auto brief_dropout = mission.update(0.58, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_NEAR(brief_dropout.target_z, -1.06, 1e-6);

  telemetry.gate_guidance_age_s = 0.30;
  const auto lost = mission.update(0.8, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_NEAR(lost.target_z, -1.5, 1e-6);
  EXPECT_NEAR(lost.target_x, 0.0, 1e-6);
  EXPECT_NEAR(lost.target_y, 0.0, 1e-6);
  EXPECT_NEAR(lost.target_yaw, 0.0, 1e-6);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  mission.update(0.9, telemetry);
  const auto reacquiring = mission.update(1.2, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_NEAR(reacquiring.target_z, -1.06, 1e-6);

  // The full hold has elapsed, but only three new observations exist.
  mission.update(1.31, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  mission.update(1.32, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, FirstGateCapturePreservesActiveTakeoffReference)
{
  for (const double vio_ratio : {0.0, 0.65}) {
    MissionConfig config{};
    config.allow_mission_start = true;
    config.enable_gate_alignment = true;
    config.gate_search_hold_mode = true;
    config.enable_continuous_gate_trajectory = true;
    config.smooth_first_gate_capture = true;
    config.preflight_stable_s = config.warmup_duration_s = 0.0;
    config.takeoff_altitude_m = 1.5;
    config.gate_acquire_hold_s = 0.4;
    MissionController mission{config};
    auto telemetry = valid_telemetry();
    telemetry.vio_prediction_error_ratio = vio_ratio;
    advance_gate_search_to_takeoff(mission, telemetry);
    MissionOutput output{};
    int observations = 0;
    for (int tick = 1; tick < 700; ++tick) {
      const double now = 0.3 + tick * 0.02;
      telemetry.gate_guidance_valid = false;
      output = mission.update(now, telemetry);
      telemetry.z = output.target_z;
      telemetry.vz = output.target_velocity[2];
      if (telemetry.z > -0.90) {continue;}
      telemetry.gate_guidance_valid = true;
      telemetry.gate_forward_distance_m = 2.0;
      telemetry.gate_vertical_error_m = -1.21 - telemetry.z;
      // Same-time update isolates the seam from normal reference advancement.
      const auto captured = mission.update(now, telemetry);
      ASSERT_TRUE(captured.publish_kinematic_feedforward);
      EXPECT_NEAR(captured.target_z, output.target_z, 1e-9);
      EXPECT_NEAR(captured.target_velocity[2], output.target_velocity[2], 1e-9);
      EXPECT_NEAR(captured.target_acceleration[2], output.target_acceleration[2], 1e-9);
      if (++observations >= 4) {break;}
    }
    EXPECT_LE(telemetry.z, -0.90) << "takeoff did not reach capture height";
    EXPECT_EQ(mission.planner_status(), "first_gate_capture_executing");
  }
}

TEST(MissionController, FirstGateTakeoffRejectsInvalidWrongShapeAndStaleGuidance)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.gate_search_min_altitude_m = 1.0;
  config.gate_acquire_hold_s = 0.4;
  config.task_sequence = {GateShape::Rectangle};
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.06;
  telemetry.gate_shape = GateShape::Rectangle;
  telemetry.gate_forward_distance_m = 1.5;
  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.0;
  const auto invalid = mission.update(0.4, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_NEAR(invalid.target_z, -1.5, 1e-6);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_shape = GateShape::Circle;
  const auto wrong_shape = mission.update(0.5, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_NEAR(wrong_shape.target_z, -1.5, 1e-6);

  telemetry.gate_shape = GateShape::Rectangle;
  telemetry.gate_guidance_age_s = config.gate_guidance_timeout_s + 0.01;
  const auto stale = mission.update(0.6, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_NEAR(stale.target_z, -1.5, 1e-6);
}

TEST(MissionController, FirstGateTakeoffCandidateHoldCannotExtendPhaseTimeout)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.gate_search_min_altitude_m = 1.0;
  config.phase_timeout_s = 1.0;
  config.gate_acquire_hold_s = 0.4;
  config.gate_acquire_evidence_window_s = 0.1;
  config.gate_acquire_min_observations = 4;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.06;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.5;
  // Fresh but sparse evidence never reaches the original observation count.
  // It must not continually restart the Takeoff phase's absolute timeout.
  for (const double now_s : {0.4, 0.6, 0.8, 1.0, 1.2}) {
    const auto held = mission.update(now_s, telemetry);
    EXPECT_EQ(mission.state(), MissionState::Takeoff);
    EXPECT_NEAR(held.target_z, -1.06, 1e-6);
  }

  const auto timed_out = mission.update(1.31, telemetry);
  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  EXPECT_TRUE(timed_out.request_land);
  EXPECT_EQ(mission.reason(), "mission phase timed out");
}

TEST(MissionController, FirstGateTakeoffHoldPausesAndRestartsContinuousTrajectory)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.enable_continuous_gate_trajectory = true;
  config.use_landing_target = true;
  config.landing_forward_offset_m = 0.5;
  config.landing_right_offset_m = 0.25;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.gate_search_min_altitude_m = 1.0;
  config.gate_acquire_hold_s = 0.4;
  config.gate_acquire_dropout_grace_s = 0.15;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.06;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.5;
  const auto held = mission.update(0.4, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_NEAR(held.target_z, -1.06, 1e-6);
  EXPECT_NEAR(held.target_x, 0.0, 1e-6);
  EXPECT_NEAR(held.target_y, 0.0, 1e-6);
  EXPECT_NEAR(held.target_velocity[2], 0.0, 1e-6);
  EXPECT_NEAR(held.target_acceleration[2], 0.0, 1e-6);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.08;
  const auto brief_dropout = mission.update(0.48, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_NEAR(brief_dropout.target_z, -1.06, 1e-6);

  // Resume from the measured pose after the hold, not the old takeoff curve.
  telemetry.z = -1.08;
  telemetry.gate_guidance_age_s = 0.3;
  const auto resumed = mission.update(0.7, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_TRUE(resumed.publish_kinematic_feedforward);
  EXPECT_NEAR(resumed.target_z, -1.08, 1e-6);

  telemetry.gate_guidance_age_s = 0.5;
  const auto climbing = mission.update(0.9, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_LT(climbing.target_z, -1.08);
  EXPECT_GT(climbing.target_z, -1.5);
  EXPECT_LT(climbing.target_velocity[2], 0.0);
}

TEST(MissionController, FirstGateTakeoffKeepsCandidateHoldNearClimbCap)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.gate_search_min_altitude_m = 1.0;
  config.gate_acquire_hold_s = 0.4;
  config.gate_acquire_dropout_grace_s = 0.15;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.44;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.5;
  EXPECT_NEAR(mission.update(0.4, telemetry).target_z, -1.44, 1e-6);
  telemetry.z = -1.46;
  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.08;
  const auto held = mission.update(0.48, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_NEAR(held.target_z, -1.44, 1e-6);
  telemetry.gate_guidance_age_s = 0.3;
  const auto resumed = mission.update(0.7, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);
  EXPECT_NEAR(resumed.target_z, -1.5, 1e-6);
}

TEST(MissionController, GateSearchHoldsAtConfiguredCapWithoutDetection)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 1.6;
  config.gate_search_timeout_s = 2.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.5;
  telemetry.gate_guidance_valid = false;
  const auto output = mission.update(0.4, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);
  EXPECT_TRUE(output.publish_setpoint);
  EXPECT_NEAR(output.target_z, -1.5, 1e-6);
  EXPECT_FALSE(output.request_land);

  const auto timed_out = mission.update(2.5, telemetry);
  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  EXPECT_TRUE(timed_out.request_land);
  EXPECT_EQ(mission.reason(), "gate search timed out without valid guidance");
}

TEST(MissionController, GateSearchAtCapTransitionsToAlignmentWhenGuidanceArrives)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 1.6;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.5;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  const auto aligned = mission.update(0.5, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_NEAR(aligned.target_x, telemetry.x, 1e-6);
  EXPECT_NEAR(aligned.target_y, telemetry.y, 1e-6);
  EXPECT_NEAR(aligned.target_z, telemetry.z, 1e-6);
}

TEST(MissionController, GateSearchRequiresStableGuidanceBeforeAlignment)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 3.0;
  config.gate_acquire_hold_s = 0.4;
  config.gate_acquire_dropout_grace_s = 0.15;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.5;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;

  mission.update(0.4, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);
  mission.update(0.6, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);
  mission.update(0.81, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, GateSearchRequiresEnoughFreshObservations)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 3.0;
  config.gate_acquire_hold_s = 0.4;
  config.gate_acquire_evidence_window_s = 0.6;
  config.gate_acquire_min_observations = 4;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.5;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;

  mission.update(0.4, telemetry);
  mission.update(0.5, telemetry);
  mission.update(0.81, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);

  mission.update(0.82, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, GateSearchCoarselyAdjustsAltitudeBeforeFineAlignment)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.0;
  config.max_altitude_m = 3.0;
  config.gate_acquire_hold_s = 0.0;
  config.gate_acquire_evidence_window_s = 0.6;
  config.gate_acquire_min_observations = 4;
  config.gate_acquire_max_center_drift_m = 0.25;
  config.gate_search_align_vertical_band_m = 0.35;
  config.gate_search_vertical_step_m = 0.10;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.gate_guidance_valid = false;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.5;
  telemetry.gate_vertical_error_m = -0.80;

  const auto first_high_gate_observation = mission.update(0.5, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);
  EXPECT_NEAR(
    first_high_gate_observation.target_z,
    telemetry.z - config.gate_search_vertical_step_m, 1e-6);

  mission.update(0.6, telemetry);
  mission.update(0.7, telemetry);
  mission.update(0.8, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);

  telemetry.gate_vertical_error_m = -0.20;
  const auto vertically_eligible = mission.update(0.9, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_TRUE(vertically_eligible.publish_setpoint);
}

TEST(MissionController, GateSearchCoarselyCentersProvisionalTargetBeforeConfirmation)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.0;
  config.max_altitude_m = 3.0;
  config.gate_acquire_hold_s = 0.0;
  config.gate_acquire_evidence_window_s = 0.6;
  config.gate_acquire_min_observations = 4;
  config.gate_acquire_max_center_drift_m = 0.25;
  config.max_alignment_horizontal_step_m = 0.25;
  config.max_alignment_horizontal_target_speed_m_s = 0.15;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.5;
  telemetry.gate_horizontal_error_m = 1.0;
  telemetry.gate_vertical_error_m = 0.0;

  const auto first = mission.update(0.5, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);
  EXPECT_NEAR(first.target_x, 0.0, 1e-6);
  EXPECT_GT(first.target_y, 0.0);
  EXPECT_LE(first.target_y, 0.15 * 0.1 + 1e-6);

  const auto second = mission.update(0.6, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);
  EXPECT_GT(second.target_y, first.target_y);
  EXPECT_LE(second.target_y - first.target_y, 0.15 * 0.1 + 1e-6);

  telemetry.vio_prediction_error_ratio = 0.85;
  telemetry.vio_prediction_error_age_s = 0.0;
  const auto vio_held = mission.update(0.7, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);
  EXPECT_NEAR(vio_held.target_y, second.target_y, 1e-6);
}

TEST(MissionController, GateSearchKeepsCoarseHorizontalTargetDuringBriefDropout)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.0;
  config.max_altitude_m = 3.0;
  config.gate_acquire_hold_s = 0.0;
  config.gate_acquire_dropout_grace_s = 0.15;
  config.gate_acquire_evidence_window_s = 0.6;
  config.gate_acquire_min_observations = 4;
  config.max_alignment_horizontal_target_speed_m_s = 0.15;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.5;
  telemetry.gate_horizontal_error_m = 1.0;
  const auto coarse = mission.update(0.5, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);
  ASSERT_GT(coarse.target_y, 0.0);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.10;
  const auto held = mission.update(0.6, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);
  EXPECT_NEAR(held.target_x, coarse.target_x, 1e-6);
  EXPECT_NEAR(held.target_y, coarse.target_y, 1e-6);
}

TEST(MissionController, GateSearchKeepsCoarseHeightDuringBriefGuidanceDropout)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.0;
  config.max_altitude_m = 3.0;
  config.gate_acquire_hold_s = 0.0;
  config.gate_acquire_dropout_grace_s = 0.15;
  config.gate_acquire_evidence_window_s = 0.6;
  config.gate_acquire_min_observations = 4;
  config.gate_search_align_vertical_band_m = 0.35;
  config.gate_search_vertical_step_m = 0.10;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.gate_guidance_valid = false;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.5;
  telemetry.gate_vertical_error_m = -0.80;
  const auto coarse = mission.update(0.5, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);
  ASSERT_LT(coarse.target_z, telemetry.z);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.10;
  const auto held = mission.update(0.6, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);
  EXPECT_NEAR(held.target_z, coarse.target_z, 1e-6);
  EXPECT_NEAR(held.target_yaw, coarse.target_yaw, 1e-6);
}

TEST(MissionController, GateSearchDoesNotCatchUpPausedScanAfterDropoutGrace)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.hold_takeoff_yaw = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.max_altitude_m = 3.0;
  config.gate_acquire_dropout_grace_s = 0.15;
  config.gate_acquire_evidence_window_s = 0.6;
  config.gate_acquire_min_observations = 4;
  config.gate_search_vertical_rate_m_s = 0.15;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  mission.update(0.4, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.5;
  const auto coarse = mission.update(0.5, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);
  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.1;
  const auto held = mission.update(0.6, telemetry);
  ASSERT_NEAR(held.target_z, coarse.target_z, 1e-9);
  telemetry.gate_guidance_age_s = 0.2;
  const auto resumed = mission.update(0.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);
  EXPECT_NEAR(held.target_z - resumed.target_z, 0.15 * 0.1, 1e-9);
  EXPECT_NEAR(resumed.target_yaw, held.target_yaw, 1e-9);
  EXPECT_NEAR(resumed.target_x, held.target_x, 1e-9);
  EXPECT_NEAR(resumed.target_y, held.target_y, 1e-9);
}

TEST(MissionController, GateSearchDoesNotCatchUpPausedLateralCorrectionOnNewGuidance)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.gate_acquire_dropout_grace_s = 0.15;
  config.gate_acquire_evidence_window_s = 0.6;
  config.gate_acquire_min_observations = 4;
  config.max_alignment_horizontal_target_speed_m_s = 0.15;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  mission.update(0.4, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.5;
  telemetry.gate_horizontal_error_m = 1.0;
  const auto coarse = mission.update(0.5, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);
  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.1;
  const auto held = mission.update(0.6, telemetry);
  ASSERT_NEAR(held.target_y, coarse.target_y, 1e-9);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  const auto resumed = mission.update(0.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);
  EXPECT_GT(resumed.target_y, held.target_y);
  EXPECT_LE(resumed.target_y - held.target_y, 0.15 * 0.1 + 1e-9);
}

TEST(MissionController, GateSearchCoarselyDescendsTowardLowerGate)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.0;
  config.max_altitude_m = 3.0;
  config.gate_acquire_hold_s = 0.0;
  config.gate_search_align_vertical_band_m = 0.35;
  config.gate_search_vertical_step_m = 0.10;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.5;
  telemetry.gate_vertical_error_m = 0.80;
  const auto coarse = mission.update(0.5, telemetry);

  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);
  EXPECT_NEAR(
    coarse.target_z, telemetry.z + config.gate_search_vertical_step_m, 1e-6);
}

TEST(MissionController, GateSearchCountsValidGuidanceEventsHiddenByLatestInvalidFrame)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 3.0;
  config.gate_acquire_hold_s = 0.0;
  config.gate_acquire_dropout_grace_s = 0.15;
  config.gate_acquire_evidence_window_s = 0.6;
  config.gate_acquire_min_observations = 4;
  config.task_sequence = {GateShape::Rectangle};
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.5;
  telemetry.gate_guidance_valid = false;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);

  for (std::uint64_t sequence = 1; sequence <= 4; ++sequence) {
    telemetry.gate_guidance_observation_sequence = sequence;
    telemetry.gate_guidance_observation_shape = GateShape::Rectangle;
    telemetry.gate_guidance_age_s = 0.03;
    mission.update(0.4 + 0.1 * static_cast<double>(sequence), telemetry);
  }

  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, GateSearchCountsEachGuidanceEventOnlyOnce)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 3.0;
  config.gate_acquire_hold_s = 0.0;
  config.gate_acquire_dropout_grace_s = 0.15;
  config.gate_acquire_evidence_window_s = 0.6;
  config.gate_acquire_min_observations = 4;
  config.task_sequence = {GateShape::Rectangle};
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.5;
  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_observation_sequence = 1;
  telemetry.gate_guidance_observation_shape = GateShape::Rectangle;
  telemetry.gate_guidance_age_s = 0.03;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);

  mission.update(0.5, telemetry);
  mission.update(0.6, telemetry);
  mission.update(0.7, telemetry);
  mission.update(0.8, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);
}

TEST(MissionController, GateSearchRejectsStaleAndWrongShapeGuidanceEvents)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 3.0;
  config.gate_acquire_hold_s = 0.0;
  config.gate_acquire_dropout_grace_s = 0.15;
  config.gate_acquire_evidence_window_s = 0.6;
  config.gate_acquire_min_observations = 4;
  config.task_sequence = {GateShape::Rectangle};
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.5;
  telemetry.gate_guidance_valid = false;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);

  for (std::uint64_t sequence = 1; sequence <= 4; ++sequence) {
    telemetry.gate_guidance_observation_sequence = sequence;
    telemetry.gate_guidance_observation_shape = GateShape::Rectangle;
    telemetry.gate_guidance_age_s = 0.16;
    mission.update(0.4 + 0.1 * static_cast<double>(sequence), telemetry);
  }
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);

  for (std::uint64_t sequence = 5; sequence <= 8; ++sequence) {
    telemetry.gate_guidance_observation_sequence = sequence;
    telemetry.gate_guidance_observation_shape = GateShape::Circle;
    telemetry.gate_guidance_age_s = 0.03;
    mission.update(0.4 + 0.1 * static_cast<double>(sequence), telemetry);
  }
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);
}

TEST(MissionController, GateSearchPrunesExpiredEvidenceDuringBriefDropout)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 3.0;
  config.gate_acquire_hold_s = 0.4;
  config.gate_acquire_dropout_grace_s = 0.15;
  config.gate_acquire_evidence_window_s = 0.3;
  config.gate_acquire_min_observations = 4;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.5;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  mission.update(0.4, telemetry);
  mission.update(0.5, telemetry);
  mission.update(0.6, telemetry);
  mission.update(0.7, telemetry);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.11;
  mission.update(0.81, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);
}

TEST(MissionController, GateSearchRestartsConfirmationAfterCandidateCenterDrift)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 3.0;
  config.gate_acquire_hold_s = 0.4;
  config.gate_acquire_max_center_drift_m = 0.25;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.5;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_horizontal_error_m = 0.0;

  mission.update(0.4, telemetry);
  mission.update(0.6, telemetry);

  telemetry.gate_horizontal_error_m = 0.35;
  mission.update(0.7, telemetry);
  mission.update(0.9, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);

  mission.update(1.11, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, GateSearchFreezesAtFirstCredibleVisualObservation)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 3.0;
  config.gate_acquire_hold_s = 0.4;
  config.gate_search_yaw_amplitude_rad = 1.0;
  config.gate_search_yaw_rate_rad_s = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.5;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);

  const auto scanning = mission.update(0.6, telemetry);
  ASSERT_GT(scanning.target_yaw, telemetry.heading);
  telemetry.heading = scanning.target_yaw;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.5;

  const auto acquiring = mission.update(0.7, telemetry);

  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);
  EXPECT_NEAR(acquiring.target_yaw, telemetry.heading, 1e-6);
  EXPECT_NEAR(acquiring.target_z, telemetry.z, 1e-6);
}

TEST(MissionController, GateSearchToleratesABriefDetectionDropoutAtConfirmation)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 3.0;
  config.gate_acquire_hold_s = 0.4;
  config.gate_acquire_dropout_grace_s = 0.15;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.5;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;

  mission.update(0.4, telemetry);
  mission.update(0.5, telemetry);
  mission.update(0.6, telemetry);
  mission.update(0.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.05;
  mission.update(0.81, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, GateSearchReleasesAnUnconfirmedSpuriousTargetLock)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 3.0;
  config.gate_acquire_hold_s = 0.4;
  config.gate_acquire_dropout_grace_s = 0.15;
  config.active_gate_lock_radius_m = 0.8;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.5;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.2;
  mission.update(0.5, telemetry);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 3.0;
  mission.update(0.6, telemetry);
  mission.update(1.01, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, GateAlignmentFallsBackToVerticalReacquireAfterGuidanceLoss)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 3.0;
  config.gate_search_vertical_min_altitude_m = 1.0;
  config.gate_search_vertical_rate_m_s = 0.2;
  // This test exercises post-alignment vertical reacquisition; keep the
  // initial observation inside the coarse-search handoff band.
  config.gate_search_align_vertical_band_m = 0.6;
  config.gate_alignment_reacquire_timeout_s = 0.8;
  config.gate_reacquire_vertical_half_span_m = 0.25;
  config.gate_search_timeout_s = 20.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.5;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_vertical_error_m = -0.5;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);
  const auto guided = mission.update(0.5, telemetry);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 1.4;
  const auto lost = mission.update(1.9, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);
  EXPECT_LT(guided.target_z, telemetry.z);
  EXPECT_NEAR(lost.target_z, telemetry.z, 1e-6);

  const auto climbing_search = mission.update(3.6, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);
  EXPECT_LT(climbing_search.target_z, lost.target_z);
  const double search_altitude = -climbing_search.target_z;
  EXPECT_GE(search_altitude, config.gate_search_vertical_min_altitude_m);
  EXPECT_LE(search_altitude, config.max_altitude_m);
}

TEST(MissionController, GateReacquisitionStartsLocalWithoutFollowingTinyVerticalNoise)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 3.0;
  config.gate_search_vertical_min_altitude_m = 1.0;
  config.gate_search_vertical_rate_m_s = 0.2;
  config.gate_alignment_reacquire_timeout_s = 0.8;
  config.gate_search_timeout_s = 20.0;
  config.post_gate_local_search_amplitude_rad = 0.25;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.5;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_vertical_error_m = -0.043;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 1.4;
  const auto entered = mission.update(1.9, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);

  const auto observe = mission.update(2.0, telemetry);
  EXPECT_NEAR(observe.target_z, entered.target_z, 1e-6);
  EXPECT_NEAR(observe.target_yaw, entered.target_yaw, 1e-6);

  const auto local_search = mission.update(6.0, telemetry);
  EXPECT_LE(std::abs(local_search.target_yaw - entered.target_yaw), 0.25 + 1e-6);
  EXPECT_LE(-local_search.target_z, 1.80);
  EXPECT_GE(-local_search.target_z, 1.25);
}

TEST(MissionController, PostApproachRealignmentGetsAFullReacquireWindow)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.gate_guidance_timeout_s = 0.5;
  config.gate_alignment_reacquire_timeout_s = 1.0;
  config.gate_approach_standoff_m = 1.0;
  config.gate_approach_tolerance_m = 0.10;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.80;
  telemetry.gate_centered = true;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);
  mission.update(0.6, telemetry);
  mission.update(1.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateApproach);

  telemetry.x = 0.71;
  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.8;
  mission.update(2.0, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);

  telemetry.gate_guidance_age_s = 1.1;
  mission.update(2.3, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);

  telemetry.gate_guidance_age_s = 2.4;
  mission.update(3.6, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);
}

TEST(MissionController, InitialAlignmentHonorsDropoutGraceBeforeReacquisition)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 2.0;
  config.gate_guidance_timeout_s = 0.5;
  config.initial_alignment_guidance_dropout_grace_s = 1.5;
  config.gate_alignment_reacquire_timeout_s = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  mission.update(0.5, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 1.1;
  const auto within_grace = mission.update(1.7, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_TRUE(within_grace.publish_setpoint);

  telemetry.gate_guidance_age_s = 1.6;
  const auto lifecycle_grace = mission.update(2.2, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_TRUE(lifecycle_grace.publish_setpoint);

  telemetry.gate_guidance_age_s = 2.6;
  const auto expired = mission.update(3.2, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);
  EXPECT_TRUE(expired.publish_setpoint);
}

TEST(MissionController, GateSearchDoesNotStopAtGenericWaypointTolerance)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 1.6;
  config.target_tolerance_m = 0.25;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.26;
  const auto climbing = mission.update(0.4, telemetry);

  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_NEAR(climbing.target_z, -1.5, 1e-6);

  telemetry.z = -1.46;
  const auto held = mission.update(0.5, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);
  EXPECT_NEAR(held.target_z, -1.5, 1e-6);
}

TEST(MissionController, GateSearchVioFailureRequestsImmediateLanding)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.vio_sanity_ok = false;
  const auto output = mission.update(0.4, telemetry);

  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  EXPECT_TRUE(output.request_land);
}

TEST(MissionController, GateAlignmentRequiresContinuousHealthyPreflightAfterArming)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = false;
  config.enable_gate_alignment = true;
  config.preflight_stable_s = 2.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  telemetry.preflight_checks_pass = true;
  telemetry.vio_sanity_ok = true;
  telemetry.estimator_healthy = true;
  telemetry.velocity_valid = true;
  telemetry.heading_good_for_control = true;
  telemetry.dead_reckoning = false;

  ASSERT_TRUE(mission.start(0.0));
  mission.update(0.0, telemetry);
  ASSERT_EQ(mission.state(), MissionState::WaitForArm);

  telemetry.armed = true;
  telemetry.landed = false;
  auto output = mission.update(0.1, telemetry);
  EXPECT_EQ(mission.state(), MissionState::WaitForArm);
  EXPECT_FALSE(output.request_offboard);

  telemetry.vio_sanity_ok = false;
  mission.update(1.5, telemetry);
  EXPECT_EQ(mission.state(), MissionState::WaitForArm);

  telemetry.vio_sanity_ok = true;
  mission.update(2.0, telemetry);
  output = mission.update(3.9, telemetry);
  EXPECT_EQ(mission.state(), MissionState::WaitForArm);
  EXPECT_FALSE(output.request_offboard);

  output = mission.update(4.1, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Warmup);
  EXPECT_TRUE(output.publish_setpoint);
}

TEST(MissionController, GateAlignmentRecapturesHomeWhenRcArms)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = false;
  config.enable_gate_alignment = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  ASSERT_TRUE(mission.start(0.0));
  mission.update(0.0, telemetry);
  ASSERT_EQ(mission.state(), MissionState::WaitForArm);

  telemetry.x = 0.6;
  telemetry.y = -0.4;
  telemetry.z = 0.1;
  telemetry.heading = 0.3;
  telemetry.armed = true;
  telemetry.landed = false;
  const auto output = mission.update(10.0, telemetry);

  ASSERT_EQ(mission.state(), MissionState::Warmup);
  EXPECT_TRUE(output.publish_setpoint);
  EXPECT_NEAR(output.target_x, telemetry.x, 1e-6);
  EXPECT_NEAR(output.target_y, telemetry.y, 1e-6);
  EXPECT_NEAR(output.target_z, telemetry.z, 1e-6);
  EXPECT_NEAR(output.target_yaw, telemetry.heading, 1e-6);
}

TEST(MissionController, GateAlignmentMovesOnlyRightAndVerticalInNed)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.preflight_stable_s = 0.0;
  config.alignment_gain = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  telemetry.x = 4.0;
  telemetry.y = -3.0;
  telemetry.z = 0.2;
  telemetry.heading = M_PI_2;

  advance_gate_alignment_to_align(mission, telemetry);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_horizontal_error_m = 0.2;
  telemetry.gate_vertical_error_m = -0.05;
  const auto output = mission.update(0.6, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_TRUE(output.publish_setpoint);
  EXPECT_NEAR(output.target_x, 3.8, 1e-6);
  EXPECT_NEAR(output.target_y, -3.0, 1e-6);
  EXPECT_NEAR(output.target_z, -0.85, 1e-6);
}

TEST(MissionController, GateAlignmentAllowsFlightBagVerticalCorrection)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.preflight_stable_s = 0.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_vertical_error_m = -0.378;
  const auto output = mission.update(0.6, telemetry);

  EXPECT_NEAR(output.target_z, -1.2646, 1e-6);
}

TEST(MissionController, GateAlignmentConvergesAsMeasuredErrorShrinks)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.preflight_stable_s = 0.0;
  config.alignment_gain = 1.0;
  config.max_alignment_horizontal_step_m = 0.25;
  config.max_alignment_vertical_step_m = 0.45;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  telemetry.x = 4.0;
  telemetry.y = -3.0;
  telemetry.z = 0.2;
  telemetry.heading = M_PI_2;

  advance_gate_alignment_to_align(mission, telemetry);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_horizontal_error_m = 0.20;
  telemetry.gate_vertical_error_m = -0.30;
  const auto first = mission.update(0.6, telemetry);

  telemetry.x = 3.90;
  telemetry.z = -0.95;
  telemetry.gate_horizontal_error_m = 0.10;
  telemetry.gate_vertical_error_m = -0.15;
  const auto converging = mission.update(0.7, telemetry);

  EXPECT_NEAR(converging.target_x, first.target_x, 1e-6);
  EXPECT_NEAR(converging.target_y, first.target_y, 1e-6);
  EXPECT_NEAR(converging.target_z, first.target_z, 1e-6);
}

TEST(MissionController, GateAlignmentRejectsAWorldFrameTargetJump)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.active_gate_lock_radius_m = 0.6;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  telemetry.gate_forward_distance_m = 2.0;

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_horizontal_error_m = 0.10;
  const auto locked = mission.update(0.6, telemetry);

  telemetry.gate_horizontal_error_m = 1.0;
  const auto distractor = mission.update(0.7, telemetry);

  EXPECT_NEAR(distractor.target_x, locked.target_x, 1e-6);
  EXPECT_NEAR(distractor.target_y, locked.target_y, 1e-6);
  EXPECT_NEAR(distractor.target_z, locked.target_z, 1e-6);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, GateAlignmentKeepsLockWhileApproachingSameWorldTarget)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.active_gate_lock_radius_m = 0.6;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  telemetry.gate_forward_distance_m = 2.0;

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.x = 0.5;
  telemetry.gate_forward_distance_m = 1.5;
  telemetry.gate_horizontal_error_m = 0.10;
  const auto same_gate = mission.update(0.6, telemetry);

  EXPECT_GT(std::hypot(same_gate.target_x, same_gate.target_y), 0.0);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, GateAlignmentTargetStaysInsideAltitudeBoundary)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.preflight_stable_s = 0.0;
  config.alignment_gain = 1.0;
  config.max_altitude_m = 1.2;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_vertical_error_m = -1.0;
  const auto output = mission.update(0.6, telemetry);

  EXPECT_NEAR(output.target_z, -1.2, 1e-6);
}

TEST(MissionController, GateAlignmentDoesNotAccumulateRepeatedGuidanceFromCurrentPosition)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.preflight_stable_s = 0.0;
  config.alignment_gain = 1.0;
  config.max_alignment_horizontal_step_m = 0.25;
  config.max_alignment_vertical_step_m = 0.10;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  telemetry.x = 4.0;
  telemetry.y = -3.0;
  telemetry.z = 0.2;
  telemetry.heading = M_PI_2;

  advance_gate_alignment_to_align(mission, telemetry);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_horizontal_error_m = 0.25;
  telemetry.gate_vertical_error_m = -0.10;
  const auto first = mission.update(0.6, telemetry);

  telemetry.x = first.target_x;
  telemetry.y = first.target_y;
  telemetry.z = first.target_z;
  const auto repeated = mission.update(0.7, telemetry);

  EXPECT_NEAR(repeated.target_x, first.target_x, 1e-6);
  EXPECT_NEAR(repeated.target_y, first.target_y, 1e-6);
  EXPECT_NEAR(repeated.target_z, first.target_z, 1e-6);
}

TEST(MissionController, GateAlignmentRateLimitsAlternatingTargets)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.preflight_stable_s = 0.0;
  config.active_gate_lock_radius_m = 0.0;
  config.max_alignment_horizontal_target_speed_m_s = 0.15;
  config.max_alignment_vertical_target_speed_m_s = 0.10;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_horizontal_error_m = 1.0;
  telemetry.gate_vertical_error_m = 0.5;
  const auto positive = mission.update(0.6, telemetry);

  EXPECT_NEAR(positive.target_y, 0.015, 1e-6);
  EXPECT_NEAR(positive.target_z, -0.99, 1e-6);

  telemetry.gate_horizontal_error_m = -1.0;
  telemetry.gate_vertical_error_m = -0.5;
  const auto reversed = mission.update(0.7, telemetry);

  EXPECT_NEAR(reversed.target_y, 0.0, 1e-6);
  EXPECT_NEAR(reversed.target_z, -1.0, 1e-6);
}

TEST(MissionController, GateAlignmentHoldsLastTargetWhenGuidanceIsInvalid)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.preflight_stable_s = 0.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_horizontal_error_m = 0.2;
  const auto guided = mission.update(0.6, telemetry);

  telemetry.gate_guidance_valid = false;
  const auto held = mission.update(0.7, telemetry);

  EXPECT_NEAR(held.target_x, guided.target_x, 1e-6);
  EXPECT_NEAR(held.target_y, guided.target_y, 1e-6);
  EXPECT_NEAR(held.target_z, guided.target_z, 1e-6);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, GateAlignmentKeepsCenteredHoldThroughBriefGuidanceDropout)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.preflight_stable_s = 0.0;
  config.gate_guidance_timeout_s = 0.5;
  config.alignment_hold_s = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.3;
  telemetry.gate_centered = false;
  mission.update(0.9, telemetry);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_centered = true;
  mission.update(1.7, telemetry);

  EXPECT_EQ(mission.state(), MissionState::SoftDescent);
}

TEST(MissionController, GateAlignmentResetsCenteredHoldAfterGuidanceTimeout)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.preflight_stable_s = 0.0;
  config.gate_guidance_timeout_s = 0.5;
  config.alignment_hold_s = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.6;
  telemetry.gate_centered = false;
  mission.update(1.2, telemetry);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_centered = true;
  mission.update(1.7, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, GateAlignmentDebouncesOneSafeUncenteredSample)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.5;
  config.alignment_centered_dropout_grace_s = 0.2;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  mission.update(2.0, telemetry);

  telemetry.gate_centered = false;
  mission.update(2.1, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);

  telemetry.gate_centered = true;
  mission.update(2.2, telemetry);
  mission.update(2.3, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateCross);
}

TEST(MissionController, GateAlignmentImmediatelyResetsHoldForUnsafeError)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.5;
  config.alignment_centered_dropout_grace_s = 0.2;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  mission.update(2.0, telemetry);

  telemetry.gate_centered = false;
  telemetry.gate_horizontal_error_m = 0.30;
  mission.update(2.1, telemetry);

  telemetry.gate_centered = true;
  telemetry.gate_horizontal_error_m = 0.0;
  mission.update(2.2, telemetry);
  mission.update(2.4, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, GateAlignmentResetsHoldWhenCenteredDropoutExpires)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.5;
  config.alignment_centered_dropout_grace_s = 0.2;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  mission.update(2.0, telemetry);

  telemetry.gate_centered = false;
  mission.update(2.1, telemetry);

  telemetry.gate_centered = true;
  mission.update(2.4, telemetry);
  mission.update(2.5, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, GateAlignmentAcceptsFiveSafeCenteredSamplesInOneSecond)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.5;
  config.alignment_evidence_window_s = 1.0;
  config.alignment_evidence_min_observations = 5U;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_horizontal_error_m = 0.18;
  telemetry.gate_vertical_error_m = 0.09;

  for (int sample = 0; sample < 9; ++sample) {
    telemetry.gate_centered = sample % 2 == 0;
    mission.update(0.6 + 0.1 * sample, telemetry);
  }

  EXPECT_EQ(mission.state(), MissionState::GateCross);
}

TEST(MissionController, GateAlignmentEvidenceResetsForClearlyUnsafeError)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_evidence_window_s = 1.0;
  config.alignment_evidence_min_observations = 5U;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_horizontal_error_m = 0.18;
  telemetry.gate_vertical_error_m = 0.09;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  mission.update(0.7, telemetry);
  mission.update(0.8, telemetry);
  mission.update(0.9, telemetry);

  telemetry.gate_centered = false;
  telemetry.gate_horizontal_error_m = 0.61;
  mission.update(1.0, telemetry);

  telemetry.gate_centered = true;
  telemetry.gate_horizontal_error_m = 0.18;
  mission.update(1.1, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, GateAlignmentEvidenceResetsForUnsafeSpeed)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_evidence_window_s = 1.0;
  config.alignment_evidence_min_observations = 5U;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_horizontal_error_m = 0.18;
  telemetry.gate_vertical_error_m = 0.09;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  mission.update(0.7, telemetry);
  mission.update(0.8, telemetry);
  mission.update(0.9, telemetry);

  telemetry.vx = 0.20;
  mission.update(1.0, telemetry);

  telemetry.vx = 0.0;
  mission.update(1.1, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, GateAlignmentEvidenceResetsAfterLongGuidanceLoss)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.initial_alignment_guidance_dropout_grace_s = 0.5;
  config.alignment_evidence_window_s = 2.0;
  config.alignment_evidence_min_observations = 5U;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_horizontal_error_m = 0.18;
  telemetry.gate_vertical_error_m = 0.09;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  mission.update(0.7, telemetry);
  mission.update(0.8, telemetry);
  mission.update(0.9, telemetry);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.6;
  telemetry.gate_centered = false;
  mission.update(1.0, telemetry);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_centered = true;
  mission.update(1.1, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, InitialCrossingAlignmentToleratesConfiguredDetectionGaps)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 2.0;
  config.gate_guidance_timeout_s = 0.5;
  config.initial_alignment_guidance_dropout_grace_s = 1.5;
  config.gate_approach_standoff_m = 1.3;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.8;
  telemetry.gate_centered = false;
  mission.update(1.4, telemetry);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_centered = true;
  mission.update(1.8, telemetry);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 1.2;
  telemetry.gate_centered = false;
  mission.update(2.6, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_centered = true;
  const auto crossing = mission.update(2.7, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateCross);
  EXPECT_TRUE(crossing.publish_setpoint);
}

TEST(MissionController, InitialCrossingAlignmentResetsAfterConfiguredDetectionGap)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 2.0;
  config.gate_guidance_timeout_s = 0.5;
  config.initial_alignment_guidance_dropout_grace_s = 1.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 1.6;
  telemetry.gate_centered = false;
  mission.update(2.2, telemetry);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_centered = true;
  mission.update(2.7, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, GateAlignmentIgnoresStaleGuidance)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.preflight_stable_s = 0.0;
  config.gate_guidance_timeout_s = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  const auto initial = mission.update(0.5, telemetry);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.6;
  telemetry.gate_horizontal_error_m = 0.2;
  const auto stale = mission.update(0.6, telemetry);

  EXPECT_NEAR(stale.target_x, initial.target_x, 1e-6);
  EXPECT_NEAR(stale.target_y, initial.target_y, 1e-6);
  EXPECT_NEAR(stale.target_z, initial.target_z, 1e-6);
}

TEST(MissionController, GateAlignmentSoftDescendsBeforeRequestingLand)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.planned_descent_rate_m_s = 0.2;
  config.land_handoff_height_m = 0.1;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);

  auto output = mission.update(1.7, telemetry);

  EXPECT_EQ(mission.state(), MissionState::SoftDescent);
  EXPECT_TRUE(output.publish_setpoint);
  EXPECT_FALSE(output.request_land);
  EXPECT_NEAR(output.target_z, -1.0, 1e-6);

  output = mission.update(3.7, telemetry);
  EXPECT_EQ(mission.state(), MissionState::SoftDescent);
  EXPECT_TRUE(output.publish_setpoint);
  EXPECT_FALSE(output.request_land);
  EXPECT_NEAR(output.target_z, -0.6, 1e-6);

  telemetry.z = -0.1;
  output = mission.update(6.2, telemetry);

  EXPECT_EQ(mission.state(), MissionState::Landing);
  EXPECT_TRUE(output.request_land);
}

TEST(MissionController, DistantGateUsesApproachWaypointBeforeFinalCrossing)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.gate_approach_standoff_m = 1.0;
  config.gate_approach_tolerance_m = 0.10;
  config.gate_cross_clearance_m = 0.50;
  config.gate_cross_max_distance_m = 2.20;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.80;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);

  const auto approach = mission.update(1.7, telemetry);

  ASSERT_EQ(mission.state(), MissionState::GateApproach);
  EXPECT_TRUE(approach.publish_setpoint);
  EXPECT_NEAR(approach.target_x, 0.80, 1e-6);
  EXPECT_NEAR(approach.target_y, 0.0, 1e-6);
  EXPECT_NEAR(approach.target_z, -1.0, 1e-6);

  telemetry.x = 0.71;
  telemetry.gate_forward_distance_m = 1.09;
  const auto realign = mission.update(2.0, telemetry);

  ASSERT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_TRUE(realign.publish_setpoint);
  EXPECT_NEAR(realign.target_x, telemetry.x, 1e-6);

  telemetry.vx = 0.0;
  telemetry.gate_centered = true;
  mission.update(2.1, telemetry);
  const auto crossing = mission.update(3.2, telemetry);

  ASSERT_EQ(mission.state(), MissionState::GateCross);
  EXPECT_NEAR(crossing.target_x, 2.30, 1e-6);
  EXPECT_NEAR(crossing.target_y, 0.0, 1e-6);
  EXPECT_NEAR(crossing.target_z, -1.0, 1e-6);
}

TEST(MissionController, GateApproachRateLimitsVisualCorrectionVectorAndAltitude)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.gate_approach_standoff_m = 1.0;
  config.gate_approach_tolerance_m = 0.10;
  config.max_alignment_horizontal_target_speed_m_s = 0.15;
  config.max_alignment_vertical_target_speed_m_s = 0.10;
  config.active_gate_lock_radius_m = 0.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  telemetry.heading = M_PI_4;

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.80;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  const auto approach = mission.update(1.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateApproach);

  telemetry.gate_horizontal_error_m = 1.0;
  telemetry.gate_vertical_error_m = 0.5;
  const auto corrected = mission.update(1.8, telemetry);

  const double horizontal_delta = std::hypot(
    corrected.target_x - approach.target_x,
    corrected.target_y - approach.target_y);
  EXPECT_NEAR(horizontal_delta, 0.15 * 0.1, 1e-6);
  EXPECT_NEAR(corrected.target_z - approach.target_z, 0.10 * 0.1, 1e-6);

  const double approach_forward_before =
    approach.target_x * std::cos(telemetry.heading) +
    approach.target_y * std::sin(telemetry.heading);
  const double approach_forward_after =
    corrected.target_x * std::cos(telemetry.heading) +
    corrected.target_y * std::sin(telemetry.heading);
  EXPECT_NEAR(approach_forward_after, approach_forward_before, 1e-6);
}

TEST(MissionController, GateApproachStaleGuidanceHoldsAndReacquires)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.gate_approach_standoff_m = 1.0;
  config.gate_approach_tolerance_m = 0.10;
  config.gate_guidance_timeout_s = 0.5;
  config.active_gate_lock_radius_m = 0.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.80;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  const auto approach = mission.update(1.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateApproach);
  ASSERT_GT(approach.target_x, telemetry.x + 0.5);

  telemetry.x = 0.20;
  telemetry.y = -0.10;
  telemetry.z = -1.05;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.6;
  const auto stale = mission.update(1.8, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_NEAR(stale.target_x, telemetry.x, 1e-6);
  EXPECT_NEAR(stale.target_y, telemetry.y, 1e-6);
  EXPECT_NEAR(stale.target_z, telemetry.z, 1e-6);
}

TEST(MissionController, PostApproachAlignmentToleratesBoundedGuidanceDropout)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.gate_guidance_timeout_s = 0.5;
  config.post_approach_guidance_dropout_grace_s = 1.0;
  config.gate_approach_standoff_m = 1.0;
  config.gate_approach_tolerance_m = 0.10;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.80;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  mission.update(1.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateApproach);

  telemetry.x = 0.71;
  telemetry.gate_forward_distance_m = 1.09;
  mission.update(2.0, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);

  telemetry.vx = 0.0;
  telemetry.gate_centered = true;
  mission.update(2.1, telemetry);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.6;
  telemetry.gate_centered = false;
  mission.update(2.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_centered = true;
  const auto crossing = mission.update(3.2, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateCross);
  EXPECT_TRUE(crossing.publish_setpoint);
}

TEST(MissionController, PostApproachAlignmentResetsAfterDropoutGraceExpires)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.gate_guidance_timeout_s = 0.5;
  config.post_approach_guidance_dropout_grace_s = 1.0;
  config.gate_approach_standoff_m = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.80;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  mission.update(1.7, telemetry);

  telemetry.x = 0.71;
  telemetry.gate_forward_distance_m = 1.09;
  mission.update(2.0, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);

  telemetry.vx = 0.0;
  mission.update(2.1, telemetry);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 1.1;
  telemetry.gate_centered = false;
  mission.update(3.2, telemetry);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_centered = true;
  mission.update(3.3, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, GateCrossUsesDedicatedAlongHeadingCompletionTolerance)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.gate_cross_clearance_m = 0.50;
  config.gate_cross_max_distance_m = 2.20;
  config.gate_cross_tolerance_m = 0.10;
  config.gate_approach_standoff_m = 1.70;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.70;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);

  const auto crossing = mission.update(1.7, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateCross);
  EXPECT_TRUE(crossing.publish_setpoint);
  EXPECT_NEAR(crossing.target_x, 2.20, 1e-6);
  EXPECT_NEAR(crossing.target_y, 0.0, 1e-6);
  EXPECT_NEAR(crossing.target_z, -1.0, 1e-6);
  EXPECT_FALSE(crossing.request_land);

  // The generic 0.25 m target tolerance would accept this position.  The
  // crossing-specific 0.10 m progress requirement must not.
  telemetry.x = 1.95;
  telemetry.y = crossing.target_y;
  telemetry.z = crossing.target_z;
  auto after_crossing = mission.update(2.0, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateCross);
  EXPECT_TRUE(after_crossing.publish_setpoint);
  EXPECT_FALSE(after_crossing.request_land);

  telemetry.x = 2.10;
  after_crossing = mission.update(2.1, telemetry);

  EXPECT_EQ(mission.state(), MissionState::SoftDescent);
  EXPECT_TRUE(after_crossing.publish_setpoint);
  EXPECT_NEAR(after_crossing.target_x, crossing.target_x, 1e-6);
  EXPECT_NEAR(after_crossing.target_y, crossing.target_y, 1e-6);
  EXPECT_NEAR(after_crossing.target_z, crossing.target_z, 1e-6);
}

TEST(MissionController, GateCrossRequiresLateralAndVerticalTolerance)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.gate_cross_clearance_m = 0.50;
  config.gate_cross_max_distance_m = 2.20;
  config.gate_cross_tolerance_m = 0.10;
  config.gate_approach_standoff_m = 1.70;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.70;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  mission.update(1.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateCross);

  telemetry.x = 2.10;
  telemetry.y = 0.11;
  telemetry.z = -1.0;
  mission.update(2.0, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateCross);

  telemetry.y = 0.0;
  telemetry.z = -0.89;
  mission.update(2.1, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateCross);

  telemetry.z = -0.90;
  mission.update(2.2, telemetry);
  EXPECT_EQ(mission.state(), MissionState::SoftDescent);
}

TEST(MissionController, GateCrossMeasuredDistanceStartsAtCurrentVehiclePosition)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.gate_cross_clearance_m = 0.50;
  config.gate_cross_max_distance_m = 2.20;
  config.gate_cross_tolerance_m = 0.10;
  config.gate_approach_standoff_m = 1.70;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.70;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);

  // Simulate the vehicle being 0.30 m ahead of the alignment setpoint when
  // the camera measures the 1.70 m gate distance.
  telemetry.x = 0.30;
  const auto crossing = mission.update(1.7, telemetry);

  ASSERT_EQ(mission.state(), MissionState::GateCross);
  EXPECT_NEAR(crossing.target_x, 2.50, 1e-6);
  EXPECT_NEAR(crossing.target_y, 0.0, 1e-6);

  telemetry.x = 2.40;
  mission.update(2.0, telemetry);
  EXPECT_EQ(mission.state(), MissionState::SoftDescent);
}

TEST(MissionController, GateCrossRejectsDistanceBeyondConfiguredMaximum)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.gate_cross_clearance_m = 0.50;
  config.gate_cross_max_distance_m = 2.20;
  config.gate_approach_standoff_m = 2.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.71;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  const auto rejected = mission.update(1.7, telemetry);

  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  EXPECT_TRUE(rejected.request_land);
  EXPECT_EQ(
    mission.reason(), "requested gate crossing distance exceeds configured maximum");
}

TEST(MissionController, GateCrossRejectsPostWaypointOutsideFlightBoundary)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.gate_approach_standoff_m = 1.0;
  config.gate_cross_clearance_m = 0.5;
  config.max_horizontal_distance_m = 1.45;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  const auto rejected = mission.update(0.7, telemetry);

  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  EXPECT_TRUE(rejected.request_land);
  EXPECT_EQ(mission.reason(), "gate crossing target exceeds mission safety boundary");
}

TEST(MissionController, GateCrossWaitsForTightCenteredErrors)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_centered = true;
  telemetry.gate_horizontal_error_m = 0.21;
  mission.update(0.6, telemetry);
  mission.update(1.7, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);

  telemetry.gate_horizontal_error_m = 0.10;
  mission.update(1.8, telemetry);
  mission.update(2.9, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateCross);
}

TEST(MissionController, GateCrossWaitsUntilVehicleIsStable)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_centered = true;
  telemetry.vx = 0.16;
  mission.update(0.6, telemetry);
  mission.update(1.7, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);

  telemetry.vx = 0.0;
  mission.update(1.8, telemetry);
  mission.update(2.9, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateCross);
}

TEST(MissionController, GateCrossRequiresContinuousFreshGuidance)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.gate_guidance_timeout_s = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.3;
  mission.update(0.9, telemetry);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  mission.update(1.7, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);

  mission.update(2.8, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateCross);
}

TEST(MissionController, GateCrossUsesVisualCorrectionsWhileApproachingGate)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.alignment_gain = 0.7;
  config.gate_cross_visual_servo_min_distance_m = 0.65;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  const auto crossing = mission.update(1.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateCross);

  telemetry.x = 0.30;
  telemetry.gate_forward_distance_m = 0.80;
  telemetry.gate_horizontal_error_m = 0.10;
  telemetry.gate_vertical_error_m = -0.05;
  const auto corrected = mission.update(1.8, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateCross);
  EXPECT_NEAR(corrected.target_x, crossing.target_x, 1e-6);
  EXPECT_NEAR(corrected.target_y, 0.07, 1e-6);
  EXPECT_NEAR(corrected.target_z, -1.035, 1e-6);
}

TEST(MissionController, GateCrossFreezesCenterlineInsideVisualServoCutoff)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.gate_cross_visual_servo_min_distance_m = 0.65;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  const auto crossing = mission.update(1.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateCross);

  telemetry.x = 0.30;
  telemetry.gate_forward_distance_m = 0.60;
  telemetry.gate_horizontal_error_m = 0.20;
  telemetry.gate_vertical_error_m = -0.08;
  const auto frozen = mission.update(1.8, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateCross);
  EXPECT_NEAR(frozen.target_x, crossing.target_x, 1e-6);
  EXPECT_NEAR(frozen.target_y, crossing.target_y, 1e-6);
  EXPECT_NEAR(frozen.target_z, crossing.target_z, 1e-6);
}

TEST(MissionController, MultiGateMissionHoldsAtFirstCrossingForNextGate)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.gate_count = 2;
  config.inter_gate_settle_s = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 0.5;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  mission.update(0.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateCross);

  telemetry.x = 1.0;
  const auto hold = mission.update(0.8, telemetry);

  EXPECT_EQ(mission.state(), MissionState::PostGateAcquire);
  EXPECT_TRUE(hold.publish_setpoint);
  EXPECT_NEAR(hold.target_x, 1.0, 1e-6);
  EXPECT_NEAR(hold.target_y, 0.0, 1e-6);
  EXPECT_NEAR(hold.target_z, -1.0, 1e-6);
}

TEST(MissionController, PostGateSearchLooksForwardBeforeStartingYawSweep)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.gate_count = 2;
  config.inter_gate_settle_s = 0.0;
  config.gate_search_timeout_s = 20.0;
  config.gate_search_full_rotation = true;
  config.gate_search_yaw_rate_rad_s = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 0.5;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  mission.update(0.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateCross);

  telemetry.x = 1.0;
  const auto entered_search = mission.update(0.8, telemetry);
  ASSERT_EQ(mission.state(), MissionState::PostGateAcquire);
  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 1.0;
  const auto forward_observation = mission.update(1.8, telemetry);

  EXPECT_NEAR(forward_observation.target_yaw, entered_search.target_yaw, 1e-6);
}

TEST(MissionController, PostGateSearchUsesLocalSweepBeforeFullRotation)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.gate_count = 2;
  config.inter_gate_settle_s = 0.0;
  config.gate_search_timeout_s = 24.0;
  config.gate_search_full_rotation = true;
  config.gate_search_yaw_rate_rad_s = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 0.5;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  mission.update(0.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateCross);
  telemetry.x = 1.0;
  mission.update(0.8, telemetry);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 3.0;
  mission.update(2.31, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);
  const auto local_search = mission.update(3.8, telemetry);
  const double local_sweep_duration_s = 2.0 * std::acos(-1.0) * 0.25 / 0.5;
  const auto wide_search = mission.update(
    2.31 + local_sweep_duration_s + 1.0, telemetry);

  EXPECT_LE(std::abs(local_search.target_yaw), 0.25 + 1e-6);
  EXPECT_NEAR(wide_search.target_yaw, 0.5, 1e-6);
}

TEST(MissionController, MultiGateMissionWaitsForSettledFreshNextObservation)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.gate_count = 2;
  config.inter_gate_settle_s = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 0.5;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  mission.update(0.7, telemetry);
  telemetry.x = 1.0;
  mission.update(0.8, telemetry);
  ASSERT_EQ(mission.state(), MissionState::PostGateAcquire);

  mission.update(1.0, telemetry);
  EXPECT_EQ(mission.state(), MissionState::PostGateAcquire);

  telemetry.gate_guidance_age_s = 0.0;
  mission.update(1.4, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);
}

TEST(MissionController, QualificationTaskSequenceFiltersAndAdvancesGateShape)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.inter_gate_settle_s = 0.0;
  config.task_sequence = {GateShape::Rectangle, GateShape::Circle};
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_shape = GateShape::Circle;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);
  EXPECT_EQ(mission.expected_gate_shape(), GateShape::Rectangle);

  mission.update(0.5, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);

  telemetry.gate_shape = GateShape::Rectangle;
  mission.update(0.6, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);
  telemetry.gate_forward_distance_m = 0.5;
  telemetry.gate_centered = true;
  mission.update(0.7, telemetry);
  mission.update(0.8, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateCross);

  telemetry.x = 1.0;
  mission.update(0.9, telemetry);

  EXPECT_EQ(mission.state(), MissionState::PostGateAcquire);
  EXPECT_EQ(mission.expected_gate_shape(), GateShape::Circle);
  EXPECT_EQ(mission.target_epoch(), 1U);
}

TEST(MissionController, QualificationGateUsesPerLegHeadingForCrossing)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.enable_per_gate_heading = true;
  config.max_gate_heading_step_rad = 1.2;
  config.task_sequence = {GateShape::Rectangle};
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_shape = GateShape::Rectangle;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_horizontal_error_m = std::sqrt(3.0);
  auto alignment = mission.update(0.4, telemetry);

  ASSERT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_NEAR(alignment.target_yaw, 0.0, 1e-6);

  const double desired_heading = std::acos(-1.0) / 3.0;
  const double observed_gate_range = std::hypot(
    telemetry.gate_forward_distance_m, telemetry.gate_horizontal_error_m);
  double commanded_heading = alignment.target_yaw;
  double now_s = 0.5;
  for (std::size_t step = 0; step < 40U; ++step) {
    const double heading_error = std::atan2(
      std::sin(desired_heading - commanded_heading),
      std::cos(desired_heading - commanded_heading));
    if (std::abs(heading_error) <= 1e-6) {
      break;
    }
    telemetry.heading = commanded_heading;
    telemetry.gate_forward_distance_m = observed_gate_range * std::cos(heading_error);
    telemetry.gate_horizontal_error_m = observed_gate_range * std::sin(heading_error);
    telemetry.gate_centered = false;
    commanded_heading = mission.update(now_s, telemetry).target_yaw;
    now_s += 0.1;
  }
  EXPECT_NEAR(commanded_heading, desired_heading, 1e-6);

  telemetry.heading = desired_heading;
  telemetry.x = 0.75;
  telemetry.y = 0.75 * std::sqrt(3.0);
  telemetry.gate_horizontal_error_m = 0.0;
  telemetry.gate_forward_distance_m = 0.5;
  telemetry.gate_centered = true;
  mission.update(now_s, telemetry);
  now_s += 0.1;
  const auto crossing = mission.update(now_s, telemetry);

  ASSERT_EQ(mission.state(), MissionState::GateCross);
  EXPECT_NEAR(crossing.target_yaw, std::acos(-1.0) / 3.0, 1e-6);
  EXPECT_NEAR(crossing.target_y, std::sqrt(3.0) * crossing.target_x, 1e-6);
  EXPECT_GT(crossing.target_x, 0.0);
}

TEST(MissionController, GateAlignmentTurnsTowardVisibleCenterWhenNormalDisagrees)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.enable_per_gate_heading = true;
  config.enable_gate_normal_path = true;
  config.max_gate_heading_step_rad = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.heading = 0.0;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 2.59;
  telemetry.gate_horizontal_error_m = -2.09;
  telemetry.gate_vertical_error_m = -0.08;
  telemetry.gate_normal_valid = true;
  telemetry.gate_normal_age_s = 0.0;
  telemetry.gate_normal_forward = 0.717;
  telemetry.gate_normal_right = 0.695;
  telemetry.gate_normal_down = 0.043;

  const auto alignment = mission.update(0.4, telemetry);

  ASSERT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_NEAR(alignment.target_yaw, 0.0, 1e-6);

  const auto following = mission.update(0.5, telemetry);
  EXPECT_NEAR(following.target_yaw, -0.035, 1e-6);
  EXPECT_LT(following.target_yaw, 0.0);
}

TEST(MissionController, HoldTakeoffYawPreservesLateralAndVerticalAlignment)
{
  EXPECT_FALSE(MissionConfig{}.hold_takeoff_yaw);
  for (const bool hold_yaw : {false, true}) {
    SCOPED_TRACE(hold_yaw);
    MissionConfig config{};
    config.allow_mission_start = true;
    config.allow_arming_command = true;
    config.warmup_duration_s = 0.0;
    config.preflight_stable_s = 0.0;
    config.enable_gate_alignment = true;
    config.enable_gate_crossing = true;
    config.gate_search_hold_mode = true;
    config.enable_per_gate_heading = true;
    config.max_gate_heading_step_rad = 1.0;
    config.hold_takeoff_yaw = hold_yaw;
    MissionController mission{config};
    auto telemetry = valid_telemetry();
    const double takeoff_yaw = 0.4;
    telemetry.heading = takeoff_yaw;
    advance_gate_search_to_takeoff(mission, telemetry);
    telemetry.z = -1.0;
    telemetry.gate_guidance_valid = true;
    telemetry.gate_guidance_age_s = 0.0;
    telemetry.gate_forward_distance_m = 2.0;
    telemetry.gate_horizontal_error_m = 1.0;
    telemetry.gate_vertical_error_m = -0.25;
    mission.update(0.4, telemetry);
    ASSERT_EQ(mission.state(), MissionState::GateAlign);

    MissionOutput output{};
    for (int step = 1; step <= 20; ++step) {
      output = mission.update(0.4 + 0.1 * step, telemetry);
      ASSERT_EQ(mission.state(), MissionState::GateAlign);
      EXPECT_TRUE(output.publish_setpoint);
      if (hold_yaw) {
        EXPECT_NEAR(output.target_yaw, takeoff_yaw, 1e-6);
      }
      const double right_correction =
        -std::sin(takeoff_yaw) * (output.target_x - telemetry.x) +
        std::cos(takeoff_yaw) * (output.target_y - telemetry.y);
      EXPECT_GT(right_correction, 0.01);
      EXPECT_LT(output.target_z, telemetry.z - 0.01);
    }
    if (!hold_yaw) {
      EXPECT_GT(output.target_yaw, takeoff_yaw + 0.1)
        << "Default-off must retain the existing gate-bearing yaw correction";
    }
  }
}

TEST(MissionController, HoldTakeoffYawOverridesBothSearchSweepModes)
{
  for (const bool full_rotation : {false, true}) {
    SCOPED_TRACE(full_rotation);
    MissionConfig config{};
    config.allow_mission_start = true;
    config.allow_arming_command = true;
    config.warmup_duration_s = 0.0;
    config.preflight_stable_s = 0.0;
    config.enable_gate_alignment = true;
    config.enable_gate_crossing = true;
    config.gate_search_hold_mode = true;
    config.hold_takeoff_yaw = true;
    config.gate_search_timeout_s = 20.0;
    config.gate_search_vertical_rate_m_s = 0.15;
    config.gate_search_full_rotation = full_rotation;
    config.gate_search_yaw_amplitude_rad = 1.0;
    config.gate_search_yaw_rate_rad_s = 0.5;
    MissionController mission{config};
    auto telemetry = valid_telemetry();
    const double takeoff_yaw = 0.4;
    telemetry.heading = takeoff_yaw;
    advance_gate_search_to_takeoff(mission, telemetry);
    telemetry.z = -1.0;
    // Heading drift after capture must not redefine the yaw hold reference.
    telemetry.heading = -0.2;
    for (const double now_s : {0.4, 1.4, 3.4, 6.4}) {
      const auto searching = mission.update(now_s, telemetry);
      ASSERT_EQ(mission.state(), MissionState::GateSearchHold);
      EXPECT_TRUE(searching.publish_setpoint);
      EXPECT_NEAR(searching.target_yaw, takeoff_yaw, 1e-6);
      if (now_s > 0.4) {
        EXPECT_LT(searching.target_z, -1.0);
      }
    }
  }
}

TEST(MissionController, HoldTakeoffYawPreservesObliqueGateNormalPathAndPostGateSearch)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.preflight_stable_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.enable_per_gate_heading = true;
  config.enable_gate_normal_path = true;
  config.hold_takeoff_yaw = true;
  config.alignment_hold_s = 0.0;
  config.gate_count = 2;
  config.gate_approach_standoff_m = 0.3;
  config.gate_cross_clearance_m = 0.5;
  config.post_gate_forward_continue_m = 0.3;
  config.post_gate_forward_acquire_s = 0.5;
  config.inter_gate_settle_s = 0.0;
  config.gate_search_timeout_s = 20.0;
  config.gate_search_full_rotation = true;
  config.gate_search_yaw_rate_rad_s = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  const double takeoff_yaw = 0.4;
  const double normal_forward = std::sqrt(3.0) / 2.0;
  const double normal_right = 0.5;
  const double c = std::cos(takeoff_yaw), s = std::sin(takeoff_yaw);
  const double normal_x = c * normal_forward - s * normal_right;
  const double normal_y = s * normal_forward + c * normal_right;
  telemetry.heading = takeoff_yaw;
  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 2.0;
  telemetry.gate_centered = true;
  telemetry.gate_normal_valid = true;
  telemetry.gate_normal_age_s = 0.0;
  telemetry.gate_normal_forward = normal_forward;
  telemetry.gate_normal_right = normal_right;
  const auto alignment = mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_NEAR(alignment.target_yaw, takeoff_yaw, 1e-6);
  mission.update(0.5, telemetry);
  const auto approach = mission.update(0.6, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateApproach);
  EXPECT_NEAR(approach.target_x, 2.0 * c - 0.3 * normal_x, 1e-6);
  EXPECT_NEAR(approach.target_y, 2.0 * s - 0.3 * normal_y, 1e-6);
  EXPECT_NEAR(approach.target_z, -1.0, 1e-6);
  EXPECT_NEAR(approach.target_yaw, takeoff_yaw, 1e-6);

  telemetry.x = approach.target_x;
  telemetry.y = approach.target_y;
  // Same physical center and normal, now seen from the pre-gate waypoint.
  // Its 0.15 m lateral offset remains inside the existing crossing envelope.
  telemetry.gate_forward_distance_m = 0.3 * normal_forward;
  telemetry.gate_horizontal_error_m = 0.3 * normal_right;
  mission.update(0.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);
  mission.update(0.8, telemetry);
  const auto crossing = mission.update(0.9, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateCross);
  EXPECT_NEAR(crossing.target_x, 2.0 * c + 0.5 * normal_x, 1e-6);
  EXPECT_NEAR(crossing.target_y, 2.0 * s + 0.5 * normal_y, 1e-6);
  EXPECT_NEAR(crossing.target_z, -1.0, 1e-6);
  EXPECT_NEAR(crossing.target_yaw, takeoff_yaw, 1e-6);

  telemetry.x = crossing.target_x;
  telemetry.y = crossing.target_y;
  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 1.0;
  const auto acquiring = mission.update(1.0, telemetry);
  ASSERT_EQ(mission.state(), MissionState::PostGateAcquire);
  EXPECT_NEAR(acquiring.target_x, crossing.target_x + 0.3 * normal_x, 1e-6);
  EXPECT_NEAR(acquiring.target_y, crossing.target_y + 0.3 * normal_y, 1e-6);
  EXPECT_NEAR(acquiring.target_yaw, takeoff_yaw, 1e-6);
  telemetry.heading = takeoff_yaw + 0.2;
  const auto observing = mission.update(1.2, telemetry);
  EXPECT_EQ(mission.state(), MissionState::PostGateAcquire);
  EXPECT_NEAR(observing.target_yaw, takeoff_yaw, 1e-6);
  for (const double now_s : {1.6, 2.6, 6.0}) {
    const auto searching = mission.update(now_s, telemetry);
    ASSERT_EQ(mission.state(), MissionState::GateSearchHold);
    EXPECT_NEAR(searching.target_yaw, takeoff_yaw, 1e-6);
  }
}

TEST(MissionController, GateAlignmentYawTargetDoesNotJumpAtVisualAcquisition)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.enable_per_gate_heading = true;
  config.max_gate_heading_step_rad = 1.0;
  config.gate_search_yaw_rate_rad_s = 0.35;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.heading = 0.0;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 2.0;
  telemetry.gate_horizontal_error_m = -2.0;

  const auto acquired = mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_NEAR(acquired.target_yaw, 0.0, 1e-6);

  const auto following = mission.update(0.5, telemetry);
  EXPECT_NEAR(following.target_yaw, -0.035, 1e-6);
}

TEST(MissionController, GateAlignmentYawTargetStartsAtCurrentHeadingAfterSearchRotation)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.enable_per_gate_heading = true;
  config.max_gate_heading_step_rad = 1.0;
  config.gate_search_yaw_rate_rad_s = 0.35;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.heading = 0.4;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 2.0;
  telemetry.gate_horizontal_error_m = -2.0;

  const auto acquired = mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_NEAR(acquired.target_yaw, telemetry.heading, 1e-6);
}

TEST(MissionController, GateAlignmentYawTargetHoldsWhenVioPredictionErrorIsHigh)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.enable_per_gate_heading = true;
  config.max_gate_heading_step_rad = 1.0;
  config.gate_search_yaw_rate_rad_s = 0.35;
  config.vio_search_slowdown_ratio = 0.5;
  config.vio_search_hold_ratio = 0.8;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.heading = 0.0;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 2.0;
  telemetry.gate_horizontal_error_m = -2.0;
  telemetry.vio_prediction_error_ratio = 0.8;
  telemetry.vio_prediction_error_age_s = 0.0;

  const auto acquired = mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_NEAR(acquired.target_yaw, 0.0, 1e-6);

  const auto held = mission.update(0.5, telemetry);
  EXPECT_NEAR(held.target_yaw, 0.0, 1e-6);
}

TEST(MissionController, GateNormalBuildsPreAndPostGateWaypoints)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.enable_per_gate_heading = true;
  config.max_gate_heading_step_rad = 1.0;
  config.gate_approach_standoff_m = 1.0;
  config.gate_cross_clearance_m = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 2.0;
  telemetry.gate_horizontal_error_m = 0.0;
  telemetry.gate_vertical_error_m = 0.0;
  telemetry.gate_normal_valid = true;
  telemetry.gate_normal_age_s = 0.0;
  telemetry.gate_normal_forward = std::sqrt(3.0) / 2.0;
  telemetry.gate_normal_right = 0.5;
  telemetry.gate_normal_down = 0.0;
  const auto alignment = mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_NEAR(alignment.target_yaw, 0.0, 1e-6);

  telemetry.gate_centered = true;
  mission.update(0.5, telemetry);
  const auto pre_gate = mission.update(0.6, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateApproach);
  EXPECT_NEAR(pre_gate.target_x, 2.0 - std::sqrt(3.0) / 2.0, 1e-6);
  EXPECT_NEAR(pre_gate.target_y, -0.5, 1e-6);
  EXPECT_NEAR(pre_gate.target_z, -1.0, 1e-6);

  telemetry.x = pre_gate.target_x;
  telemetry.y = pre_gate.target_y;
  telemetry.z = pre_gate.target_z;
  telemetry.heading = std::acos(-1.0) / 6.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_normal_forward = 1.0;
  telemetry.gate_normal_right = 0.0;
  mission.update(0.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);
  mission.update(0.8, telemetry);
  const auto post_gate = mission.update(0.9, telemetry);

  ASSERT_EQ(mission.state(), MissionState::GateCross);
  EXPECT_NEAR(post_gate.target_x, 2.0 + std::sqrt(3.0) / 4.0, 1e-6);
  EXPECT_NEAR(post_gate.target_y, 0.25, 1e-6);
  EXPECT_NEAR(post_gate.target_z, -1.0, 1e-6);
}

TEST(MissionController, GateNormalCrossingKeepsLongitudinalTargetFixed)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.enable_per_gate_heading = true;
  config.max_gate_heading_step_rad = 1.0;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.gate_approach_standoff_m = 1.0;
  config.gate_cross_clearance_m = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_centered = true;
  telemetry.gate_normal_valid = true;
  telemetry.gate_normal_age_s = 0.0;
  telemetry.gate_normal_forward = 1.0;
  mission.update(0.4, telemetry);
  mission.update(0.5, telemetry);
  const auto crossing = mission.update(0.6, telemetry);

  ASSERT_EQ(mission.state(), MissionState::GateCross);
  ASSERT_NEAR(crossing.target_x, 1.5, 1e-6);

  // A noisy depth update moves the observed center 0.6 m farther away.  Once
  // crossing has started, visual servoing may correct the transverse target,
  // but it must not move the longitudinal post-gate waypoint.
  telemetry.x = 0.5;
  telemetry.gate_forward_distance_m = 1.1;
  const auto corrected = mission.update(0.7, telemetry);

  EXPECT_EQ(mission.state(), MissionState::GateCross);
  EXPECT_NEAR(corrected.target_x, crossing.target_x, 1e-6);
}

TEST(MissionController, TiltedGateNormalCorrectionStaysInsideGatePlane)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.enable_per_gate_heading = true;
  config.max_gate_heading_step_rad = 1.0;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.gate_approach_standoff_m = 1.0;
  config.gate_cross_clearance_m = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  const double normal_forward = std::sqrt(3.0) / 2.0;
  const double normal_right = 0.5;
  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_centered = true;
  telemetry.gate_normal_valid = true;
  telemetry.gate_normal_age_s = 0.0;
  telemetry.gate_normal_forward = normal_forward;
  telemetry.gate_normal_right = normal_right;
  mission.update(0.4, telemetry);
  mission.update(0.5, telemetry);
  const auto crossing = mission.update(0.6, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateCross);

  telemetry.x = 0.2;
  telemetry.y = 0.1;
  telemetry.gate_horizontal_error_m = 0.2;
  const auto corrected = mission.update(0.7, telemetry);

  const double before_longitudinal =
    crossing.target_x * normal_forward + crossing.target_y * normal_right;
  const double after_longitudinal =
    corrected.target_x * normal_forward + corrected.target_y * normal_right;
  EXPECT_NEAR(after_longitudinal, before_longitudinal, 1e-6);
  EXPECT_GT(
    std::hypot(
      corrected.target_x - crossing.target_x,
      corrected.target_y - crossing.target_y),
    0.01);
}

TEST(MissionController, PostGateAcquireContinuesForwardAlongGateNormal)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.gate_count = 2;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.gate_approach_standoff_m = 1.0;
  config.gate_cross_clearance_m = 0.5;
  config.post_gate_forward_continue_m = 0.30;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_centered = true;
  telemetry.gate_normal_valid = true;
  telemetry.gate_normal_age_s = 0.0;
  telemetry.gate_normal_forward = 1.0;
  mission.update(0.4, telemetry);
  mission.update(0.5, telemetry);
  const auto crossing = mission.update(0.6, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateCross);

  telemetry.x = 1.4;
  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 1.0;
  const auto acquiring = mission.update(0.7, telemetry);

  ASSERT_EQ(mission.state(), MissionState::PostGateAcquire);
  EXPECT_NEAR(acquiring.target_x, crossing.target_x + 0.30, 1e-6);
  EXPECT_NEAR(acquiring.target_y, crossing.target_y, 1e-6);
  EXPECT_NEAR(acquiring.target_z, crossing.target_z, 1e-6);
}

TEST(MissionController, PostGateAcquireCoarselyCentersNextProvisionalTarget)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.gate_count = 2;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.gate_approach_standoff_m = 1.0;
  config.gate_cross_clearance_m = 0.5;
  config.inter_gate_settle_s = 0.0;
  config.post_gate_forward_acquire_s = 0.15;
  config.post_gate_forward_continue_m = 0.30;
  config.gate_acquire_evidence_window_s = 0.6;
  config.gate_acquire_min_observations = 4;
  config.max_alignment_horizontal_step_m = 0.25;
  config.max_alignment_horizontal_target_speed_m_s = 0.15;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_centered = true;
  telemetry.gate_normal_valid = true;
  telemetry.gate_normal_age_s = 0.0;
  telemetry.gate_normal_forward = 1.0;
  mission.update(0.4, telemetry);
  mission.update(0.5, telemetry);
  mission.update(0.6, telemetry);
  mission.update(0.7, telemetry);
  mission.update(0.8, telemetry);
  const auto crossing = mission.update(0.9, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateCross);

  telemetry.x = 1.4;
  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 1.0;
  const auto acquiring = mission.update(1.0, telemetry);
  ASSERT_EQ(mission.state(), MissionState::PostGateAcquire);

  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.5;
  telemetry.gate_horizontal_error_m = 1.0;
  telemetry.gate_vertical_error_m = 0.0;
  telemetry.gate_centered = false;
  const auto corrected = mission.update(1.1, telemetry);

  EXPECT_EQ(mission.state(), MissionState::PostGateAcquire);
  EXPECT_NEAR(corrected.target_x, acquiring.target_x, 1e-6);
  EXPECT_GT(corrected.target_y, acquiring.target_y);
  EXPECT_LE(corrected.target_y - acquiring.target_y, 0.15 * 0.1 + 1e-6);

  const auto search = mission.update(1.2, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);
  EXPECT_NEAR(search.target_x, corrected.target_x, 1e-6);
  EXPECT_GT(search.target_y, corrected.target_y);
}

TEST(MissionController, PostGateContinuationFallsBackAtFlightBoundary)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.gate_count = 2;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.gate_approach_standoff_m = 1.0;
  config.gate_cross_clearance_m = 0.5;
  config.post_gate_forward_continue_m = 0.30;
  config.max_horizontal_distance_m = 1.55;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_centered = true;
  telemetry.gate_normal_valid = true;
  telemetry.gate_normal_age_s = 0.0;
  telemetry.gate_normal_forward = 1.0;
  mission.update(0.4, telemetry);
  mission.update(0.5, telemetry);
  const auto crossing = mission.update(0.6, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateCross);

  telemetry.x = 1.4;
  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 1.0;
  const auto acquiring = mission.update(0.7, telemetry);

  ASSERT_EQ(mission.state(), MissionState::PostGateAcquire);
  EXPECT_NEAR(acquiring.target_x, crossing.target_x, 1e-6);
  EXPECT_NEAR(acquiring.target_y, crossing.target_y, 1e-6);
  EXPECT_NEAR(acquiring.target_z, crossing.target_z, 1e-6);
}

TEST(MissionController, ConfirmedGateKeepsAlignmentThroughLifecycleGrace)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.gate_guidance_timeout_s = 0.5;
  config.initial_alignment_guidance_dropout_grace_s = 1.5;
  config.gate_alignment_reacquire_timeout_s = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);
  const auto guided = mission.update(0.5, telemetry);

  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 1.6;
  const auto held = mission.update(2.1, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_NEAR(held.target_x, guided.target_x, 1e-6);
  EXPECT_NEAR(held.target_y, guided.target_y, 1e-6);
  EXPECT_NEAR(held.target_z, guided.target_z, 1e-6);

  telemetry.gate_guidance_age_s = 2.6;
  mission.update(3.1, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold);
}

TEST(MissionController, FreshRejectedRearGateCannotPreventNearGateReacquisition)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.active_gate_lock_radius_m = 0.8;
  config.gate_guidance_timeout_s = 0.5;
  config.initial_alignment_guidance_dropout_grace_s = 1.5;
  config.gate_alignment_reacquire_timeout_s = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.05;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_horizontal_error_m = 0.10;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);
  const auto locked = mission.update(0.5, telemetry);
  ASSERT_GT(locked.target_y, telemetry.y);
  const auto near_gate = mission.target_memory();
  ASSERT_TRUE(near_gate.candidate_valid);
  ASSERT_NEAR(near_gate.candidate_center.x_m, 1.0, 1e-6);
  const auto locked_epoch = mission.target_epoch();

  // These are new, finite, control-valid observations, but their world center
  // is 1 m behind the locked gate: outside its 0.8 m association radius.
  telemetry.gate_forward_distance_m = 2.0;
  for (int sample = 1; sample <= 28; ++sample) {
    const double now_s = 0.5 + 0.1 * sample;
    SCOPED_TRACE(now_s);
    telemetry.gate_guidance_age_s = 0.05;
    const auto output = mission.update(now_s, telemetry);
    EXPECT_TRUE(output.publish_setpoint);
    EXPECT_FALSE(output.request_land);
    EXPECT_NEAR(output.target_x, locked.target_x, 1e-6)
      << "Rejecting the rear gate must never command a forward gate skip";
    EXPECT_EQ(mission.target_epoch(), locked_epoch);
  }

  // More than 1.5 s grace + 1.0 s reacquisition delay has elapsed without any
  // accepted observation of the near gate, despite the fresh input age.
  EXPECT_EQ(mission.state(), MissionState::GateSearchHold)
    << MissionController::state_name(mission.state());
  EXPECT_NEAR(
    mission.target_memory().candidate_center.x_m, near_gate.candidate_center.x_m, 1e-6);
  EXPECT_NEAR(
    mission.target_memory().candidate_center.y_m, near_gate.candidate_center.y_m, 1e-6);

  telemetry.gate_forward_distance_m = 1.0;
  mission.update(3.4, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);
  const auto recovered = mission.update(3.5, telemetry);
  EXPECT_NEAR(recovered.target_x, locked.target_x, 1e-6);
  EXPECT_NEAR(recovered.target_y, locked.target_y, 1e-6);
  EXPECT_EQ(mission.target_epoch(), locked_epoch);
}

TEST(MissionController, NearGateRecoveryAfterBriefRejectedGuidanceDoesNotSearchEarly)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.active_gate_lock_radius_m = 0.8;
  config.gate_guidance_timeout_s = 0.5;
  config.initial_alignment_guidance_dropout_grace_s = 1.5;
  config.gate_alignment_reacquire_timeout_s = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.05;
  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_horizontal_error_m = 0.10;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateAlign);
  const auto locked = mission.update(0.5, telemetry);
  ASSERT_TRUE(mission.target_memory().candidate_valid);
  const auto locked_epoch = mission.target_epoch();

  const auto expect_near_gate_alignment = [&](const double now_s) {
      SCOPED_TRACE(now_s);
      const auto output = mission.update(now_s, telemetry);
      EXPECT_EQ(mission.state(), MissionState::GateAlign);
      EXPECT_TRUE(output.publish_setpoint);
      EXPECT_FALSE(output.request_land);
      EXPECT_NEAR(output.target_x, locked.target_x, 1e-6);
      EXPECT_NEAR(output.target_y, locked.target_y, 1e-6);
      EXPECT_NEAR(output.target_z, locked.target_z, 1e-6);
      EXPECT_EQ(mission.target_epoch(), locked_epoch);
    };

  telemetry.gate_forward_distance_m = 2.0;
  expect_near_gate_alignment(0.6);
  expect_near_gate_alignment(0.9);
  telemetry.gate_guidance_valid = false;
  telemetry.gate_guidance_age_s = 0.15;
  expect_near_gate_alignment(1.0);

  telemetry.gate_forward_distance_m = 1.0;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.05;
  for (const double now_s : {1.3, 1.8, 2.3, 2.8, 3.0}) {
    expect_near_gate_alignment(now_s);
  }
  // A later brief distraction must get the same grace after recovery, even
  // though the original acquisition is now older than the combined timeout.
  telemetry.gate_forward_distance_m = 2.0;
  for (const double now_s : {3.1, 3.3, 3.5}) {
    expect_near_gate_alignment(now_s);
  }
  telemetry.gate_forward_distance_m = 1.0;
  expect_near_gate_alignment(3.6);
  EXPECT_NEAR(mission.target_memory().candidate_center.x_m, 1.0, 1e-6);
}

TEST(MissionController, InvalidGuidanceAgeCannotPreventAcceptedTargetReacquisition)
{
  for (const double invalid_age_s : {
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(), -0.1})
  {
    SCOPED_TRACE(invalid_age_s);
    MissionConfig config{};
    config.allow_mission_start = true;
    config.allow_arming_command = true;
    config.warmup_duration_s = 0.0;
    config.enable_gate_alignment = true;
    config.enable_gate_crossing = true;
    config.gate_search_hold_mode = true;
    config.preflight_stable_s = 0.0;
    config.active_gate_lock_radius_m = 0.8;
    config.gate_guidance_timeout_s = 0.5;
    config.initial_alignment_guidance_dropout_grace_s = 1.5;
    config.gate_alignment_reacquire_timeout_s = 1.0;
    MissionController mission{config};
    auto telemetry = valid_telemetry();

    advance_gate_search_to_takeoff(mission, telemetry);
    telemetry.z = -1.0;
    telemetry.gate_guidance_valid = true;
    telemetry.gate_guidance_age_s = 0.05;
    telemetry.gate_forward_distance_m = 1.0;
    telemetry.gate_horizontal_error_m = 0.10;
    mission.update(0.4, telemetry);
    ASSERT_EQ(mission.state(), MissionState::GateAlign);
    const auto locked = mission.update(0.5, telemetry);
    const auto near_gate = mission.target_memory();
    ASSERT_TRUE(near_gate.candidate_valid);
    const auto locked_epoch = mission.target_epoch();

    telemetry.gate_guidance_age_s = invalid_age_s;
    for (const double now_s : {0.6, 1.0, 2.9}) {
      SCOPED_TRACE(now_s);
      const auto output = mission.update(now_s, telemetry);
      EXPECT_EQ(mission.state(), MissionState::GateAlign)
        << "Invalid age must not shorten the accepted target's recovery window";
      EXPECT_TRUE(output.publish_setpoint);
      EXPECT_FALSE(output.request_land);
      EXPECT_NEAR(output.target_x, locked.target_x, 1e-6);
      EXPECT_NEAR(output.target_y, locked.target_y, 1e-6);
      EXPECT_EQ(mission.target_epoch(), locked_epoch);
    }

    // The last accepted receipt was at .45 s. NaN/infinity must not mask
    // its expired 1.5 s grace + 1.0 s recovery delay.
    const auto expired = mission.update(3.1, telemetry);
    EXPECT_EQ(mission.state(), MissionState::GateSearchHold)
      << MissionController::state_name(mission.state());
    EXPECT_TRUE(expired.publish_setpoint);
    EXPECT_FALSE(expired.request_land);
    EXPECT_EQ(mission.target_epoch(), locked_epoch);
    EXPECT_NEAR(
      mission.target_memory().candidate_center.x_m, near_gate.candidate_center.x_m, 1e-6);
    EXPECT_NEAR(
      mission.target_memory().candidate_center.y_m, near_gate.candidate_center.y_m, 1e-6);
  }
}

TEST(MissionController, InvalidGuidanceAgeClearsAlignmentEvidenceBeforeRecovery)
{
  for (const double invalid_age_s : {
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(), -0.1})
  {
    SCOPED_TRACE(invalid_age_s);
    MissionConfig config{};
    config.allow_mission_start = true;
    config.allow_arming_command = true;
    config.warmup_duration_s = 0.0;
    config.enable_gate_alignment = true;
    config.enable_gate_crossing = true;
    config.gate_search_hold_mode = true;
    config.preflight_stable_s = 0.0;
    config.gate_guidance_timeout_s = 0.5;
    config.initial_alignment_guidance_dropout_grace_s = 1.5;
    config.gate_alignment_reacquire_timeout_s = 1.0;
    config.alignment_evidence_window_s = 3.0;
    config.alignment_evidence_min_observations = 3U;
    config.alignment_hold_s = 2.0;
    MissionController mission{config};
    auto telemetry = valid_telemetry();

    advance_gate_search_to_takeoff(mission, telemetry);
    telemetry.z = -1.0;
    telemetry.gate_guidance_valid = true;
    telemetry.gate_guidance_age_s = 0.05;
    telemetry.gate_forward_distance_m = 1.0;
    telemetry.gate_centered = true;
    mission.update(0.4, telemetry);
    ASSERT_EQ(mission.state(), MissionState::GateAlign);
    mission.update(0.5, telemetry);
    mission.update(0.9, telemetry);
    ASSERT_EQ(mission.state(), MissionState::GateAlign);

    telemetry.gate_guidance_age_s = invalid_age_s;
    mission.update(1.0, telemetry);
    EXPECT_EQ(mission.state(), MissionState::GateAlign)
      << "A brief invalid age clears evidence but does not trigger search";

    // The two pre-dropout observations must not combine with this new one
    // to trigger crossing. All three evidence samples must be reacquired.
    telemetry.gate_guidance_age_s = 0.05;
    mission.update(1.1, telemetry);
    EXPECT_EQ(mission.state(), MissionState::GateAlign);
    mission.update(1.2, telemetry);
    EXPECT_EQ(mission.state(), MissionState::GateAlign);
    mission.update(1.3, telemetry);
    EXPECT_EQ(mission.state(), MissionState::GateCross);
  }
}

TEST(MissionController, GateSearchYawSweepIsBoundedAndConfigurable)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.gate_search_timeout_s = 20.0;
  config.gate_search_yaw_amplitude_rad = 1.0;
  config.gate_search_yaw_rate_rad_s = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);

  const auto peak = mission.update(0.4 + std::acos(-1.0), telemetry);
  const auto opposite = mission.update(0.4 + 3.0 * std::acos(-1.0), telemetry);

  EXPECT_NEAR(peak.target_yaw, 1.0, 1e-6);
  EXPECT_NEAR(opposite.target_yaw, -1.0, 1e-6);
}

TEST(MissionController, UnknownCourseSearchCanCoverFullRotation)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.gate_search_timeout_s = 20.0;
  config.gate_search_full_rotation = true;
  config.gate_search_yaw_rate_rad_s = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);

  const auto side = mission.update(0.4 + std::acos(-1.0), telemetry);
  const auto behind = mission.update(0.4 + 2.0 * std::acos(-1.0), telemetry);

  EXPECT_NEAR(side.target_yaw, std::acos(-1.0) / 2.0, 1e-6);
  EXPECT_NEAR(std::abs(behind.target_yaw), std::acos(-1.0), 1e-6);
}

TEST(MissionController, GateSearchSlowsAndHoldsAsVioPredictionErrorRises)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.gate_search_timeout_s = 20.0;
  config.gate_search_full_rotation = true;
  config.gate_search_yaw_rate_rad_s = 0.5;
  config.vio_search_slowdown_ratio = 0.5;
  config.vio_search_hold_ratio = 0.8;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateSearchHold);

  telemetry.vio_prediction_error_ratio = 0.65;
  telemetry.vio_prediction_error_age_s = 0.0;
  const auto slowed = mission.update(1.4, telemetry);
  EXPECT_NEAR(slowed.target_yaw, 0.25, 1e-6);

  telemetry.vio_prediction_error_ratio = 0.85;
  const auto held = mission.update(2.4, telemetry);
  EXPECT_NEAR(held.target_yaw, slowed.target_yaw, 1e-6);

  telemetry.vio_prediction_error_ratio = 0.0;
  const auto recovered = mission.update(3.4, telemetry);
  EXPECT_NEAR(recovered.target_yaw, slowed.target_yaw + 0.5, 1e-6);
}

TEST(MissionController, RejectsFullRotationSearchThatTimesOutBeforeOneTurn)
{
  MissionConfig config{};
  config.gate_search_full_rotation = true;
  config.gate_search_timeout_s = 10.0;
  config.gate_search_yaw_rate_rad_s = 0.5;

  EXPECT_THROW(MissionController{config}, std::invalid_argument);

  config.gate_search_timeout_s = 13.0;
  EXPECT_NO_THROW(MissionController{config});
}

TEST(MissionController, FullRotationSearchRejectsPreviouslyCrossedGate)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.inter_gate_settle_s = 0.0;
  config.gate_count = 2;
  config.enable_per_gate_heading = true;
  config.max_gate_heading_step_rad = 1.0;
  config.completed_gate_exclusion_radius_m = 0.05;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 0.5;
  telemetry.gate_horizontal_error_m = 0.2;
  telemetry.gate_centered = true;
  mission.update(0.4, telemetry);
  mission.update(0.5, telemetry);
  const auto crossing = mission.update(0.6, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateCross);
  telemetry.x = crossing.target_x;
  telemetry.y = crossing.target_y;
  mission.update(0.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::PostGateAcquire);

  const double old_gate_dx = 0.5 - telemetry.x;
  const double old_gate_dy = 0.2 - telemetry.y;
  telemetry.heading = std::atan2(old_gate_dy, old_gate_dx);
  telemetry.gate_forward_distance_m = std::hypot(old_gate_dx, old_gate_dy);
  telemetry.gate_horizontal_error_m = 0.0;
  mission.update(0.8, telemetry);
  EXPECT_EQ(mission.state(), MissionState::PostGateAcquire);

  const auto old_gate_memory = mission.target_memory();
  EXPECT_TRUE(old_gate_memory.observation_seen);
  EXPECT_FALSE(old_gate_memory.candidate_valid);
  EXPECT_TRUE(old_gate_memory.last_observation_likely_completed);
  EXPECT_EQ(old_gate_memory.epoch, 1U);
  EXPECT_NEAR(old_gate_memory.last_observation_heading_rad, telemetry.heading, 1e-6);
  EXPECT_NEAR(old_gate_memory.last_observation_s, 0.8, 1e-6);

  telemetry.heading = 0.0;
  telemetry.gate_forward_distance_m = 1.0;
  mission.update(0.9, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);

  const auto next_gate_memory = mission.target_memory();
  EXPECT_TRUE(next_gate_memory.candidate_valid);
  EXPECT_FALSE(next_gate_memory.last_observation_likely_completed);
  EXPECT_EQ(next_gate_memory.epoch, 1U);
  EXPECT_EQ(next_gate_memory.observation_count, 1U);
}

TEST(MissionController, ConfiguredArenaPolygonReplacesRadialBoundary)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.max_horizontal_distance_m = 0.5;
  config.arena_polygon = {
    ArenaVertex{-1.0, -1.0}, ArenaVertex{1.0, -1.0},
    ArenaVertex{1.0, 1.0}, ArenaVertex{-1.0, 1.0}};
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  ASSERT_TRUE(mission.start(0.0));
  mission.update(0.0, telemetry);
  mission.update(0.1, telemetry);
  telemetry.offboard = true;
  mission.update(0.2, telemetry);
  telemetry.armed = true;
  telemetry.landed = false;
  mission.update(0.3, telemetry);

  telemetry.x = 0.75;
  mission.update(0.4, telemetry);
  EXPECT_NE(mission.state(), MissionState::AbortLanding);

  telemetry.x = 1.01;
  const auto output = mission.update(0.5, telemetry);
  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  EXPECT_TRUE(output.request_land);
}

TEST(MissionController, RejectsArenaThatExcludesHomeOrLandingTarget)
{
  MissionConfig excludes_home{};
  excludes_home.arena_polygon = {
    ArenaVertex{1.0, 1.0}, ArenaVertex{2.0, 1.0},
    ArenaVertex{2.0, 2.0}, ArenaVertex{1.0, 2.0}};
  EXPECT_THROW(MissionController{excludes_home}, std::invalid_argument);

  MissionConfig excludes_landing{};
  excludes_landing.arena_polygon = {
    ArenaVertex{-1.0, -1.0}, ArenaVertex{1.0, -1.0},
    ArenaVertex{1.0, 1.0}, ArenaVertex{-1.0, 1.0}};
  excludes_landing.use_landing_target = true;
  excludes_landing.landing_forward_offset_m = 1.5;
  EXPECT_THROW(MissionController{excludes_landing}, std::invalid_argument);
}

TEST(MissionController, QualificationReturnsToConfiguredLandingTarget)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.use_landing_target = true;
  config.landing_forward_offset_m = 0.5;
  config.landing_right_offset_m = 0.25;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 0.5;
  telemetry.gate_centered = true;
  mission.update(0.6, telemetry);
  mission.update(0.7, telemetry);
  telemetry.x = 1.0;
  const auto returning = mission.update(0.8, telemetry);

  ASSERT_EQ(mission.state(), MissionState::Return);
  EXPECT_NEAR(returning.target_x, 0.5, 1e-6);
  EXPECT_NEAR(returning.target_y, 0.25, 1e-6);

  telemetry.x = 0.5;
  telemetry.y = 0.25;
  const auto descending = mission.update(0.9, telemetry);
  EXPECT_EQ(mission.state(), MissionState::SoftDescent);
  EXPECT_NEAR(descending.target_x, 0.5, 1e-6);
  EXPECT_NEAR(descending.target_y, 0.25, 1e-6);
}

TEST(MissionController, SeededRandomizedQualificationCompletesAndLands)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.inter_gate_settle_s = 0.0;
  config.enable_per_gate_heading = true;
  config.max_gate_heading_step_rad = 0.8;
  config.task_sequence = {
    GateShape::Rectangle, GateShape::Circle, GateShape::Rectangle,
    GateShape::Circle, GateShape::Rectangle};
  config.use_landing_target = true;
  config.planned_descent_rate_m_s = 2.0;
  config.arena_polygon = {
    ArenaVertex{-5.0, -5.0}, ArenaVertex{5.0, -5.0},
    ArenaVertex{5.0, 5.0}, ArenaVertex{-5.0, 5.0}};
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  advance_gate_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.0;

  std::mt19937 generator{2026U};
  std::uniform_real_distribution<double> turn_distribution{-0.65, 0.65};
  double now_s = 0.4;
  double heading = 0.0;
  for (std::size_t gate = 0; gate < config.task_sequence.size(); ++gate) {
    const double turn = turn_distribution(generator);
    const double desired_heading = heading + turn;
    telemetry.heading = heading;
    telemetry.gate_shape = config.task_sequence[gate];
    telemetry.gate_guidance_valid = true;
    telemetry.gate_guidance_age_s = 0.0;
    telemetry.gate_forward_distance_m = 0.5;
    telemetry.gate_horizontal_error_m = 0.5 * std::tan(turn);
    telemetry.gate_vertical_error_m = 0.0;
    telemetry.gate_centered = false;
    const double observed_gate_range = std::hypot(
      telemetry.gate_forward_distance_m, telemetry.gate_horizontal_error_m);

    const auto aligning = mission.update(now_s, telemetry);
    now_s += 0.1;
    ASSERT_EQ(mission.state(), MissionState::GateAlign);
    EXPECT_NEAR(aligning.target_yaw, heading, 1e-6);

    double commanded_heading = aligning.target_yaw;
    for (std::size_t step = 0; step < 30U; ++step) {
      const double heading_error = std::atan2(
        std::sin(desired_heading - commanded_heading),
        std::cos(desired_heading - commanded_heading));
      if (std::abs(heading_error) <= 1e-6) {
        break;
      }
      telemetry.heading = commanded_heading;
      telemetry.gate_forward_distance_m = observed_gate_range * std::cos(heading_error);
      telemetry.gate_horizontal_error_m = observed_gate_range * std::sin(heading_error);
      telemetry.gate_centered = false;
      commanded_heading = mission.update(now_s, telemetry).target_yaw;
      now_s += 0.1;
    }
    EXPECT_NEAR(commanded_heading, desired_heading, 1e-6);

    heading = desired_heading;
    telemetry.heading = heading;
    telemetry.gate_forward_distance_m = observed_gate_range;
    telemetry.gate_horizontal_error_m = 0.0;
    telemetry.gate_centered = true;
    mission.update(now_s, telemetry);
    now_s += 0.1;
    const auto crossing = mission.update(now_s, telemetry);
    now_s += 0.1;
    ASSERT_EQ(mission.state(), MissionState::GateCross);

    telemetry.x = crossing.target_x;
    telemetry.y = crossing.target_y;
    telemetry.z = crossing.target_z;
    const auto after_crossing = mission.update(now_s, telemetry);
    now_s += 0.1;
    EXPECT_EQ(mission.target_epoch(), gate + 1U);
    if (gate + 1U < config.task_sequence.size()) {
      EXPECT_EQ(mission.state(), MissionState::PostGateAcquire);
    } else {
      EXPECT_EQ(mission.state(), MissionState::Return);
      EXPECT_NEAR(after_crossing.target_x, 0.0, 1e-6);
      EXPECT_NEAR(after_crossing.target_y, 0.0, 1e-6);
    }
  }

  telemetry.x = 0.0;
  telemetry.y = 0.0;
  mission.update(now_s, telemetry);
  now_s += 1.0;
  ASSERT_EQ(mission.state(), MissionState::SoftDescent);
  telemetry.z = -config.land_handoff_height_m;
  mission.update(now_s, telemetry);
  now_s += 0.1;
  ASSERT_EQ(mission.state(), MissionState::Landing);
  telemetry.landed = true;
  telemetry.armed = false;
  mission.update(now_s, telemetry);

  EXPECT_EQ(mission.state(), MissionState::Complete);
  EXPECT_LT(now_s, 300.0);
}

TEST(MissionOutput, KinematicFeedforwardIsDisabledByDefault)
{
  const MissionOutput output{};

  EXPECT_FALSE(output.publish_kinematic_feedforward);
  EXPECT_EQ(output.target_velocity, (std::array<double, 3>{}));
  EXPECT_EQ(output.target_acceleration, (std::array<double, 3>{}));
}

TEST(MissionController, ContinuousTrajectoryStartsWithTakeoff)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.enable_continuous_gate_trajectory = true;
  config.takeoff_altitude_m = 1.0;
  config.warmup_duration_s = 0.0;
  config.preflight_stable_s = 0.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  ASSERT_TRUE(mission.start(0.0));
  mission.update(0.0, telemetry);
  telemetry.armed = true;
  telemetry.landed = false;
  mission.update(0.1, telemetry);
  mission.update(0.2, telemetry);
  telemetry.offboard = true;
  const auto start = mission.update(0.3, telemetry);

  ASSERT_EQ(mission.state(), MissionState::Takeoff);
  ASSERT_TRUE(start.publish_kinematic_feedforward);
  EXPECT_NEAR(start.target_z, telemetry.z, 1e-9);

  const auto climbing = mission.update(0.8, telemetry);
  ASSERT_TRUE(climbing.publish_kinematic_feedforward);
  EXPECT_LT(climbing.target_z, telemetry.z);
  EXPECT_GT(climbing.target_z, telemetry.z - config.takeoff_altitude_m);
  EXPECT_LT(climbing.target_velocity[2], 0.0);
  EXPECT_TRUE(std::isfinite(climbing.target_acceleration[2]));
}

TEST(MissionController, RejectsContinuousTrajectoryDurationBelowPlannerDomain)
{
  MissionConfig config{};
  config.enable_continuous_gate_trajectory = true;

  config.gate_trajectory_min_segment_s = std::nextafter(
    racing_planning::kMinimumQuinticDurationS, 0.0);
  EXPECT_THROW(MissionController{config}, std::invalid_argument);

  config.gate_trajectory_min_segment_s = racing_planning::kMinimumQuinticDurationS;
  EXPECT_NO_THROW(MissionController{config});
}

TEST(MissionController, ContinuousGateTrajectoryCrossesPlaneWithNonzeroVelocity)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.enable_continuous_gate_trajectory = true;
  config.gate_trajectory_nominal_speed_m_s = 1.0;
  config.gate_trajectory_crossing_speed_m_s = 0.4;
  config.gate_trajectory_min_segment_s = 0.5;
  config.gate_trajectory_max_speed_m_s = 100.0;
  config.gate_trajectory_max_acceleration_m_s2 = 100.0;
  config.hover_duration_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.gate_approach_standoff_m = 1.0;
  config.gate_cross_clearance_m = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 0.5;
  telemetry.gate_horizontal_error_m = 0.0;
  telemetry.gate_vertical_error_m = 0.0;
  telemetry.gate_centered = true;

  mission.update(0.6, telemetry);
  const auto trajectory_start = mission.update(0.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateCross);
  ASSERT_TRUE(trajectory_start.publish_kinematic_feedforward);
  EXPECT_NEAR(trajectory_start.target_x, telemetry.x, 1e-9);

  const auto gate_plane = mission.update(1.2, telemetry);
  EXPECT_NEAR(gate_plane.target_x, 0.5, 1e-6);
  EXPECT_NEAR(gate_plane.target_velocity[0], 0.4, 1e-6);
  EXPECT_NEAR(gate_plane.target_velocity[1], 0.0, 1e-9);
  EXPECT_NEAR(gate_plane.target_velocity[2], 0.0, 1e-9);

  const auto post_gate = mission.update(1.7, telemetry);
  EXPECT_NEAR(post_gate.target_x, 1.0, 1e-6);
  EXPECT_NEAR(post_gate.target_velocity[0], 0.0, 1e-6);
  EXPECT_NEAR(post_gate.target_acceleration[0], 0.0, 1e-6);
}

TEST(MissionController, ContinuousGateTrajectoryKeepsItsCompletionGoalFrozen)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.enable_continuous_gate_trajectory = true;
  config.gate_count = 2;
  config.hover_duration_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.gate_approach_standoff_m = 1.0;
  config.gate_cross_clearance_m = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 0.5;
  telemetry.gate_horizontal_error_m = 0.0;
  telemetry.gate_vertical_error_m = 0.0;
  telemetry.gate_centered = true;

  mission.update(0.6, telemetry);
  const auto trajectory_start = mission.update(0.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::GateCross);
  ASSERT_TRUE(trajectory_start.continuous_trajectory_active);

  // Reacquiring the next visible frame must not move the completion goal of
  // the already-constructed trajectory for the current gate.
  telemetry.x = 0.2;
  telemetry.gate_forward_distance_m = 0.8;
  telemetry.gate_horizontal_error_m = 0.5;
  mission.update(0.8, telemetry);

  telemetry.x = 1.0;
  telemetry.y = 0.0;
  telemetry.z = -1.0;
  mission.update(0.9, telemetry);

  EXPECT_EQ(mission.target_epoch(), 1U);
  EXPECT_EQ(mission.state(), MissionState::PostGateAcquire);
}

TEST(MissionController, ContinuousGateTrajectoryStartsBeyondVisualServoCutoff)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.enable_continuous_gate_trajectory = true;
  config.hover_duration_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.gate_approach_standoff_m = 1.0;
  config.gate_approach_tolerance_m = 0.10;
  config.gate_cross_visual_servo_min_distance_m = 0.65;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 0.9;
  telemetry.gate_horizontal_error_m = 0.0;
  telemetry.gate_vertical_error_m = 0.0;
  telemetry.gate_centered = true;

  mission.update(0.6, telemetry);
  const auto trajectory_start = mission.update(0.7, telemetry);

  ASSERT_EQ(mission.state(), MissionState::GateCross);
  EXPECT_TRUE(trajectory_start.publish_kinematic_feedforward);
}

TEST(MissionController, ContinuousTrajectoryDelaysGateCrossAtVioHoldThreshold)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.enable_continuous_gate_trajectory = true;
  config.vio_trajectory_slowdown_ratio = 0.5;
  config.vio_trajectory_hold_ratio = 0.8;
  config.hover_duration_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 0.5;
  telemetry.gate_horizontal_error_m = 0.0;
  telemetry.gate_vertical_error_m = 0.0;
  telemetry.gate_centered = true;
  telemetry.vio_prediction_error_age_s = 0.0;
  telemetry.vio_prediction_error_ratio = 0.85;

  mission.update(0.6, telemetry);
  const auto held = mission.update(0.7, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateAlign);
  EXPECT_FALSE(held.continuous_trajectory_active);

  telemetry.vio_prediction_error_ratio = 0.4;
  const auto crossing = mission.update(0.8, telemetry);
  EXPECT_EQ(mission.state(), MissionState::GateCross);
  EXPECT_TRUE(crossing.continuous_trajectory_active);
}

TEST(MissionController, ContinuousTrajectorySlowsAsVioErrorRises)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.enable_continuous_gate_trajectory = true;
  config.vio_trajectory_slowdown_ratio = 0.5;
  config.vio_trajectory_hold_ratio = 0.8;
  config.vio_trajectory_min_speed_scale = 0.25;
  config.hover_duration_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 0.5;
  telemetry.gate_horizontal_error_m = 0.0;
  telemetry.gate_vertical_error_m = 0.0;
  telemetry.gate_centered = true;
  telemetry.vio_prediction_error_age_s = 0.0;
  telemetry.vio_prediction_error_ratio = 0.65;

  mission.update(0.6, telemetry);
  const auto start = mission.update(0.7, telemetry);

  ASSERT_EQ(mission.state(), MissionState::GateCross);
  EXPECT_TRUE(start.continuous_trajectory_active);
  EXPECT_NEAR(start.continuous_trajectory_speed_scale, 0.625, 1e-9);

  const auto sample_a = mission.update(0.8, telemetry);
  const auto sample_b = mission.update(0.801, telemetry);
  const double dt_s = 0.001;
  const double numerical_velocity_x =
    (sample_b.target_x - sample_a.target_x) / dt_s;
  const double numerical_acceleration_x =
    (sample_b.target_velocity[0] - sample_a.target_velocity[0]) / dt_s;
  EXPECT_NEAR(sample_b.target_velocity[0], numerical_velocity_x, 0.01);
  EXPECT_NEAR(sample_b.target_acceleration[0], numerical_acceleration_x, 0.05);
}

TEST(MissionController, ContinuousGateTrajectoryRespectsDynamicLimits)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.enable_continuous_gate_trajectory = true;
  config.gate_trajectory_nominal_speed_m_s = 1.0;
  config.gate_trajectory_crossing_speed_m_s = 0.4;
  config.gate_trajectory_min_segment_s = 0.5;
  config.gate_trajectory_max_speed_m_s = 1.0;
  config.gate_trajectory_max_acceleration_m_s2 = 1.5;
  config.hover_duration_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.gate_approach_standoff_m = 1.0;
  config.gate_cross_clearance_m = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  advance_gate_alignment_to_align(mission, telemetry);
  telemetry.gate_guidance_valid = true;
  telemetry.gate_guidance_age_s = 0.0;
  telemetry.gate_forward_distance_m = 0.5;
  telemetry.gate_horizontal_error_m = 0.0;
  telemetry.gate_vertical_error_m = 0.0;
  telemetry.gate_centered = true;

  mission.update(0.6, telemetry);
  for (std::size_t index = 0; index <= 430; ++index) {
    const double now_s = 0.7 + 0.01 * static_cast<double>(index);
    const auto output = mission.update(now_s, telemetry);
    ASSERT_TRUE(output.publish_kinematic_feedforward);
    const double speed = std::sqrt(
      output.target_velocity[0] * output.target_velocity[0] +
      output.target_velocity[1] * output.target_velocity[1] +
      output.target_velocity[2] * output.target_velocity[2]);
    const double acceleration = std::sqrt(
      output.target_acceleration[0] * output.target_acceleration[0] +
      output.target_acceleration[1] * output.target_acceleration[1] +
      output.target_acceleration[2] * output.target_acceleration[2]);
    EXPECT_LE(speed, config.gate_trajectory_max_speed_m_s + 1e-6);
    EXPECT_LE(acceleration, config.gate_trajectory_max_acceleration_m_s2 + 1e-6);
  }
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
TEST(MissionController, FirstGatePlansDuringClimbAndExecutesWithoutAlignmentStop) {
  MissionController mission{first_gate_trial_config()};auto t=valid_telemetry();
  advance_gate_search_to_takeoff(mission,t);
  t.z=-.7;t.vz=-.3;t.gate_guidance_valid=true;t.gate_shape=GateShape::Rectangle;
  t.gate_forward_distance_m=1.5;
  t.gate_vertical_error_m=-.3;
  auto o=trial_observation(0,.32);o.target={1.5,0.,-1.};
  mission.set_planner_observation(o);mission.update(.32,t);
  auto request=mission.take_first_gate_request(.32,t);ASSERT_TRUE(request);
  auto result=racing_px4_control::prepare_first_gate_crossing(*request);
  ASSERT_TRUE(result.witness)<<result.reason;
  mission.submit_first_gate_result(request->id,std::move(result));
  MissionOutput output;
  for(int i=1;i<=5;++i) {
    const double now=.32+i*.02;t.z=-.7-.3*(now-.32);
    t.gate_vertical_error_m=-1.-t.z;
    o.source_time_s=now;mission.set_planner_observation(o);
    output=mission.update(now,t);
  }
  EXPECT_EQ(mission.state(),MissionState::GateCross)<<mission.planner_status();
  EXPECT_TRUE(output.publish_kinematic_feedforward);
  EXPECT_NEAR(output.target_z,-.73,.01);
  EXPECT_NEAR(output.target_velocity[2],-.3,1e-6);
  EXPECT_EQ(mission.planner_status(),"first_gate_planned_crossing_executing");
}
TEST(MissionController, FirstGatePlanningCanPrepareOnGroundButCannotExecuteThere) {
  MissionController mission{first_gate_trial_config()};auto t=valid_telemetry();
  ASSERT_TRUE(mission.start(0.));mission.update(0.,t);
  auto o=trial_observation(0,.02);o.target={1.5,0.,-1.};mission.set_planner_observation(o);
  auto request=mission.take_first_gate_request(.02,t);ASSERT_TRUE(request);
  auto result=racing_px4_control::prepare_first_gate_crossing(*request);
  mission.submit_first_gate_result(request->id,std::move(result));
  const auto output=mission.update(.12,t);
  EXPECT_FALSE(output.publish_kinematic_feedforward);
  EXPECT_DOUBLE_EQ(output.target_x,t.x);
  EXPECT_DOUBLE_EQ(output.target_z,t.z);
  EXPECT_EQ(mission.state(),MissionState::WaitForArm);
}

TEST(MissionController, FirstGateRejectsChangedOrUnreadyInputsAndKeepsClimbing) {
  for(int fault=0;fault<12;++fault) {
    SCOPED_TRACE(fault);
    MissionController mission{first_gate_trial_config()};auto t=valid_telemetry();
    advance_gate_search_to_takeoff(mission,t);
    t.z=-.7;t.vz=-.3;t.gate_guidance_valid=true;t.gate_shape=GateShape::Rectangle;
    t.gate_forward_distance_m=1.5;t.gate_vertical_error_m=-.3;
    auto o=trial_observation(0,.32);o.target={1.5,0.,-1.};
    mission.set_planner_observation(o);mission.update(.32,t);
    auto r=mission.take_first_gate_request(.32,t);ASSERT_TRUE(r);
    auto result=racing_px4_control::prepare_first_gate_crossing(*r);
    ASSERT_TRUE(result.witness)<<result.reason;
    if(fault==7) mission.invalidate_next_gate_hint(.33);
    if(fault!=8) mission.submit_first_gate_result(r->id,std::move(result));
    MissionOutput output;
    for(int i=1;i<=5;++i) {
      double now=.32+i*.02;t.z=-.7-.3*(now-.32);t.gate_vertical_error_m=-1.-t.z;
      o.source_time_s=now;
      if(i==5) {
        if(fault==0)o.track_id=9;
        if(fault==1)o.source_time_s=0.;
        if(fault==2)o.complete_frame=false;
        if(fault==3)t.vx=.25;
        if(fault==4)t.gate_shape=GateShape::Circle;
        if(fault==5)t.vio_prediction_error_ratio=1.;
        if(fault==6){t.z=-.15;t.gate_vertical_error_m=-1.-t.z;}
        if(fault==9)now=.50;
        if(fault==10)o.target[1]=.3;
        if(fault==11)o.normal={-std::cos(.3),std::sin(.3),0.};
      }
      mission.set_planner_observation(o);output=mission.update(now,t);
    }
    EXPECT_EQ(mission.state(),MissionState::Takeoff)<<mission.planner_status();
    EXPECT_FALSE(output.publish_kinematic_feedforward);
    EXPECT_DOUBLE_EQ(output.target_x,0.);
    EXPECT_DOUBLE_EQ(output.target_z,-1.5);
  }
}
TEST(MissionController, FirstGateMissingObservationDoesNotInterruptBasicClimb) {
  MissionController mission{first_gate_trial_config()};auto t=valid_telemetry();
  advance_gate_search_to_takeoff(mission,t);
  for(int i=1;i<=30;++i) {
    const double now=.3+i*.05;t.z=-i*.02;t.vz=-.4;
    EXPECT_FALSE(mission.take_first_gate_request(now,t));
    const auto output=mission.update(now,t);
    ASSERT_EQ(mission.state(),MissionState::Takeoff);
    EXPECT_DOUBLE_EQ(output.target_z,-1.5);
    EXPECT_FALSE(output.publish_kinematic_feedforward);
  }
}
TEST(MissionController, FirstGateDirectPathCompletesExactlyOneGate) {
  auto c=first_gate_trial_config();c.planner_continuous_handoff=true;
  MissionController mission{c};auto t=valid_telemetry();
  advance_gate_search_to_takeoff(mission,t);
  t.z=-.7;t.vz=-.3;t.gate_guidance_valid=true;t.gate_shape=GateShape::Rectangle;
  t.gate_forward_distance_m=1.5;t.gate_vertical_error_m=-.3;
  auto o=trial_observation(0,.32);o.target={1.5,0.,-1.};
  mission.set_planner_observation(o);mission.update(.32,t);
  auto r=mission.take_first_gate_request(.32,t);ASSERT_TRUE(r);
  auto result=racing_px4_control::prepare_first_gate_crossing(*r);
  ASSERT_TRUE(result.witness)<<result.reason;
  const auto path=result.witness->trajectory();
  mission.submit_first_gate_result(r->id,std::move(result));
  for(int i=1;i<=5;++i) {
    const double now=.32+i*.02;t.z=-.7-.3*(now-.32);t.gate_vertical_error_m=-1.-t.z;
    o.source_time_s=now;mission.set_planner_observation(o);mission.update(now,t);
  }
  ASSERT_EQ(mission.state(),MissionState::GateCross);
  for(int i=1;i<1000 && mission.target_epoch()==0;++i) {
    const double elapsed=std::min(i*.02,path.duration_s());
    const auto sample=path.sample_at(elapsed);ASSERT_TRUE(sample);
    t.x=sample->translation.position[0];t.y=sample->translation.position[1];t.z=sample->translation.position[2];
    t.vx=sample->translation.velocity[0];t.vy=sample->translation.velocity[1];t.vz=sample->translation.velocity[2];
    t.gate_forward_distance_m=1.5-t.x;t.gate_vertical_error_m=-1.-t.z;
    const auto output=mission.update(.42+i*.02,t);
    EXPECT_NE(mission.state(),MissionState::GateAlign);
    EXPECT_NE(mission.state(),MissionState::GateApproach);
    ASSERT_TRUE(output.publish_kinematic_feedforward)<<mission.planner_status();
  }
  EXPECT_EQ(mission.target_epoch(),1U);
  EXPECT_GT(t.x,1.5);
  EXPECT_EQ(mission.state(),MissionState::PostGateAcquire);
}

TEST(MissionController, PlannerTrialNeverSilentlyFallsBackToLegacyCrossing) {
  MissionController m{planner_trial_config()};auto t=valid_telemetry();
  advance_gate_alignment_to_align(m,t);
  t.gate_guidance_valid=true;t.gate_centered=true;t.gate_forward_distance_m=1.;
  for(double now=.6;now<1.5;now+=.02) {
    auto out=m.update(now,t);EXPECT_FALSE(out.planner_trajectory_active);
    EXPECT_EQ(m.state(),MissionState::GateAlign);
  }
  EXPECT_EQ(m.target_epoch(),0U);
}
TEST(MissionController, PlannerTrialExecutesThreeFrozenCrossingsThenDescends) {
  MissionController m{planner_trial_config()};auto t=valid_telemetry();
  advance_gate_alignment_to_align(m,t);
  std::array<int,3> executed{};
  for(double now=.6;now<100.;now+=.02) {
    const auto epoch=m.target_epoch();
    if(epoch>=3) break;
    t.gate_guidance_valid=true;t.gate_centered=true;
    t.gate_forward_distance_m=1.+2.*epoch-t.x;
    t.gate_guidance_age_s=0.;t.gate_guidance_observation_sequence++;
    if(m.state()!=MissionState::GateCross) m.set_planner_observation(trial_observation(epoch,now));
    else m.set_planner_observation(std::nullopt); // Camera loses the frozen gate.
    auto out=m.update(now,t);
    ASSERT_FALSE(out.request_arm);
    ASSERT_NE(m.state(),MissionState::AbortLanding) << m.reason();
    if(out.planner_trajectory_active) executed[epoch]++;
    if(out.publish_setpoint) {t.x=out.target_x;t.y=out.target_y;t.z=out.target_z;}
  }
  EXPECT_EQ(m.target_epoch(),3U);
  EXPECT_EQ(m.state(),MissionState::SoftDescent);
  for(int count:executed) EXPECT_GT(count,20);
}
TEST(MissionController, PlannerTrialTrackingFaultUsesExistingLandingPath) {
  MissionController m{planner_trial_config()};auto t=valid_telemetry();
  advance_gate_alignment_to_align(m,t);
  t.gate_guidance_valid=true;t.gate_centered=true;t.gate_forward_distance_m=1.;
  m.set_planner_observation(trial_observation(0,.6));m.update(.6,t);
  m.set_planner_observation(trial_observation(0,.62));auto out=m.update(.62,t);
  ASSERT_TRUE(out.planner_trajectory_active) << m.planner_status();
  t.y=.5;out=m.update(.64,t);
  EXPECT_EQ(m.state(),MissionState::AbortLanding);
  EXPECT_FALSE(out.planner_trajectory_active);
}
TEST(MissionController, PlannerTrialRejectsSixGateAndAutomaticArmConfigurations) {
  auto c=planner_trial_config();c.gate_count=6;EXPECT_THROW(MissionController{c},std::invalid_argument);
  c=planner_trial_config();c.allow_arming_command=true;EXPECT_THROW(MissionController{c},std::invalid_argument);
}
TEST(MissionController, PlannerTrialVioHoldFreezesReferenceAndDisarmRacePublishesNothing) {
  MissionController m{planner_trial_config()};auto t=valid_telemetry();
  advance_gate_alignment_to_align(m,t);
  t.gate_guidance_valid=true;t.gate_centered=true;t.gate_forward_distance_m=1.;
  m.set_planner_observation(trial_observation(0,.6));m.update(.6,t);
  m.set_planner_observation(trial_observation(0,.62));const auto first=m.update(.62,t);
  ASSERT_TRUE(first.planner_trajectory_active);
  t.vio_prediction_error_ratio=.9;
  const auto held=m.update(.64,t);
  EXPECT_EQ(held.target_x,first.target_x);
  EXPECT_EQ(held.continuous_trajectory_speed_scale,0.);
  t.armed=false;
  EXPECT_FALSE(m.request_operator_land(.65,t).publish_setpoint);
}
TEST(MissionController, PlannerTrialRejectsStaleCandidateWithoutStartingCrossing) {
  MissionController m{planner_trial_config()};auto t=valid_telemetry();
  advance_gate_alignment_to_align(m,t);
  t.gate_guidance_valid=true;t.gate_centered=true;t.gate_forward_distance_m=1.;
  m.set_planner_observation(trial_observation(0,.2));m.update(.6,t);
  const auto out=m.update(.62,t);
  EXPECT_FALSE(out.planner_trajectory_active);
  EXPECT_EQ(m.state(),MissionState::GateAlign);
  EXPECT_EQ(m.planner_status(),"stale_observation");
}
TEST(MissionController, ControllerAlignedTrialCompletesThreeGatesWithTrackingLag) {
  auto config=planner_trial_config();config.planner_policy.geometry_verified=false;
  config.planner_policy.allow_controller_aligned_trial=true;config.phase_timeout_s=30.;
  MissionController m{config};auto t=valid_telemetry();advance_gate_alignment_to_align(m,t);
  std::array<int,3> executed{};
  for(double now=.6;now<100.;now+=.02) {
    const auto epoch=m.target_epoch();if(epoch>=3) break;
    t.gate_guidance_valid=true;t.gate_centered=true;t.gate_guidance_age_s=0.;
    t.gate_forward_distance_m=1.+2.*epoch-t.x;t.gate_guidance_observation_sequence++;
    auto observation=trial_observation(epoch,now);observation.complete_frame=false;
    observation.error_region_nonempty=false;
    if(m.state()!=MissionState::GateCross) m.set_planner_observation(observation);
    else m.set_planner_observation(std::nullopt);
    const auto out=m.update(now,t);ASSERT_FALSE(out.request_arm);
    ASSERT_NE(m.state(),MissionState::AbortLanding) << m.reason();
    if(out.planner_trajectory_active) executed[epoch]++;
    if(out.publish_setpoint) {
      // Inner velocity response, using the same feedforward inputs as PX4.
      double* positions[]={&t.x,&t.y,&t.z};double* velocities[]={&t.vx,&t.vy,&t.vz};
      const double targets[]={out.target_x,out.target_y,out.target_z};
      for(int axis=0;axis<3;++axis) {
        const double vcmd=targets[axis]-*positions[axis]+
          (out.publish_kinematic_feedforward ? out.target_velocity[axis]:0.);
        const double aff=out.publish_kinematic_feedforward ? out.target_acceleration[axis]:0.;
        const double accel=std::clamp((vcmd-*velocities[axis])/.4+aff,-1.,1.);
        *positions[axis]+=.02 * *velocities[axis]+.0002*accel;*velocities[axis]+=.02*accel;
      }
    }
  }
  EXPECT_EQ(m.target_epoch(),3U);EXPECT_EQ(m.state(),MissionState::SoftDescent);
  for(int count:executed) EXPECT_GT(count,20);
}
TEST(MissionController, PlannerCrossingDoesNotCrawlWithPositionLoopLag) {
  auto config=planner_trial_config();config.planner_policy.geometry_verified=false;
  config.planner_policy.allow_controller_aligned_trial=true;
  MissionController m{config};auto t=valid_telemetry();advance_gate_alignment_to_align(m,t);
  bool feedforward_seen=false;double crossing_started=-1.,finished=-1.;
  for(double now=.6;now<10.;now+=.02) {
    t.gate_guidance_valid=true;t.gate_centered=true;t.gate_guidance_age_s=0.;
    t.gate_forward_distance_m=1.-t.x;t.gate_guidance_observation_sequence++;
    if(m.state()!=MissionState::GateCross) m.set_planner_observation(trial_observation(0,now));
    const auto out=m.update(now,t);
    ASSERT_NE(m.state(),MissionState::AbortLanding) << m.reason();
    if(out.planner_trajectory_active) {
      if(crossing_started<0.) crossing_started=now;
      feedforward_seen=feedforward_seen || out.publish_kinematic_feedforward;
    }
    if(m.target_epoch()==1U) {finished=now;break;}
    if(out.publish_setpoint) {
      // Position P=0.9/s plus an inner velocity loop with 0.2 s response.
      // Without feedforward an 8 cm lead can only request about 0.072 m/s.
      const double vcmd=.9*(out.target_x-t.x)+
        (out.publish_kinematic_feedforward ? out.target_velocity[0]:0.);
      const double aff=out.publish_kinematic_feedforward ? out.target_acceleration[0]:0.;
      const double accel=std::clamp((vcmd-t.vx)/.2+aff,-1.,1.);
      t.x+=t.vx*.02+.5*accel*.02*.02;t.vx+=accel*.02;
    }
  }
  EXPECT_TRUE(feedforward_seen);
  ASSERT_GT(finished,0.) << "crossing did not finish; x=" << t.x;
  EXPECT_LT(finished-crossing_started,8.);
  std::cout << "feedforward_crossing_seconds=" << finished-crossing_started << std::endl;
}
TEST(MissionController, PlannerSlowdownFeedforwardMatchesClockAndVioHoldClearsIt) {
  auto config=planner_trial_config();config.planner_policy.allow_controller_aligned_trial=true;
  MissionController m{config};auto t=valid_telemetry();advance_gate_alignment_to_align(m,t);
  t.gate_guidance_valid=true;t.gate_centered=true;t.gate_forward_distance_m=1.;
  racing_px4_control::MissionOutput previous;
  double now=.6;
  for(;now<2.;now+=.002) {
    m.set_planner_observation(trial_observation(0,now));previous=m.update(now,t);
    if(previous.publish_setpoint) {t.x=previous.target_x;t.y=previous.target_y;t.z=previous.target_z;}
  }
  ASSERT_TRUE(previous.planner_trajectory_active);
  for(int i=0;i<20;++i,now+=.002) {
    t.y=previous.target_y-.04; // A bounded transverse offset invokes early slowdown.
    const auto out=m.update(now,t);ASSERT_TRUE(out.planner_trajectory_active) << m.reason();
    for(int axis=0;axis<3;++axis)
      EXPECT_NEAR((out.target_velocity[axis]-previous.target_velocity[axis])/.002,
        out.target_acceleration[axis],.01);
    EXPECT_LE(std::hypot(out.target_acceleration[0],out.target_acceleration[1],out.target_acceleration[2]),.600001);
    EXPECT_NEAR((out.target_x-previous.target_x)/.002,out.target_velocity[0],.002);
    t.x=out.target_x;t.y=out.target_y;t.z=out.target_z;previous=out;
  }
  EXPECT_LT(previous.continuous_trajectory_speed_scale,1.);
  t.vio_prediction_error_ratio=.9;const auto held=m.update(now,t);
  EXPECT_EQ(held.target_x,previous.target_x);
  EXPECT_EQ(held.continuous_trajectory_speed_scale,0.);
  for(int axis=0;axis<3;++axis) {EXPECT_EQ(held.target_velocity[axis],0.);EXPECT_EQ(held.target_acceleration[axis],0.);}
  t.vio_prediction_error_ratio=0.;const auto resumed=m.update(now+.002,t);
  EXPECT_GT(resumed.continuous_trajectory_speed_scale,0.);
  EXPECT_LT(resumed.continuous_trajectory_speed_scale,.01);
  EXPECT_LE(std::hypot(resumed.target_acceleration[0],resumed.target_acceleration[1],resumed.target_acceleration[2]),.600001);
}
TEST(MissionController, PlannerCompletesAfterBoundedTransverseDisturbance) {
  auto config=planner_trial_config();config.planner_policy.allow_controller_aligned_trial=true;
  MissionController m{config};auto t=valid_telemetry();advance_gate_alignment_to_align(m,t);
  double start=-1.,finish=-1.,max_error=0.;
  for(double now=.6;now<16.;now+=.02) {
    t.gate_guidance_valid=true;t.gate_centered=true;t.gate_guidance_age_s=0.;
    t.gate_forward_distance_m=1.-t.x;t.gate_horizontal_error_m=-t.y;
    t.gate_guidance_observation_sequence++;
    if(m.state()!=MissionState::GateCross) m.set_planner_observation(trial_observation(0,now));
    const auto out=m.update(now,t);
    ASSERT_NE(m.state(),MissionState::AbortLanding) << m.reason();
    if(out.planner_trajectory_active && start<0.) start=now;
    if(m.target_epoch()==1U) {finish=now;break;}
    if(out.publish_setpoint) {
      double* positions[]={&t.x,&t.y};double* velocities[]={&t.vx,&t.vy};
      const double targets[]={out.target_x,out.target_y};
      for(int axis=0;axis<2;++axis) {
        const double vcmd=.9*(targets[axis]-*positions[axis])+
          (out.publish_kinematic_feedforward ? out.target_velocity[axis]:0.);
        const double aff=out.publish_kinematic_feedforward ? out.target_acceleration[axis]:0.;
        const double disturbance=axis==1 && now-start>1.5 && now-start<3.5 ? .25:0.;
        const double accel=std::clamp((vcmd-*velocities[axis])/.2+aff+disturbance,-1.,1.);
        *positions[axis]+=.02 * *velocities[axis]+.0002*accel;
        *velocities[axis]+=.02*accel;
      }
      if(out.planner_trajectory_active) max_error=std::max(max_error,std::hypot(out.target_x-t.x,out.target_y-t.y));
    }
  }
  ASSERT_GT(finish,0.);EXPECT_LT(finish-start,12.);EXPECT_LT(max_error,.08);
  std::cout << "disturbed_crossing_seconds=" << finish-start << " max_tracking_error=" << max_error << std::endl;
}
TEST(MissionController, ConfiguredTrackingBudgetDoesNotBrakeAtRecordedEightCentimeterError) {
  auto config=planner_trial_config();config.planner_policy.allow_controller_aligned_trial=true;
  config.planner_policy.maximum_speed_m_s=1.;config.planner_policy.maximum_acceleration_m_s2=1.5;
  config.planner_policy.tracking_allowance_m=.16;
  config.planner_policy.tracking_full_speed_fraction=.6;
  config.planner_policy.tracking_hold_fraction=.9;
  MissionController mission{config};auto telemetry=valid_telemetry();
  advance_gate_alignment_to_align(mission,telemetry);
  telemetry.gate_guidance_valid=true;telemetry.gate_centered=true;
  telemetry.gate_forward_distance_m=1.;
  mission.set_planner_observation(trial_observation(0,.6));mission.update(.6,telemetry);
  mission.set_planner_observation(trial_observation(0,.62));auto output=mission.update(.62,telemetry);
  ASSERT_TRUE(output.planner_trajectory_active);
  // Magnitudes from the failed first-gate log, rotated to this fixture's
  // forward X direction. This tests guard policy, not a new flight outcome.
  telemetry.x=output.target_x-.0102;
  telemetry.y=output.target_y+.0665;
  telemetry.z=output.target_z+.0453;
  output=mission.update(.64,telemetry);
  ASSERT_TRUE(output.planner_trajectory_active) << mission.reason();
  EXPECT_DOUBLE_EQ(output.continuous_trajectory_speed_scale,1.);
  telemetry.y=output.target_y+.17;
  mission.update(.66,telemetry);
  EXPECT_EQ(mission.state(),MissionState::AbortLanding);
}

// These tests use an ideal reference follower to isolate handoff state and
// setpoint continuity. They do not model airframe dynamics or prove flight.
MissionConfig continuous_handoff_test_config()
{
  auto config = planner_trial_config();
  config.planner_policy.geometry_verified = false;
  config.planner_policy.allow_controller_aligned_trial = true;
  config.planner_continuous_handoff = true;
  config.planner_handoff_clearance_m = .30;
  config.gate_cross_clearance_m = .80;
  config.planner_policy.post_distance_m = .80;
  config.gate_acquire_hold_s = .06;
  config.gate_acquire_evidence_window_s = .30;
  config.gate_acquire_min_observations = 3;
  config.phase_timeout_s = 30.;
  return config;
}

struct HandoffReferenceFollower
{
  MissionConfig config{continuous_handoff_test_config()};
  MissionController mission{config};
  Telemetry telemetry{valid_telemetry()};
  racing_px4_control::MissionOutput previous{};
  double now{.6};
  static constexpr double dt = .01;

  void initialize() { advance_gate_alignment_to_align(mission, telemetry); }

  void observe(unsigned epoch, bool visible = true, bool wrong_shadow_epoch = false)
  {
    telemetry.gate_guidance_valid = visible;
    telemetry.gate_centered = true;
    telemetry.gate_guidance_age_s = visible ? 0. : 10.;
    telemetry.gate_forward_distance_m = 1. + 2. * epoch - telemetry.x;
    telemetry.gate_horizontal_error_m = -telemetry.y;
    telemetry.gate_vertical_error_m = -1. - telemetry.z;
    telemetry.gate_normal_valid = visible;
    telemetry.gate_normal_age_s = visible ? 0. : 10.;
    telemetry.gate_normal_forward = 1.;
    telemetry.gate_normal_right = 0.;
    telemetry.gate_normal_down = 0.;
    if (visible) {
      ++telemetry.gate_guidance_observation_sequence;
      auto observation = trial_observation(epoch, now);
      if (wrong_shadow_epoch) observation.epoch = epoch - 1;
      mission.set_planner_observation(observation);
    } else {
      mission.set_planner_observation(std::nullopt);
    }
  }

  racing_px4_control::MissionOutput update(bool follow = true)
  {
    const auto output = mission.update(now, telemetry);
    EXPECT_FALSE(output.request_arm);
    if (follow && output.publish_setpoint) {
      telemetry.x = output.target_x;
      telemetry.y = output.target_y;
      telemetry.z = output.target_z;
      telemetry.vx = output.publish_kinematic_feedforward ? output.target_velocity[0] : 0.;
      telemetry.vy = output.publish_kinematic_feedforward ? output.target_velocity[1] : 0.;
      telemetry.vz = output.publish_kinematic_feedforward ? output.target_velocity[2] : 0.;
    }
    previous = output;
    now += dt;
    return output;
  }

  void reach_first_handoff()
  {
    while (now < 20. && mission.target_epoch() == 0U) {
      observe(0);
      update();
      ASSERT_NE(mission.state(), MissionState::AbortLanding) << mission.reason();
    }
    ASSERT_EQ(mission.target_epoch(), 1U);
    ASSERT_EQ(mission.state(), MissionState::PostGateAcquire);
  }
};

TEST(MissionController, PlannerHandoffCountsAfterClearanceAndKeepsStoppingTailWithoutNextGate)
{
  HandoffReferenceFollower flight;
  flight.initialize();
  flight.reach_first_handoff();
  ASSERT_EQ(flight.mission.state(), MissionState::PostGateAcquire);
  EXPECT_GE(flight.telemetry.x, 1.30);
  EXPECT_LT(flight.telemetry.x, 1.70);
  ASSERT_TRUE(flight.previous.planner_trajectory_active);
  ASSERT_TRUE(flight.previous.publish_kinematic_feedforward);
  EXPECT_GT(flight.previous.target_velocity[0], .10);
  bool tail_moved = false;
  const double start_x = flight.telemetry.x;
  double last_tail_speed = 1.;
  while (flight.now < 25. && flight.mission.state() != MissionState::GateSearchHold) {
    flight.observe(1, false);
    const auto output = flight.update();
    ASSERT_NE(flight.mission.state(), MissionState::AbortLanding) << flight.mission.reason();
    EXPECT_EQ(flight.mission.target_epoch(), 1U);
    if (output.planner_trajectory_active) {
      EXPECT_TRUE(output.publish_kinematic_feedforward);
      last_tail_speed = std::hypot(output.target_velocity[0], output.target_velocity[1],
        output.target_velocity[2]);
      tail_moved = tail_moved || output.target_x > start_x + .10;
    }
  }
  EXPECT_TRUE(tail_moved);
  EXPECT_EQ(flight.mission.state(), MissionState::GateSearchHold);
  EXPECT_NEAR(flight.telemetry.x, 1.80, .015);
  EXPECT_LT(last_tail_speed, .01);
}

TEST(MissionController, PlannerHandoffReferenceIsContinuousAcrossThreeVisibleGates)
{
  HandoffReferenceFollower flight;
  flight.initialize();
  unsigned handoffs = 0;
  bool active_seen = false;
  double minimum_transfer_speed = 1.;
  while (flight.now < 65. && flight.mission.target_epoch() < 3U) {
    const auto before_state = flight.mission.state();
    const auto before_epoch = flight.mission.target_epoch();
    const auto previous = flight.previous;
    flight.observe(before_epoch);
    const auto output = flight.update();
    ASSERT_NE(flight.mission.state(), MissionState::AbortLanding) << flight.mission.reason();
    if (active_seen && flight.mission.target_epoch() < 3U) {
      EXPECT_TRUE(output.planner_trajectory_active);
      EXPECT_TRUE(output.publish_kinematic_feedforward);
      EXPECT_NE(flight.mission.state(), MissionState::GateAlign);
      EXPECT_NE(flight.mission.state(), MissionState::GateSearchHold);
    }
    active_seen = active_seen || output.planner_trajectory_active;
    if (before_state == MissionState::PostGateAcquire &&
      flight.mission.state() == MissionState::GateCross)
    {
      ++handoffs;
      EXPECT_EQ(flight.mission.target_epoch(), before_epoch);
      EXPECT_GT(output.target_velocity[0], .10);
      minimum_transfer_speed = std::min(minimum_transfer_speed, output.target_velocity[0]);
      const double old_position[] = {previous.target_x, previous.target_y, previous.target_z};
      const double new_position[] = {output.target_x, output.target_y, output.target_z};
      for (unsigned axis = 0; axis < 3; ++axis) {
        EXPECT_LE(std::abs(new_position[axis] - old_position[axis]),
          flight.config.planner_policy.maximum_speed_m_s * flight.dt + 1e-5);
        EXPECT_LE(std::abs(output.target_velocity[axis] - previous.target_velocity[axis]),
          flight.config.planner_policy.maximum_acceleration_m_s2 * flight.dt + 1e-5);
        EXPECT_LE(std::abs(output.target_acceleration[axis] - previous.target_acceleration[axis]),
          3. * flight.dt + 1e-4);
      }
    }
    if (flight.mission.target_epoch() == 3U) {
      EXPECT_EQ(flight.mission.state(), MissionState::SoftDescent);
      EXPECT_NEAR(flight.telemetry.x, 5.80, .015);
      EXPECT_LT(std::hypot(previous.target_velocity[0], previous.target_velocity[1],
        previous.target_velocity[2]), .01);
    }
  }
  EXPECT_EQ(handoffs, 2U);
  EXPECT_GT(minimum_transfer_speed, .10);
  EXPECT_EQ(flight.mission.target_epoch(), 3U);
  EXPECT_EQ(flight.mission.state(), MissionState::SoftDescent);
}

TEST(MissionController, PlannerHandoffRejectsOldEpochWithoutChangingStoppingTail)
{
  HandoffReferenceFollower missing;
  HandoffReferenceFollower stale;
  missing.initialize();
  stale.initialize();
  missing.reach_first_handoff();
  stale.reach_first_handoff();
  ASSERT_EQ(missing.now, stale.now);
  while (stale.now < 25. && stale.previous.planner_trajectory_active) {
    missing.observe(1, false);
    stale.observe(1, true, true); // Correct new world center, deliberately old identity.
    const auto baseline = missing.update();
    const auto rejected = stale.update();
    ASSERT_NE(stale.mission.state(), MissionState::AbortLanding) << stale.mission.reason();
    EXPECT_EQ(stale.mission.target_epoch(), 1U);
    EXPECT_NE(stale.mission.state(), MissionState::GateCross);
    if (!rejected.planner_trajectory_active) break;
    ASSERT_TRUE(baseline.planner_trajectory_active);
    EXPECT_NEAR(rejected.target_x, baseline.target_x, 1e-9);
    EXPECT_NEAR(rejected.target_y, baseline.target_y, 1e-9);
    EXPECT_NEAR(rejected.target_z, baseline.target_z, 1e-9);
    for (unsigned axis = 0; axis < 3; ++axis) {
      EXPECT_NEAR(rejected.target_velocity[axis], baseline.target_velocity[axis], 1e-9);
      EXPECT_NEAR(rejected.target_acceleration[axis], baseline.target_acceleration[axis], 1e-9);
    }
  }
  EXPECT_EQ(stale.mission.target_epoch(), 1U);
  EXPECT_FALSE(stale.previous.planner_trajectory_active);
  EXPECT_TRUE(stale.mission.state() == MissionState::GateAlign ||
    stale.mission.state() == MissionState::GateSearchHold);
  // Valid visual guidance may legitimately align the next gate once stopped;
  // the old shadow identity must still not authorize its planner crossing.
  for (int tick = 0; tick < 20; ++tick) {
    stale.observe(1, true, true);
    const auto rejected = stale.update();
    EXPECT_EQ(stale.mission.target_epoch(), 1U);
    EXPECT_NE(stale.mission.state(), MissionState::GateCross);
    EXPECT_FALSE(rejected.planner_trajectory_active);
  }
}

TEST(MissionController, PlannerHandoffCannotCountTransverseTrackingFaultAsPassage)
{
  HandoffReferenceFollower flight;
  flight.initialize();
  while (flight.now < 20. && flight.telemetry.x < 1.27) {
    flight.observe(0);
    flight.update();
    ASSERT_EQ(flight.mission.target_epoch(), 0U);
    ASSERT_NE(flight.mission.state(), MissionState::AbortLanding);
  }
  ASSERT_TRUE(flight.previous.planner_trajectory_active);
  flight.telemetry.x = 1.31;
  flight.telemetry.y = .25;
  flight.observe(0, false);
  const auto output = flight.update(false);
  EXPECT_EQ(flight.mission.target_epoch(), 0U);
  EXPECT_EQ(flight.mission.state(), MissionState::AbortLanding);
  EXPECT_FALSE(output.planner_trajectory_active);
}

TEST(MissionController, PlannerHandoffTailHonorsVioHoldAndManualArmBoundary)
{
  auto config = continuous_handoff_test_config();
  MissionController waiting{config};
  auto unarmed = valid_telemetry();
  ASSERT_TRUE(waiting.start(0.));
  for (int tick = 0; tick < 20; ++tick) {
    const auto output = waiting.update(tick * .02, unarmed);
    EXPECT_EQ(waiting.state(), MissionState::WaitForArm);
    EXPECT_FALSE(output.request_arm);
    EXPECT_FALSE(output.planner_trajectory_active);
  }
  HandoffReferenceFollower flight;
  flight.initialize();
  flight.reach_first_handoff();
  const auto before = flight.previous;
  flight.telemetry.vio_prediction_error_ratio = .9;
  for (int tick = 0; tick < 12; ++tick) {
    flight.observe(1);
    const auto held = flight.update();
    EXPECT_EQ(flight.mission.target_epoch(), 1U);
    EXPECT_EQ(flight.mission.state(), MissionState::PostGateAcquire);
    EXPECT_TRUE(held.planner_trajectory_active);
    EXPECT_NEAR(held.target_x, before.target_x, 1e-9);
    EXPECT_NEAR(held.target_y, before.target_y, 1e-9);
    EXPECT_NEAR(held.target_z, before.target_z, 1e-9);
    EXPECT_EQ(held.continuous_trajectory_speed_scale, 0.);
    for (unsigned axis = 0; axis < 3; ++axis) {
      EXPECT_EQ(held.target_velocity[axis], 0.);
      EXPECT_EQ(held.target_acceleration[axis], 0.);
    }
  }
  flight.telemetry.armed = false;
  EXPECT_FALSE(flight.mission.request_operator_land(flight.now, flight.telemetry).publish_setpoint);
}

TEST(MissionController, PlannerHandoffDefersDistantSeamAndKeepsExistingTail)
{
  HandoffReferenceFollower baseline;
  HandoffReferenceFollower candidate;
  baseline.initialize();
  candidate.initialize();
  baseline.reach_first_handoff();
  candidate.reach_first_handoff();
  // Accumulate real new-gate observations without yet providing an admissible
  // shadow identity. Otherwise an earlier small-dt handoff hides this case.
  for (int tick = 0; tick < 8; ++tick) {
    baseline.observe(1, true, true);
    candidate.observe(1, true, true);
    baseline.update();
    candidate.update();
  }
  ASSERT_EQ(candidate.mission.state(), MissionState::PostGateAcquire);
  constexpr double delayed_dt = .15;
  ASSERT_GT(candidate.previous.target_velocity[0] * delayed_dt -
    .5 * candidate.config.planner_policy.maximum_acceleration_m_s2 * delayed_dt * delayed_dt,
    .375 * candidate.config.planner_policy.tracking_allowance_m);
  baseline.now += delayed_dt - baseline.dt;
  candidate.now += delayed_dt - candidate.dt;
  baseline.observe(1, true, true);
  candidate.observe(1); // Fresh, matching identity; only the distant seam rejects it.
  const auto expected = baseline.update();
  const auto deferred = candidate.update();
  EXPECT_EQ(candidate.mission.state(), MissionState::PostGateAcquire);
  EXPECT_EQ(candidate.mission.target_epoch(), 1U);
  ASSERT_TRUE(deferred.planner_trajectory_active);
  EXPECT_TRUE(deferred.publish_kinematic_feedforward);
  EXPECT_NEAR(deferred.target_x, expected.target_x, 1e-9);
  EXPECT_NEAR(deferred.target_y, expected.target_y, 1e-9);
  EXPECT_NEAR(deferred.target_z, expected.target_z, 1e-9);
  for (unsigned axis = 0; axis < 3; ++axis) {
    EXPECT_NEAR(deferred.target_velocity[axis], expected.target_velocity[axis], 1e-9);
    EXPECT_NEAR(deferred.target_acceleration[axis], expected.target_acceleration[axis], 1e-9);
  }
}

struct InertialHandoffResult
{
  double duration_s{-1.};
  double maximum_error_m{0.};
  std::array<double, 2> handoff_speed{};
  unsigned handoffs{0};
  unsigned intermediate_stops{0};
  unsigned inactive_ticks{0};
  unsigned completed{0};
  MissionState state{};
  std::string reason;
  std::string planner_status;
  double reported_y_correction_m{0.};
  double reported_z_correction_m{0.};
  double max_update_ms{0.};
  double total_update_ms{0.};
};

InertialHandoffResult run_handoff_inertial_model(MissionConfig config, bool position_correction)
{
  config.planner_policy.tracking_allowance_m = .16;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  advance_gate_alignment_to_align(mission, telemetry);
  constexpr double dt = .01;
  double maximum_error = 0.;
  double started = -1.;
  double finished = -1.;
  std::array<double, 2> handoff_speed{};
  unsigned handoffs = 0;
  unsigned inactive_ticks_after_start = 0;
  unsigned intermediate_stops = 0;
  bool was_active = false;
  double y_correction = 0., z_correction = 0.;
  double max_update_ms = 0., total_update_ms = 0.;
  for (double now = .6; now < 65. && mission.target_epoch() < 3U; now += dt) {
    const auto before = mission.state();
    const auto epoch = mission.target_epoch();
    telemetry.gate_guidance_valid = true;
    telemetry.gate_centered = true;
    telemetry.gate_guidance_age_s = 0.;
    telemetry.gate_guidance_observation_sequence++;
    telemetry.gate_forward_distance_m = 1. + 2. * epoch - telemetry.x;
    telemetry.gate_horizontal_error_m = -telemetry.y;
    telemetry.gate_vertical_error_m = -1. - telemetry.z;
    telemetry.gate_normal_valid = true;
    telemetry.gate_normal_age_s = 0.;
    telemetry.gate_normal_forward = 1.;
    telemetry.gate_normal_right = 0.;
    telemetry.gate_normal_down = 0.;
    mission.set_planner_observation(trial_observation(epoch, now));
    const auto update_started = std::chrono::steady_clock::now();
    const auto output = mission.update(now, telemetry);
    const double update_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - update_started).count();
    max_update_ms = std::max(max_update_ms, update_ms);
    total_update_ms += update_ms;
    EXPECT_FALSE(output.request_arm);
    if (output.planner_trajectory_active && started < 0.) started = now;
    if (started >= 0. && mission.target_epoch() < 3U && !output.planner_trajectory_active)
      ++inactive_ticks_after_start;
    if (was_active && !output.planner_trajectory_active && mission.target_epoch() < 3U)
      ++intermediate_stops;
    was_active = output.planner_trajectory_active;
    if (before == MissionState::PostGateAcquire && mission.state() == MissionState::GateCross) {
      if (handoffs < handoff_speed.size())
        handoff_speed[handoffs] = std::hypot(telemetry.vx, telemetry.vy, telemetry.vz);
      ++handoffs;
    }
    if (mission.state() == MissionState::AbortLanding) break;
    if (mission.target_epoch() == 3U) { finished = now; break; }
    if (!output.publish_setpoint) continue;
    if (output.planner_trajectory_active) {
      maximum_error = std::max(maximum_error, std::hypot(
        output.target_x - telemetry.x, output.target_y - telemetry.y, output.target_z - telemetry.z));
    }
    double* positions[] = {&telemetry.x, &telemetry.y, &telemetry.z};
    double* velocities[] = {&telemetry.vx, &telemetry.vy, &telemetry.vz};
    const double targets[] = {output.target_x, output.target_y, output.target_z};
    for (unsigned axis = 0; axis < 3; ++axis) {
      // Deterministic position P=.9/s and velocity response time constant=.2 s.
      // Acceleration saturation is a model assumption, not a measured PX4 limit.
      const double command = .9 * (targets[axis] - *positions[axis]) +
        (output.publish_kinematic_feedforward ? output.target_velocity[axis] : 0.);
      const double feedforward = output.publish_kinematic_feedforward ?
        output.target_acceleration[axis] : 0.;
      const double acceleration = std::clamp((command - *velocities[axis]) / .2 + feedforward,
        -1.5, 1.5);
      *positions[axis] += dt * *velocities[axis] + .5 * dt * dt * acceleration;
      *velocities[axis] += dt * acceleration;
    }
    if (position_correction && started >= 0. && now - started < 2. - 1e-8) {
      // An injected position/velocity inconsistency motivated by the log's
      // integrated residual, not a claim about its underlying estimator cause.
      // The report position receives this correction; report velocity does not.
      const double correction_dt = std::min(dt, 2. - (now - started));
      telemetry.y += .0179 * correction_dt;
      telemetry.z += .0188 * correction_dt;
      y_correction += .0179 * correction_dt;
      z_correction += .0188 * correction_dt;
    }
  }
  InertialHandoffResult result;
  result.duration_s = finished >= 0. ? finished - started : -1.;
  result.maximum_error_m = maximum_error;
  result.handoff_speed = handoff_speed;
  result.handoffs = handoffs;
  result.intermediate_stops = intermediate_stops;
  result.inactive_ticks = inactive_ticks_after_start;
  result.completed = mission.target_epoch();
  result.state = mission.state();
  result.reason = mission.reason();
  result.planner_status = mission.planner_status();
  result.reported_y_correction_m = y_correction;
  result.reported_z_correction_m = z_correction;
  result.max_update_ms = max_update_ms;
  result.total_update_ms = total_update_ms;
  return result;
}

void print_handoff_inertial_result(const char* label, const InertialHandoffResult& result)
{
  std::cout << label << " seconds=" << result.duration_s << " handoffs=" << result.handoffs
    << " actual_handoff_speeds=" << result.handoff_speed[0] << "," << result.handoff_speed[1]
    << " max_reference_error=" << result.maximum_error_m << " stops=" << result.intermediate_stops
    << " inactive_ticks=" << result.inactive_ticks << " epoch=" << result.completed
    << " reported_correction_yz=" << result.reported_y_correction_m << ","
    << result.reported_z_correction_m << " planner_status=" << result.planner_status
    << " max_update_ms=" << result.max_update_ms << " total_update_ms=" << result.total_update_ms
    << " reason=" << result.reason << std::endl;
}

TEST(MissionController, PlannerHandoffThreeGateReferenceWithInertialTrackingModel)
{
  auto config = continuous_handoff_test_config();
  config.planner_policy.maximum_speed_m_s = 1.;
  config.planner_policy.maximum_acceleration_m_s2 = 1.5;
  const auto result = run_handoff_inertial_model(config, false);
  print_handoff_inertial_result("handoff_inertial_model", result);
  EXPECT_EQ(result.completed, 3U) << result.reason;
  EXPECT_EQ(result.state, MissionState::SoftDescent) << result.reason;
  EXPECT_EQ(result.handoffs, 2U);
  EXPECT_EQ(result.inactive_ticks, 0U);
  EXPECT_GT(result.handoff_speed[0], .10);
  EXPECT_GT(result.handoff_speed[1], .10);
  EXPECT_LT(result.maximum_error_m, .16);
  EXPECT_GT(result.duration_s, 0.);
}

TEST(MissionController, PlannerHandoffModelToleratesBoundedPositionOnlyCorrections)
{
  auto config = continuous_handoff_test_config();
  config.planner_policy.maximum_speed_m_s = 1.;
  config.planner_policy.maximum_acceleration_m_s2 = 1.5;
  const auto result = run_handoff_inertial_model(config, true);
  print_handoff_inertial_result("handoff_position_correction_model", result);
  EXPECT_NEAR(result.reported_y_correction_m, .0358, 1e-9);
  EXPECT_NEAR(result.reported_z_correction_m, .0376, 1e-9);
  EXPECT_EQ(result.completed, 3U) << result.reason;
  EXPECT_EQ(result.state, MissionState::SoftDescent) << result.reason;
  EXPECT_EQ(result.handoffs, 2U);
  EXPECT_EQ(result.inactive_ticks, 0U);
  EXPECT_GT(result.handoff_speed[0], .10);
  EXPECT_GT(result.handoff_speed[1], .10);
  EXPECT_LT(result.maximum_error_m, .16);
}

TEST(MissionController, PlannerHandoffInertialModelProfileComparison)
{
  // All four runs use the same course, estimator-correction injection and
  // inertial model. This compares new executor configurations, not old flights.
  for (bool fast : {false, true}) {
    for (bool handoff : {false, true}) {
      auto config = continuous_handoff_test_config();
      config.planner_continuous_handoff = handoff;
      config.planner_policy.maximum_speed_m_s = fast ? 1. : .65;
      config.planner_policy.maximum_acceleration_m_s2 = fast ? 1.5 : .6;
      const auto result = run_handoff_inertial_model(config, true);
      const std::string label = std::string("new_executor_corrected_model_") +
        (fast ? "fast_" : "baseline_") + (handoff ? "handoff" : "stop");
      print_handoff_inertial_result(label.c_str(), result);
      EXPECT_EQ(result.completed, 3U) << label << ": " << result.reason;
      EXPECT_EQ(result.state, MissionState::SoftDescent) << label << ": " << result.reason;
    }
  }
}

TEST(MissionController, PlannerHandoffCandidateWithDeployedAcquisitionEvidence)
{
  auto config = continuous_handoff_test_config();
  config.gate_acquire_hold_s = .4;
  config.gate_acquire_evidence_window_s = .6;
  config.gate_acquire_min_observations = 4;
  config.planner_policy.maximum_speed_m_s = 1.;
  config.planner_policy.maximum_acceleration_m_s2 = 1.5;
  config.planner_policy.tracking_allowance_m = .16;
  config.planner_policy.tracking_full_speed_fraction = .6;
  config.planner_policy.tracking_hold_fraction = .9;
  config.planner_policy.post_distance_m = .8;
  const auto result = run_handoff_inertial_model(config, true);
  print_handoff_inertial_result("candidate_deployed_evidence_position_correction_model", result);
  EXPECT_EQ(result.completed, 3U) << result.reason;
  EXPECT_EQ(result.state, MissionState::SoftDescent) << result.reason;
  EXPECT_EQ(result.handoffs, 2U);
  EXPECT_EQ(result.intermediate_stops, 0U);
  EXPECT_EQ(result.inactive_ticks, 0U);
  EXPECT_GT(result.handoff_speed[0], .10);
  EXPECT_GT(result.handoff_speed[1], .10);
  EXPECT_LT(result.maximum_error_m, config.planner_policy.tracking_allowance_m);
}

}  // namespace

namespace {
MissionConfig feedback_trial_config() {
  auto config=continuous_handoff_test_config();
  config.planner_policy.cross_track_feedback=true;
  config.planner_policy.maximum_speed_m_s=1.;
  config.planner_policy.maximum_acceleration_m_s2=1.5;
  config.planner_policy.tracking_allowance_m=.16;
  config.planner_policy.tracking_full_speed_fraction=.6;
  config.planner_policy.tracking_hold_fraction=.9;
  return config;
}
}
TEST(MissionController, PlannerFeedbackCorrectsCrossTrackWithoutSlowingAndStillHonorsVioAndHardGuard) {
  MissionController mission{feedback_trial_config()};auto telemetry=valid_telemetry();
  advance_gate_alignment_to_align(mission,telemetry);
  telemetry.gate_guidance_valid=true;telemetry.gate_centered=true;telemetry.gate_forward_distance_m=1.;
  racing_px4_control::MissionOutput output;
  double now=.6;
  for(;now<1. && !output.planner_trajectory_active;now+=.02) {
    telemetry.gate_guidance_observation_sequence++;
    mission.set_planner_observation(trial_observation(0,now));
    output=mission.update(now,telemetry);
  }
  ASSERT_TRUE(output.planner_trajectory_active)<<mission.planner_status();
  telemetry.x=output.target_x;telemetry.y=output.target_y+.12;telemetry.z=output.target_z;
  output=mission.update(now,telemetry);
  ASSERT_TRUE(output.planner_trajectory_active);
  EXPECT_DOUBLE_EQ(output.continuous_trajectory_speed_scale,1.);
  EXPECT_LT(output.target_velocity[1],0.);
  EXPECT_LT(output.planner_tracking_diagnostics[4],0.);
  EXPECT_NEAR(output.planner_tracking_diagnostics[1],.12,1e-8);
  telemetry.vio_prediction_error_ratio=.9;
  const auto held=mission.update(now+.02,telemetry);
  EXPECT_TRUE(held.planner_trajectory_active);
  EXPECT_EQ(held.target_velocity,(std::array<double,3>{}));
  EXPECT_EQ(held.target_acceleration,(std::array<double,3>{}));
  EXPECT_EQ(held.target_x,output.target_x);
  telemetry.vio_prediction_error_ratio=0.;telemetry.y=output.target_y+.20;
  const auto failed=mission.update(now+.04,telemetry);
  EXPECT_EQ(mission.state(),MissionState::AbortLanding);
  EXPECT_FALSE(failed.planner_trajectory_active);
  EXPECT_EQ(mission.target_epoch(),0U);
  EXPECT_FALSE(failed.request_arm);
}
TEST(MissionController, PlannerFeedbackPreservesCommandVelocityAcrossTwoHandoffs) {
  HandoffReferenceFollower flight;
  flight.config=feedback_trial_config();flight.mission=MissionController{flight.config};
  flight.initialize();unsigned handoffs=0;
  while(flight.now<30. && flight.mission.target_epoch()<3U) {
    const auto epoch=flight.mission.target_epoch();flight.observe(epoch);
    if(flight.previous.planner_trajectory_active) {
      flight.telemetry.y=flight.previous.target_y+.03;
      flight.telemetry.z=flight.previous.target_z-.02;
    }
    const auto old=flight.previous;const auto state=flight.mission.state();
    const auto output=flight.update();
    ASSERT_NE(flight.mission.state(),MissionState::AbortLanding)<<flight.mission.reason();
    if(output.planner_trajectory_active) {
      EXPECT_LE(std::hypot(output.target_velocity[0],output.target_velocity[1],output.target_velocity[2]),1.+1e-6);
      EXPECT_LE(std::hypot(output.target_acceleration[0],output.target_acceleration[1],output.target_acceleration[2]),1.5+1e-6);
    }
    if(state==MissionState::PostGateAcquire && flight.mission.state()==MissionState::GateCross) {
      ++handoffs;
      EXPECT_GT(std::hypot(output.planner_tracking_diagnostics[3],output.planner_tracking_diagnostics[4],
        output.planner_tracking_diagnostics[5]),.01);
      for(unsigned k=0;k<3;++k) {
        EXPECT_NEAR(output.planner_tracking_diagnostics[3+k],old.planner_tracking_diagnostics[3+k],1e-9);
        EXPECT_NEAR(output.planner_tracking_diagnostics[6+k],old.planner_tracking_diagnostics[6+k],1e-9);
      }
      EXPECT_LE(std::hypot(output.target_velocity[0]-old.target_velocity[0],
        output.target_velocity[1]-old.target_velocity[1],output.target_velocity[2]-old.target_velocity[2]),
        1.5*flight.dt+1e-5);
    }
  }
  EXPECT_EQ(handoffs,2U);EXPECT_EQ(flight.mission.target_epoch(),3U);
}
TEST(MissionController, PlannerFeedbackRequiresExplicitControllerAlignedTrial) {
  auto config=planner_trial_config();config.planner_policy.cross_track_feedback=true;
  config.planner_policy.allow_controller_aligned_trial=false;
  EXPECT_THROW(MissionController{config},std::invalid_argument);
}


TEST(MissionController, NextGateHintUsesBriefHigherGateAfterStoppingWithoutAuthorizingCrossing)
{
  HandoffReferenceFollower f;
  f.config.next_gate_search_hint=true;
  f.config.gate_search_vertical_rate_m_s=.15;
  f.config.next_gate_hint_vertical_rate_m_s=.30;
  f.mission=MissionController{f.config};
  f.initialize();
  bool observed=false;
  while(f.now<20. && f.mission.target_epoch()==0) {
    f.observe(0);
    f.update();
    if(!observed && f.mission.state()==MissionState::GateCross && f.telemetry.x>.7) {
      auto view=f.telemetry;
      view.gate_forward_distance_m=3.-view.x;
      view.gate_horizontal_error_m=-view.y;
      view.gate_vertical_error_m=-1.6-view.z;
      view.gate_guidance_observation_shape=GateShape::Rectangle;
      f.mission.observe_next_gate_hint(f.now,f.now,view);
      observed=true;
      ASSERT_TRUE(f.mission.next_gate_hint().valid);
    }
  }
  ASSERT_TRUE(observed);
  ASSERT_EQ(f.mission.target_epoch(),1U);
  while(f.now<25. && f.mission.state()!=MissionState::GateSearchHold) {
    f.observe(1,false);auto o=f.update();
    EXPECT_NEAR(o.target_z,-1.,.01); // No modification of the active stopping spline.
  }
  ASSERT_EQ(f.mission.state(),MissionState::GateSearchHold);
  const double start=f.now;
  const double x=f.telemetry.x,y=f.telemetry.y;
  while(f.now<start+1.) {
    f.observe(1,false);auto o=f.update();
    EXPECT_EQ(f.mission.state(),MissionState::GateSearchHold);
    EXPECT_EQ(f.mission.target_epoch(),1U);
    EXPECT_FALSE(o.planner_trajectory_active);
    EXPECT_NEAR(o.target_x,x,1e-9);EXPECT_NEAR(o.target_y,y,1e-9);
  }
  EXPECT_LT(f.telemetry.z,-1.25);
  EXPECT_GT(f.telemetry.z,-1.32);
}

namespace {
HandoffReferenceFollower hint_flight() {
  HandoffReferenceFollower f;
  f.config.next_gate_search_hint=true;
  f.config.gate_search_vertical_rate_m_s=.15;
  f.mission=MissionController{f.config};
  f.initialize();
  while(f.now<20. && f.mission.state()!=MissionState::GateCross) {f.observe(0);f.update();}
  return f;
}
Telemetry higher_gate_view(const HandoffReferenceFollower& f) {
  auto t=f.telemetry;t.gate_forward_distance_m=3.-t.x;
  t.gate_horizontal_error_m=-t.y;t.gate_vertical_error_m=-1.6-t.z;
  t.gate_guidance_observation_shape=GateShape::Rectangle;return t;
}
}

TEST(MissionController, NextGateHintRejectsCurrentWrongShapeLateAndOutOfBoundaryObservations) {
  auto f=hint_flight();auto t=higher_gate_view(f);
  for(int bad=0;bad<9;++bad) {
    auto v=t;double source=f.now;
    if(bad==0) {v.gate_forward_distance_m=1.-v.x;}
    if(bad==1) v.gate_guidance_observation_shape=GateShape::Circle;
    if(bad==2) source-=.2;
    if(bad==3) source+=.01;
    if(bad==4) v.position_age_s=.2;
    if(bad==5) v.gate_vertical_error_m=-5.;
    if(bad==6) v.gate_horizontal_error_m=2.;
    if(bad==7) v.position_age_s=-.01;
    if(bad==8) v.position_age_s=std::numeric_limits<double>::quiet_NaN();
    f.mission.observe_next_gate_hint(source,f.now,v);
    EXPECT_FALSE(f.mission.next_gate_hint().valid)<<bad;
  }
  f.mission.observe_next_gate_hint(f.now,f.now,t);
  ASSERT_TRUE(f.mission.next_gate_hint().valid);
  EXPECT_NEAR(f.mission.next_gate_hint().center[2],-1.6,1e-12);
  // Invalid frame following a brief valid event must not erase the cue.
  f.telemetry.gate_guidance_valid=false;
  f.mission.update(f.now,f.telemetry);
  EXPECT_TRUE(f.mission.next_gate_hint().valid);
  EXPECT_EQ(f.mission.target_epoch(),0U);
}

TEST(MissionController, NextGateHintCannotRefreshDuplicateOrSurviveResetOrConflict) {
  auto f=hint_flight();auto t=higher_gate_view(f);
  const double stamp=f.now;
  f.mission.observe_next_gate_hint(stamp,stamp,t);
  f.mission.observe_next_gate_hint(stamp,stamp+.02,t);
  EXPECT_EQ(f.mission.next_gate_hint().observations,1U);
  auto other=t;other.gate_vertical_error_m+=.5;
  f.mission.observe_next_gate_hint(stamp+.03,stamp+.03,other);
  EXPECT_FALSE(f.mission.next_gate_hint().valid);
  f.mission.observe_next_gate_hint(stamp+.04,stamp+.04,t);
  ASSERT_TRUE(f.mission.next_gate_hint().valid);
  f.mission.invalidate_next_gate_hint(stamp+.05);
  f.mission.observe_next_gate_hint(stamp+.04,stamp+.06,t);
  EXPECT_FALSE(f.mission.next_gate_hint().valid);
}

TEST(MissionController, NextGateHintExpiresAndCannotBypassVioHold) {
  auto f=hint_flight();
  while(f.now<20. && f.telemetry.x<.7) {f.observe(0);f.update();}
  auto t=higher_gate_view(f);
  f.mission.observe_next_gate_hint(f.now,f.now,t);const double stamp=f.now;
  while(f.now<25. && f.mission.state()!=MissionState::GateSearchHold) {
    f.observe(f.mission.target_epoch(),false);f.update();
  }
  ASSERT_EQ(f.mission.state(),MissionState::GateSearchHold);
  ASSERT_TRUE(f.mission.next_gate_hint().valid);
  const double z=f.previous.target_z;
  f.telemetry.vio_prediction_error_ratio=.9;
  for(int i=0;i<20;++i) {f.observe(1,false);auto o=f.update();EXPECT_DOUBLE_EQ(o.target_z,z);}
  f.telemetry.vio_prediction_error_ratio=0.;
  while(f.now<stamp+7.02) {f.observe(1,false);f.update();}
  EXPECT_FALSE(f.mission.next_gate_hint().valid);
  EXPECT_EQ(f.mission.target_epoch(),1U);
}

TEST(MissionController, NextGateHintDisabledAndDifferentShapeSequenceKeepOldBehavior) {
  HandoffReferenceFollower f;f.initialize();
  while(f.now<20. && f.mission.state()!=MissionState::GateCross) {f.observe(0);f.update();}
  f.mission.observe_next_gate_hint(f.now,f.now,higher_gate_view(f));
  EXPECT_FALSE(f.mission.next_gate_hint().valid);
  auto c=continuous_handoff_test_config();c.next_gate_search_hint=true;
  c.next_gate_hint_vertical_rate_m_s=.31;
  EXPECT_THROW(MissionController{c},std::invalid_argument);
  c.next_gate_hint_vertical_rate_m_s=.30;c.planner_continuous_handoff=false;
  EXPECT_THROW(MissionController{c},std::invalid_argument);
}


TEST(MissionController, NextGateHintAcceptsRecorded1728BriefObservationAsSearchCueOnly) {
  auto f=hint_flight();
  // Recorded geometry rigidly moved into the fixture's gate frame. This is a
  // snapshot admission test, not a replay of vehicle/camera motion after edits.
  f.config.max_horizontal_distance_m=10.;f.mission=MissionController{f.config};
  f.telemetry=valid_telemetry();f.now=.6;f.initialize();
  while(f.now<20. && f.telemetry.x<.2) {f.observe(0);f.update();}
  auto v=f.telemetry;
  v.x=1.0178424464222906;v.y=-.01573419687647528;v.z=-.968897376168744;
  v.heading=.004535555839538574;v.position_age_s=.01057887077331543;
  v.gate_forward_distance_m=2.012712883117449;
  v.gate_horizontal_error_m=-.165485473749718;
  v.gate_vertical_error_m=-.6356867353307141;
  v.gate_guidance_observation_shape=GateShape::Rectangle;
  f.mission.observe_next_gate_hint(f.now-.04695572274633786,f.now,v);
  const auto hint=f.mission.next_gate_hint();
  ASSERT_TRUE(hint.valid);
  EXPECT_EQ(hint.observations,1U);
  EXPECT_NEAR(hint.center[2],-1.6045841114994581,1e-10);
  EXPECT_EQ(f.mission.target_epoch(),0U);
  EXPECT_EQ(f.mission.state(),MissionState::GateCross);
}

TEST(MissionController, NextGateHintRejectsRectangleCueWhenNextGateIsCircle) {
  auto f=hint_flight();f.config.task_sequence={GateShape::Rectangle,GateShape::Circle,GateShape::Rectangle};
  f.mission=MissionController{f.config};f.telemetry=valid_telemetry();f.now=.6;
  f.telemetry.gate_shape=GateShape::Rectangle;f.initialize();
  while(f.now<20. && f.mission.state()!=MissionState::GateCross) {f.observe(0);f.update();}
  ASSERT_EQ(f.mission.state(),MissionState::GateCross);
  f.mission.observe_next_gate_hint(f.now,f.now,higher_gate_view(f));
  EXPECT_FALSE(f.mission.next_gate_hint().valid);
}

namespace {
HandoffReferenceFollower remembered_flight(bool enabled=true) {
  HandoffReferenceFollower f;
  f.config.planner_remembered_handoff=enabled;
  f.config.planner_policy.maximum_speed_m_s=1.;f.config.planner_policy.maximum_acceleration_m_s2=1.5;
  f.config.planner_policy.cross_track_feedback=true;
  f.config.task_sequence={GateShape::Rectangle,GateShape::Rectangle,GateShape::Circle};
  f.mission=MissionController(f.config);f.initialize();
  f.telemetry.gate_shape=GateShape::Rectangle;f.telemetry.gate_guidance_observation_shape=GateShape::Rectangle;
  return f;
}
racing_px4_control::PreviewDetection remembered_detection(double now) {
  racing_px4_control::PreviewDetection d;d.shape=1;d.quality=.8;
  d.gate=trial_observation(1,now);d.gate.complete_frame=true;d.gate.target={3.,.2,-1.5};return d;
}
}
TEST(MissionController, RememberedHandoffUsesConfirmedGateDuringVisualDropout) {
  auto f=remembered_flight();
  bool requested=false,adopted=false;double source=0.;
  for(int i=0;i<1400 && !adopted;++i) {
    f.observe(0,f.mission.target_epoch()==0);
    f.update();
    if(!requested && f.mission.state()==MissionState::GateCross) {
      auto d=remembered_detection(f.now);
      f.mission.observe_forward_gates(f.now,f.now,{d},f.telemetry);
      if(auto request=f.mission.take_remembered_handoff_request(f.now,f.telemetry)) {
        source=request->next.source_time_s;requested=true;
        auto result=racing_px4_control::prepare_stopping_tail_preview(request->active,request->current,
          request->next,request->elapsed_s,request->lead_s,request->now_s,request->policy);
        ASSERT_TRUE(result.witness)<<result.reason;
        f.mission.submit_remembered_handoff(request->id,std::move(result));
      }
    }
    adopted=f.mission.planner_status()=="remembered_handoff_executing_gate_2";
    ASSERT_NE(f.mission.state(),MissionState::AbortLanding)<<f.mission.reason();
  }
  EXPECT_TRUE(requested)<<f.mission.planner_status()<<" state="<<MissionController::state_name(f.mission.state());ASSERT_TRUE(adopted)<<f.mission.planner_status();
  EXPECT_EQ(f.mission.target_epoch(),1U);EXPECT_EQ(f.mission.state(),MissionState::GateCross);
  EXPECT_GT(f.now-source,.2);
  EXPECT_GT(std::hypot(f.telemetry.vx,f.telemetry.vy,f.telemetry.vz),.3);
  for(int i=0;i<700 && f.mission.target_epoch()==1;++i) {
    f.observe(1,false);f.update();ASSERT_NE(f.mission.state(),MissionState::AbortLanding)<<f.mission.reason();
  }
  EXPECT_EQ(f.mission.target_epoch(),2U);

}

TEST(MissionController, RememberedHandoffFailureModesKeepOriginalStoppingTail) {
  for(int fault=0;fault<5;++fault) {
    auto f=remembered_flight();auto baseline=remembered_flight(false);
    std::optional<racing_px4_control::RememberedHandoffRequest> request;
    for(int i=0;i<1000 && !request;++i) {
      f.observe(0);baseline.observe(0);f.update();baseline.update();
      f.mission.observe_forward_gates(f.now,f.now,{remembered_detection(f.now)},f.telemetry);
      request=f.mission.take_remembered_handoff_request(f.now,f.telemetry);
    }
    ASSERT_TRUE(request)<<fault;
    auto result=racing_px4_control::prepare_stopping_tail_preview(request->active,request->current,
      request->next,request->elapsed_s,request->lead_s,request->now_s,request->policy);
    ASSERT_TRUE(result.witness)<<result.reason;
    if(fault==0)result.witness.reset(); // Failed solve.
    if(fault==1)f.mission.invalidate_next_gate_hint(f.now); // Localization reset / invalidation.
    if(fault==2) {
      auto conflict=remembered_detection(f.now+.001);conflict.gate.target[2]-=.35;
      f.mission.observe_forward_gates(f.now+.001,f.now+.001,{conflict},f.telemetry);
    }
    if(fault!=3)f.mission.submit_remembered_handoff(request->id+(fault==4?1:0),std::move(result));
    for(int i=0;i<400 && f.mission.state()!=MissionState::GateSearchHold;++i) {
      const bool visible=f.mission.target_epoch()==0;
      f.observe(0,visible);baseline.observe(0,visible);
      const auto a=f.update(),b=baseline.update();
      EXPECT_EQ(f.mission.state(),baseline.mission.state())<<fault;
      EXPECT_NEAR(a.target_x,b.target_x,1e-12);EXPECT_NEAR(a.target_y,b.target_y,1e-12);EXPECT_NEAR(a.target_z,b.target_z,1e-12);
      EXPECT_NE(f.mission.planner_status(),"remembered_handoff_executing_gate_2");
      if(fault==3 && i==100) f.mission.submit_remembered_handoff(request->id,std::move(result)); // Missed seam.
    }
    EXPECT_EQ(f.mission.state(),MissionState::GateSearchHold)<<fault;
  }
}

TEST(MissionController, RememberedHandoffRecoversBoundedTrackingLagWithoutRefreshingTarget) {
  // The 23:13 flight cleared gate 1 after the nominal seam because the vehicle
  // lagged its reference by a few centimetres. Model that timing mismatch at
  // the real 20 ms mission period, rather than the ideal follower above. This
  // is a state/trajectory regression, not an airframe or camera simulation.
  for (const double forward_lag : {0., .03, .05, .07}) {
    SCOPED_TRACE(forward_lag);
    auto f = remembered_flight();
    // Match the deployed trial values verified in
    // analysis_outputs/handoff_stability_20260908/deployment/wait_for_arm_verification.json.
    // The default fixture's 0.08 * 0.375 = 0.03 m full-speed budget would
    // deliberately reject these flight-sized lags before seam recovery.
    f.config.planner_policy.tracking_allowance_m = .16;
    f.config.planner_policy.tracking_full_speed_fraction = .6;
    f.config.planner_policy.tracking_hold_fraction = .9;
    f.mission = MissionController(f.config);
    f.telemetry = valid_telemetry();
    f.initialize();
    f.telemetry.gate_shape = GateShape::Rectangle;
    f.telemetry.gate_guidance_observation_shape = GateShape::Rectangle;
    std::optional<racing_px4_control::RememberedHandoffRequest> pending;
    std::optional<racing_px4_control::StoppingTailPreview> prepared;
    double ready_at = 0.;
    double first_source = 0.;
    double first_request_time = 0.;
    std::uint64_t first_id = 0;
    unsigned requests = 0;
    bool adopted = false;
    bool missed_seam = false;
    bool recovered_with_new_request = false;
    bool searched = false;
    std::ostringstream trace;
    std::string previous_status;
    for (int tick = 0; tick < 1200 && !adopted; ++tick) {
      const double current_tick = f.now;
      // A bounded worker delay must not be mistaken for a result that is
      // arbitrarily stale. Source timestamps never advance after requesting.
      if (pending && current_tick + 1e-9 >= ready_at) {
        trace << "submit t=" << current_tick << " id=" << pending->id << '\n';
        f.mission.submit_remembered_handoff(pending->id, std::move(*prepared));
        pending.reset();
        prepared.reset();
      }
      f.observe(0, f.mission.target_epoch() == 0U);
      const auto control_telemetry = f.telemetry;
      const auto out = f.update(false);
      f.now += HandoffReferenceFollower::dt;  // 10 ms fixture + 10 ms = 20 ms.
      if (f.mission.planner_status() != previous_status) {
        previous_status = f.mission.planner_status();
        trace << "update t=" << current_tick << " x=" << f.telemetry.x
          << " ref=" << out.target_x << " epoch=" << f.mission.target_epoch()
          << " state=" << MissionController::state_name(f.mission.state())
          << " status=" << previous_status << '\n';
      }
      ASSERT_NE(f.mission.state(), MissionState::AbortLanding) << f.mission.reason();
      if (out.publish_setpoint) {
        // Build the offset by waiting for the reference to move ahead; do
        // not inject an instantaneous backwards position jump at activation.
        const double next_x = out.planner_trajectory_active ?
          std::max(f.telemetry.x, out.target_x - forward_lag) : out.target_x;
        f.telemetry.vx = (next_x - f.telemetry.x) / .02;
        f.telemetry.vy = (out.target_y - f.telemetry.y) / .02;
        f.telemetry.vz = (out.target_z - f.telemetry.z) / .02;
        f.telemetry.x = next_x;
        f.telemetry.y = out.target_y;
        f.telemetry.z = out.target_z;
      }
      missed_seam |= f.mission.planner_status() == "remembered_handoff_discarded:missed_seam";
      searched |= f.mission.target_epoch() == 1U &&
        f.mission.state() == MissionState::GateSearchHold;
      adopted = f.mission.planner_status() == "remembered_handoff_executing_gate_2";
      if (adopted) break;
      if (first_id == 0 && f.mission.state() == MissionState::GateCross) {
        f.mission.observe_forward_gates(current_tick, current_tick,
          {remembered_detection(current_tick)}, control_telemetry);
      }
      if (!pending) {
        // update() advances the fixture clock. Production submits the worker
        // request in the same cycle as that update, not one cycle in the future.
        if (auto request = f.mission.take_remembered_handoff_request(current_tick, control_telemetry)) {
          ++requests;
          trace << "request t=" << current_tick << " id=" << request->id
            << " elapsed=" << request->elapsed_s << " lead=" << request->lead_s
            << " age=" << current_tick-request->next.source_time_s << '\n';
          if (first_id == 0) {
            first_id = request->id;
            first_source = request->next.source_time_s;
            first_request_time = current_tick;
          } else {
            EXPECT_GT(request->id, first_id);
            EXPECT_DOUBLE_EQ(request->next.source_time_s, first_source);
            recovered_with_new_request = true;
          }
          prepared = racing_px4_control::prepare_stopping_tail_preview(
            request->active, request->current, request->next,
            request->elapsed_s, request->lead_s, request->now_s, request->policy);
          ASSERT_TRUE(prepared->witness) << prepared->reason;
          pending = std::move(request);
          ready_at = current_tick + .08;
        }
      }
      if (searched) break;
    }
    ASSERT_GT(first_id, 0U);
    EXPECT_FALSE(searched);
    ASSERT_TRUE(adopted) << "status=" << f.mission.planner_status()
      << " requests=" << requests << " missed_seam=" << missed_seam << '\n' << trace.str();
    if (missed_seam) EXPECT_TRUE(recovered_with_new_request);
    EXPECT_LT(f.now - first_source, .8 + .02);
    EXPECT_LT(f.now - first_request_time, .8);
    EXPECT_EQ(f.mission.target_epoch(), 1U);
    EXPECT_EQ(f.mission.state(), MissionState::GateCross);
    EXPECT_GT(f.telemetry.vx, .1);
    // The admitted crossing must finish even though no new gate image arrived.
    for (int tick = 0; tick < 700 && f.mission.target_epoch() == 1U; ++tick) {
      f.observe(1, false);
      f.update();
      ASSERT_NE(f.mission.state(), MissionState::AbortLanding) << f.mission.reason();
    }
    EXPECT_EQ(f.mission.target_epoch(), 2U);
  }
}

TEST(MissionController, RememberedHandoffRequiresExplicitTrialAndRectangleSequence) {
  auto c=continuous_handoff_test_config();c.planner_remembered_handoff=true;
  EXPECT_THROW(MissionController{c},std::invalid_argument);
  c.planner_policy.cross_track_feedback=true;c.task_sequence={GateShape::Rectangle,GateShape::Circle};
  EXPECT_THROW(MissionController{c},std::invalid_argument);
  c.task_sequence={GateShape::Rectangle,GateShape::Rectangle};c.planner_continuous_handoff=false;
  EXPECT_THROW(MissionController{c},std::invalid_argument);
}


namespace {
HandoffReferenceFollower candidate_approach_flight(bool enabled=true) {
  HandoffReferenceFollower f;
  f.config.planner_remembered_handoff=true;
  f.config.planner_candidate_approach=enabled;
  f.config.planner_policy.maximum_speed_m_s=1.;
  f.config.planner_policy.maximum_acceleration_m_s2=1.5;
  f.config.planner_policy.cross_track_feedback=true;
  f.config.task_sequence={GateShape::Rectangle,GateShape::Rectangle,GateShape::Circle};
  f.mission=MissionController(f.config);f.initialize();
  f.telemetry.gate_shape=GateShape::Rectangle;
  f.telemetry.gate_guidance_observation_shape=GateShape::Rectangle;
  return f;
}
void observe_two_candidate_frames(HandoffReferenceFollower& f) {
  // Latest flight had two consistent images separated by only one camera period.
  // They are a cue for an approach, never four-frame crossing confirmation.
  for(const double offset:{.033,0.}) {
    const double source=f.now-offset;
    f.mission.observe_forward_gates(source,f.now,{remembered_detection(source)},f.telemetry);
  }
}
std::optional<racing_px4_control::RememberedHandoffRequest>
two_frame_candidate_request(HandoffReferenceFollower& f) {
  bool observed=false;
  for(int i=0;i<1400;++i) {
    f.observe(0,f.mission.target_epoch()==0);f.update();
    if(!observed && f.mission.state()==MissionState::GateCross && f.telemetry.x>=1.) {
      observe_two_candidate_frames(f);observed=true;
    }
    if(auto request=f.mission.take_remembered_handoff_request(f.now,f.telemetry)) return request;
    if(f.mission.target_epoch()!=0) break;
  }
  return {};
}
}

TEST(MissionController, TwoFrameCandidateMovesToStandOffWithoutAuthorizingSecondCrossing) {
  auto f=candidate_approach_flight();
  const auto request=two_frame_candidate_request(f);
  ASSERT_TRUE(request)<<f.mission.planner_status();
  ASSERT_TRUE(request->approach_only);
  auto result=racing_px4_control::prepare_stopping_tail_preview(request->active,request->current,
    request->next,request->elapsed_s,request->lead_s,request->now_s,request->policy,
    request->approach_only);
  ASSERT_TRUE(result.witness)<<result.reason;
  const auto& path=result.witness->trajectory();
  const auto seam=request->active.trajectory().sample_at(result.seam_elapsed_s);
  const auto begin=path.sample_at(0.);const auto end=path.sample_at(path.duration_s());
  ASSERT_TRUE(seam);ASSERT_TRUE(begin);ASSERT_TRUE(end);
  for(int i=0;i<3;++i) {
    EXPECT_NEAR(begin->translation.position[i],seam->translation.position[i],1e-7);
    EXPECT_NEAR(begin->translation.velocity[i],seam->translation.velocity[i],1e-7);
    EXPECT_NEAR(begin->translation.acceleration[i],seam->translation.acceleration[i],1e-7);
    EXPECT_NEAR(end->translation.position[i],request->next.target[i]+.90*request->next.normal[i],1e-7);
    EXPECT_NEAR(end->translation.velocity[i],0.,1e-7);
    EXPECT_NEAR(end->translation.acceleration[i],0.,1e-7);
  }
  for(const auto& point:path.translation_control_points_m()) {
    double stand_off=0.;
    for(int i=0;i<3;++i)stand_off+=(point[i]-request->next.target[i])*request->next.normal[i];
    EXPECT_GE(stand_off,.90-1e-7);
  }
  EXPECT_LE(result.witness->bounds().maximum_returned_velocity_field_norm_m_s,.8+1e-7);
  EXPECT_LE(result.witness->bounds().maximum_returned_acceleration_field_norm_m_s2,1.+1e-7);
  f.mission.submit_remembered_handoff(request->id,std::move(result));
  bool approached=false;
  const double deadline=f.now+25.;
  while(f.now<deadline && f.mission.state()!=MissionState::GateSearchHold) {
    f.observe(0,f.mission.target_epoch()==0);
    const auto out=f.update();
    ASSERT_NE(f.mission.state(),MissionState::AbortLanding)<<f.mission.reason();
    EXPECT_LE(f.mission.target_epoch(),1U);
    if(f.mission.target_epoch()==1U) {
      EXPECT_NE(f.mission.state(),MissionState::GateCross);
      EXPECT_LE(out.target_x,2.10+1e-7);
      if(out.target_x>1.90) {
        approached=true;
        if(f.mission.state()!=MissionState::GateSearchHold)
          EXPECT_EQ(f.mission.state(),MissionState::PostGateAcquire);
      }
    }
  }
  EXPECT_TRUE(approached); // Original stopping tail ends at x=1.8, before this cue.
  EXPECT_EQ(f.mission.state(),MissionState::GateSearchHold);
  EXPECT_EQ(f.mission.target_epoch(),1U);
  EXPECT_NEAR(f.telemetry.x,2.10,.03);
}

TEST(MissionController, TwoFrameCandidateOptOutRetainsOriginalStoppingTail) {
  auto f=candidate_approach_flight(false);
  EXPECT_FALSE(two_frame_candidate_request(f));
  while(f.now<25. && f.mission.state()!=MissionState::GateSearchHold) {
    f.observe(0,false);f.update();
    EXPECT_FALSE(f.mission.take_remembered_handoff_request(f.now,f.telemetry));
    EXPECT_LE(f.mission.target_epoch(),1U);
  }
  EXPECT_EQ(f.mission.state(),MissionState::GateSearchHold);
  EXPECT_EQ(f.mission.target_epoch(),1U);
  EXPECT_NEAR(f.telemetry.x,1.80,.03);
}

TEST(MissionController, PartialApproachWaitsForEvidenceThatSurvivesItsFutureSeam) {
  auto f=candidate_approach_flight();bool anchored=false;
  while(f.now<15. && f.mission.target_epoch()==0U) {
    f.observe(0);f.update();
    if(!anchored && f.mission.state()==MissionState::GateCross && f.telemetry.x>=.40) {
      for(double offset:{.04,0.}) f.mission.observe_forward_gates(f.now-offset,f.now,
        {remembered_detection(f.now-offset)},f.telemetry);
      anchored=true;
    }
  }
  ASSERT_TRUE(anchored);
  ASSERT_EQ(f.mission.state(),MissionState::PostGateAcquire);
  for(double age:{.15,.11}) {
    auto partial=remembered_detection(f.now-age).gate;
    partial.complete_frame=false;partial.error_region_checked=true;partial.center_error_m=.1;
    f.mission.observe_partial_approach(f.now,partial,f.telemetry);
  }
  // Valid now, but it expires before the earliest 100 ms seam. Do not occupy
  // the async worker and then discard the result several control ticks later.
  EXPECT_FALSE(f.mission.take_remembered_handoff_request(f.now,f.telemetry));
  auto fresh=remembered_detection(f.now).gate;
  fresh.complete_frame=false;fresh.error_region_checked=true;fresh.center_error_m=.1;
  f.mission.observe_partial_approach(f.now,fresh,f.telemetry);
  const auto request=f.mission.take_remembered_handoff_request(f.now,f.telemetry);
  ASSERT_TRUE(request);
  EXPECT_FALSE(request->next.complete_frame);
  EXPECT_LE(request->now_s+request->lead_s+.02-request->next.source_time_s,.2+1e-9);
}

TEST(MissionController, FreshPartialFramesExecuteApproachAfterFullCandidateExpiresWithoutCrossing) {
  auto f = candidate_approach_flight();
  bool anchored = false;
  double anchor_source = 0.;
  // Two full observations establish association early, but no worker request
  // is made while that complete-frame candidate is fresh. Four-frame passage
  // confirmation is deliberately never supplied.
  while (f.now < 15. && f.mission.target_epoch() == 0U) {
    const double current_tick = f.now;
    f.observe(0);
    f.update();
    f.now += HandoffReferenceFollower::dt;
    if (!anchored && f.mission.state() == MissionState::GateCross && f.telemetry.x >= .40) {
      for (const double offset : {.04, 0.}) {
        auto detection = remembered_detection(current_tick - offset);
        f.mission.observe_forward_gates(current_tick - offset, current_tick,
          {detection}, f.telemetry);
      }
      anchored = true;
      anchor_source = current_tick;
    }
    ASSERT_NE(f.mission.state(), MissionState::AbortLanding) << f.mission.reason();
  }
  ASSERT_TRUE(anchored);
  ASSERT_EQ(f.mission.state(), MissionState::PostGateAcquire);
  ASSERT_GT(f.now - anchor_source, .8);
  ASSERT_LT(f.now - anchor_source, 2.);
  ASSERT_FALSE(f.mission.take_remembered_handoff_request(f.now, f.telemetry));

  std::optional<racing_px4_control::RememberedHandoffRequest> pending;
  std::optional<racing_px4_control::StoppingTailPreview> prepared;
  double ready_at = 0.;
  double last_partial = -1.;
  unsigned partial_frames = 0;
  bool requested = false;
  bool executed = false;
  bool moving_while_climbing = false;
  const double start_z = f.telemetry.z;
  for (int tick = 0; tick < 700 && f.mission.state() != MissionState::GateSearchHold; ++tick) {
    const double current_tick = f.now;
    f.observe(1, false);
    const auto control_telemetry = f.telemetry;
    if (!executed && (last_partial < 0. || current_tick - last_partial >= .04 - 1e-9)) {
      auto partial = remembered_detection(current_tick).gate;
      partial.complete_frame = false;
      partial.error_region_checked = true;
      partial.error_region_nonempty = false;  // No certified opening for passage.
      partial.center_error_m = .10;
      partial.target[2] -= .05;  // Bounded update of the earlier associated gate.
      f.mission.observe_partial_approach(current_tick, partial, control_telemetry);
      last_partial = current_tick;
      ++partial_frames;
    }
    if (pending && current_tick + 1e-9 >= ready_at) {
      f.mission.submit_remembered_handoff(pending->id, std::move(*prepared));
      pending.reset();
      prepared.reset();
    }
    const auto out = f.update();
    f.now += HandoffReferenceFollower::dt;
    ASSERT_NE(f.mission.state(), MissionState::AbortLanding) << f.mission.reason();
    EXPECT_EQ(f.mission.target_epoch(), 1U);
    EXPECT_NE(f.mission.state(), MissionState::GateCross);
    EXPECT_LE(out.target_x, 2.10 + 1e-7);
    executed |= f.mission.planner_status() == "candidate_approach_executing_gate_2";
    if (executed && out.publish_kinematic_feedforward &&
        out.target_z < start_z - .05 && out.target_velocity[0] > .05 &&
        out.target_velocity[2] < -.05) moving_while_climbing = true;
    if (!requested) {
      if (auto request = f.mission.take_remembered_handoff_request(current_tick, control_telemetry)) {
        ASSERT_GE(partial_frames, 2U);
        ASSERT_TRUE(request->approach_only);
        ASSERT_FALSE(request->next.complete_frame);
        ASSERT_TRUE(request->next.approach_anchor);
        EXPECT_DOUBLE_EQ(request->next.approach_anchor->source_time_s, anchor_source);
        EXPECT_GT(request->next.source_time_s - anchor_source, .8);
        prepared = racing_px4_control::prepare_stopping_tail_preview(
          request->active, request->current, request->next, request->elapsed_s,
          request->lead_s, request->now_s, request->policy, true);
        ASSERT_TRUE(prepared->witness) << prepared->reason;
        ready_at = current_tick + .08;
        pending = std::move(request);
        requested = true;
      }
    }
  }
  EXPECT_TRUE(requested) << f.mission.planner_status();
  EXPECT_TRUE(executed) << f.mission.planner_status();
  EXPECT_TRUE(moving_while_climbing);
  EXPECT_EQ(f.mission.target_epoch(), 1U);
  EXPECT_EQ(f.mission.state(), MissionState::GateSearchHold);
  EXPECT_GT(f.telemetry.x, 1.80);
  EXPECT_LE(f.telemetry.x, 2.10 + 1e-7);
  EXPECT_NEAR(f.telemetry.z, -1.55, .03);
}

TEST(MissionController, CandidateConflictInvalidationWrongIdAndLateResultCannotReplaceStoppingTail) {
  for(int fault=0;fault<4;++fault) {
    SCOPED_TRACE(fault);
    auto f=candidate_approach_flight();
    const auto request=two_frame_candidate_request(f);
    ASSERT_TRUE(request);ASSERT_TRUE(request->approach_only);
    auto result=racing_px4_control::prepare_stopping_tail_preview(request->active,request->current,
      request->next,request->elapsed_s,request->lead_s,request->now_s,request->policy,true);
    ASSERT_TRUE(result.witness)<<result.reason;
    if(fault==0) {
      auto conflict=remembered_detection(f.now+.001);conflict.gate.target[2]-=.35;
      f.mission.observe_forward_gates(f.now+.001,f.now+.001,{conflict},f.telemetry);
    }
    if(fault==1)f.mission.invalidate_next_gate_hint(f.now); // Changed localization generation.
    if(fault!=3)f.mission.submit_remembered_handoff(request->id+(fault==2?1:0),std::move(result));
    for(int i=0;i<800 && f.mission.state()!=MissionState::GateSearchHold;++i) {
      f.observe(0,f.mission.target_epoch()==0);const auto out=f.update();
      ASSERT_NE(f.mission.state(),MissionState::AbortLanding)<<f.mission.reason();
      EXPECT_LE(out.target_x,1.80+1e-7);
      EXPECT_LE(f.mission.target_epoch(),1U);
      if(f.mission.target_epoch()==1U)EXPECT_NE(f.mission.state(),MissionState::GateCross);
      if(fault==3 && i==100)f.mission.submit_remembered_handoff(request->id,std::move(result));
    }
    EXPECT_EQ(f.mission.state(),MissionState::GateSearchHold);
    EXPECT_NEAR(f.telemetry.x,1.80,.03);
  }
}


TEST(MissionController, CandidateRequestRejectsCrossingWitnessEvenWithMatchingIdAndSeam) {
  auto f=candidate_approach_flight();
  const auto request=two_frame_candidate_request(f);
  ASSERT_TRUE(request);ASSERT_TRUE(request->approach_only);
  // Simulate a worker that accidentally forgot the approach_only argument.
  // The witness has valid dynamics and the exact requested PVA seam, but its
  // terminal point is beyond the unconfirmed gate. Admission must recheck it.
  auto wrong_result=racing_px4_control::prepare_stopping_tail_preview(request->active,
    request->current,request->next,request->elapsed_s,request->lead_s,request->now_s,
    request->policy,false);
  ASSERT_TRUE(wrong_result.witness)<<wrong_result.reason;
  const auto& path=wrong_result.witness->trajectory();
  const auto begin=path.sample_at(0.);
  const auto seam=request->active.trajectory().sample_at(wrong_result.seam_elapsed_s);
  const auto end=path.sample_at(path.duration_s());
  ASSERT_TRUE(begin);ASSERT_TRUE(seam);ASSERT_TRUE(end);
  for(int i=0;i<3;++i) {
    EXPECT_NEAR(begin->translation.position[i],seam->translation.position[i],1e-7);
    EXPECT_NEAR(begin->translation.velocity[i],seam->translation.velocity[i],1e-7);
    EXPECT_NEAR(begin->translation.acceleration[i],seam->translation.acceleration[i],1e-7);
  }
  double terminal_stand_off=0.;
  for(int i=0;i<3;++i)
    terminal_stand_off+=(end->translation.position[i]-request->next.target[i])*request->next.normal[i];
  ASSERT_LT(terminal_stand_off,0.);
  f.mission.submit_remembered_handoff(request->id,std::move(wrong_result));
  for(int i=0;i<800 && f.mission.state()!=MissionState::GateSearchHold;++i) {
    f.observe(0,f.mission.target_epoch()==0);const auto out=f.update();
    ASSERT_NE(f.mission.state(),MissionState::AbortLanding)<<f.mission.reason();
    EXPECT_NE(f.mission.planner_status(),"candidate_approach_executing_gate_2");
    EXPECT_LE(out.target_x,1.80+1e-7);
    EXPECT_LE(f.mission.target_epoch(),1U);
    if(f.mission.target_epoch()==1U)EXPECT_NE(f.mission.state(),MissionState::GateCross);
  }
  EXPECT_EQ(f.mission.state(),MissionState::GateSearchHold);
  EXPECT_EQ(f.mission.target_epoch(),1U);
  EXPECT_NEAR(f.telemetry.x,1.80,.03);
}

TEST(MissionController, ConfirmedFramesUpgradePendingApproachAndInvalidateItsWorkerResult) {
  auto f=candidate_approach_flight();
  const auto approach=two_frame_candidate_request(f);
  ASSERT_TRUE(approach);ASSERT_TRUE(approach->approach_only);
  auto old_result=racing_px4_control::prepare_stopping_tail_preview(approach->active,
    approach->current,approach->next,approach->elapsed_s,approach->lead_s,approach->now_s,
    approach->policy,true);
  ASSERT_TRUE(old_result.witness)<<old_result.reason;
  const double first_two_received=f.now;
  std::optional<racing_px4_control::RememberedHandoffRequest> crossing;
  int extra_frames=0;
  for(int i=0;i<30 && !crossing;++i) {
    f.observe(0);f.update();
    ASSERT_EQ(f.mission.state(),MissionState::GateCross);
    if((extra_frames==0 && f.now-first_two_received>=.08) ||
        (extra_frames==1 && f.now-first_two_received>=.17)) {
      f.mission.observe_forward_gates(f.now,f.now,{remembered_detection(f.now)},f.telemetry);
      ++extra_frames;
    }
    crossing=f.mission.take_remembered_handoff_request(f.now,f.telemetry);
  }
  ASSERT_EQ(extra_frames,2);
  ASSERT_TRUE(crossing)<<f.mission.planner_status();
  EXPECT_FALSE(crossing->approach_only);
  EXPECT_NE(crossing->id,approach->id);
  auto crossing_result=racing_px4_control::prepare_stopping_tail_preview(crossing->active,
    crossing->current,crossing->next,crossing->elapsed_s,crossing->lead_s,crossing->now_s,
    crossing->policy,crossing->approach_only);
  ASSERT_TRUE(crossing_result.witness)<<crossing_result.reason;
  f.mission.submit_remembered_handoff(crossing->id,std::move(crossing_result));
  // The older worker finishes last. It must neither overwrite nor invalidate
  // the new accepted result, even though it belongs to the same visual target.
  f.mission.submit_remembered_handoff(approach->id,std::move(old_result));
  bool adopted=false;
  for(int i=0;i<300 && !adopted;++i) {
    f.observe(0,f.mission.target_epoch()==0);f.update();
    ASSERT_NE(f.mission.state(),MissionState::AbortLanding)<<f.mission.reason();
    EXPECT_NE(f.mission.planner_status(),"candidate_approach_executing_gate_2");
    adopted=f.mission.planner_status()=="remembered_handoff_executing_gate_2";
  }
  EXPECT_TRUE(adopted)<<f.mission.planner_status();
  EXPECT_EQ(f.mission.target_epoch(),1U);
  EXPECT_EQ(f.mission.state(),MissionState::GateCross);
}

TEST(MissionController, RememberedHandoffRepeatsAcrossMixedThreeAndSixGateSequences) {
  for(unsigned count:{3U,6U}) {
    SCOPED_TRACE(count);
    HandoffReferenceFollower f;
    f.config.enable_planner_gate_sequence=count!=3;
    f.config.gate_count=count;f.config.max_horizontal_distance_m=20.;
    f.config.planner_remembered_handoff=true;f.config.planner_policy.cross_track_feedback=true;
    f.config.planner_policy.maximum_speed_m_s=1.;f.config.planner_policy.maximum_acceleration_m_s2=1.5;
    f.config.task_sequence.clear();
    for(unsigned i=0;i<count;++i)f.config.task_sequence.push_back(i%2 ? GateShape::Circle:GateShape::Rectangle);
    f.mission=MissionController(f.config);f.initialize();
    std::vector<bool> early(count,false),adopted(count,false);
    double last_frame=-1.;
    for(int i=0;i<14000 && f.mission.target_epoch()<count;++i) {
      const auto epoch=f.mission.target_epoch();
      f.telemetry.gate_shape=f.config.task_sequence[epoch];
      f.telemetry.gate_guidance_observation_shape=f.telemetry.gate_shape;
      f.observe(epoch,epoch==0);
      f.update();
      ASSERT_NE(f.mission.state(),MissionState::AbortLanding)<<f.mission.reason();
      const auto current=f.mission.target_epoch();
      if(current>=count)break;
      if(!adopted[current] && f.mission.planner_status()=="remembered_handoff_executing_gate_"+std::to_string(current+1)) {
        adopted[current]=true;
        EXPECT_GT(std::hypot(f.telemetry.vx,f.telemetry.vy,f.telemetry.vz),.1);
      }
      const unsigned next=current+(f.mission.state()==MissionState::GateCross ? 1:0);
      if(next>=count || next==0)continue;
      if(f.now-last_frame>=.04) {
        auto d=remembered_detection(f.now);d.shape=next%2 ? 2:1;
        d.gate.target={1.+2.*next,.15*(next%2),-1.-.20*(next%3)};
        f.mission.observe_forward_gates(f.now,f.now,{d},f.telemetry);last_frame=f.now;
      }
      if(auto r=f.mission.take_remembered_handoff_request(f.now,f.telemetry)) {
        EXPECT_EQ(r->next.epoch,r->current.epoch+1);
        if(f.mission.state()==MissionState::GateCross)early[r->next.epoch]=true;
        auto result=racing_px4_control::prepare_stopping_tail_preview(r->active,r->current,r->next,
          r->elapsed_s,r->lead_s,r->now_s,r->policy,r->approach_only);
        ASSERT_TRUE(result.witness)<<r->next.epoch<<":"<<result.reason;
        f.mission.submit_remembered_handoff(r->id,std::move(result));
      }
    }
    EXPECT_EQ(f.mission.target_epoch(),count)<<f.mission.planner_status();
    EXPECT_EQ(f.mission.state(),MissionState::SoftDescent);
    for(unsigned i=1;i<count;++i){EXPECT_TRUE(early[i])<<i;EXPECT_TRUE(adopted[i])<<i;}
  }
}

TEST(MissionController, GateSequenceRequiresExplicitFiniteKnownOrderAndManualArm) {
  auto c=continuous_handoff_test_config();c.enable_planner_gate_sequence=true;c.gate_count=6;
  c.task_sequence=std::vector<GateShape>(6,GateShape::Circle);
  EXPECT_NO_THROW(MissionController{c});
  for(int fault=0;fault<6;++fault) {
    auto invalid=c;
    if(fault==0)invalid.task_sequence.pop_back();
    if(fault==1)invalid.task_sequence[3]=GateShape::Unknown;
    if(fault==2)invalid.allow_arming_command=true;
    if(fault==3)invalid.enable_three_plus_three=true;
    if(fault==4){invalid.gate_count=65;invalid.task_sequence.resize(65,GateShape::Circle);}
    if(fault==5){invalid.gate_count=1;invalid.task_sequence.resize(1);}
    EXPECT_THROW(MissionController{invalid},std::invalid_argument)<<fault;
  }
}
TEST(MissionController, LaterGateFailedResetConflictingAndLatePlansRetainStoppingTail) {
  for(int fault=0;fault<5;++fault) {
    SCOPED_TRACE(fault);auto f=remembered_flight();bool injected=false;
    std::optional<racing_px4_control::StoppingTailPreview> late;
    std::uint64_t late_id=0;double late_at=0.;
    double last_frame=-1.;
    for(int i=0;i<6000 && f.mission.state()!=MissionState::GateSearchHold;++i) {
      f.observe(f.mission.target_epoch(),f.mission.target_epoch()==0);f.update();
      ASSERT_NE(f.mission.state(),MissionState::AbortLanding)<<f.mission.reason();
      ASSERT_LE(f.mission.target_epoch(),2U);
      if(late && f.now>late_at){f.mission.submit_remembered_handoff(late_id,std::move(*late));late.reset();}
      if(injected)continue;
      const auto epoch=f.mission.target_epoch();
      const auto next=epoch+(f.mission.state()==MissionState::GateCross ? 1:0);
      if(next==0 || next>=3)continue;
      if(f.now-last_frame>=.04) {
        auto d=remembered_detection(f.now);d.shape=next==2 ? 2:1;
        d.gate.target={1.+2.*next,0.,-1.};
        f.mission.observe_forward_gates(f.now,f.now,{d},f.telemetry);last_frame=f.now;
      }
      if(auto r=f.mission.take_remembered_handoff_request(f.now,f.telemetry)) {
        auto result=racing_px4_control::prepare_stopping_tail_preview(r->active,r->current,r->next,
          r->elapsed_s,r->lead_s,r->now_s,r->policy);
        ASSERT_TRUE(result.witness)<<result.reason;
        if(r->next.epoch==2) {
          injected=true;
          if(fault==0)result.witness.reset();
          if(fault==1)f.mission.invalidate_next_gate_hint(f.now);
          if(fault==2) {
            auto d=remembered_detection(f.now+.001);d.shape=2;d.gate.target={5.,.4,-1.};
            f.mission.observe_forward_gates(f.now+.001,f.now+.001,{d},f.telemetry);
          }
          if(fault==3){late=std::move(result);late_id=r->id;late_at=f.now+1.;continue;}
        }
        f.mission.submit_remembered_handoff(r->id+(injected && fault==4?1:0),std::move(result));
      }
    }
    EXPECT_TRUE(injected);EXPECT_EQ(f.mission.target_epoch(),2U);
    EXPECT_EQ(f.mission.state(),MissionState::GateSearchHold);
    EXPECT_NE(f.mission.planner_status(),"remembered_handoff_executing_gate_3");
    EXPECT_NEAR(f.telemetry.x,3.8,.02);
  }
}

TEST(FirstGateCrossing, ClimbingStartsRemainFeasibleWithTrackingFeedbackReserve) {
  for(double height:{.55,.65,.75,.85}) {
    auto r=climbing_first_gate_request();r.policy.cross_track_feedback=true;
    r.policy.post_distance_m=.8;r.reference.terminal={2.3,0.,-1.};
    r.start.position[2]=-height;
    auto result=racing_px4_control::prepare_first_gate_crossing(r);
    ASSERT_TRUE(result.witness)<<height<<":"<<result.reason;
    EXPECT_NEAR(result.witness->trajectory().sample_at(0.)->translation.velocity[2],-.3,1e-7);
    EXPECT_LE(result.witness->bounds().maximum_returned_velocity_field_norm_m_s,.8+1e-7);
    EXPECT_LE(result.witness->bounds().maximum_returned_acceleration_field_norm_m_s2,1.+1e-7);
  }
}

TEST(MissionController, FirstGateConfirmedTargetSurvivesBriefInvalidGuidanceAtActivation) {
  auto c=first_gate_trial_config();c.gate_acquire_hold_s=.4;
  MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
  t.z=-1.;t.gate_shape=GateShape::Rectangle;t.gate_guidance_valid=true;
  t.gate_forward_distance_m=1.5;t.gate_vertical_error_m=0.;
  auto o=trial_observation(0,.32);o.target={1.5,0.,-1.};
  m.set_planner_observation(o);m.update(.32,t);
  o.source_time_s=.38;m.set_planner_observation(o);m.update(.38,t);
  auto r=m.take_first_gate_request(.38,t);ASSERT_TRUE(r);
  auto result=racing_px4_control::prepare_first_gate_crossing(*r);ASSERT_TRUE(result.witness)<<result.reason;
  m.submit_first_gate_result(r->id,std::move(result));
  t.gate_guidance_valid=false;t.gate_guidance_age_s=.10;
  const auto output=m.update(.48,t);
  EXPECT_EQ(m.state(),MissionState::GateCross)<<m.planner_status();
  EXPECT_TRUE(output.publish_kinematic_feedforward);
}

TEST(MissionController, FirstGateMemoryCannotBridgeLongDropoutConflictOrReset) {
  for(int fault=0;fault<6;++fault) {
    SCOPED_TRACE(fault);auto c=first_gate_trial_config();c.gate_acquire_hold_s=.4;
    MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
    t.z=-1.;t.gate_shape=GateShape::Rectangle;t.gate_guidance_valid=true;
    t.gate_forward_distance_m=1.5;t.gate_vertical_error_m=0.;
    auto o=trial_observation(0,.32);o.target={1.5,0.,-1.};
    m.set_planner_observation(o);m.update(.32,t);
    o.source_time_s=.38;m.set_planner_observation(o);m.update(.38,t);
    auto r=m.take_first_gate_request(.38,t);ASSERT_TRUE(r);
    auto result=racing_px4_control::prepare_first_gate_crossing(*r);ASSERT_TRUE(result.witness);
    m.submit_first_gate_result(r->id,std::move(result));
    double now=.48;
    if(fault==0){now=.98;t.gate_guidance_valid=false;t.gate_guidance_age_s=.6;}
    if(fault==1){o.track_id=8;o.source_time_s=.46;m.set_planner_observation(o);}
    if(fault==2){o.target[1]=.3;o.source_time_s=.46;m.set_planner_observation(o);}
    if(fault==3)m.invalidate_next_gate_hint(.46);
    if(fault==4){t.gate_shape=GateShape::Circle;}
    if(fault==5){t.gate_shape=GateShape::Circle;t.gate_guidance_valid=false;}
    const auto output=m.update(now,t);
    EXPECT_NE(m.state(),MissionState::GateCross)<<m.planner_status();
    EXPECT_FALSE(output.planner_trajectory_active);
  }
}

TEST(MissionController, FirstGateSingleFrameApproachesAndStopsBeforeUnconfirmedGate) {
  auto c=first_gate_trial_config();c.planner_first_gate_approach=true;c.gate_acquire_hold_s=.4;
  MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
  t.z=-1.3;t.gate_shape=GateShape::Rectangle;t.gate_guidance_valid=true;
  t.gate_forward_distance_m=1.6;t.gate_vertical_error_m=.3;
  auto o=trial_observation(0,.32);o.target={1.6,0.,-1.};
  m.set_planner_observation(o);m.update(.32,t);
  auto r=m.take_first_gate_request(.32,t);ASSERT_TRUE(r);EXPECT_TRUE(r->approach_only);
  auto result=racing_px4_control::prepare_first_gate_approach(*r);ASSERT_TRUE(result.witness)<<result.reason;
  const auto path=result.witness->trajectory();m.submit_first_gate_result(r->id,std::move(result));
  t.gate_guidance_valid=false;t.gate_guidance_age_s=.1;
  auto output=m.update(.42,t);ASSERT_EQ(m.state(),MissionState::FirstGateApproach)<<m.planner_status();
  EXPECT_EQ(m.target_epoch(),0U);EXPECT_TRUE(output.publish_kinematic_feedforward);
  bool simultaneous=false;
  for(int i=1;i<800 && m.state()==MissionState::FirstGateApproach;++i) {
    const auto at=path.sample_at(std::min(i*.02,path.duration_s()));ASSERT_TRUE(at);
    t.x=at->translation.position[0];t.z=at->translation.position[2];
    t.vx=at->translation.velocity[0];t.vz=at->translation.velocity[2];
    t.gate_guidance_age_s=.1+i*.02;
    // Re-delivery of the same source image cannot manufacture confirmation.
    m.set_planner_observation(o);output=m.update(.42+i*.02,t);
    EXPECT_EQ(m.target_epoch(),0U);EXPECT_LE(output.target_x,.7+1e-6);
    if(output.target_velocity[0]>.10 && std::abs(output.target_velocity[2])>.05)simultaneous=true;
  }
  EXPECT_TRUE(simultaneous);EXPECT_EQ(m.state(),MissionState::GateSearchHold);
  EXPECT_NEAR(output.target_x,.7,1e-6);EXPECT_NEAR(output.target_z,-1.,1e-6);
  EXPECT_FALSE(output.planner_trajectory_active);
}

TEST(MissionController, FirstGateApproachConfirmationSplicesWithoutStopping) {
  auto c=first_gate_trial_config();c.planner_first_gate_approach=true;c.gate_acquire_hold_s=.4;
  MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
  t.z=-1.3;t.gate_shape=GateShape::Rectangle;t.gate_guidance_valid=true;
  t.gate_forward_distance_m=1.6;t.gate_vertical_error_m=.3;
  t.gate_guidance_observation_sequence=1;
  auto o=trial_observation(0,.32);o.target={1.6,0.,-1.};
  m.set_planner_observation(o);m.update(.32,t);
  auto r=m.take_first_gate_request(.32,t);ASSERT_TRUE(r);ASSERT_TRUE(r->approach_only);
  auto result=racing_px4_control::prepare_first_gate_approach(*r);ASSERT_TRUE(result.witness)<<result.reason;
  const auto path=result.witness->trajectory();m.submit_first_gate_result(r->id,std::move(result));
  t.gate_guidance_valid=false;t.gate_guidance_age_s=.1;
  m.update(.42,t);ASSERT_EQ(m.state(),MissionState::FirstGateApproach);
  bool requested=false,joined=false;
  for(int i=1;i<90 && m.state()==MissionState::FirstGateApproach;++i) {
    const double now=.42+i*.02;
    const auto at=path.sample_at(std::min(i*.02,path.duration_s()));ASSERT_TRUE(at);
    t.x=at->translation.position[0];t.z=at->translation.position[2];
    t.vx=at->translation.velocity[0];t.vz=at->translation.velocity[2];
    if(i>=15) {
      o.source_time_s=now;m.set_planner_observation(o);
      t.gate_guidance_valid=true;t.gate_guidance_age_s=0.;++t.gate_guidance_observation_sequence;
      t.gate_forward_distance_m=1.6-t.x;t.gate_vertical_error_m=-1.-t.z;
    } else t.gate_guidance_age_s=.1+i*.02;
    auto output=m.update(now,t);
    if(m.state()==MissionState::GateCross) {
      joined=true;EXPECT_GT(output.target_velocity[0],.05);
      EXPECT_GT(std::abs(output.target_velocity[2]),.01);
      for(int axis=0;axis<3;++axis) {
        EXPECT_NEAR((axis==0?output.target_x:axis==1?output.target_y:output.target_z),at->translation.position[axis],1e-6);
        EXPECT_NEAR(output.target_velocity[axis],at->translation.velocity[axis],1e-6);
        EXPECT_NEAR(output.target_acceleration[axis],at->translation.acceleration[axis],1e-6);
      }
      break;
    }
    if(i>=15 && !requested) {
      // The ROS timer requests work just after advancing the active clock.
      auto next=m.take_first_gate_request(now+.001,t);ASSERT_TRUE(next)<<m.planner_status();
      EXPECT_FALSE(next->approach_only);EXPECT_GE(next->active_seam_s,0.);
      const auto seam=path.sample_at(next->active_seam_s);ASSERT_TRUE(seam);
      for(int axis=0;axis<3;++axis) EXPECT_NEAR(next->start.acceleration[axis],seam->translation.acceleration[axis],1e-9);
      auto crossing=racing_px4_control::prepare_first_gate_crossing(*next);
      ASSERT_TRUE(crossing.witness)<<crossing.reason;
      m.submit_first_gate_result(next->id,std::move(crossing));requested=true;
    }
  }
  EXPECT_TRUE(requested);EXPECT_TRUE(joined)<<m.planner_status();EXPECT_EQ(m.target_epoch(),0U);
}

TEST(MissionController, FirstGateApproachFrameResetDoesNotExecuteOldReference) {
  auto c=first_gate_trial_config();c.planner_first_gate_approach=true;
  MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
  t.z=-1.;t.gate_shape=GateShape::Rectangle;t.gate_guidance_valid=true;
  t.gate_forward_distance_m=1.6;t.gate_vertical_error_m=0.;
  auto o=trial_observation(0,.32);o.target={1.6,0.,-1.};
  m.set_planner_observation(o);m.update(.32,t);
  auto r=m.take_first_gate_request(.32,t);ASSERT_TRUE(r);
  auto result=racing_px4_control::prepare_first_gate_approach(*r);ASSERT_TRUE(result.witness);
  m.submit_first_gate_result(r->id,std::move(result));m.update(.42,t);
  ASSERT_EQ(m.state(),MissionState::FirstGateApproach);
  m.invalidate_next_gate_hint(.43);const auto output=m.update(.44,t);
  EXPECT_EQ(m.state(),MissionState::AbortLanding);EXPECT_FALSE(output.planner_trajectory_active);
  EXPECT_EQ(m.target_epoch(),0U);
}
TEST(MissionController, FirstGateApproachSplicePreservesNonzeroFeedback) {
  auto c=first_gate_trial_config();c.planner_first_gate_approach=true;c.gate_acquire_hold_s=.4;
  c.planner_policy.cross_track_feedback=true;c.planner_policy.tracking_full_speed_fraction=.5;
  MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
  t.z=-1.3;t.gate_shape=GateShape::Rectangle;t.gate_guidance_valid=true;
  t.gate_forward_distance_m=1.6;t.gate_vertical_error_m=.3;
  t.gate_guidance_observation_sequence=1;
  auto o=trial_observation(0,.32);o.target={1.6,0.,-1.};
  m.set_planner_observation(o);m.update(.32,t);
  auto r=m.take_first_gate_request(.32,t);ASSERT_TRUE(r);ASSERT_TRUE(r->approach_only);
  auto result=racing_px4_control::prepare_first_gate_approach(*r);ASSERT_TRUE(result.witness)<<result.reason;
  const auto path=result.witness->trajectory();m.submit_first_gate_result(r->id,std::move(result));
  t.gate_guidance_valid=false;t.gate_guidance_age_s=.1;
  m.update(.42,t);ASSERT_EQ(m.state(),MissionState::FirstGateApproach);
  bool requested=false,joined=false;
  std::array<double,3> last_feedback{},last_feedback_acceleration{};
  for(int i=1;i<90 && m.state()==MissionState::FirstGateApproach;++i) {
    const double now=.42+i*.02;
    const auto at=path.sample_at(std::min(i*.02,path.duration_s()));ASSERT_TRUE(at);
    t.x=at->translation.position[0];t.z=at->translation.position[2];
    t.vx=at->translation.velocity[0];t.vz=at->translation.velocity[2];
    t.y=-.06;t.vy=.12;t.gate_horizontal_error_m=.06;
    if(i>=45) {
      o.source_time_s=now;m.set_planner_observation(o);
      t.gate_guidance_valid=true;t.gate_guidance_age_s=0.;++t.gate_guidance_observation_sequence;
      t.gate_forward_distance_m=1.6-t.x;t.gate_vertical_error_m=-1.-t.z;
    } else t.gate_guidance_age_s=.1+i*.02;
    auto output=m.update(now,t);
    if(m.state()==MissionState::GateCross) {
      EXPECT_NEAR(last_feedback[1],.12,1e-6);
      joined=true;EXPECT_GT(output.target_velocity[0],.05);
      EXPECT_GT(std::abs(output.target_velocity[2]),.01);
      for(int axis=0;axis<3;++axis) {
        EXPECT_NEAR((axis==0?output.target_x:axis==1?output.target_y:output.target_z),at->translation.position[axis],1e-6);
        EXPECT_NEAR(output.target_velocity[axis],at->translation.velocity[axis]+last_feedback[axis],1e-6);
        EXPECT_NEAR(output.target_acceleration[axis],at->translation.acceleration[axis]+last_feedback_acceleration[axis],1e-6);
      }
      break;
    }
    for(int axis=0;axis<3;++axis) {
      last_feedback[axis]=output.planner_tracking_diagnostics[3+axis];
      last_feedback_acceleration[axis]=output.planner_tracking_diagnostics[6+axis];
    }
    if(i>=48 && !requested) {
      auto next=m.take_first_gate_request(now,t);ASSERT_TRUE(next)<<m.planner_status();
      EXPECT_FALSE(next->approach_only);EXPECT_GE(next->active_seam_s,0.);
      const auto seam=path.sample_at(next->active_seam_s);ASSERT_TRUE(seam);
      for(int axis=0;axis<3;++axis) EXPECT_NEAR(next->start.acceleration[axis],seam->translation.acceleration[axis],1e-9);
      auto crossing=racing_px4_control::prepare_first_gate_crossing(*next);
      ASSERT_TRUE(crossing.witness)<<crossing.reason;
      m.submit_first_gate_result(next->id,std::move(crossing));requested=true;
    }
  }
  EXPECT_TRUE(requested);EXPECT_TRUE(joined)<<m.planner_status();EXPECT_EQ(m.target_epoch(),0U);
}

TEST(MissionController, FirstGateSingleGuidanceEventSurvivesInvalidBoolBeforeTimer) {
  auto c=first_gate_trial_config();c.planner_first_gate_approach=true;c.gate_acquire_hold_s=.4;
  MissionController m{c};auto t=valid_telemetry();advance_gate_search_to_takeoff(m,t);
  t.z=-1.3;t.gate_shape=GateShape::Rectangle;t.gate_guidance_valid=false;
  t.gate_guidance_observation_sequence=1;t.gate_guidance_observation_shape=GateShape::Rectangle;
  t.gate_forward_distance_m=1.6;t.gate_vertical_error_m=.3;
  auto o=trial_observation(0,.32);o.target={1.6,0.,-1.};
  m.set_planner_observation(o);m.update(.32,t);
  auto r=m.take_first_gate_request(.32,t);ASSERT_TRUE(r);EXPECT_TRUE(r->approach_only);
  auto result=racing_px4_control::prepare_first_gate_approach(*r);ASSERT_TRUE(result.witness)<<result.reason;
  const auto path=result.witness->trajectory();m.submit_first_gate_result(r->id,std::move(result));
  t.gate_guidance_valid=false;t.gate_guidance_age_s=.1;
  auto output=m.update(.42,t);ASSERT_EQ(m.state(),MissionState::FirstGateApproach)<<m.planner_status();
  EXPECT_EQ(m.target_epoch(),0U);EXPECT_TRUE(output.publish_kinematic_feedforward);
  bool simultaneous=false;
  for(int i=1;i<800 && m.state()==MissionState::FirstGateApproach;++i) {
    const auto at=path.sample_at(std::min(i*.02,path.duration_s()));ASSERT_TRUE(at);
    t.x=at->translation.position[0];t.z=at->translation.position[2];
    t.vx=at->translation.velocity[0];t.vz=at->translation.velocity[2];
    t.gate_guidance_age_s=.1+i*.02;
    // Re-delivery of the same source image cannot manufacture confirmation.
    m.set_planner_observation(o);output=m.update(.42+i*.02,t);
    EXPECT_EQ(m.target_epoch(),0U);EXPECT_LE(output.target_x,.7+1e-6);
    if(output.target_velocity[0]>.10 && std::abs(output.target_velocity[2])>.05)simultaneous=true;
  }
  EXPECT_TRUE(simultaneous);EXPECT_EQ(m.state(),MissionState::GateSearchHold);
  EXPECT_NEAR(output.target_x,.7,1e-6);EXPECT_NEAR(output.target_z,-1.,1e-6);
  EXPECT_FALSE(output.planner_trajectory_active);
}


TEST(MissionController, PreparedHandoffDoesNotLoseSeamToStateTransitionTick) {
  unsigned opportunities=0;
  for (double lag : {.02,.025,.03,.035,.04,.045,.05,.055,.06,.065,.07,.075,.08}) {
    auto f=remembered_flight();
    f.config.planner_policy.tracking_allowance_m=.16;
    f.config.planner_policy.tracking_full_speed_fraction=.6;
    f.config.planner_policy.tracking_hold_fraction=.9;
    f.mission=MissionController(f.config);f.telemetry=valid_telemetry();f.initialize();
    f.telemetry.gate_shape=GateShape::Rectangle;f.telemetry.gate_guidance_observation_shape=GateShape::Rectangle;
    std::optional<racing_px4_control::RememberedHandoffRequest> pending;
    std::optional<racing_px4_control::StoppingTailPreview> result;
    double ready=0.,cleared_at=-1.;bool submitted=false,adopted=false,missed=false;unsigned requests=0;
    for(int tick=0;tick<1200;++tick) {
      const double now=f.now;
      if(pending && now+1e-9>=ready) {
        f.mission.submit_remembered_handoff(pending->id,std::move(*result));pending.reset();result.reset();submitted=true;
      }
      f.observe(0,f.mission.target_epoch()==0);
      const auto telemetry=f.telemetry;const auto before=f.mission.target_epoch();
      const auto output=f.update(false);f.now+=HandoffReferenceFollower::dt;
      ASSERT_NE(f.mission.state(),MissionState::AbortLanding)<<f.mission.reason();
      missed |= f.mission.planner_status()=="remembered_handoff_discarded:missed_seam";
      if(before==0 && f.mission.target_epoch()==1 && submitted) {
        cleared_at=now;
        // These 4/4.5 cm tracking lags put the prepared seam inside the
        // clearance transition tick of this 20 ms reference follower.
        // Do not estimate the trajectory clock from request wall time.
        if(lag==.04 || lag==.045) {
          ++opportunities;
          EXPECT_EQ(f.mission.planner_status(),"remembered_handoff_executing_gate_2")<<"lag="<<lag;
        }
      }
      if(f.mission.planner_status()=="remembered_handoff_executing_gate_2") {
        adopted=true;
        std::cout<<"SEAM_AB lag="<<lag<<" clear="<<cleared_at<<" adopt="<<now
          <<" delay="<<now-cleared_at<<" requests="<<requests<<" missed="<<missed<<'\n';
        EXPECT_GT(output.target_velocity[0],.1);
        break;
      }
      if(output.publish_setpoint) {
        const double x=output.planner_trajectory_active ? std::max(f.telemetry.x,output.target_x-lag) : output.target_x;
        f.telemetry.vx=(x-f.telemetry.x)/.02;f.telemetry.vy=(output.target_y-f.telemetry.y)/.02;f.telemetry.vz=(output.target_z-f.telemetry.z)/.02;
        f.telemetry.x=x;f.telemetry.y=output.target_y;f.telemetry.z=output.target_z;
      }
      if(!requests && f.mission.state()==MissionState::GateCross)
        f.mission.observe_forward_gates(now,now,{remembered_detection(now)},telemetry);
      if(!pending)if(auto r=f.mission.take_remembered_handoff_request(now,telemetry)) {
        ++requests;ready=now+.08;submitted=false;
        result=racing_px4_control::prepare_stopping_tail_preview(r->active,r->current,r->next,r->elapsed_s,r->lead_s,r->now_s,r->policy);
        ASSERT_TRUE(result->witness)<<result->reason;pending=std::move(r);
      }
    }
    EXPECT_TRUE(adopted)<<"lag="<<lag;
  }
  EXPECT_EQ(opportunities,2U);
}

TEST(MissionController, LateConfirmationRecoversAcrossWorkerAndVisualDelays) {
  for(double worker_delay:{.04,.08,.12,.20}) for(double guidance_delay:{0.,.1,.3,.6}) {
    auto f=candidate_approach_flight();
    const auto approach=two_frame_candidate_request(f);ASSERT_TRUE(approach);
    auto ready=racing_px4_control::prepare_stopping_tail_preview(approach->active,
      approach->current,approach->next,approach->elapsed_s,approach->lead_s,
      approach->now_s,approach->policy,true);ASSERT_TRUE(ready.witness);
    f.mission.submit_remembered_handoff(approach->id,std::move(ready));
    const double start=f.now;unsigned extra=0,requests=0;double clear=-1.,approached=-1.,cross=-1.;
    std::optional<racing_px4_control::StoppingTailPreview> pending;std::uint64_t id=0;double due=0.;
    for(int i=0;i<3000 && f.mission.target_epoch()<2;++i) {
      if(pending && f.now>=due) {f.mission.submit_remembered_handoff(id,std::move(*pending));pending.reset();}
      const unsigned epoch=f.mission.target_epoch();
      const bool visible=epoch==0 || (clear>=0 && f.now-clear>=guidance_delay);
      f.observe(epoch,visible);
      if(epoch==1 && visible) {
        f.telemetry.gate_horizontal_error_m=.2-f.telemetry.y;
        f.telemetry.gate_vertical_error_m=-1.5-f.telemetry.z;
        auto observation=trial_observation(1,f.now);observation.target={3.,.2,-1.5};
        f.mission.set_planner_observation(observation);
      }
      const auto output=f.update();
      ASSERT_NE(f.mission.state(),MissionState::AbortLanding)<<f.mission.reason();
      if(epoch==0 && f.mission.target_epoch()==1)clear=f.now;
      if(approached<0 && f.mission.planner_status()=="candidate_approach_executing_gate_2")approached=f.now;
      if(cross<0 && f.mission.target_epoch()==1 && f.mission.state()==MissionState::GateCross)cross=f.now;
      if(f.mission.state()==MissionState::GateCross && f.mission.target_epoch()==0 &&
         ((extra==0 && f.now-start>=.08) || (extra==1 && f.telemetry.x>=1.30))) {
        f.mission.observe_forward_gates(f.now,f.now,{remembered_detection(f.now)},f.telemetry);++extra;
      }
      if(!pending)if(auto r=f.mission.take_remembered_handoff_request(f.now,f.telemetry)) {
        ++requests;id=r->id;due=f.now+worker_delay;
        pending=racing_px4_control::prepare_stopping_tail_preview(r->active,r->current,
          r->next,r->elapsed_s,r->lead_s,r->now_s,r->policy,r->approach_only);
        ASSERT_TRUE(pending->witness)<<pending->reason;
      }
    }
    EXPECT_EQ(f.mission.target_epoch(),2U)<<f.mission.planner_status();
    if(worker_delay==.12 && guidance_delay>0.) {
      // Previously all three 100 ms recovery seams were missed by this
      // 120 ms worker, and the fallback finished the next gate around 7.9 s.
      EXPECT_LE(requests,3U);EXPECT_LT(f.now,7.25);
    }
    if(worker_delay<=.08) {EXPECT_EQ(requests,1U);EXPECT_LT(f.now,7.05);}
    std::cout<<"LATE_TOTAL delay="<<worker_delay<<" guidance_delay="<<guidance_delay<<" clear="<<clear<<" approach="<<approached
      <<" cross="<<cross<<" finish="<<f.now<<" requests="<<requests<<'\n';
  }
}
