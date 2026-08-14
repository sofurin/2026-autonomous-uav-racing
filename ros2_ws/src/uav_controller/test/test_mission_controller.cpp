#include <gtest/gtest.h>

#include <cmath>

#include "uav_controller/mission_controller.hpp"

namespace
{
using uav_controller::MissionConfig;
using uav_controller::MissionController;
using uav_controller::MissionState;
using uav_controller::Telemetry;
using uav_controller::CommandRetryPolicy;
using uav_controller::VehicleCommandRequest;

Telemetry valid_telemetry()
{
  Telemetry telemetry{};
  telemetry.position_valid = true;
  telemetry.position_age_s = 0.0;
  telemetry.landed = true;
  telemetry.landed_age_s = 0.0;
  telemetry.heading = 0.0;
  telemetry.preflight_checks_pass = true;
  telemetry.vio_sanity_ok = true;
  telemetry.estimator_healthy = true;
  telemetry.velocity_valid = true;
  telemetry.heading_good_for_control = true;
  telemetry.dead_reckoning = false;
  return telemetry;
}

void advance_obs_alignment_to_align(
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
  ASSERT_EQ(mission.state(), MissionState::ObsAlign);
}

void advance_obs_search_to_takeoff(MissionController & mission, Telemetry & telemetry)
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

TEST(MissionController, DefaultsDoNotPermitArming)
{
  MissionController mission{MissionConfig{}};
  EXPECT_FALSE(mission.start(0.0));
  EXPECT_EQ(mission.state(), MissionState::Standby);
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

TEST(MissionController, ObsAlignmentWaitsForRcArmBeforeRequestingOffboard)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = false;
  config.enable_obs_alignment = true;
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

TEST(MissionController, ObsSearchTransitionsToAlignmentAtConfirmedObstacle)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = false;
  config.enable_obs_alignment = true;
  config.obs_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 1.6;
  config.obs_search_min_altitude_m = 0.3;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_search_to_takeoff(mission, telemetry);
  telemetry.z = -0.65;
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  const auto output = mission.update(0.4, telemetry);

  EXPECT_EQ(mission.state(), MissionState::ObsAlign);
  EXPECT_TRUE(output.publish_setpoint);
  EXPECT_NEAR(output.target_x, 0.0, 1e-6);
  EXPECT_NEAR(output.target_y, 0.0, 1e-6);
  EXPECT_NEAR(output.target_z, -0.65, 1e-6);
  EXPECT_FALSE(output.request_land);

  telemetry.z = -0.70;
  telemetry.obs_guidance_valid = false;
  const auto held = mission.update(0.5, telemetry);
  EXPECT_EQ(mission.state(), MissionState::ObsAlign);
  EXPECT_NEAR(held.target_z, -0.65, 1e-6);
}

TEST(MissionController, ObsSearchHoldsAtConfiguredCapWithoutDetection)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_obs_alignment = true;
  config.obs_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 1.6;
  config.obs_search_timeout_s = 2.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.5;
  telemetry.obs_guidance_valid = false;
  const auto output = mission.update(0.4, telemetry);

  EXPECT_EQ(mission.state(), MissionState::ObsSearchHold);
  EXPECT_TRUE(output.publish_setpoint);
  EXPECT_NEAR(output.target_z, -1.5, 1e-6);
  EXPECT_FALSE(output.request_land);

  const auto timed_out = mission.update(2.5, telemetry);
  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  EXPECT_TRUE(timed_out.request_land);
  EXPECT_EQ(mission.reason(), "obstacle search timed out without valid guidance");
}

TEST(MissionController, ObsSearchAtCapTransitionsToAlignmentWhenGuidanceArrives)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_obs_alignment = true;
  config.obs_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 1.6;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.5;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::ObsSearchHold);

  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  const auto aligned = mission.update(0.5, telemetry);

  EXPECT_EQ(mission.state(), MissionState::ObsAlign);
  EXPECT_NEAR(aligned.target_x, telemetry.x, 1e-6);
  EXPECT_NEAR(aligned.target_y, telemetry.y, 1e-6);
  EXPECT_NEAR(aligned.target_z, telemetry.z, 1e-6);
}

TEST(MissionController, ObsSearchDoesNotStopAtGenericWaypointTolerance)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_obs_alignment = true;
  config.obs_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 1.5;
  config.max_altitude_m = 1.6;
  config.target_tolerance_m = 0.25;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_search_to_takeoff(mission, telemetry);
  telemetry.z = -1.26;
  const auto climbing = mission.update(0.4, telemetry);

  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_NEAR(climbing.target_z, -1.5, 1e-6);

  telemetry.z = -1.46;
  const auto held = mission.update(0.5, telemetry);
  EXPECT_EQ(mission.state(), MissionState::ObsSearchHold);
  EXPECT_NEAR(held.target_z, -1.5, 1e-6);
}

TEST(MissionController, ObsSearchVioFailureRequestsImmediateLanding)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_obs_alignment = true;
  config.obs_search_hold_mode = true;
  config.preflight_stable_s = 0.0;
  config.warmup_duration_s = 0.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_search_to_takeoff(mission, telemetry);
  telemetry.vio_sanity_ok = false;
  const auto output = mission.update(0.4, telemetry);

  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  EXPECT_TRUE(output.request_land);
}

TEST(MissionController, ObsAlignmentRequiresContinuousHealthyPreflightAfterArming)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = false;
  config.enable_obs_alignment = true;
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

TEST(MissionController, ObsAlignmentRecapturesHomeWhenRcArms)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = false;
  config.enable_obs_alignment = true;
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

TEST(MissionController, ObsAlignmentMovesOnlyRightAndVerticalInNed)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.preflight_stable_s = 0.0;
  config.alignment_gain = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  telemetry.x = 4.0;
  telemetry.y = -3.0;
  telemetry.z = 0.2;
  telemetry.heading = M_PI_2;

  advance_obs_alignment_to_align(mission, telemetry);

  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_horizontal_error_m = 0.2;
  telemetry.obs_vertical_error_m = -0.05;
  const auto output = mission.update(0.6, telemetry);

  EXPECT_EQ(mission.state(), MissionState::ObsAlign);
  EXPECT_TRUE(output.publish_setpoint);
  EXPECT_NEAR(output.target_x, 3.8, 1e-6);
  EXPECT_NEAR(output.target_y, -3.0, 1e-6);
  EXPECT_NEAR(output.target_z, -0.85, 1e-6);
}

TEST(MissionController, ObsAlignmentAllowsFlightBagVerticalCorrection)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.preflight_stable_s = 0.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_vertical_error_m = -0.378;
  const auto output = mission.update(0.6, telemetry);

  EXPECT_NEAR(output.target_z, -1.2646, 1e-6);
}

TEST(MissionController, ObsAlignmentConvergesAsMeasuredErrorShrinks)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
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

  advance_obs_alignment_to_align(mission, telemetry);

  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_horizontal_error_m = 0.20;
  telemetry.obs_vertical_error_m = -0.30;
  const auto first = mission.update(0.6, telemetry);

  telemetry.x = 3.90;
  telemetry.z = -0.95;
  telemetry.obs_horizontal_error_m = 0.10;
  telemetry.obs_vertical_error_m = -0.15;
  const auto converging = mission.update(0.7, telemetry);

  EXPECT_NEAR(converging.target_x, first.target_x, 1e-6);
  EXPECT_NEAR(converging.target_y, first.target_y, 1e-6);
  EXPECT_NEAR(converging.target_z, first.target_z, 1e-6);
}

TEST(MissionController, ObsAlignmentTargetStaysInsideAltitudeBoundary)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.preflight_stable_s = 0.0;
  config.alignment_gain = 1.0;
  config.max_altitude_m = 1.2;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_vertical_error_m = -1.0;
  const auto output = mission.update(0.6, telemetry);

  EXPECT_NEAR(output.target_z, -1.2, 1e-6);
}

TEST(MissionController, ObsAlignmentDoesNotAccumulateRepeatedGuidanceFromCurrentPosition)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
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

  advance_obs_alignment_to_align(mission, telemetry);

  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_horizontal_error_m = 0.25;
  telemetry.obs_vertical_error_m = -0.10;
  const auto first = mission.update(0.6, telemetry);

  telemetry.x = first.target_x;
  telemetry.y = first.target_y;
  telemetry.z = first.target_z;
  const auto repeated = mission.update(0.7, telemetry);

  EXPECT_NEAR(repeated.target_x, first.target_x, 1e-6);
  EXPECT_NEAR(repeated.target_y, first.target_y, 1e-6);
  EXPECT_NEAR(repeated.target_z, first.target_z, 1e-6);
}

TEST(MissionController, ObsAlignmentHoldsLastTargetWhenGuidanceIsInvalid)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.preflight_stable_s = 0.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_horizontal_error_m = 0.2;
  const auto guided = mission.update(0.6, telemetry);

  telemetry.obs_guidance_valid = false;
  const auto held = mission.update(0.7, telemetry);

  EXPECT_NEAR(held.target_x, guided.target_x, 1e-6);
  EXPECT_NEAR(held.target_y, guided.target_y, 1e-6);
  EXPECT_NEAR(held.target_z, guided.target_z, 1e-6);
  EXPECT_EQ(mission.state(), MissionState::ObsAlign);
}

TEST(MissionController, ObsAlignmentKeepsCenteredHoldThroughBriefGuidanceDropout)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.preflight_stable_s = 0.0;
  config.obs_guidance_timeout_s = 0.5;
  config.alignment_hold_s = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_centered = true;
  mission.update(0.6, telemetry);

  telemetry.obs_guidance_valid = false;
  telemetry.obs_guidance_age_s = 0.3;
  telemetry.obs_centered = false;
  mission.update(0.9, telemetry);

  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_centered = true;
  mission.update(1.7, telemetry);

  EXPECT_EQ(mission.state(), MissionState::SoftDescent);
}

TEST(MissionController, ObsAlignmentResetsCenteredHoldAfterGuidanceTimeout)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.preflight_stable_s = 0.0;
  config.obs_guidance_timeout_s = 0.5;
  config.alignment_hold_s = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_centered = true;
  mission.update(0.6, telemetry);

  telemetry.obs_guidance_valid = false;
  telemetry.obs_guidance_age_s = 0.6;
  telemetry.obs_centered = false;
  mission.update(1.2, telemetry);

  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_centered = true;
  mission.update(1.7, telemetry);

  EXPECT_EQ(mission.state(), MissionState::ObsAlign);
}

TEST(MissionController, ObsAlignmentIgnoresStaleGuidance)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.preflight_stable_s = 0.0;
  config.obs_guidance_timeout_s = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  const auto initial = mission.update(0.5, telemetry);

  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.6;
  telemetry.obs_horizontal_error_m = 0.2;
  const auto stale = mission.update(0.6, telemetry);

  EXPECT_NEAR(stale.target_x, initial.target_x, 1e-6);
  EXPECT_NEAR(stale.target_y, initial.target_y, 1e-6);
  EXPECT_NEAR(stale.target_z, initial.target_z, 1e-6);
}

TEST(MissionController, ObsAlignmentSoftDescendsBeforeRequestingLand)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.planned_descent_rate_m_s = 0.2;
  config.land_handoff_height_m = 0.1;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_centered = true;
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

TEST(MissionController, DistantObstacleUsesApproachWaypointBeforeFinalCrossing)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.enable_obs_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.obs_approach_standoff_m = 1.0;
  config.obs_approach_tolerance_m = 0.10;
  config.obs_cross_clearance_m = 0.50;
  config.obs_cross_max_distance_m = 2.20;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_forward_distance_m = 1.80;
  telemetry.obs_centered = true;
  mission.update(0.6, telemetry);

  const auto approach = mission.update(1.7, telemetry);

  ASSERT_EQ(mission.state(), MissionState::ObsApproach);
  EXPECT_TRUE(approach.publish_setpoint);
  EXPECT_NEAR(approach.target_x, 0.80, 1e-6);
  EXPECT_NEAR(approach.target_y, 0.0, 1e-6);
  EXPECT_NEAR(approach.target_z, -1.0, 1e-6);

  telemetry.x = 0.71;
  telemetry.obs_forward_distance_m = 1.09;
  const auto realign = mission.update(2.0, telemetry);

  ASSERT_EQ(mission.state(), MissionState::ObsAlign);
  EXPECT_TRUE(realign.publish_setpoint);
  EXPECT_NEAR(realign.target_x, telemetry.x, 1e-6);

  telemetry.vx = 0.0;
  telemetry.obs_centered = true;
  mission.update(2.1, telemetry);
  const auto crossing = mission.update(3.2, telemetry);

  ASSERT_EQ(mission.state(), MissionState::ObsCross);
  EXPECT_NEAR(crossing.target_x, 2.30, 1e-6);
  EXPECT_NEAR(crossing.target_y, 0.0, 1e-6);
  EXPECT_NEAR(crossing.target_z, -1.0, 1e-6);
}

TEST(MissionController, ObsCrossUsesDedicatedAlongHeadingCompletionTolerance)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.enable_obs_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.obs_cross_clearance_m = 0.50;
  config.obs_cross_max_distance_m = 2.20;
  config.obs_cross_tolerance_m = 0.10;
  config.obs_approach_standoff_m = 1.70;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_forward_distance_m = 1.70;
  telemetry.obs_centered = true;
  mission.update(0.6, telemetry);

  const auto crossing = mission.update(1.7, telemetry);

  EXPECT_EQ(mission.state(), MissionState::ObsCross);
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

  EXPECT_EQ(mission.state(), MissionState::ObsCross);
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

TEST(MissionController, ObsCrossRequiresLateralAndVerticalTolerance)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.enable_obs_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.obs_cross_clearance_m = 0.50;
  config.obs_cross_max_distance_m = 2.20;
  config.obs_cross_tolerance_m = 0.10;
  config.obs_approach_standoff_m = 1.70;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_forward_distance_m = 1.70;
  telemetry.obs_centered = true;
  mission.update(0.6, telemetry);
  mission.update(1.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::ObsCross);

  telemetry.x = 2.10;
  telemetry.y = 0.11;
  telemetry.z = -1.0;
  mission.update(2.0, telemetry);
  EXPECT_EQ(mission.state(), MissionState::ObsCross);

  telemetry.y = 0.0;
  telemetry.z = -0.89;
  mission.update(2.1, telemetry);
  EXPECT_EQ(mission.state(), MissionState::ObsCross);

  telemetry.z = -0.90;
  mission.update(2.2, telemetry);
  EXPECT_EQ(mission.state(), MissionState::SoftDescent);
}

TEST(MissionController, ObsCrossMeasuredDistanceStartsAtCurrentVehiclePosition)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.enable_obs_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.obs_cross_clearance_m = 0.50;
  config.obs_cross_max_distance_m = 2.20;
  config.obs_cross_tolerance_m = 0.10;
  config.obs_approach_standoff_m = 1.70;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_forward_distance_m = 1.70;
  telemetry.obs_centered = true;
  mission.update(0.6, telemetry);

  // Simulate the vehicle being 0.30 m ahead of the alignment setpoint when
  // the camera measures the 1.70 m obstacle-frame distance.
  telemetry.x = 0.30;
  const auto crossing = mission.update(1.7, telemetry);

  ASSERT_EQ(mission.state(), MissionState::ObsCross);
  EXPECT_NEAR(crossing.target_x, 2.50, 1e-6);
  EXPECT_NEAR(crossing.target_y, 0.0, 1e-6);

  telemetry.x = 2.40;
  mission.update(2.0, telemetry);
  EXPECT_EQ(mission.state(), MissionState::SoftDescent);
}

TEST(MissionController, ObsCrossRejectsDistanceBeyondConfiguredMaximum)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.enable_obs_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.obs_cross_clearance_m = 0.50;
  config.obs_cross_max_distance_m = 2.20;
  config.obs_approach_standoff_m = 2.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_forward_distance_m = 1.71;
  telemetry.obs_centered = true;
  mission.update(0.6, telemetry);
  const auto rejected = mission.update(1.7, telemetry);

  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  EXPECT_TRUE(rejected.request_land);
  EXPECT_EQ(
    mission.reason(), "requested obstacle crossing distance exceeds configured maximum");
}

TEST(MissionController, ObsCrossWaitsForTightCenteredErrors)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.enable_obs_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_forward_distance_m = 1.0;
  telemetry.obs_centered = true;
  telemetry.obs_horizontal_error_m = 0.21;
  mission.update(0.6, telemetry);
  mission.update(1.7, telemetry);
  EXPECT_EQ(mission.state(), MissionState::ObsAlign);

  telemetry.obs_horizontal_error_m = 0.10;
  mission.update(1.8, telemetry);
  mission.update(2.9, telemetry);
  EXPECT_EQ(mission.state(), MissionState::ObsCross);
}

TEST(MissionController, ObsCrossWaitsUntilVehicleIsStable)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.enable_obs_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_forward_distance_m = 1.0;
  telemetry.obs_centered = true;
  telemetry.vx = 0.16;
  mission.update(0.6, telemetry);
  mission.update(1.7, telemetry);
  EXPECT_EQ(mission.state(), MissionState::ObsAlign);

  telemetry.vx = 0.0;
  mission.update(1.8, telemetry);
  mission.update(2.9, telemetry);
  EXPECT_EQ(mission.state(), MissionState::ObsCross);
}

TEST(MissionController, ObsCrossRequiresContinuousFreshGuidance)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.enable_obs_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.obs_guidance_timeout_s = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_forward_distance_m = 1.0;
  telemetry.obs_centered = true;
  mission.update(0.6, telemetry);

  telemetry.obs_guidance_valid = false;
  telemetry.obs_guidance_age_s = 0.3;
  mission.update(0.9, telemetry);

  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  mission.update(1.7, telemetry);
  EXPECT_EQ(mission.state(), MissionState::ObsAlign);

  mission.update(2.8, telemetry);
  EXPECT_EQ(mission.state(), MissionState::ObsCross);
}

TEST(MissionController, ObsCrossUsesVisualCorrectionsWhileApproachingObstacle)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.enable_obs_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.alignment_gain = 0.7;
  config.obs_cross_visual_servo_min_distance_m = 0.65;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_forward_distance_m = 1.0;
  telemetry.obs_centered = true;
  mission.update(0.6, telemetry);
  const auto crossing = mission.update(1.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::ObsCross);

  telemetry.x = 0.30;
  telemetry.obs_forward_distance_m = 0.80;
  telemetry.obs_horizontal_error_m = 0.10;
  telemetry.obs_vertical_error_m = -0.05;
  const auto corrected = mission.update(1.8, telemetry);

  EXPECT_EQ(mission.state(), MissionState::ObsCross);
  EXPECT_NEAR(corrected.target_x, crossing.target_x, 1e-6);
  EXPECT_NEAR(corrected.target_y, 0.07, 1e-6);
  EXPECT_NEAR(corrected.target_z, -1.035, 1e-6);
}

TEST(MissionController, ObsCrossFreezesCenterlineInsideVisualServoCutoff)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.enable_obs_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.obs_cross_visual_servo_min_distance_m = 0.65;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_forward_distance_m = 1.0;
  telemetry.obs_centered = true;
  mission.update(0.6, telemetry);
  const auto crossing = mission.update(1.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::ObsCross);

  telemetry.x = 0.30;
  telemetry.obs_forward_distance_m = 0.60;
  telemetry.obs_horizontal_error_m = 0.20;
  telemetry.obs_vertical_error_m = -0.08;
  const auto frozen = mission.update(1.8, telemetry);

  EXPECT_EQ(mission.state(), MissionState::ObsCross);
  EXPECT_NEAR(frozen.target_x, crossing.target_x, 1e-6);
  EXPECT_NEAR(frozen.target_y, crossing.target_y, 1e-6);
  EXPECT_NEAR(frozen.target_z, crossing.target_z, 1e-6);
}

TEST(MissionController, ObsApproachStaleGuidanceRequestsImmediateLanding)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.enable_obs_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.obs_guidance_timeout_s = 0.5;
  config.obs_approach_standoff_m = 1.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_forward_distance_m = 1.8;
  telemetry.obs_centered = true;
  mission.update(0.6, telemetry);
  mission.update(1.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::ObsApproach);

  telemetry.obs_guidance_age_s = 0.6;
  const auto output = mission.update(1.8, telemetry);

  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  EXPECT_TRUE(output.request_land);
  EXPECT_FALSE(output.publish_setpoint);
}

TEST(MissionController, ObsCrossStaleGuidanceBeforeGatePlaneRequestsImmediateLanding)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.enable_obs_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.obs_guidance_timeout_s = 0.5;
  config.obs_cross_clearance_m = 0.5;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_forward_distance_m = 1.0;
  telemetry.obs_centered = true;
  mission.update(0.6, telemetry);
  const auto crossing = mission.update(1.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::ObsCross);

  telemetry.x = 0.4;
  telemetry.obs_guidance_age_s = 0.6;
  const auto output = mission.update(1.8, telemetry);

  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  EXPECT_TRUE(output.request_land);
  EXPECT_FALSE(output.publish_setpoint);
  EXPECT_TRUE(crossing.publish_setpoint);
}

TEST(MissionController, ObsCrossStaleGuidanceAfterGatePlaneCompletesFrozenClearance)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.enable_obs_alignment = true;
  config.enable_obs_crossing = true;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 1.0;
  config.obs_guidance_timeout_s = 0.5;
  config.obs_cross_clearance_m = 0.5;
  config.obs_cross_tolerance_m = 0.1;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  advance_obs_alignment_to_align(mission, telemetry);
  telemetry.obs_guidance_valid = true;
  telemetry.obs_guidance_age_s = 0.0;
  telemetry.obs_forward_distance_m = 1.0;
  telemetry.obs_centered = true;
  mission.update(0.6, telemetry);
  const auto crossing = mission.update(1.7, telemetry);
  ASSERT_EQ(mission.state(), MissionState::ObsCross);

  telemetry.x = 1.05;
  telemetry.obs_guidance_age_s = 0.6;
  telemetry.obs_horizontal_error_m = 0.2;
  telemetry.obs_vertical_error_m = -0.08;
  auto output = mission.update(1.8, telemetry);

  EXPECT_EQ(mission.state(), MissionState::ObsCross);
  EXPECT_TRUE(output.publish_setpoint);
  EXPECT_FALSE(output.request_land);
  EXPECT_NEAR(output.target_x, crossing.target_x, 1e-6);
  EXPECT_NEAR(output.target_y, crossing.target_y, 1e-6);
  EXPECT_NEAR(output.target_z, crossing.target_z, 1e-6);

  telemetry.x = 1.4;
  output = mission.update(1.9, telemetry);
  EXPECT_EQ(mission.state(), MissionState::SoftDescent);
  EXPECT_TRUE(output.publish_setpoint);
  EXPECT_FALSE(output.request_land);
}

TEST(MissionController, StaleLandedTelemetryCannotCompleteLanding)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.forward_distance_m = 0.0;
  config.takeoff_altitude_m = 0.5;
  config.land_handoff_height_m = 0.1;
  config.landed_timeout_s = 0.5;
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
  telemetry.z = -0.5;
  mission.update(0.4, telemetry);
  mission.update(0.5, telemetry);
  telemetry.z = -0.1;
  mission.update(4.0, telemetry);
  ASSERT_EQ(mission.state(), MissionState::Landing);

  telemetry.landed = true;
  telemetry.landed_age_s = 0.6;
  auto output = mission.update(4.1, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Landing);
  EXPECT_TRUE(output.request_land);

  telemetry.landed_age_s = 0.0;
  output = mission.update(4.2, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Complete);
  EXPECT_FALSE(output.request_land);
}

TEST(MissionController, StaleLandedTelemetryCannotFinishAbortLanding)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = true;
  config.warmup_duration_s = 0.0;
  config.landed_timeout_s = 0.5;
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
  mission.abort(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::AbortLanding);

  telemetry.landed = true;
  telemetry.armed = false;
  telemetry.landed_age_s = 0.6;
  auto output = mission.update(0.5, telemetry);
  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  EXPECT_TRUE(output.request_land);

  telemetry.landed_age_s = 0.0;
  output = mission.update(0.6, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Aborted);
  EXPECT_FALSE(output.request_land);
}

TEST(CommandRetryPolicy, LandHasPriorityAndAnIndependentRetryClock)
{
  CommandRetryPolicy policy{1.0};
  uav_controller::MissionOutput output{};
  output.request_offboard = true;
  output.request_arm = true;
  output.request_land = true;

  EXPECT_EQ(policy.next_request(0.0, output), VehicleCommandRequest::Land);
  policy.mark_sent(VehicleCommandRequest::Land, 0.0);

  output.request_land = false;
  EXPECT_EQ(policy.next_request(0.1, output), VehicleCommandRequest::Offboard);
  policy.mark_sent(VehicleCommandRequest::Offboard, 0.1);

  output.request_land = true;
  EXPECT_EQ(policy.next_request(0.2, output), VehicleCommandRequest::None);
  EXPECT_EQ(policy.next_request(1.0, output), VehicleCommandRequest::Land);
}

TEST(MissionController, HoverWaitsForHealthyGroundStateBeforeCapturingHome)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  MissionController mission{config};
  auto telemetry = valid_telemetry();
  telemetry.vio_sanity_ok = false;

  ASSERT_TRUE(mission.start(0.0));
  auto output = mission.update(0.0, telemetry);
  EXPECT_EQ(mission.state(), MissionState::WaitForPosition);
  EXPECT_FALSE(output.publish_setpoint);

  telemetry.vio_sanity_ok = true;
  output = mission.update(0.1, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Warmup);
  EXPECT_TRUE(output.publish_setpoint);
}

TEST(MissionController, ManualArmWaitDoesNotExpire)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = false;
  config.warmup_duration_s = 0.0;
  config.phase_timeout_s = 2.0;
  MissionController mission{config};
  auto telemetry = valid_telemetry();

  ASSERT_TRUE(mission.start(0.0));
  mission.update(0.0, telemetry);
  mission.update(0.1, telemetry);
  telemetry.offboard = true;
  mission.update(0.2, telemetry);
  ASSERT_EQ(mission.state(), MissionState::WaitForArm);

  const auto output = mission.update(30.0, telemetry);
  EXPECT_EQ(mission.state(), MissionState::WaitForArm);
  EXPECT_TRUE(output.publish_setpoint);
  EXPECT_FALSE(output.request_arm);
}

TEST(MissionController, OneMeterHoverBoundaryAllowsTransientButStillLandsOutside)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = false;
  config.warmup_duration_s = 0.0;
  config.max_horizontal_distance_m = 1.0;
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
  ASSERT_EQ(mission.state(), MissionState::Takeoff);

  telemetry.x = 0.99;
  auto output = mission.update(0.4, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);
  EXPECT_FALSE(output.request_land);

  telemetry.x = 1.01;
  output = mission.update(0.5, telemetry);
  EXPECT_EQ(mission.state(), MissionState::AbortLanding);
  EXPECT_TRUE(output.request_land);
}

TEST(MissionController, PureHoverUsesSoftDescentBeforeLand)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = false;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 0.5;
  config.hover_duration_s = 0.0;
  config.forward_distance_m = 0.0;
  config.target_tolerance_m = 0.08;
  config.target_max_speed_m_s = 0.15;
  config.planned_descent_rate_m_s = 0.15;
  config.land_handoff_height_m = 0.10;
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
  telemetry.z = -0.5;
  mission.update(0.4, telemetry);
  ASSERT_EQ(mission.state(), MissionState::Hover);

  auto output = mission.update(0.5, telemetry);
  ASSERT_EQ(mission.state(), MissionState::SoftDescent);
  EXPECT_TRUE(output.publish_setpoint);
  EXPECT_FALSE(output.request_land);
  EXPECT_NEAR(output.target_z, -0.5, 1e-6);

  output = mission.update(1.5, telemetry);
  EXPECT_NEAR(output.target_z, -0.35, 1e-6);
  telemetry.z = -0.10;
  output = mission.update(4.0, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Landing);
  EXPECT_TRUE(output.request_land);
}

TEST(MissionController, UnexpectedDisarmStopsActiveMissionSetpoints)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = false;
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
  ASSERT_EQ(mission.state(), MissionState::Takeoff);

  telemetry.armed = false;
  const auto output = mission.update(0.4, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Aborted);
  EXPECT_FALSE(output.publish_setpoint);
  EXPECT_FALSE(output.request_land);
}

TEST(MissionController, TakeoffArrivalRequiresLowSpeed)
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.allow_arming_command = false;
  config.warmup_duration_s = 0.0;
  config.takeoff_altitude_m = 0.5;
  config.target_tolerance_m = 0.08;
  config.target_max_speed_m_s = 0.15;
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
  telemetry.z = -0.5;
  telemetry.vx = 0.20;
  mission.update(0.4, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Takeoff);

  telemetry.vx = 0.05;
  mission.update(0.5, telemetry);
  EXPECT_EQ(mission.state(), MissionState::Hover);
}
}  // namespace
