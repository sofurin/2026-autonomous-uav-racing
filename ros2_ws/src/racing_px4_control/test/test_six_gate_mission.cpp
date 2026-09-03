#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "racing_px4_control/mission_controller.hpp"

namespace
{
using racing_px4_control::ArenaVertex;
using racing_px4_control::GateShape;
using racing_px4_control::MissionConfig;
using racing_px4_control::MissionController;
using racing_px4_control::MissionOutput;
using racing_px4_control::MissionState;
using racing_px4_control::Telemetry;

constexpr double kPi = 3.14159265358979323846;

double angle_error(const double left, const double right)
{
  return std::atan2(std::sin(left - right), std::cos(left - right));
}

MissionConfig six_gate_config()
{
  MissionConfig config{};
  config.allow_mission_start = true;
  config.enable_gate_alignment = true;
  config.enable_gate_crossing = true;
  config.gate_search_hold_mode = true;
  config.hold_takeoff_yaw = true;
  config.enable_three_plus_three = true;
  config.gate_count = 6;
  config.warmup_duration_s = 0.0;
  config.hover_duration_s = 0.0;
  config.preflight_stable_s = 0.0;
  config.alignment_hold_s = 0.0;
  config.inter_gate_settle_s = 0.3;
  config.phase_timeout_s = 120.0;
  config.gate_search_timeout_s = 120.0;
  config.max_horizontal_distance_m = 20.0;
  return config;
}

// A deterministic vehicle follows only the controller's public setpoints.
// No state injection or access to private mission bookkeeping is used.
class Flight
{
public:
  explicit Flight(const MissionConfig & config, const double heading = 0.0)
  : config(config), mission(config)
  {
    telemetry.position_valid = true;
    telemetry.preflight_checks_pass = true;
    telemetry.vio_sanity_ok = true;
    telemetry.estimator_healthy = true;
    telemetry.velocity_valid = true;
    telemetry.heading_good_for_control = true;
    telemetry.dead_reckoning = false;
    telemetry.heading = heading;
  }

  void tick(const double dt_s = 0.1)
  {
    now_s += dt_s;
    output = mission.update(now_s, telemetry);
  }

  void follow_setpoint()
  {
    telemetry.x = output.target_x;
    telemetry.y = output.target_y;
    telemetry.z = output.target_z;
    telemetry.heading = output.target_yaw;
  }

  void start()
  {
    const double home_z = telemetry.z;
    ASSERT_TRUE(mission.start(now_s));
    output = mission.update(now_s, telemetry);
    ASSERT_EQ(mission.state(), MissionState::WaitForArm);
    telemetry.armed = true;
    telemetry.landed = false;
    tick();
    ASSERT_EQ(mission.state(), MissionState::Warmup);
    tick();
    ASSERT_EQ(mission.state(), MissionState::WaitForOffboard);
    telemetry.offboard = true;
    tick();
    ASSERT_EQ(mission.state(), MissionState::Takeoff);
    telemetry.z = home_z - config.takeoff_altitude_m;
    tick();
    ASSERT_EQ(mission.state(), MissionState::GateSearchHold);
  }

  void fresh_gate()
  {
    telemetry.gate_guidance_valid = true;
    telemetry.gate_guidance_age_s = 0.0;
    ++telemetry.gate_guidance_observation_sequence;
    telemetry.gate_shape = mission.expected_gate_shape() == GateShape::Unknown ?
      GateShape::Rectangle : mission.expected_gate_shape();
    telemetry.gate_guidance_observation_shape = telemetry.gate_shape;
    telemetry.gate_forward_distance_m = 0.5;
    telemetry.gate_horizontal_error_m = 0.0;
    telemetry.gate_vertical_error_m = 0.0;
    telemetry.gate_centered = true;
    tick();
  }

  void cross_gate()
  {
    const std::size_t epoch = mission.target_epoch();
    for (int step = 0; step < 40 && mission.state() != MissionState::GateCross; ++step) {
      follow_setpoint();
      fresh_gate();
    }
    ASSERT_EQ(mission.state(), MissionState::GateCross) << mission.reason();
    crossing = output;
    follow_setpoint();
    telemetry.gate_guidance_valid = false;
    telemetry.gate_guidance_age_s = config.gate_guidance_timeout_s + 1.0;
    tick();
    ASSERT_EQ(mission.target_epoch(), epoch + 1U);
  }

  void first_row()
  {
    start();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    for (int gate = 0; gate < 3; ++gate) {
      cross_gate();
      ASSERT_FALSE(::testing::Test::HasFatalFailure());
      if (gate < 2) {
        ASSERT_EQ(mission.state(), MissionState::PostGateAcquire);
      }
    }
  }

  void reach_transfer_state(const MissionState target)
  {
    for (int step = 0; step < 600 && mission.state() != target; ++step) {
      ASSERT_TRUE(
        mission.state() == MissionState::RowBrake ||
        mission.state() == MissionState::RowShift ||
        mission.state() == MissionState::RowTurn) << mission.reason();
      follow_setpoint();
      tick();
      ASSERT_EQ(mission.target_epoch(), 3U);
    }
    ASSERT_EQ(mission.state(), target) << mission.reason();
  }

  MissionConfig config;
  MissionController mission;
  Telemetry telemetry{};
  MissionOutput output{};
  MissionOutput crossing{};
  double now_s{0.0};
};

TEST(SixGateMission, ThirdCrossingBrakesAtItsOriginalEndpointWithoutForwardContinuation)
{
  auto config = six_gate_config();
  config.post_gate_forward_continue_m = 0.4;
  Flight flight{config};
  flight.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());

  ASSERT_EQ(flight.mission.state(), MissionState::RowBrake);
  EXPECT_EQ(flight.mission.target_epoch(), 3U);
  EXPECT_TRUE(flight.output.publish_setpoint);
  EXPECT_DOUBLE_EQ(flight.output.target_x, flight.crossing.target_x);
  EXPECT_DOUBLE_EQ(flight.output.target_y, flight.crossing.target_y);
  EXPECT_DOUBLE_EQ(flight.output.target_z, flight.crossing.target_z);
}

TEST(SixGateMission, DisabledByDefaultPreservesThreeGateCompletion)
{
  EXPECT_FALSE(MissionConfig{}.enable_three_plus_three);
  auto config = six_gate_config();
  config.enable_three_plus_three = false;
  config.gate_count = 3;
  Flight flight{config};
  flight.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());

  EXPECT_EQ(flight.mission.state(), MissionState::SoftDescent);
  EXPECT_EQ(flight.mission.target_epoch(), 3U);
  EXPECT_FALSE(flight.output.request_land);
}

TEST(SixGateMission, SixGatesUseHomeRelativeRightShiftAndReverseHeadingThenOriginalLandingTarget)
{
  for (const double home_heading : {1.1, 3.10, -3.10}) {
    SCOPED_TRACE(home_heading);
    auto config = six_gate_config();
    config.use_landing_target = true;
    config.landing_forward_offset_m = 0.25;
    config.landing_right_offset_m = -0.20;
    config.arena_polygon = {
      ArenaVertex{-1.0, -1.0}, ArenaVertex{4.0, -1.0},
      ArenaVertex{4.0, 3.0}, ArenaVertex{-1.0, 3.0}};
    config.task_sequence = {
      GateShape::Circle, GateShape::Rectangle, GateShape::Circle,
      GateShape::Rectangle, GateShape::Circle, GateShape::Rectangle};
    Flight flight{config, home_heading};
    flight.telemetry.x = 5.0;
    flight.telemetry.y = -2.0;
    flight.telemetry.z = 0.4;
    flight.first_row();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    ASSERT_EQ(flight.mission.state(), MissionState::RowBrake);
    const auto row_end = flight.crossing;
    EXPECT_EQ(flight.mission.expected_gate_shape(), config.task_sequence[3]);

    flight.reach_transfer_state(MissionState::RowShift);
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    flight.reach_transfer_state(MissionState::RowTurn);
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    EXPECT_NEAR(
      flight.output.target_x,
      row_end.target_x - std::sin(home_heading) * config.row_shift_right_m, 1e-8);
    EXPECT_NEAR(
      flight.output.target_y,
      row_end.target_y + std::cos(home_heading) * config.row_shift_right_m, 1e-8);
    EXPECT_NEAR(flight.output.target_z, row_end.target_z, 1e-8);
    flight.reach_transfer_state(MissionState::GateSearchHold);
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    EXPECT_NEAR(angle_error(flight.output.target_yaw, home_heading + kPi), 0.0, 1e-8);
    EXPECT_EQ(flight.mission.target_epoch(), 3U);
    EXPECT_EQ(flight.mission.expected_gate_shape(), config.task_sequence[3]);
    // Turning the camera must not rotate the original home-relative fence.
    auto boundary_probe = flight.telemetry;
    boundary_probe.x = 5.0 + 3.8 * std::cos(home_heading) - 2.8 * std::sin(home_heading);
    boundary_probe.y = -2.0 + 3.8 * std::sin(home_heading) + 2.8 * std::cos(home_heading);
    EXPECT_TRUE(flight.mission.within_flight_boundary(boundary_probe));

    for (std::size_t gate = 3; gate < 6; ++gate) {
      flight.cross_gate();
      ASSERT_FALSE(::testing::Test::HasFatalFailure());
      EXPECT_NEAR(angle_error(flight.crossing.target_yaw, home_heading + kPi), 0.0, 1e-8);
      EXPECT_EQ(flight.mission.target_epoch(), gate + 1U);
      ASSERT_EQ(
        flight.mission.state(), gate < 5 ?
        MissionState::PostGateAcquire : MissionState::Return);
    }
    EXPECT_NEAR(
      flight.output.target_x, 5.0 + 0.25 * std::cos(home_heading) +
      0.20 * std::sin(home_heading), 1e-8);
    EXPECT_NEAR(
      flight.output.target_y, -2.0 + 0.25 * std::sin(home_heading) -
      0.20 * std::cos(home_heading), 1e-8);
    flight.follow_setpoint();
    flight.tick();
    ASSERT_EQ(flight.mission.state(), MissionState::SoftDescent);
    flight.telemetry.z = 0.4 - config.land_handoff_height_m;
    flight.tick(10.0);
    ASSERT_EQ(flight.mission.state(), MissionState::Landing);
    EXPECT_TRUE(flight.output.request_land);
    flight.telemetry.armed = false;
    flight.telemetry.landed = true;
    flight.tick();
    EXPECT_EQ(flight.mission.state(), MissionState::Complete);
    EXPECT_EQ(flight.mission.target_epoch(), 6U);
  }
}

TEST(SixGateMission, BrakeRequiresContinuousPositionAndThreeDimensionalSpeedSettle)
{
  auto config = six_gate_config();
  config.inter_gate_settle_s = 0.5;
  Flight flight{config};
  flight.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  ASSERT_EQ(flight.mission.state(), MissionState::RowBrake);

  flight.telemetry.vz = config.preflight_max_speed_m_s + 0.01;
  flight.tick(1.0);
  EXPECT_EQ(flight.mission.state(), MissionState::RowBrake);
  flight.telemetry.vz = 0.0;
  flight.telemetry.x = flight.crossing.target_x + config.gate_cross_tolerance_m + 0.02;
  flight.tick(1.0);
  EXPECT_EQ(flight.mission.state(), MissionState::RowBrake);
  flight.follow_setpoint();
  flight.tick(0.1);
  flight.tick(0.3);
  EXPECT_EQ(flight.mission.state(), MissionState::RowBrake);
  flight.telemetry.vx = 0.1;
  flight.telemetry.vy = 0.1;
  flight.telemetry.vz = 0.1;  // Each axis is below the limit, but 3D speed is not.
  flight.tick(0.3);
  EXPECT_EQ(flight.mission.state(), MissionState::RowBrake);
  flight.telemetry.vx = flight.telemetry.vy = flight.telemetry.vz = 0.0;
  flight.tick(0.1);
  flight.tick(0.4);
  EXPECT_EQ(flight.mission.state(), MissionState::RowBrake);
  flight.tick(0.11);
  EXPECT_EQ(flight.mission.state(), MissionState::RowShift);
  EXPECT_EQ(flight.mission.target_epoch(), 3U);
}

TEST(SixGateMission, ShiftAndTurnSetpointsAreRateLimitedEvenAfterDelayedUpdates)
{
  auto config = six_gate_config();
  Flight flight{config, 3.10};
  flight.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  flight.reach_transfer_state(MissionState::RowShift);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  bool saw_turn = false;
  for (int step = 0; step < 600 &&
    flight.mission.state() != MissionState::GateSearchHold; ++step)
  {
    const auto before = flight.output;
    const auto state = flight.mission.state();
    const double dt_s = step % 7 == 0 ? 0.8 : 0.1;
    flight.follow_setpoint();
    flight.tick(dt_s);
    ASSERT_TRUE(flight.output.publish_setpoint);
    ASSERT_EQ(flight.mission.target_epoch(), 3U);
    EXPECT_TRUE(std::isfinite(flight.output.target_yaw));
    const double distance = std::hypot(
      flight.output.target_x - before.target_x,
      flight.output.target_y - before.target_y);
    if (state == MissionState::RowShift) {
      EXPECT_LE(distance, config.row_shift_speed_m_s * std::min(dt_s, 0.2) + 1e-9);
      EXPECT_NEAR(angle_error(flight.output.target_yaw, 3.10), 0.0, 1e-8);
    } else {
      ASSERT_EQ(state, MissionState::RowTurn);
      saw_turn = true;
      EXPECT_NEAR(distance, 0.0, 1e-9);
      EXPECT_LE(
        std::abs(angle_error(flight.output.target_yaw, before.target_yaw)),
        config.row_turn_yaw_rate_rad_s * std::min(dt_s, 0.2) + 1e-9);
    }
    EXPECT_NEAR(flight.output.target_z, before.target_z, 1e-9);
  }
  EXPECT_TRUE(saw_turn);
  EXPECT_EQ(flight.mission.state(), MissionState::GateSearchHold);
}

TEST(SixGateMission, ShiftStopsAdvancingWhenTheVehicleFallsBehind)
{
  Flight flight{six_gate_config()};
  flight.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  flight.reach_transfer_state(MissionState::RowShift);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  flight.tick();
  const auto last_safe_target = flight.output;
  flight.telemetry.x -= 1.0;
  for (int step = 0; step < 8; ++step) {
    flight.tick(0.2);
    ASSERT_EQ(flight.mission.state(), MissionState::RowShift);
    EXPECT_DOUBLE_EQ(flight.output.target_x, last_safe_target.target_x);
    EXPECT_DOUBLE_EQ(flight.output.target_y, last_safe_target.target_y);
  }
  flight.follow_setpoint();
  flight.tick();
  EXPECT_GT(flight.output.target_y, last_safe_target.target_y);
}

TEST(SixGateMission, ShiftCannotFinishUntilFinalPositionAndSpeedRemainSettled)
{
  auto config = six_gate_config();
  config.inter_gate_settle_s = 0.5;
  Flight flight{config};
  flight.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  flight.reach_transfer_state(MissionState::RowShift);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  flight.telemetry.vz = config.preflight_max_speed_m_s + 0.01;
  for (int step = 0; step < 100; ++step) {
    flight.follow_setpoint();
    flight.tick();
    ASSERT_EQ(flight.mission.state(), MissionState::RowShift);
  }
  EXPECT_NEAR(
    flight.output.target_y, flight.crossing.target_y + config.row_shift_right_m, 1e-8);
  flight.telemetry.vz = 0.0;
  flight.follow_setpoint();
  flight.telemetry.x += config.gate_cross_tolerance_m + 0.01;
  flight.tick(1.0);
  EXPECT_EQ(flight.mission.state(), MissionState::RowShift);
  flight.follow_setpoint();
  flight.tick();
  flight.tick(0.4);
  EXPECT_EQ(flight.mission.state(), MissionState::RowShift);
  flight.tick(0.11);
  EXPECT_EQ(flight.mission.state(), MissionState::RowTurn);
}

TEST(SixGateMission, TurnStopsAdvancingWhenPositionOrYawTrackingFallsBehind)
{
  Flight flight{six_gate_config()};
  flight.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  flight.reach_transfer_state(MissionState::RowTurn);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  flight.tick();
  const auto last_safe_target = flight.output;
  flight.telemetry.x -= 1.0;
  flight.tick(0.8);
  EXPECT_NEAR(angle_error(flight.output.target_yaw, last_safe_target.target_yaw), 0.0, 1e-8);
  flight.follow_setpoint();
  flight.telemetry.heading -= 1.0;
  flight.tick(0.8);
  EXPECT_NEAR(angle_error(flight.output.target_yaw, last_safe_target.target_yaw), 0.0, 1e-8);
  flight.follow_setpoint();
  flight.tick();
  EXPECT_GT(std::abs(angle_error(flight.output.target_yaw, last_safe_target.target_yaw)), 0.0);
  EXPECT_EQ(flight.mission.state(), MissionState::RowTurn);
}

TEST(SixGateMission, TurnRequiresMeasuredYawPositionAndSpeedSettle)
{
  auto config = six_gate_config();
  config.inter_gate_settle_s = 0.5;
  Flight flight{config};
  flight.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  flight.reach_transfer_state(MissionState::RowTurn);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  // Keep the yaw target tracked until it reaches the final heading, while
  // nonzero vertical speed prevents completion.
  flight.telemetry.vz = config.preflight_max_speed_m_s + 0.01;
  for (int step = 0; step < 120; ++step) {
    flight.follow_setpoint();
    flight.tick();
    ASSERT_EQ(flight.mission.state(), MissionState::RowTurn);
  }
  EXPECT_NEAR(angle_error(flight.output.target_yaw, kPi), 0.0, 1e-8);
  flight.telemetry.vz = 0.0;
  flight.telemetry.heading = kPi - 0.11;
  flight.tick(1.0);
  EXPECT_EQ(flight.mission.state(), MissionState::RowTurn);
  flight.follow_setpoint();
  flight.telemetry.z += config.gate_cross_tolerance_m + 0.01;
  flight.tick(1.0);
  EXPECT_EQ(flight.mission.state(), MissionState::RowTurn);
  flight.follow_setpoint();
  flight.tick();
  flight.tick(0.4);
  EXPECT_EQ(flight.mission.state(), MissionState::RowTurn);
  flight.tick(0.11);
  EXPECT_EQ(flight.mission.state(), MissionState::GateSearchHold);
}

TEST(SixGateMission, TransferIgnoresGuidanceAndRequiresNewPostTurnAcquisitionEvidence)
{
  auto config = six_gate_config();
  config.gate_acquire_min_observations = 3;
  config.gate_acquire_evidence_window_s = 1.0;
  Flight flight{config};
  flight.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  ASSERT_EQ(flight.mission.state(), MissionState::RowBrake);
  for (int step = 0; step < 600 &&
    flight.mission.state() != MissionState::GateSearchHold; ++step)
  {
    flight.follow_setpoint();
    // An attractive target is reported throughout braking, shifting and
    // turning. It must not acquire a lock or contribute confirmation evidence.
    flight.fresh_gate();
    ASSERT_EQ(flight.mission.target_epoch(), 3U);
    EXPECT_FALSE(flight.mission.target_memory().candidate_valid);
    EXPECT_FALSE(flight.mission.target_memory().observation_seen);
  }
  ASSERT_EQ(flight.mission.state(), MissionState::GateSearchHold);
  const double turn_finished_s = flight.now_s;
  flight.telemetry.gate_guidance_age_s = 0.2;
  flight.tick(0.1);
  EXPECT_EQ(flight.mission.state(), MissionState::GateSearchHold);
  EXPECT_FALSE(flight.mission.target_memory().candidate_valid);
  // A new event identity with an old timestamp must also be rejected.
  ++flight.telemetry.gate_guidance_observation_sequence;
  flight.telemetry.gate_guidance_age_s = flight.now_s + 0.1 - turn_finished_s + 0.01;
  flight.tick(0.1);
  EXPECT_EQ(flight.mission.state(), MissionState::GateSearchHold);
  EXPECT_FALSE(flight.mission.target_memory().candidate_valid);
  flight.fresh_gate();
  EXPECT_EQ(flight.mission.state(), MissionState::GateSearchHold);
  flight.fresh_gate();
  EXPECT_EQ(flight.mission.state(), MissionState::GateSearchHold);
  flight.fresh_gate();
  EXPECT_EQ(flight.mission.state(), MissionState::GateAlign);
  EXPECT_EQ(flight.mission.target_epoch(), 3U);
}

TEST(SixGateMission, SecondRowRetainsCompletedGateExclusionRecords)
{
  auto config = six_gate_config();
  config.completed_gate_exclusion_radius_m = 0.3;
  Flight flight{config};
  flight.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  flight.reach_transfer_state(MissionState::GateSearchHold);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  flight.follow_setpoint();
  flight.telemetry.gate_guidance_valid = true;
  flight.telemetry.gate_guidance_age_s = 0.0;
  ++flight.telemetry.gate_guidance_observation_sequence;
  flight.telemetry.gate_shape = GateShape::Rectangle;
  flight.telemetry.gate_guidance_observation_shape = GateShape::Rectangle;
  flight.telemetry.gate_forward_distance_m = config.gate_cross_clearance_m;
  flight.telemetry.gate_horizontal_error_m = config.row_shift_right_m;
  flight.telemetry.gate_vertical_error_m = 0.0;
  flight.telemetry.gate_centered = false;
  flight.tick();
  EXPECT_EQ(flight.mission.state(), MissionState::GateSearchHold);
  EXPECT_TRUE(flight.mission.target_memory().last_observation_likely_completed);
  EXPECT_FALSE(flight.mission.target_memory().candidate_valid);
  flight.fresh_gate();
  EXPECT_EQ(flight.mission.state(), MissionState::GateAlign);
}

TEST(SixGateMission, FreshPostTurnCenterCannotReuseAPreTurnGateNormal)
{
  for (const bool fresh_normal : {false, true}) {
    SCOPED_TRACE(fresh_normal);
    auto config = six_gate_config();
    config.enable_per_gate_heading = true;
    config.enable_gate_normal_path = true;
    Flight flight{config};
    flight.first_row();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    flight.reach_transfer_state(MissionState::RowTurn);
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    flight.telemetry.gate_normal_valid = true;
    flight.telemetry.gate_normal_forward = 0.8;
    flight.telemetry.gate_normal_right = 0.48;
    flight.telemetry.gate_normal_down = 0.36;
    flight.telemetry.gate_normal_age_s = 0.01;
    flight.reach_transfer_state(MissionState::GateSearchHold);
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    flight.follow_setpoint();
    const auto search_anchor = flight.output;
    const double preturn_normal_s = flight.now_s - 0.01;
    for (int step = 0; step < 3; ++step) {
      flight.telemetry.gate_guidance_valid = true;
      flight.telemetry.gate_guidance_age_s = 0.0;
      ++flight.telemetry.gate_guidance_observation_sequence;
      flight.telemetry.gate_forward_distance_m = 2.0;
      flight.telemetry.gate_centered = true;
      flight.telemetry.gate_normal_age_s = fresh_normal ?
        0.0 : flight.now_s + 0.1 - preturn_normal_s;
      ASSERT_LT(flight.telemetry.gate_normal_age_s, config.gate_normal_timeout_s);
      flight.tick();
    }
    ASSERT_EQ(flight.mission.state(), MissionState::GateApproach);
    EXPECT_NEAR(
      flight.output.target_x,
      search_anchor.target_x - 2.0 + config.gate_approach_standoff_m *
      (fresh_normal ? 0.8 : 1.0), 1e-8);
    EXPECT_NEAR(
      flight.output.target_y,
      search_anchor.target_y + config.gate_approach_standoff_m *
      (fresh_normal ? 0.48 : 0.0), 1e-8);
    EXPECT_NEAR(
      flight.output.target_z,
      search_anchor.target_z - config.gate_approach_standoff_m *
      (fresh_normal ? 0.36 : 0.0), 1e-8);
    EXPECT_NEAR(angle_error(flight.output.target_yaw, kPi), 0.0, 1e-8);
  }
}

TEST(SixGateMission, SecondRowSearchMovesVerticallyWithoutYawScanning)
{
  auto config = six_gate_config();
  config.gate_search_full_rotation = true;
  config.gate_search_vertical_min_altitude_m = 0.4;
  config.gate_search_vertical_rate_m_s = 0.2;
  Flight flight{config, 0.7};
  flight.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  flight.reach_transfer_state(MissionState::GateSearchHold);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  const auto anchor = flight.output;
  bool moved_up = false;
  bool moved_down = false;
  for (int step = 0; step < 100; ++step) {
    const double previous_z = flight.output.target_z;
    flight.follow_setpoint();
    flight.tick(0.2);
    ASSERT_EQ(flight.mission.state(), MissionState::GateSearchHold);
    EXPECT_EQ(flight.mission.target_epoch(), 3U);
    EXPECT_NEAR(flight.output.target_x, anchor.target_x, 1e-8);
    EXPECT_NEAR(flight.output.target_y, anchor.target_y, 1e-8);
    EXPECT_NEAR(angle_error(flight.output.target_yaw, 0.7 + kPi), 0.0, 1e-8);
    EXPECT_GE(flight.output.target_z, -config.max_altitude_m - 1e-8);
    EXPECT_LE(flight.output.target_z, -config.gate_search_vertical_min_altitude_m + 1e-8);
    moved_up = moved_up || flight.output.target_z < previous_z - 1e-8;
    moved_down = moved_down || flight.output.target_z > previous_z + 1e-8;
  }
  EXPECT_TRUE(moved_up);
  EXPECT_TRUE(moved_down);
}

TEST(SixGateMission, EveryTransferPhaseRetainsHealthPositionAndOffboardAbortGuards)
{
  const char * faults[] = {
    "failsafe", "vio sanity", "estimator", "velocity validity", "heading validity",
    "dead reckoning", "stale position", "non-finite velocity", "offboard loss",
    "boundary", "phase timeout"};
  for (const auto phase : {
      MissionState::RowBrake, MissionState::RowShift, MissionState::RowTurn})
  {
    for (int fault = 0; fault < 11; ++fault) {
      SCOPED_TRACE(MissionController::state_name(phase));
      SCOPED_TRACE(faults[fault]);
      Flight flight{six_gate_config()};
      flight.first_row();
      ASSERT_FALSE(::testing::Test::HasFatalFailure());
      flight.reach_transfer_state(phase);
      ASSERT_FALSE(::testing::Test::HasFatalFailure());
      switch (fault) {
        case 0: flight.telemetry.failsafe = true; break;
        case 1: flight.telemetry.vio_sanity_ok = false; break;
        case 2: flight.telemetry.estimator_healthy = false; break;
        case 3: flight.telemetry.velocity_valid = false; break;
        case 4: flight.telemetry.heading_good_for_control = false; break;
        case 5: flight.telemetry.dead_reckoning = true; break;
        case 6:
          flight.telemetry.position_age_s = flight.config.position_timeout_s + 0.1;
          break;
        case 7: flight.telemetry.vz = std::numeric_limits<double>::quiet_NaN(); break;
        case 8: flight.telemetry.offboard = false; break;
        case 9: flight.telemetry.x = flight.config.max_horizontal_distance_m + 1.0; break;
        default: break;
      }
      flight.tick(fault == 10 ? flight.config.phase_timeout_s + 0.1 : 0.1);
      EXPECT_EQ(flight.mission.state(), MissionState::AbortLanding);
      EXPECT_TRUE(flight.output.request_land);
      EXPECT_FALSE(flight.output.publish_setpoint);
      EXPECT_EQ(flight.mission.target_epoch(), 3U);
      EXPECT_FALSE(flight.mission.reason().empty());
    }
  }
}

TEST(SixGateMission, OperatorLandingInterruptsEveryTransferPhaseWithExistingSoftDescent)
{
  for (const auto phase : {
      MissionState::RowBrake, MissionState::RowShift, MissionState::RowTurn})
  {
    SCOPED_TRACE(MissionController::state_name(phase));
    Flight flight{six_gate_config()};
    flight.first_row();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    flight.reach_transfer_state(phase);
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    flight.output = flight.mission.request_operator_land(flight.now_s, flight.telemetry);
    ASSERT_EQ(flight.mission.state(), MissionState::SoftDescent);
    EXPECT_TRUE(flight.output.publish_setpoint);
    EXPECT_FALSE(flight.output.request_land);
    EXPECT_DOUBLE_EQ(flight.output.target_x, flight.telemetry.x);
    EXPECT_DOUBLE_EQ(flight.output.target_y, flight.telemetry.y);
    EXPECT_DOUBLE_EQ(flight.output.target_z, flight.telemetry.z);
    EXPECT_NEAR(angle_error(flight.output.target_yaw, flight.telemetry.heading), 0.0, 1e-8);
    EXPECT_EQ(flight.mission.target_epoch(), 3U);
  }
}

TEST(SixGateMission, RejectsTransferOutsideRadialOrConcavePolygonBoundary)
{
  for (const bool concave_polygon : {false, true}) {
    SCOPED_TRACE(concave_polygon);
    auto config = six_gate_config();
    if (concave_polygon) {
      // Both row endpoints (3,0) and (3,2.1) are inside, but the right-shift
      // segment crosses the open notch at forward > 2 and right in (0.5,1.5).
      config.arena_polygon = {
        ArenaVertex{-1.0, -1.0}, ArenaVertex{4.0, -1.0}, ArenaVertex{4.0, 0.5},
        ArenaVertex{2.0, 0.5}, ArenaVertex{2.0, 1.5}, ArenaVertex{4.0, 1.5},
        ArenaVertex{4.0, 3.0}, ArenaVertex{-1.0, 3.0}};
    } else {
      config.max_horizontal_distance_m = 3.3;
    }
    Flight flight{config};
    flight.first_row();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    if (concave_polygon) {
      auto endpoint = flight.telemetry;
      endpoint.y += config.row_shift_right_m;
      EXPECT_TRUE(flight.mission.within_flight_boundary(endpoint));
    }
    for (int step = 0; step < 20 &&
      flight.mission.state() != MissionState::AbortLanding; ++step)
    {
      // The path must be rejected before lateral motion, not after reaching
      // the notch or silently clipping the requested row displacement.
      EXPECT_NE(flight.mission.state(), MissionState::RowShift);
      EXPECT_NEAR(flight.output.target_y, flight.crossing.target_y, 1e-8);
      flight.follow_setpoint();
      flight.tick();
    }
    EXPECT_EQ(flight.mission.state(), MissionState::AbortLanding);
    EXPECT_TRUE(flight.output.request_land);
    EXPECT_EQ(flight.mission.target_epoch(), 3U);
  }
}

TEST(SixGateMission, RejectsIncompatibleModeAndGateCountConfiguration)
{
  EXPECT_NO_THROW(MissionController{six_gate_config()});
  for (int invalid = 0; invalid < 6; ++invalid) {
    SCOPED_TRACE(invalid);
    auto config = six_gate_config();
    switch (invalid) {
      case 0: config.gate_count = 3; break;
      case 1: config.enable_gate_alignment = false; break;
      case 2: config.enable_gate_crossing = false; break;
      case 3: config.hold_takeoff_yaw = false; break;
      case 4: config.task_sequence.assign(5, GateShape::Rectangle); break;
      case 5:
        config.gate_count = 3;
        config.task_sequence.assign(6, GateShape::Rectangle);
        break;
    }
    EXPECT_THROW(MissionController{config}, std::invalid_argument);
  }
}

TEST(SixGateMission, RejectsNonfiniteAndNonpositiveTransferSafetyParameters)
{
  double MissionConfig::* positive_fields[] = {
    &MissionConfig::row_shift_right_m, &MissionConfig::row_shift_speed_m_s,
    &MissionConfig::row_turn_yaw_rate_rad_s, &MissionConfig::gate_cross_tolerance_m,
    &MissionConfig::preflight_max_speed_m_s, &MissionConfig::phase_timeout_s};
  for (const auto field : positive_fields) {
    for (const double invalid : {
        0.0, -0.1, std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::quiet_NaN()})
    {
      auto config = six_gate_config();
      config.*field = invalid;
      EXPECT_THROW(MissionController{config}, std::invalid_argument);
    }
  }
  for (const double invalid : {
      -0.1, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()})
  {
    auto config = six_gate_config();
    config.inter_gate_settle_s = invalid;
    EXPECT_THROW(MissionController{config}, std::invalid_argument);
  }
  auto zero_settle = six_gate_config();
  zero_settle.inter_gate_settle_s = 0.0;
  EXPECT_NO_THROW(MissionController{zero_settle});
}

TEST(SixGateMission, RestartClearsTransferProgressAndRecapturesFirstRowHeading)
{
  for (const auto phase : {
      MissionState::RowBrake, MissionState::RowShift, MissionState::RowTurn})
  {
    SCOPED_TRACE(MissionController::state_name(phase));
    Flight flight{six_gate_config(), 0.7};
    const auto initial_telemetry = flight.telemetry;
    flight.first_row();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    flight.reach_transfer_state(phase);
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    flight.output = flight.mission.abort(flight.now_s, flight.telemetry);
    ASSERT_EQ(flight.mission.state(), MissionState::AbortLanding);
    flight.telemetry.armed = false;
    flight.telemetry.landed = true;
    flight.tick();
    ASSERT_EQ(flight.mission.state(), MissionState::Aborted);
    flight.telemetry = initial_telemetry;
    flight.telemetry.x = 4.0;
    flight.telemetry.y = -1.0;
    flight.telemetry.z = 0.3;
    flight.telemetry.heading = -0.6;
    flight.start();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    EXPECT_EQ(flight.mission.target_epoch(), 0U);
    EXPECT_FALSE(flight.mission.target_memory().candidate_valid);
    EXPECT_NEAR(angle_error(flight.output.target_yaw, -0.6), 0.0, 1e-8);
    for (int gate = 0; gate < 3; ++gate) {
      flight.cross_gate();
      ASSERT_FALSE(::testing::Test::HasFatalFailure());
    }
    ASSERT_EQ(flight.mission.state(), MissionState::RowBrake);
    flight.reach_transfer_state(MissionState::GateSearchHold);
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    EXPECT_EQ(flight.mission.target_epoch(), 3U);
    EXPECT_NEAR(angle_error(flight.output.target_yaw, -0.6 + kPi), 0.0, 1e-8);
  }
}
}  // namespace
