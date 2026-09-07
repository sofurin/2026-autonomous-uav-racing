#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

#include "racing_px4_control/mission_controller.hpp"
#include "racing_px4_control/compact_u_turn.hpp"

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
    telemetry.vio_position_variance_m2 = 0.01;
    telemetry.vio_position_covariance_age_s = 0.0;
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

  void begin_crossing()
  {
    for (int step = 0; step < 40 && mission.state() != MissionState::GateCross; ++step) {
      follow_setpoint();
      fresh_gate();
    }
    ASSERT_EQ(mission.state(), MissionState::GateCross) << mission.reason();
    crossing = output;
  }

  void cross_gate()
  {
    const std::size_t epoch = mission.target_epoch();
    begin_crossing();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    for (int step = 0; step < 600 && mission.target_epoch() == epoch; ++step) {
      ASSERT_EQ(mission.state(), MissionState::GateCross) << mission.reason();
      // Retain the final crossing reference, not the next state's target,
      // which may include post-gate continuation or a landing destination.
      crossing = output;
      follow_setpoint();
      telemetry.gate_guidance_valid = false;
      telemetry.gate_guidance_age_s = config.gate_guidance_timeout_s + 1.0;
      tick();
    }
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

void expect_second_gate_acquisition_after_height_search(const double height_delta_m)
{
  auto config = six_gate_config();
  config.gate_search_vertical_min_altitude_m = 0.2;
  config.gate_search_vertical_rate_m_s = 0.15;
  config.max_altitude_m = 3.0;
  config.gate_acquire_evidence_window_s = 0.8;
  config.gate_acquire_min_observations = 4;
  Flight flight{config, 0.3};
  flight.start();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  flight.cross_gate();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  ASSERT_EQ(flight.mission.state(), MissionState::PostGateAcquire);
  const auto exit = flight.output;
  const double gate_z = flight.crossing.target_z - height_delta_m;
  // The next gate is unavailable for several seconds, as in the successful
  // recording. No synthetic old-gate guidance is carried across the epoch.
  for (int step = 0; step < 43; ++step) {
    flight.follow_setpoint();
    flight.telemetry.gate_guidance_valid = false;
    flight.telemetry.gate_guidance_age_s = 1.0;
    flight.tick();
    ASSERT_EQ(flight.mission.target_epoch(), 1U);
    ASSERT_TRUE(flight.mission.state() == MissionState::PostGateAcquire ||
      flight.mission.state() == MissionState::GateSearchHold);
    EXPECT_NEAR(flight.output.target_x, exit.target_x, 1e-8);
    EXPECT_NEAR(flight.output.target_y, exit.target_y, 1e-8);
    EXPECT_NEAR(angle_error(flight.output.target_yaw, exit.target_yaw), 0.0, 1e-8);
  }
  ASSERT_LT(flight.output.target_z, exit.target_z - 0.25);
  // Once the next gate is in view, intermittent fresh observations are
  // enough. The fixed world height produces real coarse vertical correction
  // rather than pretending the gate is centred in every sample.
  for (int step = 0; step < 50 && flight.mission.state() != MissionState::GateAlign; ++step) {
    flight.follow_setpoint();
    auto & telemetry = flight.telemetry;
    telemetry.gate_guidance_valid = step % 4 != 3;
    telemetry.gate_guidance_age_s = telemetry.gate_guidance_valid ? 0.0 : 0.1;
    if (telemetry.gate_guidance_valid) ++telemetry.gate_guidance_observation_sequence;
    telemetry.gate_shape = flight.mission.expected_gate_shape();
    telemetry.gate_guidance_observation_shape = telemetry.gate_shape;
    telemetry.gate_forward_distance_m = 1.5;
    telemetry.gate_horizontal_error_m = 0.0;
    telemetry.gate_vertical_error_m = gate_z - telemetry.z;
    telemetry.gate_centered = false;
    flight.tick();
    ASSERT_EQ(flight.mission.target_epoch(), 1U);
    ASSERT_TRUE(flight.mission.state() == MissionState::GateSearchHold ||
      flight.mission.state() == MissionState::GateAlign) << flight.mission.reason();
    EXPECT_NEAR(angle_error(flight.output.target_yaw, exit.target_yaw), 0.0, 1e-8);
  }
  ASSERT_EQ(flight.mission.state(), MissionState::GateAlign) << flight.mission.reason();
  EXPECT_LE(std::abs(gate_z - flight.telemetry.z), config.gate_search_align_vertical_band_m);
}

TEST(SixGateMission, HigherSecondGateCanBeAcquiredAfterBlindHeightSearch)
{
  expect_second_gate_acquisition_after_height_search(0.5);
}

TEST(SixGateMission, LowerSecondGateCanBeAcquiredAfterBlindHeightSearch)
{
  expect_second_gate_acquisition_after_height_search(-0.5);
}

MissionConfig lateral_search_config()
{
  auto config = six_gate_config();
  config.second_gate_lateral_search_half_span_m = 0.4;
  config.second_gate_lateral_search_speed_m_s = 0.1;
  config.second_gate_lateral_search_delay_s = 3.0;
  config.gate_search_vertical_min_altitude_m = 0.4;
  config.gate_search_vertical_rate_m_s = 0.15;
  config.max_altitude_m = 3.0;
  return config;
}

void reach_second_gate_blind_search(Flight & flight)
{
  flight.start();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  flight.cross_gate();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  for (int i = 0; i < 30 && flight.mission.state() == MissionState::PostGateAcquire; ++i) {
    flight.follow_setpoint();
    flight.tick();
  }
  ASSERT_EQ(flight.mission.state(), MissionState::GateSearchHold);
}

TEST(SixGateMission, InterGateLateralSearchWaitsThenSweepsWithoutForwardOrYawMotion)
{
  const auto config = lateral_search_config();
  Flight flight{config, 0.7};
  reach_second_gate_blind_search(flight);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  const auto anchor = flight.output;
  const double start = flight.now_s;
  double previous = 0.0, minimum = 0.0, maximum = 0.0;
  for (int i = 0; i < 180; ++i) {
    flight.follow_setpoint();
    flight.tick();
    ASSERT_EQ(flight.mission.state(), MissionState::GateSearchHold);
    const double dx = flight.output.target_x - anchor.target_x;
    const double dy = flight.output.target_y - anchor.target_y;
    const double lateral = -std::sin(0.7) * dx + std::cos(0.7) * dy;
    EXPECT_NEAR(std::cos(0.7) * dx + std::sin(0.7) * dy, 0.0, 1e-8);
    EXPECT_NEAR(angle_error(flight.output.target_yaw, anchor.target_yaw), 0.0, 1e-8);
    EXPECT_LE(std::abs(lateral), 0.4 + 1e-8);
    EXPECT_LE(std::abs(lateral - previous), 0.01 + 1e-8);
    if (flight.now_s - start <= 3.0 + 1e-8) EXPECT_NEAR(lateral, 0.0, 1e-8);
    minimum = std::min(minimum, lateral);
    maximum = std::max(maximum, lateral);
    previous = lateral;
  }
  EXPECT_LT(minimum, -0.39);
  EXPECT_GT(maximum, 0.39);
  EXPECT_LT(flight.output.target_z, anchor.target_z - 0.3);
}

TEST(SixGateMission, InterGateLateralSearchNeverRunsBeforeFirstCrossing)
{
  Flight flight{lateral_search_config()};
  flight.start();
  const auto initial = flight.output;
  for (int i = 0; i < 90; ++i) {
    flight.follow_setpoint();
    flight.tick();
    ASSERT_EQ(flight.mission.state(), MissionState::GateSearchHold);
    EXPECT_NEAR(flight.output.target_x, initial.target_x, 1e-8);
    EXPECT_NEAR(flight.output.target_y, initial.target_y, 1e-8);
  }
}

TEST(SixGateMission, InterGateLateralSearchStopsForGuidanceAndResumesAfterDropout)
{
  auto config = lateral_search_config();
  config.gate_acquire_evidence_window_s = 0.6;
  config.gate_acquire_min_observations = 4;
  Flight flight{config};
  reach_second_gate_blind_search(flight);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  for (int i = 0; i < 40; ++i) {flight.follow_setpoint(); flight.tick();}
  const double scanned_y = flight.output.target_y;
  EXPECT_LT(scanned_y, -0.09);
  flight.follow_setpoint();
  flight.fresh_gate();
  ASSERT_EQ(flight.mission.state(), MissionState::GateSearchHold);
  EXPECT_NEAR(flight.output.target_y, scanned_y, 1e-8);
  flight.telemetry.gate_guidance_valid = false;
  flight.telemetry.gate_guidance_age_s = 0.1;
  flight.tick();
  EXPECT_NEAR(flight.output.target_y, scanned_y, 1e-8);
  flight.telemetry.gate_guidance_age_s = 0.2;
  flight.tick();
  EXPECT_NEAR(flight.output.target_y, scanned_y - 0.01, 1e-8);
  for (int i = 0; i < 8 && flight.mission.state() != MissionState::GateAlign; ++i) {
    flight.follow_setpoint(); flight.fresh_gate();
  }
  EXPECT_EQ(flight.mission.state(), MissionState::GateAlign);
}

TEST(SixGateMission, InterGateLateralSearchHoldsForVioAndHonorsArenaBoundary)
{
  auto config = lateral_search_config();
  config.arena_polygon = {{-1.0,-0.15},{10.0,-0.15},{10.0,0.15},{-1.0,0.15}};
  Flight flight{config};
  reach_second_gate_blind_search(flight);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  for (int i = 0; i < 40; ++i) {flight.follow_setpoint(); flight.tick();}
  const auto before = flight.output;
  flight.telemetry.vio_prediction_error_ratio = config.vio_search_hold_ratio;
  flight.telemetry.vio_prediction_error_age_s = 0.0;
  for (int i = 0; i < 5; ++i) {
    flight.follow_setpoint(); flight.tick();
    EXPECT_NEAR(flight.output.target_y, before.target_y, 1e-8);
    EXPECT_NEAR(flight.output.target_z, before.target_z, 1e-8);
  }
  flight.telemetry.vio_prediction_error_ratio = 0.0;
  bool changed = false;
  for (int i = 0; i < 120; ++i) {
    flight.follow_setpoint(); flight.tick();
    ASSERT_EQ(flight.mission.state(), MissionState::GateSearchHold) << flight.mission.reason();
    EXPECT_LE(std::abs(flight.output.target_y), 0.15 + 1e-8);
    changed |= std::abs(flight.output.target_y - before.target_y) > 0.05;
  }
  EXPECT_TRUE(changed);
}

TEST(SixGateMission, InterGateLateralSearchPreservesSixGateEpochsAndRowTransfer)
{
  Flight flight{lateral_search_config()};
  flight.start();
  for (std::size_t gate = 0; gate < 6; ++gate) {
    if (gate == 3) {
      flight.reach_transfer_state(MissionState::GateSearchHold);
      ASSERT_FALSE(::testing::Test::HasFatalFailure());
    }
    const auto before_search = flight.output;
    for (int i = 0; i < 50; ++i) {
      flight.follow_setpoint();
      flight.telemetry.gate_guidance_valid = false;
      flight.telemetry.gate_guidance_age_s = 1.0;
      flight.tick();
      ASSERT_EQ(flight.mission.target_epoch(), gate);
      ASSERT_TRUE(flight.mission.state() == MissionState::PostGateAcquire ||
        flight.mission.state() == MissionState::GateSearchHold) << flight.mission.reason();
      if (gate != 1) {
        EXPECT_NEAR(flight.output.target_x, before_search.target_x, 1e-8);
        EXPECT_NEAR(flight.output.target_y, before_search.target_y, 1e-8);
      }
    }
    flight.cross_gate();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    ASSERT_EQ(flight.mission.target_epoch(), gate + 1);
  }
}

TEST(SixGateMission, InterGateLateralSearchRejectsInvalidConfiguration)
{
  for (int variant = 0; variant < 5; ++variant) {
    auto config = lateral_search_config();
    if (variant == 0) config.second_gate_lateral_search_half_span_m = -0.1;
    if (variant == 1) config.second_gate_lateral_search_speed_m_s = 0.0;
    if (variant == 2) config.second_gate_lateral_search_delay_s = -1.0;
    if (variant == 3) config.hold_takeoff_yaw = false;
    if (variant == 4) config.second_gate_lateral_search_half_span_m = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(MissionController{config}, std::invalid_argument);
  }
}

void expect_row_safety_abort(
  const Flight & flight, const bool tracking_error = false, const std::size_t expected_epoch = 3U)
{
  EXPECT_EQ(flight.mission.state(), MissionState::AbortLanding);
  EXPECT_TRUE(flight.output.request_land);
  EXPECT_FALSE(flight.output.publish_setpoint);
  EXPECT_EQ(flight.mission.target_epoch(), expected_epoch);
  const auto & reason = flight.mission.reason();
  EXPECT_NE(reason.find("row"), std::string::npos) << reason;
  if (tracking_error) {
    EXPECT_NE(reason.find("tracking"), std::string::npos) << reason;
  } else {
    EXPECT_TRUE(
      reason.find("covariance") != std::string::npos ||
      reason.find("variance") != std::string::npos) << reason;
  }
}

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

TEST(SixGateMission, ThirdGateBrakesThenTurnsBeforeAnyNewHeadingRightShift)
{
  Flight flight{six_gate_config(), 3.10};
  flight.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  const auto crossing_endpoint = flight.output;
  for (int step = 0; step < 100 && flight.mission.state() == MissionState::RowBrake; ++step) {
    flight.follow_setpoint();
    flight.tick();
  }
  ASSERT_EQ(flight.mission.state(), MissionState::RowTurn);
  for (int step = 0; step < 600 && flight.mission.state() == MissionState::RowTurn; ++step) {
    EXPECT_DOUBLE_EQ(flight.output.target_x, crossing_endpoint.target_x);
    EXPECT_DOUBLE_EQ(flight.output.target_y, crossing_endpoint.target_y);
    flight.follow_setpoint();
    flight.tick();
  }
  ASSERT_EQ(flight.mission.state(), MissionState::RowShift);
  EXPECT_NEAR(angle_error(flight.output.target_yaw, 3.10 + kPi), 0.0, 1e-8);
  flight.reach_transfer_state(MissionState::GateSearchHold);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  EXPECT_NEAR(flight.output.target_x, crossing_endpoint.target_x + 2.1 * std::sin(3.10), 1e-8);
  EXPECT_NEAR(flight.output.target_y, crossing_endpoint.target_y - 2.1 * std::cos(3.10), 1e-8);
}

TEST(SixGateMission, ThirdCrossingPositionProfileStartsAtMeasuredPositionWithoutFeedforward)
{
  auto config = six_gate_config();
  config.enable_continuous_gate_trajectory = false;
  EXPECT_DOUBLE_EQ(config.row_cross_max_speed_m_s, 0.90);
  EXPECT_DOUBLE_EQ(config.row_cross_max_acceleration_m_s2, 0.60);
  Flight flight{config, 1.1};
  flight.start();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  for (int gate = 0; gate < 2; ++gate) {
    flight.cross_gate();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
  }
  flight.begin_crossing();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  EXPECT_EQ(flight.mission.target_epoch(), 2U);
  EXPECT_NEAR(flight.output.target_x, flight.telemetry.x, 1e-9);
  EXPECT_NEAR(flight.output.target_y, flight.telemetry.y, 1e-9);
  EXPECT_NEAR(flight.output.target_z, flight.telemetry.z, 1e-9);
  EXPECT_NEAR(angle_error(flight.output.target_yaw, 1.1), 0.0, 1e-9);
  EXPECT_TRUE(flight.output.publish_setpoint);
  EXPECT_FALSE(flight.output.publish_kinematic_feedforward);
}

TEST(SixGateMission, ThirdCrossingPositionProfileFinishesDecelerationBeforeCountingTheGate)
{
  Flight flight{six_gate_config(), -0.7};
  flight.start();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  for (int gate = 0; gate < 2; ++gate) {
    flight.cross_gate();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
  }
  flight.begin_crossing();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  const auto start = flight.telemetry;
  const double distance = start.gate_forward_distance_m + flight.config.gate_cross_clearance_m +
    flight.config.row_gate_extra_clearance_m;
  const double forward_x = std::cos(start.heading);
  const double forward_y = std::sin(start.heading);
  double previous_progress = 0.0;
  double previous_speed = 0.0;
  double previous_dt_s = 0.02;
  double elapsed_reference_s = 0.0;
  bool saw_deceleration = false;
  for (int step = 0; step < 1000 && flight.mission.state() == MissionState::GateCross; ++step) {
    // A delayed callback may advance profile time by at most 0.2 seconds.
    const double callback_dt_s = step % 7 == 6 ? 0.8 : 0.02;
    const double profile_dt_s = std::min(callback_dt_s, 0.2);
    flight.follow_setpoint();
    flight.telemetry.gate_guidance_valid = false;
    flight.telemetry.gate_guidance_age_s = flight.config.gate_guidance_timeout_s + 1.0;
    flight.tick(callback_dt_s);
    elapsed_reference_s += profile_dt_s;
    const double dx = flight.output.target_x - start.x;
    const double dy = flight.output.target_y - start.y;
    const double progress = dx * forward_x + dy * forward_y;
    const double speed = (progress - previous_progress) / profile_dt_s;
    const double acceleration =
      2.0 * (speed - previous_speed) / (profile_dt_s + previous_dt_s);
    EXPECT_GE(progress, previous_progress - 1e-9);
    EXPECT_LE(progress, distance + 1e-9);
    EXPECT_NEAR(-dx * forward_y + dy * forward_x, 0.0, 1e-9);
    EXPECT_NEAR(flight.output.target_z, start.z, 1e-9);
    EXPECT_NEAR(angle_error(flight.output.target_yaw, start.heading), 0.0, 1e-9);
    EXPECT_TRUE(flight.output.publish_setpoint);
    EXPECT_FALSE(flight.output.publish_kinematic_feedforward);
    EXPECT_LE(speed, flight.config.row_cross_max_speed_m_s + 1e-6);
    EXPECT_LE(std::abs(acceleration), flight.config.row_cross_max_acceleration_m_s2 + 1e-6);
    saw_deceleration = saw_deceleration ||
      (previous_speed > 0.10 && speed < previous_speed - 1e-5);
    if (flight.mission.state() == MissionState::GateCross) {
      EXPECT_EQ(flight.mission.target_epoch(), 2U);
    } else {
      ASSERT_EQ(flight.mission.state(), MissionState::RowBrake) << flight.mission.reason();
      EXPECT_EQ(flight.mission.target_epoch(), 3U);
      // Geometric crossing tolerance must not cut off the final deceleration.
      EXPECT_NEAR(progress, distance, 1e-8);
      EXPECT_LE(speed, flight.config.row_cross_max_acceleration_m_s2 * profile_dt_s / 2.0 + 1e-6);
      EXPECT_GE(
        elapsed_reference_s,
        1.875 * distance / flight.config.row_cross_max_speed_m_s - 1e-6);
    }
    previous_progress = progress;
    previous_speed = speed;
    previous_dt_s = profile_dt_s;
  }
  EXPECT_TRUE(saw_deceleration);
  EXPECT_EQ(flight.mission.state(), MissionState::RowBrake);
}

TEST(SixGateMission, ThirdCrossingLaggingPositionFollowerCompletesThenShiftsAndTurns)
{
  auto config = six_gate_config();
  config.phase_timeout_s = 30.0;
  config.row_max_tracking_error_m = 0.35;
  config.row_max_position_variance_m2 = 0.04;
  Flight flight{config, 0.6};
  flight.start();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  for (int gate = 0; gate < 2; ++gate) {
    flight.cross_gate();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
  }
  flight.begin_crossing();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  const auto start = flight.telemetry;
  const double distance = start.gate_forward_distance_m + config.gate_cross_clearance_m +
    config.row_gate_extra_clearance_m;
  // Position-only follower, 0.6/s gain: at 0.35 m error it moves only 0.21 m/s,
  // matching the observed lag. A free-running 0.45 m/s reference outruns it.
  constexpr double dt = 0.02;
  for (int step = 0; step < 1500 && flight.mission.state() == MissionState::GateCross;
    ++step)
  {
    flight.telemetry.vx = 0.6 * (flight.output.target_x - flight.telemetry.x);
    flight.telemetry.vy = 0.6 * (flight.output.target_y - flight.telemetry.y);
    flight.telemetry.x += flight.telemetry.vx * dt;
    flight.telemetry.y += flight.telemetry.vy * dt;
    flight.telemetry.gate_guidance_valid = false;
    flight.telemetry.gate_guidance_age_s = config.gate_guidance_timeout_s + 1.0;
    flight.tick(dt);
    ASSERT_NE(flight.mission.state(), MissionState::AbortLanding) << flight.mission.reason();
    EXPECT_FALSE(flight.output.publish_kinematic_feedforward);
    EXPECT_LE(std::hypot(
      flight.output.target_x - flight.telemetry.x,
      flight.output.target_y - flight.telemetry.y), config.row_max_tracking_error_m + 1e-9);
  }
  ASSERT_EQ(flight.mission.state(), MissionState::RowBrake) << flight.mission.reason();
  EXPECT_EQ(flight.mission.target_epoch(), 3U);
  const auto endpoint = flight.output;
  EXPECT_NEAR(endpoint.target_x, start.x + distance * std::cos(start.heading), 1e-8);
  EXPECT_NEAR(endpoint.target_y, start.y + distance * std::sin(start.heading), 1e-8);
  // Complete the unchanged transfer with the existing ideal follower, isolating
  // this regression to third-gate progress rather than a new transfer model.
  flight.telemetry.vx = 0.0;
  flight.telemetry.vy = 0.0;
  flight.reach_transfer_state(MissionState::RowTurn);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  flight.reach_transfer_state(MissionState::RowShift);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  flight.reach_transfer_state(MissionState::GateSearchHold);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  EXPECT_NEAR(flight.output.target_x,
    endpoint.target_x + 2.1 * std::sin(start.heading), 1e-8);
  EXPECT_NEAR(flight.output.target_y,
    endpoint.target_y - 2.1 * std::cos(start.heading), 1e-8);
  EXPECT_EQ(flight.mission.target_epoch(), 3U);
  EXPECT_NEAR(angle_error(flight.output.target_yaw, start.heading + kPi), 0.0, 1e-8);
}

TEST(SixGateMission, ThirdCrossingAndFullTransferCompleteWithLaggingPositionAndYawFollower)
{
  auto config = six_gate_config();
  config.phase_timeout_s = 30.0;
  config.row_max_tracking_error_m = 0.35;
  Flight flight{config, 3.0};  // The half-turn must cross the +/-pi yaw wrap.
  flight.start();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  for (int gate = 0; gate < 2; ++gate) {
    flight.cross_gate();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
  }
  flight.begin_crossing();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  const auto start = flight.telemetry;
  const double distance = start.gate_forward_distance_m + config.gate_cross_clearance_m +
    config.row_gate_extra_clearance_m;
  const std::array<MissionState, 4> stages = {
    MissionState::GateCross, MissionState::RowBrake, MissionState::RowShift, MissionState::RowTurn};
  std::array<double, 4> duration_s{};
  constexpr double dt = 0.02;
  for (int step = 0; step < 6000 && flight.mission.state() != MissionState::GateSearchHold;
    ++step)
  {
    const auto stage = std::find(stages.begin(), stages.end(), flight.mission.state());
    ASSERT_NE(stage, stages.end()) << flight.mission.reason();
    duration_s[static_cast<std::size_t>(stage - stages.begin())] += dt;
    flight.telemetry.vx = 0.6 * (flight.output.target_x - flight.telemetry.x);
    flight.telemetry.vy = 0.6 * (flight.output.target_y - flight.telemetry.y);
    flight.telemetry.x += flight.telemetry.vx * dt;
    flight.telemetry.y += flight.telemetry.vy * dt;
    const double yaw_step = 2.0 * angle_error(flight.output.target_yaw, flight.telemetry.heading) * dt;
    flight.telemetry.heading = angle_error(flight.telemetry.heading + yaw_step, 0.0);
    flight.telemetry.gate_guidance_valid = false;
    flight.telemetry.gate_guidance_age_s = config.gate_guidance_timeout_s + 1.0;
    flight.tick(dt);
    ASSERT_NE(flight.mission.state(), MissionState::AbortLanding)
      << flight.mission.reason() << " durations crossing/brake/shift/turn: "
      << duration_s[0] << "/" << duration_s[1] << "/" << duration_s[2] << "/" << duration_s[3];
    EXPECT_LE(std::hypot(flight.output.target_x - flight.telemetry.x,
      flight.output.target_y - flight.telemetry.y), config.row_max_tracking_error_m + 1e-9);
  }
  for (std::size_t stage = 0; stage < stages.size(); ++stage) {
    EXPECT_GT(duration_s[stage], 0.0);
    EXPECT_LE(duration_s[stage], config.phase_timeout_s);
  }
  RecordProperty("crossing_duration_s", std::to_string(duration_s[0]));
  RecordProperty("brake_duration_s", std::to_string(duration_s[1]));
  RecordProperty("shift_duration_s", std::to_string(duration_s[2]));
  RecordProperty("turn_duration_s", std::to_string(duration_s[3]));
  ASSERT_EQ(flight.mission.state(), MissionState::GateSearchHold) << flight.mission.reason();
  EXPECT_EQ(flight.mission.target_epoch(), 3U);
  EXPECT_NEAR(flight.output.target_x,
    start.x + distance * std::cos(start.heading) + 2.1 * std::sin(start.heading), 1e-8);
  EXPECT_NEAR(flight.output.target_y,
    start.y + distance * std::sin(start.heading) - 2.1 * std::cos(start.heading), 1e-8);
  EXPECT_NEAR(angle_error(flight.output.target_yaw, start.heading + kPi), 0.0, 1e-8);
}

TEST(SixGateMission, ThirdCrossingAcceptsRecordedAlongTrackLagButNotCrossTrackLag)
{
  for (bool cross_track : {false, true}) {
    Flight flight{six_gate_config()};
    flight.start();
    for (int gate = 0; gate < 2; ++gate) {flight.cross_gate();}
    flight.begin_crossing();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    for (int i = 0; i < 5; ++i) {flight.follow_setpoint(); flight.tick();}
    flight.follow_setpoint();
    if (cross_track) {flight.telemetry.y -= 0.23;}
    else {flight.telemetry.x -= 0.23;}
    flight.telemetry.z += 0.05;
    flight.tick();
    ASSERT_EQ(flight.mission.state(), MissionState::GateCross);
    EXPECT_EQ(flight.mission.target_epoch(), 2U);
    if (cross_track) {EXPECT_LT(flight.output.continuous_trajectory_speed_scale, 0.3);}
    else {EXPECT_GT(flight.output.continuous_trajectory_speed_scale, 0.45);}
    EXPECT_LE(std::hypot(flight.output.target_x - flight.telemetry.x,
      flight.output.target_y - flight.telemetry.y, flight.output.target_z - flight.telemetry.z),
      flight.config.row_max_tracking_error_m);
  }
}

TEST(SixGateMission, ThirdCrossingStationaryFollowerHoldsWithoutCountingOrAdvancingPastLimit)
{
  auto config = six_gate_config();
  config.phase_timeout_s = 30.0;
  config.row_max_tracking_error_m = 0.35;
  Flight flight{config};
  flight.start();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  for (int gate = 0; gate < 2; ++gate) {
    flight.cross_gate();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
  }
  flight.begin_crossing();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  // Healthy stationary telemetry is not a completed crossing. Give the vehicle
  // eight seconds to catch up, well inside the existing phase timeout.
  for (int step = 0; step < 400; ++step) {
    flight.telemetry.gate_guidance_valid = false;
    flight.telemetry.gate_guidance_age_s = config.gate_guidance_timeout_s + 1.0;
    flight.tick(0.02);
    ASSERT_EQ(flight.mission.state(), MissionState::GateCross) << flight.mission.reason();
    EXPECT_EQ(flight.mission.target_epoch(), 2U);
    EXPECT_FALSE(flight.output.request_land);
    EXPECT_LE(std::hypot(
      flight.output.target_x - flight.telemetry.x,
      flight.output.target_y - flight.telemetry.y), config.row_max_tracking_error_m + 1e-9);
  }
  // A pause is not accumulated profile time: following again resumes with
  // bounded increments rather than jumping to the endpoint to catch up.
  for (int step = 0; step < 1000 && flight.mission.state() == MissionState::GateCross;
    ++step)
  {
    const auto previous = flight.output;
    flight.follow_setpoint();
    flight.tick(0.02);
    ASSERT_NE(flight.mission.state(), MissionState::AbortLanding) << flight.mission.reason();
    EXPECT_LE(std::hypot(flight.output.target_x - previous.target_x,
      flight.output.target_y - previous.target_y, flight.output.target_z - previous.target_z),
      config.row_cross_max_speed_m_s * 0.02 + 1e-9);
  }
  EXPECT_EQ(flight.mission.state(), MissionState::RowBrake);
  EXPECT_EQ(flight.mission.target_epoch(), 3U);
}

TEST(SixGateMission, ThirdCrossingPositionProfileLeavesFirstTwoAndDisabledModeUnchanged)
{
  for (const bool enabled : {false, true}) {
    SCOPED_TRACE(enabled);
    auto config = six_gate_config();
    config.enable_three_plus_three = enabled;
    config.gate_count = enabled ? 6 : 3;
    Flight flight{config, 0.6};
    flight.start();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    for (int gate = 0; gate < (enabled ? 2 : 3); ++gate) {
      SCOPED_TRACE(gate);
      flight.begin_crossing();
      ASSERT_FALSE(::testing::Test::HasFatalFailure());
      const double distance =
        flight.telemetry.gate_forward_distance_m + config.gate_cross_clearance_m;
      EXPECT_NEAR(
        flight.output.target_x, flight.telemetry.x + distance * std::cos(0.6), 1e-9);
      EXPECT_NEAR(
        flight.output.target_y, flight.telemetry.y + distance * std::sin(0.6), 1e-9);
      EXPECT_NEAR(flight.output.target_z, flight.telemetry.z, 1e-9);
      flight.follow_setpoint();
      flight.telemetry.gate_guidance_valid = false;
      flight.telemetry.gate_guidance_age_s = config.gate_guidance_timeout_s + 1.0;
      flight.tick();
      EXPECT_EQ(flight.mission.target_epoch(), static_cast<std::size_t>(gate + 1));
    }
  }
}

TEST(SixGateMission, ThirdCrossingPositionProfileFaultsFailClosedAndRestartFromNewMeasuredOrigin)
{
  for (const bool tracking_fault : {false, true}) {
    for (const bool operator_land : {false, true}) {
      SCOPED_TRACE(tracking_fault);
      SCOPED_TRACE(operator_land);
      Flight flight{six_gate_config(), 0.7};
      const auto initial_telemetry = flight.telemetry;
      flight.start();
      ASSERT_FALSE(::testing::Test::HasFatalFailure());
      for (int gate = 0; gate < 2; ++gate) {
        flight.cross_gate();
        ASSERT_FALSE(::testing::Test::HasFatalFailure());
      }
      flight.begin_crossing();
      ASSERT_FALSE(::testing::Test::HasFatalFailure());
      for (int step = 0; step < 10; ++step) {
        flight.follow_setpoint();
        flight.tick();
        ASSERT_EQ(flight.mission.state(), MissionState::GateCross);
      }
      flight.follow_setpoint();
      if (tracking_fault) {
        flight.telemetry.x -= flight.config.row_max_tracking_error_m + 0.05;
      } else {
        flight.telemetry.vio_position_variance_m2 =
          flight.config.row_max_position_variance_m2 + 0.001;
      }
      if (operator_land) {
        flight.output = flight.mission.request_operator_land(flight.now_s, flight.telemetry);
      } else {
        flight.tick();
      }
      expect_row_safety_abort(flight, tracking_fault, 2U);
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
      for (int gate = 0; gate < 2; ++gate) {
        flight.cross_gate();
        ASSERT_FALSE(::testing::Test::HasFatalFailure());
      }
      flight.begin_crossing();
      ASSERT_FALSE(::testing::Test::HasFatalFailure());
      EXPECT_EQ(flight.mission.target_epoch(), 2U);
      EXPECT_NEAR(flight.output.target_x, flight.telemetry.x, 1e-9);
      EXPECT_NEAR(flight.output.target_y, flight.telemetry.y, 1e-9);
      EXPECT_NEAR(flight.output.target_z, flight.telemetry.z, 1e-9);
      EXPECT_NEAR(angle_error(flight.output.target_yaw, -0.6), 0.0, 1e-9);
      const auto restarted_origin = flight.output;
      flight.tick();
      const double first_step = std::hypot(
        flight.output.target_x - restarted_origin.target_x,
        flight.output.target_y - restarted_origin.target_y,
        flight.output.target_z - restarted_origin.target_z);
      EXPECT_GT(first_step, 0.0);
      EXPECT_LE(first_step, 0.5 * flight.config.row_cross_max_acceleration_m_s2 * 0.1 * 0.1);
      flight.cross_gate();
      ASSERT_FALSE(::testing::Test::HasFatalFailure());
      EXPECT_EQ(flight.mission.state(), MissionState::RowBrake);
      EXPECT_EQ(flight.mission.target_epoch(), 3U);
    }
  }
}

TEST(SixGateMission, ThirdCrossingPositionProfileCannotMaskOldReferenceTrackingErrorByAdvancing)
{
  Flight flight{six_gate_config()};
  flight.start();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  for (int gate = 0; gate < 2; ++gate) {
    flight.cross_gate();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
  }
  flight.begin_crossing();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  for (int step = 0; step < 20; ++step) {
    flight.follow_setpoint();
    flight.tick();
    ASSERT_EQ(flight.mission.state(), MissionState::GateCross);
  }
  flight.follow_setpoint();
  // At mid-profile the next reference advances about 0.09 m. It must not
  // conceal this already-unsafe 0.36 m error relative to the published point.
  flight.telemetry.x += flight.config.row_max_tracking_error_m + 0.01;
  flight.tick(0.2);
  expect_row_safety_abort(flight, true, 2U);
}

TEST(SixGateMission, SixGatesTurnThenUseNewHeadingRightShiftAndOriginalLandingTarget)
{
  for (const double home_heading : {1.1, 3.10, -3.10}) {
    SCOPED_TRACE(home_heading);
    auto config = six_gate_config();
    config.use_landing_target = true;
    config.landing_forward_offset_m = 0.25;
    config.landing_right_offset_m = -0.20;
    config.arena_polygon = {
      ArenaVertex{-1.0, -3.0}, ArenaVertex{4.0, -3.0},
      ArenaVertex{4.0, 1.0}, ArenaVertex{-1.0, 1.0}};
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

    flight.reach_transfer_state(MissionState::RowTurn);
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    flight.reach_transfer_state(MissionState::RowShift);
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    flight.reach_transfer_state(MissionState::GateSearchHold);
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    EXPECT_NEAR(
      flight.output.target_x,
      row_end.target_x + std::sin(home_heading) * config.row_shift_right_m, 1e-8);
    EXPECT_NEAR(
      flight.output.target_y,
      row_end.target_y - std::cos(home_heading) * config.row_shift_right_m, 1e-8);
    EXPECT_NEAR(flight.output.target_z, row_end.target_z, 1e-8);
    flight.reach_transfer_state(MissionState::GateSearchHold);
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    EXPECT_NEAR(angle_error(flight.output.target_yaw, home_heading + kPi), 0.0, 1e-8);
    EXPECT_EQ(flight.mission.target_epoch(), 3U);
    EXPECT_EQ(flight.mission.expected_gate_shape(), config.task_sequence[3]);
    // Turning the camera must not rotate the original home-relative fence.
    auto boundary_probe = flight.telemetry;
    boundary_probe.x = 5.0 + 3.8 * std::cos(home_heading) + 2.8 * std::sin(home_heading);
    boundary_probe.y = -2.0 + 3.8 * std::sin(home_heading) - 2.8 * std::cos(home_heading);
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
  EXPECT_EQ(flight.mission.state(), MissionState::RowTurn);
  EXPECT_EQ(flight.mission.target_epoch(), 3U);
}

TEST(SixGateMission, ShiftAndTurnSetpointsAreRateLimitedEvenAfterDelayedUpdates)
{
  auto config = six_gate_config();
  Flight flight{config, 3.10};
  flight.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  flight.reach_transfer_state(MissionState::RowTurn);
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
      EXPECT_NEAR(angle_error(flight.output.target_yaw, 3.10 + kPi), 0.0, 1e-8);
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

TEST(SixGateMission, FasterTurnRampsAtBothEndsAndKeepsRateBound)
{
  auto config = six_gate_config();
  config.row_turn_yaw_rate_rad_s = 0.8;
  Flight flight{config, 3.10};
  flight.first_row();
  flight.reach_transfer_state(MissionState::RowTurn);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  double previous_rate = 0.0;
  double peak_rate = 0.0;
  double elapsed = 0.0;
  while (flight.mission.state() == MissionState::RowTurn && elapsed < 8.0) {
    const double before = flight.output.target_yaw;
    flight.follow_setpoint();
    flight.tick(0.02);
    const double rate = angle_error(flight.output.target_yaw, before) / 0.02;
    EXPECT_GE(rate, -1e-9);
    EXPECT_LE(rate, 0.8 + 1e-9);
    EXPECT_LE(std::abs(rate - previous_rate), 0.8 * kPi / 2.0 * 0.02 + 1e-6);
    peak_rate = std::max(peak_rate, rate);
    previous_rate = rate;
    elapsed += 0.02;
  }
  EXPECT_EQ(flight.mission.state(), MissionState::RowShift);
  EXPECT_GT(peak_rate, 0.79);
  EXPECT_LT(elapsed, 5.5);
  EXPECT_NEAR(angle_error(flight.output.target_yaw, 3.10 + kPi), 0.0, 1e-8);
}

TEST(CompactUTurn, ModerateProfileHasBoundedMotionAndCorrectEndpoints)
{
  racing_px4_control::CompactUTurn curve{0.8, 1.2, 2.5, 0.45, 0.65, 0.6, 0.6};
  auto previous = curve.sample(0.0);
  EXPECT_DOUBLE_EQ(previous.forward, 0.8);
  EXPECT_DOUBLE_EQ(previous.right, 0.0);
  const double dt = curve.duration() / 10000.0;
  double vx = 0.0, vy = 0.0;
  for (int i = 1; i <= 10000; ++i) {
    const auto point = curve.sample(i * dt);
    const double next_vx = (point.forward - previous.forward) / dt;
    const double next_vy = (point.right - previous.right) / dt;
    EXPECT_LE(std::hypot(next_vx, next_vy), 0.65 + 1e-6);
    EXPECT_LE(std::hypot(next_vx - vx, next_vy - vy) / dt, 0.6 + 1e-4);
    EXPECT_LE(std::abs(point.yaw - previous.yaw) / dt, 0.6 + 1e-6);
    EXPECT_LE(point.forward, curve.max_forward() + 1e-9);
    EXPECT_GE(point.forward, 0.8 - 1e-9);
    EXPECT_GE(point.right, previous.right - 1e-9);
    EXPECT_GE(point.yaw, previous.yaw - 1e-9);
    previous = point;
    vx = next_vx;
    vy = next_vy;
  }
  EXPECT_NEAR(previous.forward, 1.2, 1e-9);
  EXPECT_NEAR(previous.right, 2.5, 1e-9);
  EXPECT_NEAR(previous.yaw, kPi, 1e-9);
  EXPECT_LT(std::hypot(vx, vy), 0.001);
  EXPECT_LT(curve.max_forward(), 1.6);
  EXPECT_LT(curve.duration(), 15.0);
}

TEST(SixGateMission, CompactUTurnEndsAtFourthGateStandoffWithoutSeparateShift)
{
  auto config = six_gate_config();
  config.enable_compact_u_turn = true;
  config.row_shift_right_m = 2.5;
  config.row_turn_yaw_rate_rad_s = 0.6;
  Flight flight{config, 0.7};
  flight.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  const auto start = flight.output;
  flight.reach_transfer_state(MissionState::RowTurn);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  bool moved_while_turning = false;
  for (int i = 0; i < 1500 && flight.mission.state() == MissionState::RowTurn; ++i) {
    flight.follow_setpoint();
    flight.tick(0.02);
    EXPECT_FALSE(flight.output.publish_kinematic_feedforward);
    EXPECT_EQ(flight.mission.target_epoch(), 3U);
    if (std::hypot(flight.output.target_x - start.target_x,
      flight.output.target_y - start.target_y) > 0.2) {moved_while_turning = true;}
  }
  EXPECT_TRUE(moved_while_turning);
  ASSERT_EQ(flight.mission.state(), MissionState::GateSearchHold) << flight.mission.reason();
  const double dx = flight.output.target_x - start.target_x;
  const double dy = flight.output.target_y - start.target_y;
  EXPECT_NEAR(-dx * std::sin(0.7) + dy * std::cos(0.7), 2.5, 1e-6);
  EXPECT_NEAR(dx * std::cos(0.7) + dy * std::sin(0.7),
    config.row_u_turn_standoff_m - config.gate_cross_clearance_m -
    config.row_gate_extra_clearance_m, 1e-6);
  EXPECT_NEAR(angle_error(flight.output.target_yaw, 0.7 - kPi), 0.0, 1e-6);
}

TEST(SixGateMission, CompactUTurnPausesForYawLagAndKeepsVioAbort)
{
  auto config = six_gate_config();
  config.enable_compact_u_turn = true;
  config.row_shift_right_m = 2.5;
  Flight flight{config};
  flight.first_row();
  flight.reach_transfer_state(MissionState::RowTurn);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  for (int i = 0; i < 50; ++i) {flight.follow_setpoint(); flight.tick();}
  flight.follow_setpoint();
  flight.telemetry.heading += 0.2;
  const auto held = flight.output;
  flight.tick(0.8);
  EXPECT_EQ(flight.mission.state(), MissionState::RowTurn);
  EXPECT_DOUBLE_EQ(flight.output.target_x, held.target_x);
  EXPECT_DOUBLE_EQ(flight.output.target_y, held.target_y);
  EXPECT_DOUBLE_EQ(flight.output.target_yaw, held.target_yaw);
  flight.follow_setpoint();
  flight.tick();
  EXPECT_GT(std::hypot(flight.output.target_x - held.target_x,
    flight.output.target_y - held.target_y), 0.0);
  flight.telemetry.vio_position_covariance_age_s = 2.0;
  flight.tick();
  expect_row_safety_abort(flight);
}

TEST(SixGateMission, CompactUTurnRejectsForwardLimitAndConcaveBoundaryNotch)
{
  auto config = six_gate_config();
  config.enable_compact_u_turn = true;
  config.row_shift_right_m = 2.5;
  Flight reference{config};
  reference.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  const double notch = reference.output.target_x + 0.1;
  config.arena_polygon = {{-20, -20}, {20, -20}, {20, 1.1},
    {notch, 1.1}, {notch, 1.4}, {20, 1.4}, {20, 20}, {-20, 20}};
  Flight boundary{config};
  boundary.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  EXPECT_EQ(boundary.mission.state(), MissionState::AbortLanding);
  EXPECT_NE(boundary.mission.reason().find("compact U-turn"), std::string::npos);
  config.arena_polygon.clear();
  config.row_u_turn_max_forward_m = 1.3;
  Flight limited{config};
  limited.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  EXPECT_EQ(limited.mission.state(), MissionState::AbortLanding);
}

TEST(SixGateMission, CompactUTurnContinuesToSixGates)
{
  auto config = six_gate_config();
  config.enable_compact_u_turn = true;
  config.row_shift_right_m = 2.5;
  Flight flight{config};
  flight.first_row();
  flight.reach_transfer_state(MissionState::GateSearchHold);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  for (int i = 0; i < 3; ++i) {
    flight.cross_gate();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
  }
  EXPECT_EQ(flight.mission.target_epoch(), 6U);
  EXPECT_EQ(flight.mission.state(), MissionState::SoftDescent);
}

TEST(CompactUTurn, RejectsInvalidLimits)
{
  for (double bad : {0.0, -1.0, std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::quiet_NaN()})
  {
    EXPECT_THROW((racing_px4_control::CompactUTurn{0.8, 1.2, 2.5, 0.45, bad, 0.6, 0.6}),
      std::invalid_argument);
    auto config = six_gate_config();
    config.enable_compact_u_turn = true;
    config.row_u_turn_standoff_m = bad;
    EXPECT_THROW(MissionController{config}, std::invalid_argument);
  }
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
  flight.follow_setpoint();
  const double recoverable_lag =
    (flight.config.gate_cross_tolerance_m + flight.config.row_max_tracking_error_m) / 2.0;
  flight.telemetry.x -= recoverable_lag;
  for (int step = 0; step < 8; ++step) {
    flight.tick(0.2);
    ASSERT_EQ(flight.mission.state(), MissionState::RowShift);
    EXPECT_DOUBLE_EQ(flight.output.target_x, last_safe_target.target_x);
    EXPECT_DOUBLE_EQ(flight.output.target_y, last_safe_target.target_y);
  }
  flight.follow_setpoint();
  flight.tick();
  EXPECT_LT(flight.output.target_y, last_safe_target.target_y);
}

TEST(SixGateMission, ShiftSoftLeadLimitAndCrossTrackHeightYawStillPauseUntilRecovered)
{
  for (int fault = 0; fault < 6; ++fault) {
    SCOPED_TRACE(fault);
    constexpr double heading = 1.1;
    Flight flight{six_gate_config(), heading};
    flight.first_row();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    flight.reach_transfer_state(MissionState::RowShift);
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    flight.follow_setpoint();
    const auto held = flight.output;
    if (fault == 0 || fault == 5) {
      const double lag = fault == 0 ? 0.80 * flight.config.row_max_tracking_error_m : 0.15;
      flight.telemetry.x -= lag * std::sin(heading);
      flight.telemetry.y += lag * std::cos(heading);
    } else if (fault == 1) {
      const double offset = flight.config.gate_cross_tolerance_m + 0.01;
      flight.telemetry.x += offset * std::cos(heading);
      flight.telemetry.y += offset * std::sin(heading);
    } else if (fault == 2) {
      flight.telemetry.z += flight.config.gate_cross_tolerance_m + 0.01;
    } else if (fault == 3) {
      flight.telemetry.heading += 0.11;
    } else {
      // Each component is below tolerance, but the combined cross-track norm is not.
      flight.telemetry.x += 0.08 * std::cos(heading);
      flight.telemetry.y += 0.08 * std::sin(heading);
      flight.telemetry.z += 0.08;
    }
    flight.tick(0.8);
    ASSERT_EQ(flight.mission.state(), MissionState::RowShift) << flight.mission.reason();
    if (fault == 5) {
      const double dx = flight.output.target_x - held.target_x;
      const double dy = flight.output.target_y - held.target_y;
      EXPECT_GT(dx * std::sin(heading) - dy * std::cos(heading), 0.0);
      EXPECT_NEAR(dx * std::cos(heading) + dy * std::sin(heading), 0.0, 1e-9);
      EXPECT_LE(std::hypot(dx, dy), flight.config.row_shift_speed_m_s * 0.2 + 1e-9);
      EXPECT_DOUBLE_EQ(flight.output.target_z, held.target_z);
      continue;
    }
    EXPECT_DOUBLE_EQ(flight.output.target_x, held.target_x);
    EXPECT_DOUBLE_EQ(flight.output.target_y, held.target_y);
    EXPECT_DOUBLE_EQ(flight.output.target_z, held.target_z);
    flight.follow_setpoint();
    flight.tick(0.1);
    EXPECT_LT(flight.output.target_y, held.target_y);
    EXPECT_LE(held.target_y - flight.output.target_y,
      flight.config.row_shift_speed_m_s * 0.1 + 1e-9);
  }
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
    flight.output.target_y, flight.crossing.target_y - config.row_shift_right_m, 1e-8);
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
  EXPECT_EQ(flight.mission.state(), MissionState::GateSearchHold);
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
  flight.follow_setpoint();
  const double recoverable_lag =
    (flight.config.gate_cross_tolerance_m + flight.config.row_max_tracking_error_m) / 2.0;
  flight.telemetry.x -= recoverable_lag;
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
  EXPECT_EQ(flight.mission.state(), MissionState::RowShift);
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
  flight.telemetry.gate_forward_distance_m =
    config.gate_cross_clearance_m + config.row_gate_extra_clearance_m;
  flight.telemetry.gate_horizontal_error_m = -config.row_shift_right_m;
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

TEST(SixGateMission, EveryTransferPhaseRejectsInvalidOrExcessiveRawVioPositionVariance)
{
  for (const auto phase : {
      MissionState::RowBrake, MissionState::RowShift, MissionState::RowTurn})
  {
    for (const double variance_limit : {0.02, 0.04}) {
      for (const double invalid_variance : {
          0.0, -0.01, std::numeric_limits<double>::quiet_NaN(),
          std::numeric_limits<double>::infinity(),
          -std::numeric_limits<double>::infinity(), variance_limit + 0.001})
      {
        SCOPED_TRACE(MissionController::state_name(phase));
        SCOPED_TRACE(variance_limit);
        SCOPED_TRACE(invalid_variance);
        auto config = six_gate_config();
        config.row_max_position_variance_m2 = variance_limit;
        Flight flight{config};
        flight.first_row();
        ASSERT_FALSE(::testing::Test::HasFatalFailure());
        flight.reach_transfer_state(phase);
        ASSERT_FALSE(::testing::Test::HasFatalFailure());
        flight.follow_setpoint();
        flight.telemetry.vio_position_variance_m2 = invalid_variance;
        // The bridge's boolean health can remain true above the row limit.
        ASSERT_TRUE(flight.telemetry.vio_sanity_ok);
        flight.tick();
        expect_row_safety_abort(flight);
      }
    }
  }
}

TEST(SixGateMission, EveryTransferPhaseRejectsInvalidOrStaleRawVioCovarianceAge)
{
  for (const auto phase : {
      MissionState::RowBrake, MissionState::RowShift, MissionState::RowTurn})
  {
    for (const double timeout_s : {0.2, 0.5}) {
      for (const double invalid_age_s : {
          -0.01, std::numeric_limits<double>::quiet_NaN(),
          std::numeric_limits<double>::infinity(),
          -std::numeric_limits<double>::infinity(), timeout_s + 0.001})
      {
        SCOPED_TRACE(MissionController::state_name(phase));
        SCOPED_TRACE(timeout_s);
        SCOPED_TRACE(invalid_age_s);
        auto config = six_gate_config();
        config.vio_prediction_error_timeout_s = timeout_s;
        Flight flight{config};
        flight.first_row();
        ASSERT_FALSE(::testing::Test::HasFatalFailure());
        flight.reach_transfer_state(phase);
        ASSERT_FALSE(::testing::Test::HasFatalFailure());
        flight.follow_setpoint();
        flight.telemetry.vio_position_covariance_age_s = invalid_age_s;
        flight.tick();
        expect_row_safety_abort(flight);
      }
    }
  }
}

TEST(SixGateMission, EveryTransferPhaseRejectsExcessiveThreeDimensionalTrackingError)
{
  const std::array<std::array<double, 3>, 4> error_directions{{
    {{1.01, 0.0, 0.0}}, {{0.0, 1.01, 0.0}}, {{0.0, 0.0, 1.01}},
    // No single axis exceeds the limit; their 3D norm does.
    {{0.60, 0.60, 0.60}}
  }};
  for (const auto phase : {
      MissionState::RowBrake, MissionState::RowShift, MissionState::RowTurn})
  {
    for (const double tracking_limit : {0.20, 0.35}) {
      for (const auto & direction : error_directions) {
        SCOPED_TRACE(MissionController::state_name(phase));
        SCOPED_TRACE(tracking_limit);
        SCOPED_TRACE(::testing::PrintToString(direction));
        auto config = six_gate_config();
        config.row_max_tracking_error_m = tracking_limit;
        Flight flight{config};
        flight.first_row();
        ASSERT_FALSE(::testing::Test::HasFatalFailure());
        flight.reach_transfer_state(phase);
        ASSERT_FALSE(::testing::Test::HasFatalFailure());
        flight.follow_setpoint();
        flight.telemetry.x += direction[0] * tracking_limit;
        flight.telemetry.y += direction[1] * tracking_limit;
        flight.telemetry.z += direction[2] * tracking_limit;
        ASSERT_TRUE(flight.mission.within_flight_boundary(flight.telemetry));
        flight.tick();
        expect_row_safety_abort(flight, true);
        // Loss of tracking must not keep commanding the frozen old target.
        flight.tick();
        EXPECT_TRUE(flight.output.request_land);
        EXPECT_FALSE(flight.output.publish_setpoint);
      }
    }
  }
}

TEST(SixGateMission, EveryTransferPhaseAcceptsTheConfiguredSafetyLimits)
{
  for (const auto phase : {
      MissionState::RowBrake, MissionState::RowShift, MissionState::RowTurn})
  {
    SCOPED_TRACE(MissionController::state_name(phase));
    auto config = six_gate_config();
    config.row_max_position_variance_m2 = 0.02;
    config.row_max_tracking_error_m = 0.25;
    Flight flight{config};
    flight.first_row();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    flight.reach_transfer_state(phase);
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    flight.follow_setpoint();
    flight.telemetry.vio_position_variance_m2 = config.row_max_position_variance_m2;
    flight.telemetry.vio_position_covariance_age_s = config.vio_prediction_error_timeout_s;
    // This binary-exact offset is outside the settle tolerance, but not unsafe.
    flight.telemetry.x += config.row_max_tracking_error_m;
    flight.tick();
    EXPECT_EQ(flight.mission.state(), phase);
    EXPECT_FALSE(flight.output.request_land);
    EXPECT_TRUE(flight.output.publish_setpoint);
  }
}

TEST(SixGateMission, ThirdCrossingChecksRowSafetyBeforePublishingItsFirstBrakeTarget)
{
  const char * faults[] = {"missing variance", "excessive variance", "stale covariance", "overshoot"};
  for (int fault = 0; fault < 4; ++fault) {
    SCOPED_TRACE(faults[fault]);
    Flight flight{six_gate_config()};
    flight.start();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    for (int gate = 0; gate < 2; ++gate) {
      flight.cross_gate();
      ASSERT_FALSE(::testing::Test::HasFatalFailure());
    }
    flight.begin_crossing();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    ASSERT_EQ(flight.mission.target_epoch(), 2U);
    const double distance =
      flight.telemetry.gate_forward_distance_m + flight.config.gate_cross_clearance_m +
      flight.config.row_gate_extra_clearance_m;
    const double endpoint_x = flight.telemetry.x + distance * std::cos(flight.telemetry.heading);
    const double endpoint_y = flight.telemetry.y + distance * std::sin(flight.telemetry.heading);
    const double endpoint_z = flight.telemetry.z;
    for (int step = 0; step < 200 &&
      std::hypot(flight.output.target_x - endpoint_x, flight.output.target_y - endpoint_y,
        flight.output.target_z - endpoint_z) > 1e-9; ++step)
    {
      flight.follow_setpoint();
      flight.telemetry.gate_guidance_valid = false;
      flight.telemetry.gate_guidance_age_s = flight.config.gate_guidance_timeout_s + 1.0;
      flight.tick();
      ASSERT_EQ(flight.mission.state(), MissionState::GateCross);
      ASSERT_EQ(flight.mission.target_epoch(), 2U);
    }
    ASSERT_NEAR(flight.output.target_x, endpoint_x, 1e-9);
    ASSERT_NEAR(flight.output.target_y, endpoint_y, 1e-9);
    ASSERT_NEAR(flight.output.target_z, endpoint_z, 1e-9);
    // The profile has just emitted its endpoint, but the next update has not
    // counted the crossing or emitted its first RowBrake reference yet.
    flight.follow_setpoint();
    flight.telemetry.gate_guidance_valid = false;
    flight.telemetry.gate_guidance_age_s = flight.config.gate_guidance_timeout_s + 1.0;
    switch (fault) {
      case 0:
        flight.telemetry.vio_position_variance_m2 = Telemetry{}.vio_position_variance_m2;
        break;
      case 1:
        flight.telemetry.vio_position_variance_m2 =
          flight.config.row_max_position_variance_m2 + 0.001;
        break;
      case 2:
        flight.telemetry.vio_position_covariance_age_s =
          flight.config.vio_prediction_error_timeout_s + 0.001;
        break;
      case 3:
        // Crossing accepts forward overshoot, but braking at the old endpoint
        // must not pull the aircraft back across an excessive tracking error.
        flight.telemetry.x += flight.config.row_max_tracking_error_m + 0.01;
        break;
    }
    flight.tick();
    expect_row_safety_abort(flight, fault == 3);
  }
}

TEST(SixGateMission, MissingDefaultCovarianceDoesNotAuthorizeTheRowTransfer)
{
  const Telemetry missing{};
  EXPECT_TRUE(std::isnan(missing.vio_position_variance_m2));
  EXPECT_TRUE(std::isinf(missing.vio_position_covariance_age_s));
  Flight flight{six_gate_config()};
  flight.telemetry.vio_position_variance_m2 = missing.vio_position_variance_m2;
  flight.telemetry.vio_position_covariance_age_s = missing.vio_position_covariance_age_s;
  flight.start();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  for (int gate = 0; gate < 2; ++gate) {
    flight.cross_gate();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
  }
  ASSERT_EQ(flight.mission.target_epoch(), 2U);
  for (int step = 0; step < 40 && flight.mission.state() != MissionState::AbortLanding; ++step) {
    flight.follow_setpoint();
    flight.fresh_gate();
  }
  // Missing raw covariance now fails closed at the third GateCross entry,
  // before the reference can advance or the third gate can be counted.
  expect_row_safety_abort(flight, false, 2U);
}

TEST(SixGateMission, HealthyThreeGateMissionDoesNotRequireRawVioCovariance)
{
  auto config = six_gate_config();
  config.enable_three_plus_three = false;
  config.gate_count = 3;
  Flight flight{config};
  flight.telemetry.vio_position_variance_m2 = Telemetry{}.vio_position_variance_m2;
  flight.telemetry.vio_position_covariance_age_s = Telemetry{}.vio_position_covariance_age_s;
  flight.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  EXPECT_EQ(flight.mission.state(), MissionState::SoftDescent);
  EXPECT_EQ(flight.mission.target_epoch(), 3U);
  EXPECT_FALSE(flight.output.request_land);
  EXPECT_TRUE(flight.output.publish_setpoint);
}

TEST(SixGateMission, Recorded20260903VarianceRiseAbortsBeforeContinuingTheRowTransfer)
{
  // gate_alignment_20260903_123643_754181: raw maximum position variance
  // at row + 0.0, + 0.5, + 1.0 and + 1.25 s, while vio_sanity_ok stayed true.
  struct Sample {double row_elapsed_s; double variance_m2;};
  const std::array<Sample, 4> samples{{
    {0.0, 0.01708}, {0.5, 0.02162}, {1.0, 0.03175}, {1.25, 0.04312}
  }};
  Flight flight{six_gate_config()};
  flight.telemetry.vio_position_variance_m2 = samples.front().variance_m2;
  flight.first_row();
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  ASSERT_EQ(flight.mission.state(), MissionState::RowBrake);
  ASSERT_TRUE(flight.output.publish_setpoint);
  for (std::size_t sample = 1; sample < samples.size(); ++sample) {
    SCOPED_TRACE(samples[sample].row_elapsed_s);
    // Normalize the recorded episode to the fixture frame and isolate the
    // covariance fault from tracking: the aircraft follows each public target.
    flight.follow_setpoint();
    ASSERT_LE(
      std::hypot(flight.telemetry.x - flight.output.target_x,
        flight.telemetry.y - flight.output.target_y, flight.telemetry.z - flight.output.target_z),
      flight.config.row_max_tracking_error_m);
    flight.telemetry.vio_position_variance_m2 = samples[sample].variance_m2;
    flight.telemetry.vio_position_covariance_age_s = 0.0;
    ASSERT_TRUE(flight.telemetry.vio_sanity_ok);
    flight.tick(samples[sample].row_elapsed_s - samples[sample - 1].row_elapsed_s);
    if (sample + 1 < samples.size()) {
      EXPECT_NE(flight.mission.state(), MissionState::AbortLanding);
      EXPECT_TRUE(flight.output.publish_setpoint);
      EXPECT_FALSE(flight.output.request_land);
    } else {
      expect_row_safety_abort(flight);
    }
  }
}

TEST(SixGateMission, OperatorLandingDoesNotPublishPositionAfterAirborneStatusClears)
{
  for (const auto phase : {MissionState::GateCross, MissionState::RowBrake,
      MissionState::RowShift, MissionState::RowTurn})
  {
    for (const bool reported_landed : {false, true}) {
      SCOPED_TRACE(MissionController::state_name(phase));
      SCOPED_TRACE(reported_landed);
      Flight flight{six_gate_config()};
      if (phase == MissionState::GateCross) {
        flight.start();
        ASSERT_FALSE(::testing::Test::HasFatalFailure());
        for (int gate = 0; gate < 2; ++gate) {
          flight.cross_gate();
          ASSERT_FALSE(::testing::Test::HasFatalFailure());
        }
        flight.begin_crossing();
        ASSERT_FALSE(::testing::Test::HasFatalFailure());
        for (int step = 0; step < 20; ++step) {
          flight.follow_setpoint();
          flight.tick();
          ASSERT_EQ(flight.mission.state(), MissionState::GateCross);
        }
      } else {
        flight.first_row();
        ASSERT_FALSE(::testing::Test::HasFatalFailure());
        flight.reach_transfer_state(phase);
        ASSERT_FALSE(::testing::Test::HasFatalFailure());
      }
      flight.telemetry.armed = reported_landed;
      flight.telemetry.landed = reported_landed;
      // RC landing and status callbacks may arrive in either order. Neither
      // landed + armed nor disarmed + airborne may emit a stale row target.
      flight.output = flight.mission.request_operator_land(flight.now_s, flight.telemetry);
      EXPECT_FALSE(flight.output.publish_setpoint);
      EXPECT_FALSE(flight.output.publish_kinematic_feedforward);
    }
  }
}

TEST(SixGateMission, OperatorLandingCannotBypassTransferCovarianceOrTrackingSafety)
{
  const char * faults[] = {"excessive variance", "stale covariance", "excessive tracking error"};
  for (const auto phase : {
      MissionState::RowBrake, MissionState::RowShift, MissionState::RowTurn})
  {
    for (int fault = 0; fault < 3; ++fault) {
      SCOPED_TRACE(MissionController::state_name(phase));
      SCOPED_TRACE(faults[fault]);
      Flight flight{six_gate_config()};
      flight.first_row();
      ASSERT_FALSE(::testing::Test::HasFatalFailure());
      flight.reach_transfer_state(phase);
      ASSERT_FALSE(::testing::Test::HasFatalFailure());
      flight.follow_setpoint();
      switch (fault) {
        case 0:
          flight.telemetry.vio_position_variance_m2 =
            flight.config.row_max_position_variance_m2 + 0.001;
          break;
        case 1:
          flight.telemetry.vio_position_covariance_age_s =
            flight.config.vio_prediction_error_timeout_s + 0.001;
          break;
        case 2:
          flight.telemetry.x += flight.config.row_max_tracking_error_m + 0.01;
          break;
      }
      // The operator entry point is called directly, without an update tick
      // giving the normal transition guard a chance to catch the fault first.
      flight.output = flight.mission.request_operator_land(flight.now_s, flight.telemetry);
      expect_row_safety_abort(flight, fault == 2);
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
      // Both endpoints (3.3,0) and (3.3,-2.1) are inside, but the new-heading
      // right segment crosses the notch at forward > 2 and right in (-1.5,-0.5).
      config.arena_polygon = {
        ArenaVertex{-1.0, 1.0}, ArenaVertex{4.0, 1.0}, ArenaVertex{4.0, -0.5},
        ArenaVertex{2.0, -0.5}, ArenaVertex{2.0, -1.5}, ArenaVertex{4.0, -1.5},
        ArenaVertex{4.0, -3.0}, ArenaVertex{-1.0, -3.0}};
    } else {
      config.max_horizontal_distance_m = 3.6;
    }
    Flight flight{config};
    flight.first_row();
    ASSERT_FALSE(::testing::Test::HasFatalFailure());
    if (concave_polygon) {
      auto endpoint = flight.telemetry;
      endpoint.y -= config.row_shift_right_m;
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

TEST(SixGateMission, ThirdGateExtraClearanceRejectsInvalidValuesAndAcceptsZero)
{
  auto config = six_gate_config();
  config.row_gate_extra_clearance_m = 0.0;
  EXPECT_NO_THROW(MissionController{config});
  for (const double value : {-0.01, std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::quiet_NaN()})
  {
    config.row_gate_extra_clearance_m = value;
    EXPECT_THROW(MissionController{config}, std::invalid_argument);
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
    &MissionConfig::row_max_position_variance_m2, &MissionConfig::row_max_tracking_error_m,
    &MissionConfig::row_cross_max_speed_m_s, &MissionConfig::row_cross_max_acceleration_m_s2,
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
