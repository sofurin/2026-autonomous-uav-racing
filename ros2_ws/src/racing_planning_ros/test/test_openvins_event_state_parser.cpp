#include "racing_planning_ros/openvins_event_state_parser.hpp"

#include "racing_planning_ros/ros_event_time_token.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <type_traits>
#include <utility>

namespace
{

using racing_planning_ros::OpenVinsEventStateParser;
using racing_planning_ros::OpenVinsEventStateParserConfig;
using racing_planning_ros::OpenVinsEventStateRejectionReason;
using racing_planning_ros::OpenVinsOdometryIngestStatus;
using racing_planning_ros::SealedOpenVinsEventState;

constexpr double kPi = 3.141592653589793238462643383279502884;

static_assert(!std::is_default_constructible_v<SealedOpenVinsEventState>);
static_assert(!std::is_copy_constructible_v<SealedOpenVinsEventState>);
static_assert(!std::is_copy_assignable_v<SealedOpenVinsEventState>);
static_assert(std::is_nothrow_move_constructible_v<SealedOpenVinsEventState>);
static_assert(!std::is_move_assignable_v<SealedOpenVinsEventState>);
static_assert(!std::is_copy_constructible_v<OpenVinsEventStateParser>);
static_assert(!std::is_move_constructible_v<OpenVinsEventStateParser>);

builtin_interfaces::msg::Time stamp(
  const std::int32_t sec, const std::uint32_t nanosec = 0U)
{
  builtin_interfaces::msg::Time value;
  value.sec = sec;
  value.nanosec = nanosec;
  return value;
}

geometry_msgs::msg::Quaternion yaw_quaternion(const double yaw_rad)
{
  geometry_msgs::msg::Quaternion value;
  value.z = std::sin(0.5 * yaw_rad);
  value.w = std::cos(0.5 * yaw_rad);
  return value;
}

geometry_msgs::msg::Quaternion x_quaternion(const double angle_rad)
{
  geometry_msgs::msg::Quaternion value;
  value.x = std::sin(0.5 * angle_rad);
  value.w = std::cos(0.5 * angle_rad);
  return value;
}

nav_msgs::msg::Odometry odometry(
  const builtin_interfaces::msg::Time & sample_stamp,
  const std::array<double, 3> & position,
  const std::array<double, 3> & velocity_imu,
  const geometry_msgs::msg::Quaternion & global_from_imu)
{
  nav_msgs::msg::Odometry value;
  value.header.stamp = sample_stamp;
  value.header.frame_id = "global";
  value.child_frame_id = "imu";
  value.pose.pose.position.x = position[0];
  value.pose.pose.position.y = position[1];
  value.pose.pose.position.z = position[2];
  value.pose.pose.orientation = global_from_imu;
  value.twist.twist.linear.x = velocity_imu[0];
  value.twist.twist.linear.y = velocity_imu[1];
  value.twist.twist.linear.z = velocity_imu[2];
  return value;
}

std_msgs::msg::Header detection_header(
  const builtin_interfaces::msg::Time & event_stamp)
{
  std_msgs::msg::Header value;
  value.stamp = event_stamp;
  value.frame_id = "camera_depth_optical_frame";
  return value;
}

OpenVinsEventStateParserConfig valid_config()
{
  OpenVinsEventStateParserConfig config;
  config.imu_from_camera_depth_optical.rotation.w = 1.0;
  config.calibration_id = "sha256:openvins-depth-optical-calibration-v1";
  config.camera_to_imu_offset_s = 0.0;
  config.maximum_bracket_gap_s = 2.5;
  config.transform_translation_uncertainty_m = 0.03;
  config.transform_rotation_uncertainty_rad = 0.02;
  config.maximum_buffered_odometry_samples = 8U;
  return config;
}

void expect_array_near(
  const std::array<double, 3> & actual,
  const std::array<double, 3> & expected, const double tolerance = 1.0e-12)
{
  for (std::size_t index = 0U; index < actual.size(); ++index) {
    EXPECT_NEAR(actual[index], expected[index], tolerance);
  }
}

TEST(OpenVinsEventStateParserTest, ExactSampleBindsCameraEventAndShadowHead)
{
  OpenVinsEventStateParser parser{valid_config()};
  const auto sample = odometry(
    stamp(10), {1.0, 2.0, 3.0}, {1.0, 0.0, 0.0},
    yaw_quaternion(0.5 * kPi));
  ASSERT_EQ(
    parser.ingest_openvins_odometry(sample),
    OpenVinsOdometryIngestStatus::Accepted);

  auto result = parser.try_make_event_state(detection_header(stamp(10)), 42U);
  ASSERT_TRUE(result.accepted());
  ASSERT_TRUE(result.event_state.has_value());
  const auto & state = *result.event_state;
  EXPECT_TRUE(state.valid());
  EXPECT_EQ(state.world_header().frame_id, "global");
  EXPECT_EQ(state.world_header().stamp, stamp(10));
  EXPECT_EQ(
    state.exact_camera_event_time_token(),
    racing_planning_ros::ros_event_time_token(stamp(10)));
  EXPECT_EQ(state.source_frame_index(), 42U);
  EXPECT_EQ(
    state.calibration_id(),
    "sha256:openvins-depth-optical-calibration-v1");

  const auto & transform = state.global_from_camera();
  EXPECT_EQ(transform.source_frame_index, 42U);
  EXPECT_EQ(transform.target_from_source.header.frame_id, "global");
  EXPECT_EQ(
    transform.target_from_source.child_frame_id,
    "camera_depth_optical_frame");
  EXPECT_EQ(transform.target_from_source.header.stamp, stamp(10));
  EXPECT_DOUBLE_EQ(transform.translation_uncertainty_m, 0.03);
  EXPECT_DOUBLE_EQ(transform.rotation_uncertainty_rad, 0.02);

  const auto & head = state.shadow_head();
  expect_array_near(head.translation.position, {1.0, 2.0, 3.0});
  expect_array_near(state.openvins_linear_velocity_global_m_s(), {0.0, 1.0, 0.0});
  expect_array_near(head.translation.velocity, {0.0, 1.0, 0.0});
  expect_array_near(head.translation.acceleration, {0.0, 0.0, 0.0});
  EXPECT_NEAR(head.yaw.unwrapped_yaw_rad, 0.5 * kPi, 1.0e-12);
  EXPECT_DOUBLE_EQ(head.yaw.yaw_rate_rad_s, 0.0);
  EXPECT_DOUBLE_EQ(head.yaw.yaw_acceleration_rad_s2, 0.0);

  const auto & bracket = state.interpolation_bracket();
  EXPECT_TRUE(bracket.exact_sample);
  EXPECT_EQ(bracket.lower_odom_stamp, stamp(10));
  EXPECT_EQ(bracket.upper_odom_stamp, stamp(10));
  EXPECT_DOUBLE_EQ(bracket.interpolation_fraction, 0.0);
  EXPECT_DOUBLE_EQ(bracket.bracket_gap_s, 0.0);
  EXPECT_DOUBLE_EQ(bracket.camera_to_imu_offset_s, 0.0);
}

TEST(OpenVinsEventStateParserTest, CameraToImuOffsetSelectsAndInterpolatesBracket)
{
  auto config = valid_config();
  config.camera_to_imu_offset_s = 1.0;
  OpenVinsEventStateParser parser{config};
  ASSERT_EQ(
    parser.ingest_openvins_odometry(
      odometry(stamp(10), {0.0, 0.0, 0.0}, {0.0, 2.0, 0.0},
        yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);
  ASSERT_EQ(
    parser.ingest_openvins_odometry(
      odometry(stamp(12), {2.0, 4.0, 6.0}, {2.0, 4.0, 0.0},
        yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);

  auto result = parser.try_make_event_state(detection_header(stamp(10)), 7U);
  ASSERT_TRUE(result.accepted());
  const auto & state = *result.event_state;
  expect_array_near(state.shadow_head().translation.position, {1.0, 2.0, 3.0});
  expect_array_near(state.openvins_linear_velocity_global_m_s(), {1.0, 3.0, 0.0});
  expect_array_near(state.shadow_head().translation.velocity, {1.0, 3.0, 0.0});
  EXPECT_EQ(state.world_header().stamp, stamp(10));
  EXPECT_EQ(state.global_from_camera().target_from_source.header.stamp, stamp(10));
  EXPECT_FALSE(state.interpolation_bracket().exact_sample);
  EXPECT_EQ(state.interpolation_bracket().lower_odom_stamp, stamp(10));
  EXPECT_EQ(state.interpolation_bracket().upper_odom_stamp, stamp(12));
  EXPECT_DOUBLE_EQ(state.interpolation_bracket().interpolation_fraction, 0.5);
  EXPECT_DOUBLE_EQ(state.interpolation_bracket().bracket_gap_s, 2.0);
  EXPECT_DOUBLE_EQ(state.interpolation_bracket().camera_to_imu_offset_s, 1.0);
}

TEST(OpenVinsEventStateParserTest, EpochScaleOneNanosecondBracketRemainsDistinct)
{
  constexpr std::int32_t epoch_second = 1700000000;
  auto config = valid_config();
  config.camera_to_imu_offset_s = 0.5e-9;
  config.maximum_bracket_gap_s = 2.0e-9;
  OpenVinsEventStateParser parser{config};
  ASSERT_EQ(
    parser.ingest_openvins_odometry(
      odometry(stamp(epoch_second, 100U), {0.0, 0.0, 0.0}, {},
        yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);
  ASSERT_EQ(
    parser.ingest_openvins_odometry(
      odometry(stamp(epoch_second, 101U), {1.0, 0.0, 0.0}, {},
        yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);

  auto midpoint = parser.try_make_event_state(
    detection_header(stamp(epoch_second, 100U)), 0U);
  ASSERT_TRUE(midpoint.accepted());
  EXPECT_EQ(midpoint.event_state->source_frame_index(), 0U);
  EXPECT_NEAR(
    midpoint.event_state->shadow_head().translation.position[0], 0.5,
    1.0e-12);
  EXPECT_NEAR(
    midpoint.event_state->interpolation_bracket().interpolation_fraction,
    0.5, 1.0e-12);
  EXPECT_NEAR(
    midpoint.event_state->interpolation_bracket().bracket_gap_s,
    1.0e-9, 1.0e-21);
  EXPECT_EQ(
    midpoint.event_state->exact_camera_event_time_token(),
    racing_planning_ros::ros_event_time_token(stamp(epoch_second, 100U)));

  auto exact_config = valid_config();
  exact_config.maximum_bracket_gap_s = 2.0e-9;
  OpenVinsEventStateParser exact_parser{exact_config};
  ASSERT_EQ(
    exact_parser.ingest_openvins_odometry(
      odometry(stamp(epoch_second, 100U), {}, {}, yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);
  ASSERT_EQ(
    exact_parser.ingest_openvins_odometry(
      odometry(stamp(epoch_second, 101U), {1.0, 0.0, 0.0}, {},
        yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);
  auto exact = exact_parser.try_make_event_state(
    detection_header(stamp(epoch_second, 101U)), 0U);
  ASSERT_TRUE(exact.accepted());
  EXPECT_TRUE(exact.event_state->interpolation_bracket().exact_sample);
  EXPECT_DOUBLE_EQ(
    exact.event_state->shadow_head().translation.position[0], 1.0);
}

TEST(OpenVinsEventStateParserTest, SlerpUsesShortestArcAcrossQuaternionSign)
{
  OpenVinsEventStateParser parser{valid_config()};
  auto negative_ninety = yaw_quaternion(0.5 * kPi);
  negative_ninety.x = -negative_ninety.x;
  negative_ninety.y = -negative_ninety.y;
  negative_ninety.z = -negative_ninety.z;
  negative_ninety.w = -negative_ninety.w;
  ASSERT_EQ(
    parser.ingest_openvins_odometry(
      odometry(stamp(20), {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0},
        yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);
  ASSERT_EQ(
    parser.ingest_openvins_odometry(
      odometry(stamp(22), {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0},
        negative_ninety)),
    OpenVinsOdometryIngestStatus::Accepted);

  auto result = parser.try_make_event_state(detection_header(stamp(21)), 8U);
  ASSERT_TRUE(result.accepted());
  const auto & state = *result.event_state;
  EXPECT_NEAR(state.shadow_head().yaw.unwrapped_yaw_rad, 0.25 * kPi, 1.0e-12);
  expect_array_near(
    state.openvins_linear_velocity_global_m_s(),
    {0.5, 0.5, 0.0}, 1.0e-12);
  const auto & rotation =
    state.global_from_camera().target_from_source.transform.rotation;
  EXPECT_NEAR(rotation.x, 0.0, 1.0e-12);
  EXPECT_NEAR(rotation.y, 0.0, 1.0e-12);
  EXPECT_NEAR(rotation.z, std::sin(0.125 * kPi), 1.0e-12);
  EXPECT_NEAR(rotation.w, std::cos(0.125 * kPi), 1.0e-12);
}

TEST(OpenVinsEventStateParserTest, ComposesFullGlobalImuAndImuCameraSe3)
{
  auto config = valid_config();
  config.imu_from_camera_depth_optical.translation.x = 1.0;
  config.imu_from_camera_depth_optical.rotation = x_quaternion(0.5 * kPi);
  OpenVinsEventStateParser parser{config};
  ASSERT_EQ(
    parser.ingest_openvins_odometry(
      odometry(stamp(30), {1.0, 2.0, 3.0}, {1.0, 0.0, 0.0},
        yaw_quaternion(0.5 * kPi))),
    OpenVinsOdometryIngestStatus::Accepted);

  auto result = parser.try_make_event_state(detection_header(stamp(30)), 9U);
  ASSERT_TRUE(result.accepted());
  const auto & transform =
    result.event_state->global_from_camera().target_from_source.transform;
  EXPECT_NEAR(transform.translation.x, 1.0, 1.0e-12);
  EXPECT_NEAR(transform.translation.y, 3.0, 1.0e-12);
  EXPECT_NEAR(transform.translation.z, 3.0, 1.0e-12);
  EXPECT_NEAR(transform.rotation.x, 0.5, 1.0e-12);
  EXPECT_NEAR(transform.rotation.y, 0.5, 1.0e-12);
  EXPECT_NEAR(transform.rotation.z, 0.5, 1.0e-12);
  EXPECT_NEAR(transform.rotation.w, 0.5, 1.0e-12);
  expect_array_near(
    result.event_state->shadow_head().translation.position,
    {1.0, 2.0, 3.0});
}

TEST(OpenVinsEventStateParserTest, RejectsGapAndEveryFormOfExtrapolation)
{
  auto gap_config = valid_config();
  gap_config.maximum_bracket_gap_s = 0.25;
  OpenVinsEventStateParser gap_parser{gap_config};
  ASSERT_EQ(
    gap_parser.ingest_openvins_odometry(
      odometry(stamp(40), {}, {}, yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);
  ASSERT_EQ(
    gap_parser.ingest_openvins_odometry(
      odometry(stamp(41), {}, {}, yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);
  auto gap = gap_parser.try_make_event_state(
    detection_header(stamp(40, 500000000U)), 1U);
  EXPECT_EQ(
    gap.rejection_reason,
    OpenVinsEventStateRejectionReason::BracketGapExceeded);
  EXPECT_FALSE(gap.event_state.has_value());

  OpenVinsEventStateParser before_parser{valid_config()};
  ASSERT_EQ(
    before_parser.ingest_openvins_odometry(
      odometry(stamp(40), {}, {}, yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);
  auto before = before_parser.try_make_event_state(
    detection_header(stamp(39, 999999999U)), 2U);
  EXPECT_EQ(
    before.rejection_reason,
    OpenVinsEventStateRejectionReason::ExtrapolationForbidden);
  EXPECT_FALSE(before.event_state.has_value());

  OpenVinsEventStateParser after_parser{valid_config()};
  ASSERT_EQ(
    after_parser.ingest_openvins_odometry(
      odometry(stamp(40), {}, {}, yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);
  auto after = after_parser.try_make_event_state(
    detection_header(stamp(40, 1U)), 3U);
  EXPECT_EQ(
    after.rejection_reason,
    OpenVinsEventStateRejectionReason::ExtrapolationForbidden);
  EXPECT_FALSE(after.event_state.has_value());
}

TEST(OpenVinsEventStateParserTest, OdomFramesQuaternionRollbackAndConflictFailClosed)
{
  OpenVinsEventStateParser parser{valid_config()};
  auto wrong_global = odometry(stamp(50), {}, {}, yaw_quaternion(0.0));
  wrong_global.header.frame_id = "map";
  EXPECT_EQ(
    parser.ingest_openvins_odometry(wrong_global),
    OpenVinsOdometryIngestStatus::FrameMismatch);
  auto wrong_imu = odometry(stamp(50), {}, {}, yaw_quaternion(0.0));
  wrong_imu.child_frame_id = "base_link";
  EXPECT_EQ(
    parser.ingest_openvins_odometry(wrong_imu),
    OpenVinsOdometryIngestStatus::FrameMismatch);
  auto zero_stamp = odometry(stamp(0), {}, {}, yaw_quaternion(0.0));
  EXPECT_EQ(
    parser.ingest_openvins_odometry(zero_stamp),
    OpenVinsOdometryIngestStatus::InvalidTimestamp);
  auto zero_quaternion = yaw_quaternion(0.0);
  zero_quaternion.w = 0.0;
  auto invalid_quaternion = odometry(stamp(50), {}, {}, zero_quaternion);
  EXPECT_EQ(
    parser.ingest_openvins_odometry(invalid_quaternion),
    OpenVinsOdometryIngestStatus::InvalidQuaternion);
  EXPECT_EQ(parser.buffered_odometry_count(), 0U);

  const auto first = odometry(stamp(50), {1.0, 0.0, 0.0}, {},
      yaw_quaternion(0.0));
  EXPECT_EQ(
    parser.ingest_openvins_odometry(first),
    OpenVinsOdometryIngestStatus::Accepted);
  EXPECT_EQ(
    parser.ingest_openvins_odometry(first),
    OpenVinsOdometryIngestStatus::TimestampReplay);
  auto conflicting = first;
  conflicting.pose.pose.position.x = 2.0;
  EXPECT_EQ(
    parser.ingest_openvins_odometry(conflicting),
    OpenVinsOdometryIngestStatus::TimestampConflict);
  EXPECT_TRUE(parser.compromised());
  EXPECT_EQ(
    parser.ingest_openvins_odometry(
      odometry(stamp(51), {}, {}, yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::ParserCompromised);

  OpenVinsEventStateParser rollback_parser{valid_config()};
  EXPECT_EQ(
    rollback_parser.ingest_openvins_odometry(
      odometry(stamp(60), {}, {}, yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);
  EXPECT_EQ(
    rollback_parser.ingest_openvins_odometry(
      odometry(stamp(59), {}, {}, yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::TimestampRollback);
  EXPECT_TRUE(rollback_parser.compromised());

  OpenVinsEventStateParser frame_conflict_parser{valid_config()};
  ASSERT_EQ(
    frame_conflict_parser.ingest_openvins_odometry(
      odometry(stamp(60), {}, {}, yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);
  auto same_stamp_other_frame =
    odometry(stamp(60), {}, {}, yaw_quaternion(0.0));
  same_stamp_other_frame.header.frame_id = "map";
  EXPECT_EQ(
    frame_conflict_parser.ingest_openvins_odometry(same_stamp_other_frame),
    OpenVinsOdometryIngestStatus::TimestampConflict);
  EXPECT_TRUE(frame_conflict_parser.compromised());
}

TEST(OpenVinsEventStateParserTest, DetectionIdentityAndFrameConflictsFailClosed)
{
  OpenVinsEventStateParser parser{valid_config()};
  ASSERT_EQ(
    parser.ingest_openvins_odometry(
      odometry(stamp(70), {}, {}, yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);
  ASSERT_EQ(
    parser.ingest_openvins_odometry(
      odometry(stamp(71), {}, {}, yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);
  auto wrong_frame = detection_header(stamp(70));
  wrong_frame.frame_id = "cam0";
  auto rejected = parser.try_make_event_state(wrong_frame, 4U);
  EXPECT_EQ(
    rejected.rejection_reason,
    OpenVinsEventStateRejectionReason::FrameMismatch);

  auto accepted = parser.try_make_event_state(detection_header(stamp(70)), 4U);
  ASSERT_TRUE(accepted.accepted());
  auto replay = parser.try_make_event_state(detection_header(stamp(70)), 4U);
  EXPECT_EQ(
    replay.rejection_reason,
    OpenVinsEventStateRejectionReason::SourceEventReplay);
  auto conflict = parser.try_make_event_state(detection_header(stamp(71)), 4U);
  EXPECT_EQ(
    conflict.rejection_reason,
    OpenVinsEventStateRejectionReason::SourceEventConflict);
  EXPECT_TRUE(parser.compromised());

  OpenVinsEventStateParser frame_conflict_parser{valid_config()};
  ASSERT_EQ(
    frame_conflict_parser.ingest_openvins_odometry(
      odometry(stamp(70), {}, {}, yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);
  ASSERT_TRUE(
    frame_conflict_parser.try_make_event_state(
      detection_header(stamp(70)), 0U).accepted());
  auto conflicting_frame = detection_header(stamp(70));
  conflicting_frame.frame_id = "cam0";
  auto frame_conflict = frame_conflict_parser.try_make_event_state(
    conflicting_frame, 0U);
  EXPECT_EQ(
    frame_conflict.rejection_reason,
    OpenVinsEventStateRejectionReason::SourceEventConflict);
  EXPECT_TRUE(frame_conflict_parser.compromised());

  OpenVinsEventStateParser rollback_parser{valid_config()};
  ASSERT_EQ(
    rollback_parser.ingest_openvins_odometry(
      odometry(stamp(70), {}, {}, yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);
  ASSERT_EQ(
    rollback_parser.ingest_openvins_odometry(
      odometry(stamp(71), {}, {}, yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);
  ASSERT_TRUE(
    rollback_parser.try_make_event_state(detection_header(stamp(71)), 8U)
    .accepted());
  auto rollback = rollback_parser.try_make_event_state(
    detection_header(stamp(70)), 9U);
  EXPECT_EQ(
    rollback.rejection_reason,
    OpenVinsEventStateRejectionReason::SourceEventRollback);
  EXPECT_TRUE(rollback_parser.compromised());
}

TEST(OpenVinsEventStateParserTest, ConfigurationAndFixedBufferCapFailClosed)
{
  auto invalid = valid_config();
  invalid.calibration_id.clear();
  invalid.transform_translation_uncertainty_m = 0.0;
  invalid.maximum_buffered_odometry_samples =
    OpenVinsEventStateParser::kOdometryBufferHardCap + 1U;
  OpenVinsEventStateParser invalid_parser{invalid};
  EXPECT_EQ(
    invalid_parser.ingest_openvins_odometry(
      odometry(stamp(80), {}, {}, yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::InvalidConfiguration);
  auto invalid_query = invalid_parser.try_make_event_state(
    detection_header(stamp(80)), 1U);
  EXPECT_EQ(
    invalid_query.rejection_reason,
    OpenVinsEventStateRejectionReason::InvalidConfiguration);

  auto bounded = valid_config();
  bounded.maximum_buffered_odometry_samples = 2U;
  OpenVinsEventStateParser bounded_parser{bounded};
  for (std::int32_t second = 80; second <= 82; ++second) {
    ASSERT_EQ(
      bounded_parser.ingest_openvins_odometry(
        odometry(stamp(second), {}, {}, yaw_quaternion(0.0))),
      OpenVinsOdometryIngestStatus::Accepted);
  }
  EXPECT_EQ(bounded_parser.buffered_odometry_count(), 2U);
  auto evicted = bounded_parser.try_make_event_state(
    detection_header(stamp(80)), 2U);
  EXPECT_EQ(
    evicted.rejection_reason,
    OpenVinsEventStateRejectionReason::ExtrapolationForbidden);
  EXPECT_FALSE(evicted.event_state.has_value());
  auto newest = bounded_parser.try_make_event_state(
    detection_header(stamp(82)), 2U);
  ASSERT_TRUE(newest.accepted());
  EXPECT_TRUE(newest.event_state->interpolation_bracket().exact_sample);
}

TEST(OpenVinsEventStateParserTest, MovedFromSealedStateIsInvalid)
{
  OpenVinsEventStateParser parser{valid_config()};
  ASSERT_EQ(
    parser.ingest_openvins_odometry(
      odometry(stamp(90), {}, {}, yaw_quaternion(0.0))),
    OpenVinsOdometryIngestStatus::Accepted);
  auto result = parser.try_make_event_state(detection_header(stamp(90)), 11U);
  ASSERT_TRUE(result.accepted());

  SealedOpenVinsEventState moved{std::move(*result.event_state)};
  EXPECT_TRUE(moved.valid());
  EXPECT_FALSE(result.event_state->valid());
  EXPECT_EQ(result.event_state->exact_camera_event_time_token(), 0U);
}

}  // namespace
