#include "racing_planning_ros/partial_passage_continuity.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>
#include <utility>

namespace {
using Assessment = racing_interfaces::msg::PartialPassageAssessment;
using Continuity = racing_planning_ros::PartialPassageContinuity;
using Result = racing_planning_ros::PartialPassageContinuityResult;
using Status = racing_planning_ros::PartialPassageContinuityStatus;
using Config = racing_planning_ros::PartialPassageContinuityConfig;

builtin_interfaces::msg::Time stamp(double seconds)
{
  const auto ns = static_cast<int64_t>(std::llround(seconds * 1e9));
  builtin_interfaces::msg::Time value;
  value.sec = static_cast<int32_t>(ns / 1000000000LL);
  value.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
  return value;
}

geometry_msgs::msg::Point point(const Eigen::Vector3d & v)
{
  geometry_msgs::msg::Point p;
  p.x = v.x(); p.y = v.y(); p.z = v.z();
  return p;
}

geometry_msgs::msg::Quaternion quaternion(const Eigen::Quaterniond & q)
{
  geometry_msgs::msg::Quaternion value;
  value.x = q.x(); value.y = q.y(); value.z = q.z(); value.w = q.w();
  return value;
}

const Eigen::Vector3d kCenter(0.0, 0.0, 3.0);
const Eigen::Vector3d kTarget(0.1, 0.025, 3.0);

// The synthetic opening stays fixed in global coordinates. Camera motion is
// applied inversely to every measured point, just as it is in a depth image.
Assessment assessment(
  double time, uint32_t index, const Eigen::Vector3d & camera = Eigen::Vector3d::Zero(),
  const Eigen::Quaterniond & global_from_camera = Eigen::Quaterniond::Identity(),
  const Eigen::Vector3d & center_shift = Eigen::Vector3d::Zero())
{
  Assessment a;
  a.header.stamp = stamp(time);
  a.header.frame_id = "camera_depth_optical_frame";
  a.source_frame_index = index;
  a.target_epoch = 7;
  a.status = Assessment::STATUS_CONDITIONAL_REGION;
  a.assessment_only = true;
  a.model_profile = "assumed-outer-1.6-three-heights";
  a.assumed_outer_width_m = 1.6;
  a.assumed_outer_heights_m = {0.9, 1.0, 1.1};
  a.assumed_opening_width_m = 1.2;
  a.assumed_opening_height_m = 0.7;
  a.assumed_plane_body_width_m = 0.4;
  a.assumed_plane_body_height_m = 0.4;
  a.assumed_pose_error_m = 0.02;
  a.assumed_tracking_error_m = 0.02;
  a.assumed_safety_margin_m = 0.05;
  a.max_source_age_s = 0.5;
  a.region_candidate_count = 1;
  const auto local = [&](const Eigen::Vector3d & world) {
      return point(global_from_camera.conjugate() * (world + center_shift - camera));
    };
  a.plane_pose.position = local(kCenter);
  a.plane_pose.orientation = quaternion(global_from_camera.conjugate());
  a.target_point = local(kTarget);
  a.preferred_point = local(kCenter);
  for (const auto & offset : {Eigen::Vector3d(-0.25, -0.05, 0.0),
      Eigen::Vector3d(0.25, -0.05, 0.0), Eigen::Vector3d(0.25, 0.05, 0.0),
      Eigen::Vector3d(-0.25, 0.05, 0.0)}) {
    a.feasible_polygon.push_back(local(kCenter + offset));
  }
  return a;
}

// No hand-built sealed state: every call goes through the real parser using
// a same-time OpenVINS odometry sample and the exact source image identity.
racing_planning_ros::SealedOpenVinsEventState state_for(
  const Assessment & a, const Eigen::Vector3d & camera = Eigen::Vector3d::Zero(),
  const Eigen::Quaterniond & rotation = Eigen::Quaterniond::Identity())
{
  racing_planning_ros::OpenVinsEventStateParserConfig config;
  config.imu_from_camera_depth_optical.rotation.w = 1.0;
  config.calibration_id = "test-measured-camera-extrinsics";
  config.camera_to_imu_offset_s = 0.0;
  config.maximum_bracket_gap_s = 0.25;
  config.transform_translation_uncertainty_m = 0.03;
  config.transform_rotation_uncertainty_rad = 0.02;
  config.maximum_buffered_odometry_samples = 8U;
  racing_planning_ros::OpenVinsEventStateParser parser(config);
  nav_msgs::msg::Odometry odom;
  odom.header.stamp = a.header.stamp;
  odom.header.frame_id = "global";
  odom.child_frame_id = "imu";
  odom.pose.pose.position = point(camera);
  odom.pose.pose.orientation = quaternion(rotation);
  if (parser.ingest_openvins_odometry(odom) !=
    racing_planning_ros::OpenVinsOdometryIngestStatus::Accepted) {
    throw std::runtime_error("fixture odometry was rejected");
  }
  auto result = parser.try_make_event_state(a.header, a.source_frame_index);
  if (!result.accepted()) { throw std::runtime_error("fixture event was not sealed"); }
  return std::move(*result.event_state);
}

Result feed(Continuity & continuity, double time, uint32_t index,
  const Eigen::Vector3d & shift = Eigen::Vector3d::Zero())
{
  const auto a = assessment(time, index, Eigen::Vector3d::Zero(),
      Eigen::Quaterniond::Identity(), shift);
  const auto state = state_for(a);
  return continuity.update(a, state, time, time + 100.0);
}

TEST(PartialPassageGeometry, ConvertsOneImageWithoutCreatingASeparateConfirmationHistory)
{
  auto a=assessment(10.,1);const auto state=state_for(a);
  auto geometry=racing_planning_ros::convert_partial_passage_geometry(a,state);
  ASSERT_TRUE(geometry);EXPECT_EQ(geometry->polygon.size(),4U);
  EXPECT_NEAR((geometry->center-kCenter).norm(),0.,1e-12);
  a.source_frame_index=2;
  EXPECT_FALSE(racing_planning_ros::convert_partial_passage_geometry(a,state));
  a.source_frame_index=1;a.feasible_polygon[0].z+=.01;
  EXPECT_FALSE(racing_planning_ros::convert_partial_passage_geometry(a,state));
}

void expect_no_geometry(const Result & result)
{
  EXPECT_FALSE(result.geometry.has_value());
}

TEST(PartialPassageContinuityTest, OneImageWaitsAndThreeMovingCameraImagesAgreeInWorld)
{
  Continuity continuity;
  continuity.set_epoch(7);
  Result result;
  for (unsigned i = 0; i < 3; ++i) {
    const double time = 10.0 + 0.1 * i;
    const Eigen::Vector3d camera(0.25 * i, -0.1 * i, 0.1 * i);
    const Eigen::Quaterniond rotation(
      Eigen::AngleAxisd(0.15 * i, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(-0.1 * i, Eigen::Vector3d::UnitZ()));
    const auto a = assessment(time, i + 1, camera, rotation);
    const auto state = state_for(a, camera, rotation);
    result = continuity.update(a, state, time + 0.01, 20.0 + 0.1 * i);
    EXPECT_EQ(result.consecutive_samples, i + 1);
    EXPECT_EQ(result.status, i == 2 ? Status::Consistent : Status::Waiting);
    if (i < 2) { expect_no_geometry(result); }
  }
  ASSERT_TRUE(result.geometry.has_value());
  EXPECT_EQ(result.geometry->header.frame_id, "global");
  EXPECT_EQ(result.geometry->header.stamp, stamp(10.2));
  EXPECT_LT((result.geometry->center - kCenter).norm(), 1e-10);
  EXPECT_LT((result.geometry->target - kTarget).norm(), 1e-10);
  EXPECT_LT(result.geometry->orientation.angularDistance(Eigen::Quaterniond::Identity()), 1e-10);
  ASSERT_EQ(result.geometry->polygon.size(), 4U);
  EXPECT_LT((result.geometry->polygon[0] - Eigen::Vector3d(-0.25, -0.05, 3.0)).norm(), 1e-10);
}

TEST(PartialPassageContinuityTest, SampleCountCannotReplaceMinimumTimeSpan)
{
  Continuity continuity;
  continuity.set_epoch(7);
  feed(continuity, 10.0, 1);
  feed(continuity, 10.01, 2);
  EXPECT_EQ(feed(continuity, 10.02, 3).status, Status::Waiting);
  EXPECT_EQ(feed(continuity, 10.20, 4).status, Status::Consistent);
}

TEST(PartialPassageContinuityTest, DuplicateOutOfOrderAndMismatchedEventsCannotAccumulate)
{
  Continuity continuity;
  continuity.set_epoch(7);
  EXPECT_EQ(feed(continuity, 10.0, 1).consecutive_samples, 1U);
  auto a = assessment(10.1, 2);
  const auto state = state_for(a);
  EXPECT_EQ(continuity.update(a, state, 10.1, 110.1).consecutive_samples, 2U);
  auto duplicate = continuity.update(a, state, 10.11, 110.11);
  EXPECT_EQ(duplicate.status, Status::Rejected);
  expect_no_geometry(duplicate);
  EXPECT_EQ(feed(continuity, 10.2, 3).status, Status::Waiting);

  auto older = assessment(10.15, 4);
  const auto older_state = state_for(older);
  EXPECT_EQ(continuity.update(older, older_state, 10.2, 110.21).status, Status::Rejected);
  a = assessment(10.3, 5);
  auto other = assessment(10.31, 6);
  const auto other_state = state_for(other);
  EXPECT_EQ(continuity.update(a, other_state, 10.31, 110.31).status, Status::Rejected);
  EXPECT_EQ(feed(continuity, 10.4, 7).status, Status::Waiting);
}

TEST(PartialPassageContinuityTest, OldSourceAndFutureSourceAreRejectedWithoutAccumulating)
{
  for (const double now : {9.99, 10.51}) {
    Continuity continuity;
    continuity.set_epoch(7);
    const auto a = assessment(10.0, 1);
    const auto state = state_for(a);
    const auto result = continuity.update(a, state, now, 110.0);
    EXPECT_NE(result.status, Status::Consistent);
    EXPECT_EQ(result.consecutive_samples, 0U);
    expect_no_geometry(result);
  }
}

TEST(PartialPassageContinuityTest, LongImageGapRestartsEvidence)
{
  Continuity continuity;
  continuity.set_epoch(7);
  feed(continuity, 10.0, 1);
  feed(continuity, 10.1, 2);
  const auto result = feed(continuity, 10.41, 3);
  EXPECT_EQ(result.status, Status::Waiting);
  EXPECT_EQ(result.consecutive_samples, 1U);
  expect_no_geometry(result);
}

TEST(PartialPassageContinuityTest, SteadyExpiryClearsGeometryEvenWhenSourceClockStops)
{
  Continuity continuity;
  continuity.set_epoch(7);
  feed(continuity, 10.0, 1);
  feed(continuity, 10.1, 2);
  ASSERT_EQ(feed(continuity, 10.2, 3).status, Status::Consistent);
  const auto stale = continuity.poll(10.2, 110.71);
  EXPECT_EQ(stale.status, Status::Stale);
  expect_no_geometry(stale);
  EXPECT_EQ(feed(continuity, 10.8, 4).status, Status::Waiting);
}

TEST(PartialPassageContinuityTest, InvalidAndAmbiguousAssessmentsClearCountButKeepOriginalAnchor)
{
  for (const auto status : {Assessment::STATUS_INVALID_INPUT, Assessment::STATUS_AMBIGUOUS}) {
    Continuity continuity;
    continuity.set_epoch(7);
    feed(continuity, 10.0, 1);
    feed(continuity, 10.1, 2);
    auto a = assessment(10.2, 3);
    a.status = status;
    a.feasible_polygon.clear();
    a.region_candidate_count = status == Assessment::STATUS_AMBIGUOUS ? 2 : 0;
    const auto state = state_for(a);
    const auto rejected = continuity.update(a, state, 10.2, 110.2);
    EXPECT_EQ(rejected.consecutive_samples, 0U);
    expect_no_geometry(rejected);
    const auto moved = feed(continuity, 10.3, 4, Eigen::Vector3d(0.4, 0.0, 0.0));
    EXPECT_EQ(moved.status, Status::IdentityChanged);
    expect_no_geometry(moved);
  }
}

TEST(PartialPassageContinuityTest, IncrementalDriftUsesFirstAnchorAndIdentityFailureLatches)
{
  Continuity continuity;
  continuity.set_epoch(7);
  feed(continuity, 10.0, 1);
  feed(continuity, 10.1, 2, Eigen::Vector3d(0.12, 0, 0));
  EXPECT_EQ(feed(continuity, 10.2, 3, Eigen::Vector3d(0.24, 0, 0)).status, Status::Consistent);
  EXPECT_EQ(feed(continuity, 10.3, 4, Eigen::Vector3d(0.36, 0, 0)).status, Status::IdentityChanged);
  continuity.set_epoch(7);  // Duplicate external authority must not erase the latch.
  continuity.invalidate();
  const auto still_latched = feed(continuity, 10.4, 5);
  EXPECT_EQ(still_latched.status, Status::IdentityChanged);
  expect_no_geometry(still_latched);
  continuity.restart();
  EXPECT_EQ(feed(continuity, 10.5, 6).status, Status::Waiting);
}

TEST(PartialPassageContinuityTest, NormalRotationDriftCannotRollItsAnchor)
{
  Continuity continuity;
  continuity.set_epoch(7);
  for (unsigned i = 0; i < 4; ++i) {
    auto a = assessment(10.0 + 0.1 * i, i + 1);
    const Eigen::Quaterniond q(Eigen::AngleAxisd(0.08 * i, Eigen::Vector3d::UnitY()));
    a.plane_pose.orientation = quaternion(q);
    for (auto & p : a.feasible_polygon) {
      p = point(kCenter + q * (Eigen::Vector3d(p.x, p.y, p.z) - kCenter));
    }
    a.target_point = point(kCenter + q * (kTarget - kCenter));
    const auto state = state_for(a);
    const auto result = continuity.update(a, state, 10.0 + 0.1 * i, 110.0 + 0.1 * i);
    if (i == 3) { EXPECT_EQ(result.status, Status::IdentityChanged); }
  }
}

TEST(PartialPassageContinuityTest, EpochAuthorityIsRequiredAndCannotBeInferredFromAssessment)
{
  Continuity continuity;
  EXPECT_EQ(feed(continuity, 10.0, 1).status, Status::Rejected);
  continuity.set_epoch(8);
  EXPECT_EQ(feed(continuity, 10.1, 2).status, Status::Rejected);
  auto a = assessment(10.2, 3);
  a.target_epoch = 8;
  const auto state = state_for(a);
  EXPECT_EQ(continuity.update(a, state, 10.2, 110.2).status, Status::Waiting);
  continuity.set_epoch(9);
  a = assessment(10.3, 4, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity(),
    Eigen::Vector3d(2.0, 0.0, 0.0));
  a.target_epoch = 9;
  const auto new_state = state_for(a);
  EXPECT_EQ(continuity.update(a, new_state, 10.3, 110.3).status, Status::Waiting);
}

TEST(PartialPassageContinuityTest, RestartDoesNotPermitOldSourceReplay)
{
  Continuity continuity;
  continuity.set_epoch(7);
  feed(continuity, 10.0, 1);
  continuity.restart();
  EXPECT_EQ(feed(continuity, 10.0, 1).status, Status::Rejected);
  EXPECT_EQ(feed(continuity, 10.1, 2).status, Status::Waiting);
}

TEST(PartialPassageContinuityTest, ChangedAssumptionsOrProfileNeverSilentlyContinue)
{
  const std::vector<std::function<void(Assessment &)>> mutations = {
    [](Assessment & a) { a.model_profile = "different-profile"; },
    [](Assessment & a) { a.assumed_outer_heights_m[1] = 1.01; },
    [](Assessment & a) { a.assumed_outer_width_m = 1.61; },
    [](Assessment & a) { a.assumed_opening_height_m = 0.71; },
    [](Assessment & a) { a.assumed_plane_body_width_m = 0.41; },
    [](Assessment & a) { a.assumed_pose_error_m = 0.01; },
    [](Assessment & a) { a.assumed_tracking_error_m = 0.01; },
    [](Assessment & a) { a.assumed_safety_margin_m = 0.06; }};
  for (size_t i = 0; i < mutations.size(); ++i) {
    SCOPED_TRACE(i);
    Continuity continuity;
    continuity.set_epoch(7);
    feed(continuity, 10.0, 1);
    feed(continuity, 10.1, 2);
    auto a = assessment(10.2, 3);
    mutations[i](a);
    const auto state = state_for(a);
    const auto result = continuity.update(a, state, 10.2, 110.2);
    EXPECT_NE(result.status, Status::Consistent);
    expect_no_geometry(result);
    EXPECT_NE(feed(continuity, 10.3, 4).status, Status::Consistent);
  }
}

TEST(PartialPassageContinuityTest, InvalidGeometryCannotBecomeContinuousEvidence)
{
  const std::vector<std::function<void(Assessment &)>> mutations = {
    [](Assessment & a) { a.feasible_polygon.resize(2); },
    [](Assessment & a) { for (auto & p : a.feasible_polygon) { p.y = 0.0; } },
    [](Assessment & a) { a.feasible_polygon[2] = point(Eigen::Vector3d(0, -0.04, 3)); },
    [](Assessment & a) { std::swap(a.feasible_polygon[1], a.feasible_polygon[2]); },
    [](Assessment & a) { a.feasible_polygon[0].z += 0.05; },
    [](Assessment & a) { a.plane_pose.orientation.w = 0; },
    [](Assessment & a) { a.plane_pose.orientation.w = 2; },
    [](Assessment & a) { a.target_point.x = 0.5; },
    [](Assessment & a) { a.target_point.z = 3.1; },
    [](Assessment & a) { a.target_point.y = std::numeric_limits<double>::quiet_NaN(); },
    [](Assessment & a) { a.region_candidate_count = 2; },
    [](Assessment & a) { a.assessment_only = false; },
    [](Assessment & a) { a.assumed_safety_margin_m = -0.1; }};
  for (size_t i = 0; i < mutations.size(); ++i) {
    SCOPED_TRACE(i);
    Continuity continuity;
    continuity.set_epoch(7);
    feed(continuity, 10.0, 1);
    feed(continuity, 10.1, 2);
    auto a = assessment(10.2, 3);
    mutations[i](a);
    const auto state = state_for(a);
    const auto result = continuity.update(a, state, 10.2, 110.2);
    EXPECT_EQ(result.status, Status::Rejected);
    EXPECT_EQ(result.consecutive_samples, 0U);
    expect_no_geometry(result);
  }
}

TEST(PartialPassageContinuityTest, ExpiryDoesNotEraseIdentityAnchor)
{
  Continuity continuity;
  continuity.set_epoch(7);
  feed(continuity, 10.0, 1);
  continuity.poll(10.6, 110.6);
  const auto moved = feed(continuity, 10.7, 2, Eigen::Vector3d(0.4, 0.0, 0.0));
  EXPECT_EQ(moved.status, Status::IdentityChanged);
  expect_no_geometry(moved);
}

TEST(PartialPassageContinuityTest, InvalidConfigurationFailsAtConstruction)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const std::vector<std::function<void(Config &)>> mutations = {
    [](Config & c) { c.required_samples = 1; },
    [](Config & c) { c.required_samples = 65; },
    [](Config & c) { c.minimum_span_s = 0; },
    [nan](Config & c) { c.minimum_span_s = nan; },
    [](Config & c) { c.maximum_gap_s = -0.1; },
    [inf](Config & c) { c.maximum_gap_s = inf; },
    [](Config & c) { c.maximum_age_s = 0; },
    [nan](Config & c) { c.maximum_age_s = nan; },
    [](Config & c) { c.maximum_anchor_shift_m = -0.01; },
    [inf](Config & c) { c.maximum_anchor_shift_m = inf; },
    [](Config & c) { c.maximum_anchor_rotation_rad = -0.01; },
    [nan](Config & c) { c.maximum_anchor_rotation_rad = nan; }};
  for (size_t i = 0; i < mutations.size(); ++i) {
    SCOPED_TRACE(i);
    Config config;
    mutations[i](config);
    EXPECT_THROW({ Continuity invalid(config); }, std::invalid_argument);
  }
  Config long_span;
  long_span.minimum_span_s = 0.6;
  long_span.maximum_gap_s = 0.25;
  EXPECT_NO_THROW({ Continuity valid(long_span); });
}

TEST(PartialPassageContinuityTest, MatchingStampAndIndexDoNotAuthorizeAnotherCameraFrame)
{
  Continuity continuity;
  continuity.set_epoch(7);
  feed(continuity, 10.0, 1);
  feed(continuity, 10.1, 2);
  auto a = assessment(10.2, 3);
  const auto state = state_for(a);
  a.header.frame_id = "camera_color_optical_frame";
  const auto rejected = continuity.update(a, state, 10.2, 110.2);
  EXPECT_EQ(rejected.status, Status::Rejected);
  EXPECT_EQ(rejected.consecutive_samples, 0U);
  expect_no_geometry(rejected);
}

TEST(PartialPassageContinuityTest, BodyLargerThanAssumedOpeningCannotYieldARegion)
{
  Continuity continuity;
  continuity.set_epoch(7);
  auto a = assessment(10.0, 1);
  a.assumed_plane_body_height_m = a.assumed_opening_height_m + 0.01;
  const auto state = state_for(a);
  const auto rejected = continuity.update(a, state, 10.0, 110.0);
  EXPECT_EQ(rejected.status, Status::Rejected);
  EXPECT_EQ(rejected.consecutive_samples, 0U);
  expect_no_geometry(rejected);
}

TEST(PartialPassageContinuityTest, ConvexPolygonCannotExceedItsOwnAssumedClearance)
{
  Continuity continuity;
  continuity.set_epoch(7);
  auto a = assessment(10.0, 1);
  const double allowed_half_width =
    0.5 * (a.assumed_opening_width_m - a.assumed_plane_body_width_m) -
    a.assumed_pose_error_m - a.assumed_tracking_error_m - a.assumed_safety_margin_m;
  ASSERT_GT(allowed_half_width, 0.0);
  // Still convex and coplanar, with the independently valid target strictly
  // inside. Only the claimed region exceeds the profile's available clearance.
  for (auto & p : a.feasible_polygon) {
    p.x = std::copysign(allowed_half_width + 0.01, p.x);
  }
  ASSERT_LT(std::abs(a.target_point.x), allowed_half_width);
  const auto state = state_for(a);
  const auto rejected = continuity.update(a, state, 10.0, 110.0);
  EXPECT_EQ(rejected.status, Status::Rejected);
  EXPECT_EQ(rejected.consecutive_samples, 0U);
  expect_no_geometry(rejected);
}

Assessment no_region(double time, uint32_t index)
{
  auto a = assessment(time, index);
  a.status = Assessment::STATUS_NO_REGION;
  a.region_candidate_count = 0;
  a.feasible_polygon.clear();
  a.plane_pose = geometry_msgs::msg::Pose{};
  a.plane_pose.orientation.w = 0.0;
  a.target_point = geometry_msgs::msg::Point{};
  a.preferred_point = geometry_msgs::msg::Point{};
  return a;
}

void confirm(Continuity & continuity)
{
  continuity.set_epoch(7);
  feed(continuity, 10.0, 1);
  feed(continuity, 10.1, 2);
  ASSERT_EQ(feed(continuity, 10.2, 3).status, Status::Consistent);
}

TEST(PartialPassageContinuityTest, ShortNoRegionPreservesConfirmedSupportButPublishesNoGeometry)
{
  for (const unsigned missing_count : {1U, 2U}) {
    SCOPED_TRACE(missing_count);
    Continuity continuity;
    confirm(continuity);
    for (unsigned i = 0; i < missing_count; ++i) {
      const double time = 10.25 + 0.05 * i;
      const auto miss = continuity.observe_no_region(no_region(time, 4 + i), time, time + 100);
      EXPECT_EQ(miss.status, Status::Rejected);
      EXPECT_EQ(miss.consecutive_samples, 0U);
      expect_no_geometry(miss);
      expect_no_geometry(continuity.poll(time, time + 100));
    }
    // The resumed output must come from this image, never cached old geometry.
    const Eigen::Vector3d shift(0.08, 0, 0);
    const auto resumed = feed(continuity, 10.35, 4 + missing_count, shift);
    ASSERT_EQ(resumed.status, Status::Consistent);
    ASSERT_TRUE(resumed.geometry.has_value());
    EXPECT_EQ(resumed.geometry->header.stamp, stamp(10.35));
    EXPECT_LT((resumed.geometry->center - kCenter - shift).norm(), 1e-10);
    EXPECT_LT((resumed.geometry->target - kTarget - shift).norm(), 1e-10);
  }
}

TEST(PartialPassageContinuityTest, NoRegionCannotCompleteUnconfirmedEvidence)
{
  Continuity continuity;
  continuity.set_epoch(7);
  feed(continuity, 10.0, 1);
  feed(continuity, 10.1, 2);
  continuity.observe_no_region(no_region(10.2, 3), 10.2, 110.2);
  const auto resumed = feed(continuity, 10.3, 4);
  EXPECT_EQ(resumed.status, Status::Waiting);
  EXPECT_EQ(resumed.consecutive_samples, 1U);
  expect_no_geometry(resumed);
}

TEST(PartialPassageContinuityTest, RepeatedNoRegionCannotRenewLastValidGeometryDeadline)
{
  Continuity continuity;
  confirm(continuity);
  for (unsigned i = 0; i < 4; ++i) {
    const double time = 10.3 + 0.1 * i;
    expect_no_geometry(continuity.observe_no_region(no_region(time, 4 + i), time, time + 100));
  }
  const auto resumed = feed(continuity, 10.65, 8);
  EXPECT_EQ(resumed.status, Status::Waiting);
  EXPECT_EQ(resumed.consecutive_samples, 1U);
}

TEST(PartialPassageContinuityTest, NoRegionCannotRenewSteadyDeadlineOrSourceTimeout)
{
  for (const double source_timeout : {0.5, 0.25}) {
    SCOPED_TRACE(source_timeout);
    Continuity continuity;
    continuity.set_epoch(7);
    for (unsigned i = 0; i < 3; ++i) {
      auto a = assessment(10.0 + 0.1 * i, i + 1);
      a.max_source_age_s = source_timeout;
      continuity.update(a, state_for(a), 10.0 + 0.1 * i, 110.0 + 0.1 * i);
    }
    auto miss = no_region(10.25, 4);
    miss.max_source_age_s = source_timeout;
    continuity.observe_no_region(miss, 10.25, 110.21);
    auto a = assessment(10.3, 5);
    a.max_source_age_s = source_timeout;
    const auto resumed = continuity.update(a, state_for(a), 10.3, 110.21 + source_timeout);
    EXPECT_EQ(resumed.status, Status::Waiting);
    EXPECT_EQ(resumed.consecutive_samples, 1U);
    expect_no_geometry(resumed);
  }
}

TEST(PartialPassageContinuityTest, FreshDelayedFramesCannotRecoverSourceExpiredSupport)
{
  for (const bool expires_during_miss : {true, false}) {
    SCOPED_TRACE(expires_during_miss);
    Continuity continuity;
    confirm(continuity);  // Last valid source = 10.2, steady = 110.2.
    // Both the missing frame and the next positive frame are individually
    // younger than 0.5 s. The retained valid observation nevertheless expires
    // in source time, either during the miss or before the positive arrives.
    const double miss_now = expires_during_miss ? 10.79 : 10.31;
    const auto miss = continuity.observe_no_region(no_region(10.3, 4), miss_now, 110.3);
    expect_no_geometry(miss);
    const auto a = assessment(10.4, 5);
    const auto resumed = continuity.update(a, state_for(a), 10.8, 110.4);
    EXPECT_EQ(resumed.status, Status::Waiting);
    EXPECT_EQ(resumed.consecutive_samples, 1U);
    expect_no_geometry(resumed);
  }
}

TEST(PartialPassageContinuityTest, DuplicateAndOutOfOrderNoRegionClearConfirmedSupport)
{
  for (const auto stale : {no_region(10.3, 4), no_region(10.29, 5), no_region(10.31, 3)}) {
    Continuity continuity;
    confirm(continuity);
    continuity.observe_no_region(no_region(10.3, 4), 10.3, 110.3);
    const auto rejected = continuity.observe_no_region(stale, 10.32, 110.32);
    expect_no_geometry(rejected);
    EXPECT_EQ(rejected.consecutive_samples, 0U);
    EXPECT_EQ(feed(continuity, 10.4, 6).status, Status::Waiting);
  }
}

TEST(PartialPassageContinuityTest, AcceptedNoRegionAdvancesSourceStampAndIndexOrdering)
{
  for (const auto old_geometry : {assessment(10.25, 5), assessment(10.35, 4)}) {
    Continuity continuity;
    confirm(continuity);
    continuity.observe_no_region(no_region(10.3, 4), 10.3, 110.3);
    const auto rejected = continuity.update(old_geometry, state_for(old_geometry), 10.35, 110.35);
    EXPECT_EQ(rejected.status, Status::Rejected);
    expect_no_geometry(rejected);
    EXPECT_EQ(feed(continuity, 10.4, 6).status, Status::Waiting);
  }
}

TEST(PartialPassageContinuityTest, DirtyOrForeignNoRegionCannotPreserveConfirmedSupport)
{
  const std::vector<std::function<void(Assessment &)>> mutations = {
    [](Assessment & a) { a.region_candidate_count = 1; },
    [](Assessment & a) { a.feasible_polygon.push_back(geometry_msgs::msg::Point{}); },
    [](Assessment & a) { a.plane_pose.orientation.w = 1; },
    [](Assessment & a) { a.plane_pose.position.x = 0.01; },
    [](Assessment & a) { a.target_point.z = 0.01; },
    [](Assessment & a) { a.preferred_point.y = 0.01; },
    [](Assessment & a) { a.assessment_only = false; },
    [](Assessment & a) { a.status = Assessment::STATUS_AMBIGUOUS; },
    [](Assessment & a) { a.target_epoch = 8; },
    [](Assessment & a) { a.header.frame_id = "another_camera"; },
    [](Assessment & a) { a.model_profile = "different-profile"; },
    [](Assessment & a) { a.assumed_outer_heights_m[0] = 0.8; },
    [](Assessment & a) { a.header.stamp = stamp(10.8); },
    [](Assessment & a) { a.max_source_age_s = 0.001; }};
  for (size_t i = 0; i < mutations.size(); ++i) {
    SCOPED_TRACE(i);
    Continuity continuity;
    confirm(continuity);
    auto a = no_region(10.3, 4);
    mutations[i](a);
    const auto rejected = continuity.observe_no_region(a, 10.31, 110.31);
    EXPECT_NE(rejected.status, Status::Consistent);
    EXPECT_EQ(rejected.consecutive_samples, 0U);
    expect_no_geometry(rejected);
    EXPECT_NE(feed(continuity, 10.4, 5).status, Status::Consistent);
  }
}

TEST(PartialPassageContinuityTest, NoRegionRetainsFixedAnchorAndLatchedIdentityFailure)
{
  Continuity continuity;
  confirm(continuity);
  continuity.observe_no_region(no_region(10.25, 4), 10.25, 110.25);
  EXPECT_EQ(feed(continuity, 10.3, 5, Eigen::Vector3d(0.4, 0, 0)).status, Status::IdentityChanged);
  continuity.observe_no_region(no_region(10.35, 6), 10.35, 110.35);
  EXPECT_EQ(feed(continuity, 10.4, 7).status, Status::IdentityChanged);
}

TEST(PartialPassageContinuityTest, HardInvalidationOrEpochChangeDiscardsSoftRecovery)
{
  for (const bool epoch_change : {false, true}) {
    Continuity continuity;
    confirm(continuity);
    continuity.observe_no_region(no_region(10.25, 4), 10.25, 110.25);
    if (epoch_change) { continuity.set_epoch(8); } else { continuity.invalidate(); }
    auto a = assessment(10.3, 5);
    if (epoch_change) { a.target_epoch = 8; }
    const auto resumed = continuity.update(a, state_for(a), 10.3, 110.3);
    EXPECT_EQ(resumed.status, Status::Waiting);
    EXPECT_EQ(resumed.consecutive_samples, 1U);
    expect_no_geometry(resumed);
  }
}

// Rotate the physical opening, then optionally reverse both in-plane axes.
// The latter changes only its pose parameterization, never any measured point.
Assessment oriented_assessment(
  double time, uint32_t index, const Eigen::Quaterniond & physical_rotation,
  bool reverse_in_plane_axes, const Eigen::Vector3d & camera = Eigen::Vector3d::Zero(),
  const Eigen::Quaterniond & camera_rotation = Eigen::Quaterniond::Identity(),
  const Eigen::Vector3d & shift = Eigen::Vector3d::Zero())
{
  auto a = assessment(time, index);
  const auto local = [&](const geometry_msgs::msg::Point & p) {
      const Eigen::Vector3d world = kCenter + shift +
        physical_rotation * (Eigen::Vector3d(p.x, p.y, p.z) - kCenter);
      return point(camera_rotation.conjugate() * (world - camera));
    };
  a.plane_pose.position = local(a.plane_pose.position);
  a.preferred_point = local(a.preferred_point);
  a.target_point = local(a.target_point);
  for (auto & p : a.feasible_polygon) { p = local(p); }
  Eigen::Quaterniond representation = physical_rotation;
  if (reverse_in_plane_axes) {
    representation = representation *
      Eigen::Quaterniond(Eigen::AngleAxisd(std::acos(-1.0), Eigen::Vector3d::UnitZ()));
  }
  a.plane_pose.orientation = quaternion(camera_rotation.conjugate() * representation);
  return a;
}

TEST(PartialPassageContinuityTest, InPlaneAxisReversalPreservesConfirmationWithMovingCamera)
{
  Continuity continuity;
  continuity.set_epoch(7);
  for (unsigned i = 0; i < 4; ++i) {
    SCOPED_TRACE(i);
    const double time = 10.0 + 0.1 * i;
    const Eigen::Vector3d camera(0.12 * i, -0.04 * i, 0.07 * i);
    const Eigen::Quaterniond rotation(
      Eigen::AngleAxisd(0.07 * i, Eigen::Vector3d::UnitY()));
    const auto a = oriented_assessment(time, i + 1, Eigen::Quaterniond::Identity(),
      i == 1 || i == 2, camera, rotation);
    const auto result = continuity.update(a, state_for(a, camera, rotation), time, time + 100);
    EXPECT_EQ(result.status, i < 2 ? Status::Waiting : Status::Consistent);
    EXPECT_EQ(result.consecutive_samples, i + 1);
    if (i < 2) { expect_no_geometry(result); continue; }
    ASSERT_TRUE(result.geometry.has_value());
    EXPECT_EQ(result.geometry->header.stamp, stamp(time));
    EXPECT_LT((result.geometry->center - kCenter).norm(), 1e-10);
    EXPECT_LT((result.geometry->target - kTarget).norm(), 1e-10);
    ASSERT_EQ(result.geometry->polygon.size(), 4U);
    EXPECT_LT((result.geometry->polygon[0] - Eigen::Vector3d(-0.25, -0.05, 3)).norm(), 1e-10);
  }
}

TEST(PartialPassageContinuityTest, InPlaneAxisReversalResumesConfirmedSupportAndCanReverseBack)
{
  Continuity continuity;
  confirm(continuity);
  expect_no_geometry(continuity.observe_no_region(no_region(10.25, 4), 10.25, 110.25));
  for (unsigned i = 0; i < 2; ++i) {
    const double time = 10.3 + 0.1 * i;
    const Eigen::Quaterniond physical(Eigen::AngleAxisd(0.0455, Eigen::Vector3d::UnitY()));
    const Eigen::Vector3d shift(0.07168, 0, 0);
    const auto a = oriented_assessment(time, i + 5, physical, i == 0,
      Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity(), shift);
    const auto result = continuity.update(a, state_for(a), time, time + 100);
    ASSERT_EQ(result.status, Status::Consistent);
    ASSERT_TRUE(result.geometry.has_value());
    EXPECT_EQ(result.geometry->header.stamp, stamp(time));
    EXPECT_LT((result.geometry->center - kCenter - shift).norm(), 1e-10);
    EXPECT_LT((result.geometry->target - kCenter - shift - physical * (kTarget - kCenter)).norm(),
      1e-10);
  }
}

TEST(PartialPassageContinuityTest, AxisEquivalenceCannotHideNormalSwapAxisSwapRotationOrTranslation)
{
  const double pi = std::acos(-1.0);
  const std::vector<Eigen::Quaterniond> rotations = {
    Eigen::Quaterniond(Eigen::AngleAxisd(pi, Eigen::Vector3d::UnitX())),
    Eigen::Quaterniond(Eigen::AngleAxisd(pi / 2, Eigen::Vector3d::UnitZ())),
    Eigen::Quaterniond(Eigen::AngleAxisd(0.21, Eigen::Vector3d::UnitY())),
    Eigen::Quaterniond(Eigen::AngleAxisd(0.21, Eigen::Vector3d::UnitZ())),
    Eigen::Quaterniond::Identity()};
  for (size_t i = 0; i < rotations.size(); ++i) {
    SCOPED_TRACE(i);
    Continuity continuity;
    confirm(continuity);
    const auto reversed = oriented_assessment(10.3, 4, Eigen::Quaterniond::Identity(), true);
    EXPECT_EQ(continuity.update(reversed, state_for(reversed), 10.3, 110.3).status,
      Status::Consistent);
    const Eigen::Vector3d shift = i == rotations.size() - 1 ?
      Eigen::Vector3d(0.31, 0, 0) : Eigen::Vector3d::Zero();
    const auto changed = oriented_assessment(10.4, 5, rotations[i], true,
      Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity(), shift);
    const auto result = continuity.update(changed, state_for(changed), 10.4, 110.4);
    EXPECT_EQ(result.status, Status::IdentityChanged);
    expect_no_geometry(result);
    const auto latched = feed(continuity, 10.5, 6);
    EXPECT_EQ(latched.status, Status::IdentityChanged);
    expect_no_geometry(latched);
  }
}

TEST(PartialPassageContinuityTest, InPlaneAxisReversalCannotRollTheRotationAnchor)
{
  Continuity continuity;
  continuity.set_epoch(7);
  for (unsigned i = 0; i < 4; ++i) {
    const double time = 10.0 + 0.1 * i;
    const Eigen::Quaterniond physical(Eigen::AngleAxisd(0.08 * i, Eigen::Vector3d::UnitZ()));
    const auto a = oriented_assessment(time, i + 1, physical, i % 2 == 1);
    const auto result = continuity.update(a, state_for(a), time, time + 100);
    EXPECT_EQ(result.status, i < 2 ? Status::Waiting :
      (i == 2 ? Status::Consistent : Status::IdentityChanged));
    if (i == 3) { expect_no_geometry(result); }
  }
  EXPECT_EQ(feed(continuity, 10.4, 5).status, Status::IdentityChanged);
}

}  // namespace
