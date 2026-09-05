#include "racing_planning_ros/partial_passage_minco.hpp"
#include <gtest/gtest.h>
#include <limits>

namespace {
using namespace racing_planning_ros;
using A = racing_interfaces::msg::PartialPassageAssessment;
using M = racing_interfaces::msg::PartialPassageMincoShadow;
geometry_msgs::msg::Point p(double x, double y, double z) {
  geometry_msgs::msg::Point v; v.x=x; v.y=y; v.z=z; return v;
}
builtin_interfaces::msg::Time stamp(double t) {
  const auto ns=static_cast<int64_t>(std::llround(t*1e9));
  builtin_interfaces::msg::Time s; s.sec=ns/1000000000; s.nanosec=ns%1000000000; return s;
}
A observation(double t, uint32_t index) {
  A a; a.header.stamp=stamp(t); a.header.frame_id="camera_depth_optical_frame";
  a.source_frame_index=index; a.target_epoch=7; a.status=A::STATUS_CONDITIONAL_REGION;
  a.assessment_only=true; a.model_profile="test-explicit-three-height-assumptions";
  a.assumed_outer_width_m=1.6; a.assumed_outer_heights_m={.9,1.,1.1};
  a.assumed_opening_width_m=1.2; a.assumed_opening_height_m=.7;
  a.assumed_plane_body_width_m=a.assumed_plane_body_height_m=.4;
  a.assumed_pose_error_m=a.assumed_tracking_error_m=.02; a.assumed_safety_margin_m=.05;
  a.max_source_age_s=.5; a.region_candidate_count=1;
  a.plane_pose.position=p(0,0,3); a.plane_pose.orientation.x=1; a.plane_pose.orientation.w=0;
  a.target_point=p(.1,0,3); a.preferred_point=p(0,0,3);
  a.feasible_polygon={p(-.25,.01,3),p(.25,.01,3),p(.25,-.01,3),p(-.25,-.01,3)};
  return a;
}
SealedOpenVinsEventState state(const A & a) {
  OpenVinsEventStateParserConfig c;
  c.imu_from_camera_depth_optical.rotation.w=1; c.calibration_id="synthetic-test";
  c.camera_to_imu_offset_s=0; c.maximum_bracket_gap_s=.25;
  c.transform_translation_uncertainty_m=.03; c.transform_rotation_uncertainty_rad=.02;
  c.maximum_buffered_odometry_samples=8;
  OpenVinsEventStateParser parser(c);
  nav_msgs::msg::Odometry odom; odom.header.stamp=a.header.stamp;
  odom.header.frame_id="global"; odom.child_frame_id="imu"; odom.pose.pose.orientation.w=1;
  odom.twist.twist.linear.z=.15;
  EXPECT_EQ(parser.ingest_openvins_odometry(odom), OpenVinsOdometryIngestStatus::Accepted);
  auto r=parser.try_make_event_state(a.header,a.source_frame_index);
  if(!r.accepted()) throw std::runtime_error("invalid fixture state");
  return std::move(*r.event_state);
}
racing_planning::RollingMincoShadowPolicy policy() { return {.5,.25,8.,20.,.5}; }
PartialPassageContinuityResult confirm(PartialPassageContinuity & c) {
  c.set_epoch(7);
  PartialPassageContinuityResult r;
  for(int i=0;i<3;++i) { auto a=observation(10.+i*.1,i+1); auto s=state(a); r=c.update(a,s,10.001+i*.1,20.+i*.1); }
  return r;
}
void empty_candidate(const M & m) {
  EXPECT_NE(m.status,M::STATUS_CANDIDATE_BUILT);
  EXPECT_TRUE(m.shadow_only); EXPECT_TRUE(m.candidate_only); EXPECT_FALSE(m.path_clearance_checked);
  EXPECT_TRUE(m.trajectory_samples.empty()); EXPECT_TRUE(m.piece_durations_s.empty());
  EXPECT_TRUE(m.trajectory_content_id_sha256.empty()); EXPECT_TRUE(m.world_feasible_polygon.empty());
}
TEST(PartialPassageMinco, ConfirmedCurrentPartialActuallyCallsBackend) {
  PartialPassageContinuity c; auto r=confirm(c); ASSERT_TRUE(r.geometry);
  auto a=observation(10.2,3); auto s=state(a);
  auto m=build_partial_passage_minco(a,r,s,policy());
  ASSERT_EQ(m.status,M::STATUS_CANDIDATE_BUILT);
  EXPECT_EQ(m.global_minco_status,0); EXPECT_EQ(m.trajectory_content_id_sha256.size(),64u);
  ASSERT_EQ(m.piece_durations_s.size(),2u); ASSERT_EQ(m.trajectory_samples.size(),65u);
  EXPECT_EQ(m.source_assessment,a); EXPECT_EQ(m.header,s.world_header());
  EXPECT_EQ(m.source_frame_index,3u); EXPECT_EQ(m.target_epoch,7u);
  EXPECT_DOUBLE_EQ(m.crossing_target.x,.1); EXPECT_NEAR(m.trajectory_samples[32].z,3.,1e-8);
  EXPECT_NEAR(m.trajectory_samples[32].x,.1,1e-8); EXPECT_DOUBLE_EQ(m.terminal_position.z,3.5);
  EXPECT_NEAR(m.trajectory_samples.back().z,3.5,1e-8);
  EXPECT_TRUE(m.shadow_only); EXPECT_TRUE(m.candidate_only); EXPECT_FALSE(m.path_clearance_checked);
}
TEST(PartialPassageMinco, UnconfirmedAndMismatchedEventsNeverSolve) {
  PartialPassageContinuity c; c.set_epoch(7); auto a=observation(10.,1); auto s=state(a);
  auto r=c.update(a,s,10.,20.); empty_candidate(build_partial_passage_minco(a,r,s,policy()));
  PartialPassageContinuity fresh; r=confirm(fresh); ASSERT_TRUE(r.geometry);
  auto other=observation(10.3,4); auto os=state(other);
  auto m=build_partial_passage_minco(observation(10.2,3),r,os,policy());
  empty_candidate(m); EXPECT_EQ(m.global_minco_status,255);
}
TEST(PartialPassageMinco, NoRegionAndInvalidPolicyNeverReuseCandidate) {
  PartialPassageContinuity c; auto r=confirm(c); ASSERT_TRUE(r.geometry);
  auto a=observation(10.2,3); auto s=state(a);
  a.status=A::STATUS_NO_REGION;
  empty_candidate(build_partial_passage_minco(a,r,s,policy()));
  a=observation(10.2,3); auto bad=policy(); bad.nominal_speed_m_s=std::numeric_limits<double>::quiet_NaN();
  auto m=build_partial_passage_minco(a,r,s,bad); empty_candidate(m); EXPECT_EQ(m.global_minco_status,255);
}
TEST(PartialPassageMinco, ReversedPlaneAndChangedTargetCannotCreateCrossing) {
  PartialPassageContinuity c; auto r=confirm(c); ASSERT_TRUE(r.geometry);
  auto a=observation(10.2,3); auto s=state(a);
  r.geometry->orientation=Eigen::Quaterniond::Identity();
  empty_candidate(build_partial_passage_minco(a,r,s,policy()));
  PartialPassageContinuity fresh; r=confirm(fresh);
  r.geometry->target.x()=2.;
  empty_candidate(build_partial_passage_minco(a,r,s,policy()));
}
TEST(PartialPassageMinco, NonfiniteSourceCannotBorrowValidWorldGeometry) {
  PartialPassageContinuity c; auto r=confirm(c); ASSERT_TRUE(r.geometry);
  const auto original=observation(10.2,3); auto s=state(original);
  for(int field=0;field<3;++field) {
    auto a=original;
    const double nan=std::numeric_limits<double>::quiet_NaN();
    if(field==0) a.target_point.x=nan;
    if(field==1) a.plane_pose.position.x=nan;
    if(field==2) a.feasible_polygon[0].x=nan;
    auto m=build_partial_passage_minco(a,r,s,policy());
    empty_candidate(m); EXPECT_EQ(m.global_minco_status,255);
  }
}
}
