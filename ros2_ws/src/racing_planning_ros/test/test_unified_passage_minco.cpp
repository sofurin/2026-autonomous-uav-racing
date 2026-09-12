#include "racing_planning_ros/unified_passage_minco.hpp"
#include <gtest/gtest.h>
namespace {
using namespace racing_planning_ros;
using A=racing_interfaces::msg::PartialPassageAssessment;
A assessment() {
  A a;a.header.frame_id="camera_depth_optical_frame";a.header.stamp.sec=10;
  a.source_frame_index=1;a.target_epoch=1;a.status=A::STATUS_NO_REGION;a.assessment_only=true;
  a.model_profile="test";a.assumed_outer_width_m=1.6;a.assumed_outer_heights_m={.9,1.,1.1};
  a.assumed_opening_width_m=1.2;a.assumed_opening_height_m=.7;
  a.assumed_plane_body_width_m=a.assumed_plane_body_height_m=.4;
  a.assumed_pose_error_m=a.assumed_tracking_error_m=.02;a.assumed_safety_margin_m=.05;
  a.max_source_age_s=.5;a.plane_pose.orientation.w=0.;return a;
}
SealedOpenVinsEventState state_for(const A & a) {
  OpenVinsEventStateParserConfig c;c.imu_from_camera_depth_optical.rotation.w=1.;
  c.calibration_id="synthetic";c.camera_to_imu_offset_s=0.;c.maximum_bracket_gap_s=.1;
  c.transform_translation_uncertainty_m=.02;c.transform_rotation_uncertainty_rad=.035;
  c.maximum_buffered_odometry_samples=8;OpenVinsEventStateParser p(c);
  nav_msgs::msg::Odometry o;o.header=a.header;o.header.frame_id="global";o.child_frame_id="imu";
  o.pose.pose.orientation.w=1.;(void)p.ingest_openvins_odometry(o);
  auto r=p.try_make_event_state(a.header,a.source_frame_index);return std::move(*r.event_state);
}
PassageStoreResult prefix(const SealedOpenVinsEventState & state,int count) {
  PassageStoreResult r;r.status=PassageStoreStatus::Ready;r.target_id=1;r.tracked_obstacles=count;
  for(int i=1;i<=count;++i) {
    PassageEvidence e;e.region.header=state.world_header();e.shape=1;e.source_mask=(i%2)?1:2;
    e.model_key="test";e.quality=.9;e.center_error_m=.1;e.normal_error_rad=.03;
    e.region.center={0.,0.,double(i)};e.region.target=e.region.center;
    e.region.orientation=Eigen::Quaterniond(0.,1.,0.,0.);
    for(const Eigen::Vector3d & v:std::vector<Eigen::Vector3d>{{-.2,-.1,0.},{.2,-.1,0.},{.2,.1,0.},{-.2,.1,0.}})
      e.region.polygon.push_back(e.region.center+e.region.orientation*v);
    r.prefix.push_back({uint64_t(i),3,e});
  }return r;
}
racing_planning::RollingMincoShadowPolicy policy() {
  racing_planning::RollingMincoShadowPolicy p;p.nominal_speed_m_s=1.;p.minimum_piece_duration_s=.25;
  p.maximum_piece_duration_s=3.;p.maximum_total_duration_s=10.;p.post_terminal_stop_distance_m=.5;return p;
}
TEST(UnifiedPassageMinco, OneTwoThreeGatesUseOneBackendAndAllCrossingKnots) {
  auto a=assessment();auto s=state_for(a);
  for(int n=1;n<=3;++n) {
    auto r=build_unified_passage_minco(a,prefix(s,n),s,policy());
    ASSERT_EQ(r.status,r.STATUS_CANDIDATE_BUILT);EXPECT_EQ(r.planned_gates.size(),size_t(n));
    EXPECT_EQ(r.piece_durations_s.size(),size_t(n+1));EXPECT_EQ(r.trajectory_samples.size(),size_t(32*(n+1)+1));
    EXPECT_TRUE(r.shadow_only);EXPECT_TRUE(r.candidate_only);EXPECT_FALSE(r.crossing_authorized);
    EXPECT_FALSE(r.path_clearance_checked);EXPECT_EQ(r.trajectory_content_id_sha256.size(),64U);
    for(int i=1;i<=n;++i) {
      EXPECT_NEAR(r.trajectory_samples[i*32].z,double(i),1e-8);
      EXPECT_EQ(r.planned_gates[i-1].track_id,uint64_t(i));
    }
  }
}
TEST(UnifiedPassageMinco, BadSourceOrDuplicateIdentityCannotBuildAndFieldsStayCleared) {
  auto a=assessment();auto s=state_for(a);auto p=prefix(s,2);
  p.prefix[1].id=1;
  auto bad=build_unified_passage_minco(a,p,s,policy());
  EXPECT_NE(bad.status,bad.STATUS_CANDIDATE_BUILT);EXPECT_TRUE(bad.planned_gates.empty());
  EXPECT_TRUE(bad.trajectory_samples.empty());
  a.source_frame_index=2;
  bad=build_unified_passage_minco(a,prefix(s,1),s,policy());
  EXPECT_NE(bad.status,bad.STATUS_CANDIDATE_BUILT);EXPECT_TRUE(bad.trajectory_samples.empty());
}
TEST(UnifiedPassageMinco,PublishesEachTracksOwnBudgetIncludingRememberedGates) {
  auto a=assessment();auto s=state_for(a);auto records=prefix(s,2);
  for(size_t i=0;i<2;++i) {
    auto& b=records.prefix[i].evidence.nominal_budget;b.version=1;
    b.body_width_m=.4;b.body_height_m=.2;b.tracking_error_m=.02+.01*i;b.safety_margin_m=.05;
  }
  auto r=build_unified_passage_minco(a,records,s,policy());
  ASSERT_EQ(r.status,r.STATUS_CANDIDATE_BUILT);ASSERT_EQ(r.planned_gates.size(),2U);
  for(size_t i=0;i<2;++i)EXPECT_EQ(r.planned_gates[i].nominal_budget,records.prefix[i].evidence.nominal_budget);
}
TEST(UnifiedPassageMinco,MalformedBudgetCannotBeSerializedAsCandidate) {
  auto a=assessment();auto s=state_for(a);auto records=prefix(s,1);
  records.prefix[0].evidence.nominal_budget.version=1;
  auto r=build_unified_passage_minco(a,records,s,policy());
  EXPECT_NE(r.status,r.STATUS_CANDIDATE_BUILT);EXPECT_TRUE(r.planned_gates.empty());
}
TEST(UnifiedPassageMinco,OpeningGeometryIsPerTrackAndPartialCannotClaimFullOpening) {
  auto a=assessment();auto s=state_for(a);auto records=prefix(s,2);
  auto& first=records.prefix[0].evidence;first.region.complete_frame=true;first.opening_region_version=1;
  for(const auto& v:first.region.polygon)first.opening_region.push_back(first.region.center+2.*(v-first.region.center));
  auto r=build_unified_passage_minco(a,records,s,policy());
  ASSERT_EQ(r.status,r.STATUS_CANDIDATE_BUILT);ASSERT_EQ(r.planned_gates.size(),2U);
  EXPECT_EQ(r.planned_gates[0].opening_region_version,1);ASSERT_EQ(r.planned_gates[0].opening_region.size(),4U);
  EXPECT_DOUBLE_EQ(r.planned_gates[0].opening_region[0].x,first.opening_region[0].x());
  EXPECT_EQ(r.planned_gates[1].opening_region_version,0);EXPECT_TRUE(r.planned_gates[1].opening_region.empty());
  first.source_mask=3;
  auto bad=build_unified_passage_minco(a,records,s,policy());
  EXPECT_NE(bad.status,bad.STATUS_CANDIDATE_BUILT);EXPECT_TRUE(bad.planned_gates.empty());
}
} // namespace
