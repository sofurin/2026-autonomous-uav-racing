#include "racing_planning_ros/unified_passage_minco.hpp"
#include <gtest/gtest.h>
#include <limits>
#include <racing_planning/canonical_content_id.hpp>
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
PassageStoreResult prefix_with_full_source(const SealedOpenVinsEventState& state) {
  auto records=prefix(state,1);auto& e=records.prefix.front().evidence;
  e.region.complete_frame=true;e.source_mask=3;
  e.normal_error_rad=e.in_plane_error_rad=-1.;
  auto& b=e.nominal_budget;b.version=1;b.body_width_m=.4;b.body_height_m=.2;
  b.tracking_error_m=.02;b.safety_margin_m=.05;
  auto& s=e.full_source;s.version=1;s.header=e.region.header;s.source_frame_index=137;
  s.shape=1;s.model_key=e.model_key;s.nominal_budget=b;
  s.plane_pose.position.z=1.;s.plane_pose.orientation.x=1.;s.plane_pose.orientation.w=0.;
  s.crossing_target.z=1.;s.quality=.9;s.center_error_m=.1;s.normal_error_rad=.03;
  s.in_plane_error_rad=-1.;s.error_region_checked=s.error_region_nonempty=true;
  for(auto xy:{std::array<double,2>{-.33,.18},{.33,.18},{.33,-.18},{-.33,-.18}}) {
    geometry_msgs::msg::Point p;p.x=xy[0];p.y=xy[1];p.z=1.;s.nominal_region.push_back(p);
    p.x*=.6/.33;p.y*=.35/.18;s.opening_region.push_back(p);
  }
  return records;
}
TEST(UnifiedPassageMinco,PreservesFullSourceWithoutReplacingCombinedConstraints) {
  auto a=assessment();auto state=state_for(a);auto records=prefix_with_full_source(state);
  const auto& e=records.prefix.front().evidence;
  ASSERT_TRUE(valid_full_passage_source(e));
  const auto result=build_unified_passage_minco(a,records,state,policy());
  ASSERT_EQ(result.status,result.STATUS_CANDIDATE_BUILT);
  ASSERT_EQ(result.planned_gates.size(),1U);
  const auto& g=result.planned_gates.front();
  EXPECT_EQ(g.full_source,e.full_source);
  EXPECT_EQ(g.full_source.source_frame_index,137U);
  EXPECT_EQ(g.nominal_region.size(),4U);
  EXPECT_DOUBLE_EQ(g.nominal_region.front().x,-.2);
  EXPECT_DOUBLE_EQ(g.full_source.nominal_region.front().x,-.33);
  EXPECT_LT(g.normal_error_rad,0.);EXPECT_GT(g.full_source.normal_error_rad,0.);
  EXPECT_EQ(g.opening_region_version,0);EXPECT_TRUE(g.opening_region.empty());
  EXPECT_FALSE(result.path_clearance_checked);EXPECT_FALSE(result.crossing_authorized);
}
TEST(UnifiedPassageMinco,RejectsStaleConflictingOrWidenedFullSourceInStoreAndPublisher) {
  auto a=assessment();auto state=state_for(a);
  for(int fault=0;fault<17;++fault) {
    auto records=prefix_with_full_source(state);auto& e=records.prefix.front().evidence;
    auto& s=e.full_source;
    if(fault==0)s.header.stamp.nanosec+=1;
    if(fault==1)s.header.frame_id="other";
    if(fault==2)s.shape=2;
    if(fault==3)s.model_key="other-model";
    if(fault==4)s.nominal_budget.tracking_error_m+=.01;
    if(fault==5)s.normal_error_rad=std::numeric_limits<double>::quiet_NaN();
    if(fault==6)s.plane_pose.orientation.x=2.;
    if(fault==7)s.plane_pose.position.z+=.4;
    if(fault==8)s.opening_region.front().z+=.1;
    if(fault==9)e.region.polygon.front().x()=-.5;
    if(fault==10)s.version=2;
    if(fault==11)s.version=0;
    if(fault==12)e.source_mask=2;
    if(fault==13)s.crossing_target.x=2.;
    if(fault==14)e.source_mask=1; // full-only record must equal its own source
    if(fault==15) {
      e.nominal_budget=racing_interfaces::msg::NominalApertureBudget{};
      s.nominal_budget=e.nominal_budget;
    }
    if(fault==16)s.crossing_target.z+=.1;
    EXPECT_FALSE(valid_full_passage_source(e))<<fault;
    UnifiedPassageStore store;store.reset(1);
    EXPECT_EQ(store.observe(e.region.header,1,1,{e},Eigen::Vector3d::Zero(),10.,1.).status,
              PassageStoreStatus::InvalidInput)<<fault;
    const auto result=build_unified_passage_minco(a,records,state,policy());
    EXPECT_EQ(result.status,result.STATUS_INVALID_INPUT)<<fault;
    EXPECT_TRUE(result.planned_gates.empty())<<fault;
  }
}
TEST(UnifiedPassageMinco, OneTwoThreeGatesUseOneBackendAndAllCrossingKnots) {
  auto a=assessment();auto s=state_for(a);
  for(int n=1;n<=3;++n) {
    auto r=build_unified_passage_minco(a,prefix(s,n),s,policy());
    ASSERT_EQ(r.status,r.STATUS_CANDIDATE_BUILT);EXPECT_EQ(r.planned_gates.size(),size_t(n));
    EXPECT_EQ(r.piece_durations_s.size(),size_t(n+1));EXPECT_EQ(r.trajectory_samples.size(),size_t(32*(n+1)+1));
    EXPECT_TRUE(r.shadow_only);EXPECT_TRUE(r.candidate_only);EXPECT_FALSE(r.crossing_authorized);
    EXPECT_FALSE(r.path_clearance_checked);EXPECT_EQ(r.trajectory_content_id_sha256.size(),64U);
    ASSERT_EQ(r.spline_version,1U);
    std::vector<std::array<double,3>> controls;
    for(const auto& p:r.spline_translation_controls)controls.push_back({p.x,p.y,p.z});
    std::vector<double> breaks{0.};
    for(double dt:r.piece_durations_s)breaks.push_back(breaks.back()+dt);
    auto exact=racing_planning::GlobalQuinticBsplineTrajectory::create(
      breaks,controls,std::vector<double>(r.spline_yaw_controls.begin(),r.spline_yaw_controls.end()));
    ASSERT_TRUE(exact.trajectory);
    const auto content=racing_planning::compute_global_trajectory_content_id(*exact.trajectory);
    ASSERT_TRUE(content);EXPECT_EQ(content->hex(),r.trajectory_content_id_sha256);
    for(int piece=0;piece<n+1;++piece)for(int k=0;k<=32;++k) {
      const auto sample=exact.trajectory->sample_at(std::min(breaks.back(),breaks[piece]+r.piece_durations_s[piece]*k/32.));
      ASSERT_TRUE(sample);const auto& old=r.trajectory_samples[piece*32+k];
      EXPECT_NEAR(sample->translation.position[0],old.x,1e-10);
      EXPECT_NEAR(sample->translation.position[1],old.y,1e-10);
      EXPECT_NEAR(sample->translation.position[2],old.z,1e-10);
    }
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
TEST(UnifiedPassageMinco,HistoricalFutureKeepsItsOwnSourceTime) {
  auto a=assessment();auto state=state_for(a);auto r=prefix(state,1);
  auto e=prefix_with_full_source(state).prefix[0].evidence;auto& f=e.full_source;
  e.source_mask=1;e.region.complete_frame=true;e.opening_region_version=1;
  e.normal_error_rad=f.normal_error_rad;e.in_plane_error_rad=f.in_plane_error_rad;
  e.error_region_checked=f.error_region_checked;e.error_region_nonempty=f.error_region_nonempty;
  e.region.polygon.clear();e.opening_region.clear();
  for(auto& p:f.nominal_region) {p.z+=2.;e.region.polygon.push_back({p.x,p.y,p.z});}
  for(auto& p:f.opening_region) {p.z+=2.;e.opening_region.push_back({p.x,p.y,p.z});}
  e.region.center.z()=e.region.target.z()=3.;f.plane_pose.position.z=f.crossing_target.z=3.;
  e.region.header.stamp.sec=9;e.region.header.stamp.nanosec=900000000U;f.header=e.region.header;
  ASSERT_TRUE(valid_full_passage_source(e));r.prefix.push_back({2,3,e});
  auto result=build_unified_passage_minco(a,r,state,policy());
  ASSERT_EQ(result.status,result.STATUS_CANDIDATE_BUILT);
  ASSERT_EQ(result.planned_gates.size(),2U);
  EXPECT_EQ(result.planned_gates[1].observation_header,e.region.header);
  EXPECT_EQ(result.planned_gates[1].full_source.header,e.region.header);
  for(bool future:{false,true}) {
    auto bad=r;auto& last=bad.prefix.back().evidence;
    last.region.header.stamp.sec=future?11:9;last.region.header.stamp.nanosec=0;
    last.full_source.header=last.region.header;
    EXPECT_EQ(build_unified_passage_minco(a,bad,state,policy()).status,result.STATUS_INVALID_INPUT);
  }
}

} // namespace
