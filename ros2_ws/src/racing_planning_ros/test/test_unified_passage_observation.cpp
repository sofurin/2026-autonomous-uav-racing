#include "racing_planning_ros/unified_passage_observation.hpp"
#include <gtest/gtest.h>
namespace {
using namespace racing_planning_ros;
using A=racing_interfaces::msg::PartialPassageAssessment;
using D=racing_interfaces::msg::GateDetection;
using B=racing_interfaces::msg::GateDetectionArray;
A assessment() {
  A a;a.header.frame_id="camera_depth_optical_frame";a.header.stamp.sec=10;
  a.source_frame_index=1;a.target_epoch=1;a.status=A::STATUS_CONDITIONAL_REGION;
  a.assessment_only=true;a.model_profile="test";a.assumed_outer_width_m=1.6;
  a.assumed_outer_heights_m={.9,1.,1.1};a.assumed_opening_width_m=1.2;a.assumed_opening_height_m=.7;
  a.assumed_plane_body_width_m=a.assumed_plane_body_height_m=.4;
  a.assumed_pose_error_m=a.assumed_tracking_error_m=.02;a.assumed_safety_margin_m=.05;
  a.max_source_age_s=.5;a.region_candidate_count=1;
  a.plane_pose.position.z=2.;a.plane_pose.orientation.x=1.;a.plane_pose.orientation.w=0.;
  a.target_point.z=a.preferred_point.z=2.;
  for(auto xy:{std::array<double,2>{-.3,.05},{.3,.05},{.3,-.05},{-.3,-.05}}) {
    geometry_msgs::msg::Point p;p.x=xy[0];p.y=xy[1];p.z=2.;a.feasible_polygon.push_back(p);
  }return a;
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
B batch(const A & a) {
  B b;b.header=a.header;b.source_frame_index=a.source_frame_index;b.source_image_width=640;
  b.source_image_height=480;b.roi.width=640;b.roi.height=480;b.is_full_frame=true;
  b.evaluated_shape_mask=3;b.valid_depth_fraction=1.;
  D d;d.shape=1;d.pose=a.plane_pose;d.measured_outer_width_m=1.6;d.measured_outer_height_m=1.;
  d.nominal_opening_width_m=1.2;d.nominal_opening_height_m=.7;d.plane_rms_m=.01;
  d.detection_quality=d.geometry_confidence=.9;b.detections.push_back(d);return b;
}
GateObservationBatchConversionResult converted(const B & b,const SealedOpenVinsEventState & s) {
  GateObservationAdapterConfig c;c.world_frame_id="global";c.required_evaluated_shape_mask=3;
  c.maximum_detections_per_batch=32;c.maximum_image_width_px=1920;c.maximum_image_height_px=1080;
  c.minimum_valid_depth_fraction=.1;c.quaternion_norm_tolerance=1e-6;c.rectangle={.08,.04};c.circle={.06,.03};
  return try_make_gate_observation_batch(b,s.global_from_camera(),{1,2,3},c);
}
TEST(UnifiedPassageObservation, OneImageWithFullAndPartialIsOneEvidenceItem) {
  auto a=assessment();auto s=state_for(a);auto c=converted(batch(a),s);
  auto r=merge_passage_observations(a,c,s);
  ASSERT_EQ(r.status,PassageObservationStatus::Accepted);ASSERT_EQ(r.observations.size(),1U);
  EXPECT_EQ(r.observations[0].source_mask,3);EXPECT_TRUE(r.observations[0].region.complete_frame);
  EXPECT_LT(r.observations[0].in_plane_error_rad,0.);
  const auto& source=r.observations[0].full_source;
  EXPECT_EQ(source.version,1);
  EXPECT_GT(source.normal_error_rad,0.);
  EXPECT_LT(source.in_plane_error_rad,0.);
  EXPECT_EQ(source.header,s.world_header());
  EXPECT_EQ(source.opening_region.size(),4U);
  // Retaining the complete source must not erase the narrower partial region.
  EXPECT_EQ(r.observations[0].opening_region_version,0);
  EXPECT_TRUE(r.observations[0].opening_region.empty());
}
TEST(UnifiedPassageObservation,PartialTargetSurvivesInsteadOfReturningToPolygonCenter) {
  auto a=assessment();a.target_point.x=.20;a.target_point.y=.02;
  auto s=state_for(a);auto b=batch(a);b.detections.clear();
  const auto r=merge_passage_observations(a,converted(b,s),s);
  ASSERT_EQ(r.observations.size(),1U);
  EXPECT_NEAR(r.observations[0].region.target.x(),.20,1e-12);
  EXPECT_NEAR(r.observations[0].region.target.y(),.02,1e-12);
  EXPECT_EQ(r.observations[0].source_mask,2);
  EXPECT_LT(r.observations[0].in_plane_error_rad,0.);
}
TEST(UnifiedPassageObservation,FullMergeKeepsAnInteriorPartialTarget) {
  auto a=assessment();a.target_point.x=.20;a.target_point.y=.02;
  auto s=state_for(a);
  const auto r=merge_passage_observations(a,converted(batch(a),s),s);
  ASSERT_EQ(r.observations.size(),1U);
  const auto& e=r.observations[0];
  EXPECT_NEAR(e.region.target.x(),.20,1e-12);
  EXPECT_NEAR(e.region.target.y(),.02,1e-12);
  EXPECT_EQ(e.source_mask,3);
  EXPECT_DOUBLE_EQ(e.full_source.crossing_target.x,0.);
  EXPECT_TRUE(valid_full_passage_source(e));
}
TEST(UnifiedPassageObservation,NarrowingMergeClipsTargetToCommonRegionWithoutRecentering) {
  auto a=assessment();a.target_point.x=.25;a.target_point.y=.02;
  auto s=state_for(a);auto b=batch(a);b.detections[0].pose.position.x=-.2;
  const auto r=merge_passage_observations(a,converted(b,s),s);
  ASSERT_EQ(r.observations.size(),1U);const auto& e=r.observations[0];
  // Full nominal right edge: -.2 + (1.2-.4)/2 - .02 - .05 = .13.
  EXPECT_NEAR(e.region.target.x(),.13,1e-10);
  EXPECT_NEAR(e.region.target.y(),.02,1e-10);
  EXPECT_TRUE(valid_full_passage_source(e));
  const Eigen::Vector3d n=e.region.orientation*Eigen::Vector3d::UnitZ();
  for(size_t i=0;i<e.region.polygon.size();++i) {
    const auto& p=e.region.polygon[i];
    const Eigen::Vector3d edge=e.region.polygon[(i+1)%e.region.polygon.size()]-p;
    EXPECT_GE(edge.cross(e.region.target-p).dot(n),-1e-10);
  }
}
TEST(UnifiedPassageObservation,NarrowedTargetFollowsRotatedGatePlane) {
  auto a=assessment();a.target_point.x=.25;a.target_point.y=.02;
  auto b=batch(a);b.detections[0].pose.position.x=-.2;
  const Eigen::Quaterniond rotation=Eigen::AngleAxisd(.2,Eigen::Vector3d::UnitY())*
    Eigen::AngleAxisd(.35,Eigen::Vector3d::UnitZ());
  const auto rotate_point=[&](geometry_msgs::msg::Point& p) {
    const Eigen::Vector3d v=rotation*Eigen::Vector3d(p.x,p.y,p.z);p.x=v.x();p.y=v.y();p.z=v.z();
  };
  const auto rotate_pose=[&](geometry_msgs::msg::Pose& p) {
    rotate_point(p.position);auto& q=p.orientation;
    const Eigen::Quaterniond out=rotation*Eigen::Quaterniond(q.w,q.x,q.y,q.z);
    q.w=out.w();q.x=out.x();q.y=out.y();q.z=out.z();
  };
  rotate_pose(a.plane_pose);rotate_pose(b.detections[0].pose);
  rotate_point(a.target_point);rotate_point(a.preferred_point);
  for(auto& p:a.feasible_polygon)rotate_point(p);
  auto s=state_for(a);const auto r=merge_passage_observations(a,converted(b,s),s);
  ASSERT_EQ(r.observations.size(),1U);
  const Eigen::Vector3d expected=rotation*Eigen::Vector3d(.13,.02,2.);
  EXPECT_LT((r.observations[0].region.target-expected).norm(),1e-10);
  EXPECT_TRUE(valid_full_passage_source(r.observations[0]));
}
TEST(UnifiedPassageObservation, FullOnlyAndPartialOnlyUseTheSameModelKey) {
  auto a=assessment();auto s=state_for(a);auto b=batch(a);auto c=converted(b,s);
  b.detections.clear();auto empty=converted(b,s);auto partial=merge_passage_observations(a,empty,s);
  a.status=A::STATUS_NO_REGION;a.region_candidate_count=0;a.feasible_polygon.clear();
  a.plane_pose=geometry_msgs::msg::Pose();a.plane_pose.orientation.w=0.;
  a.target_point=geometry_msgs::msg::Point();a.preferred_point=geometry_msgs::msg::Point();
  auto full=merge_passage_observations(a,c,s);
  ASSERT_EQ(full.observations.size(),1U);ASSERT_EQ(partial.observations.size(),1U);
  EXPECT_EQ(full.observations[0].model_key,partial.observations[0].model_key);
  EXPECT_EQ(full.observations[0].source_mask,1);EXPECT_EQ(partial.observations[0].source_mask,2);
  EXPECT_EQ(full.observations[0].opening_region_version,1);
  ASSERT_EQ(full.observations[0].opening_region.size(),4U);
  EXPECT_EQ(partial.observations[0].opening_region_version,0);
  EXPECT_TRUE(partial.observations[0].opening_region.empty());
  auto merged=merge_passage_observations(assessment(),c,s);
  ASSERT_EQ(merged.observations.size(),1U);
  EXPECT_EQ(full.observations[0].full_source.version,1);
  EXPECT_EQ(merged.observations[0].full_source,full.observations[0].full_source);
  EXPECT_EQ(partial.observations[0].full_source.version,0);
  for(const auto* e:{&full.observations[0],&partial.observations[0],&merged.observations[0]}) {
    EXPECT_EQ(e->nominal_budget.version,1);
    EXPECT_DOUBLE_EQ(e->nominal_budget.body_width_m,.4);
    EXPECT_DOUBLE_EQ(e->nominal_budget.body_height_m,.4);
    EXPECT_DOUBLE_EQ(e->nominal_budget.tracking_error_m,.02);
    EXPECT_DOUBLE_EQ(e->nominal_budget.safety_margin_m,.05);
  }
}
TEST(UnifiedPassageObservation, CurrentCircleContinuationIsNotRelabeledComplete) {
  auto a=assessment();auto s=state_for(a);auto b=batch(a);auto& d=b.detections.front();
  d.shape=2;d.measured_outer_width_m=d.measured_outer_height_m=0.;
  d.nominal_opening_width_m=d.nominal_opening_height_m=0.;
  d.measured_ring_radius_m=.75;d.nominal_opening_radius_m=.5;d.is_partial=true;
  d.pose.position.x=1.; // distinct from the rectangular partial assessment
  auto c=converted(b,s);ASSERT_TRUE(c.accepted());
  const auto r=merge_passage_observations(a,c,s);ASSERT_EQ(r.observations.size(),2U);
  EXPECT_EQ(r.observations.front().shape,2);EXPECT_EQ(r.observations.front().source_mask,2);
  EXPECT_FALSE(r.observations.front().region.complete_frame);
  EXPECT_LT(r.observations.front().normal_error_rad,0.);
}
TEST(UnifiedPassageObservation, MultipleNearbyFullFramesAndWrongSourceFailClosed) {
  auto a=assessment();auto s=state_for(a);auto b=batch(a);b.detections.push_back(b.detections[0]);
  auto c=converted(b,s);
  EXPECT_EQ(merge_passage_observations(a,c,s).status,PassageObservationStatus::Ambiguous);
  a.source_frame_index=2;
  EXPECT_EQ(merge_passage_observations(a,c,s).status,PassageObservationStatus::InvalidInput);
}
TEST(UnifiedPassageObservation, WeakOrUnavailableFullProductDoesNotEraseValidPartialEvidence) {
  auto a=assessment();auto s=state_for(a);auto b=batch(a);
  b.detections[0].detection_quality=.1;
  auto weak=converted(b,s);ASSERT_TRUE(weak.accepted());
  auto r=merge_passage_observations(a,weak,s);
  ASSERT_EQ(r.observations.size(),1U);EXPECT_EQ(r.observations[0].source_mask,2);
  b.valid_depth_fraction=0.;auto unavailable=converted(b,s);ASSERT_FALSE(unavailable.accepted());
  r=merge_passage_observations(a,unavailable,s);
  ASSERT_EQ(r.status,PassageObservationStatus::Accepted);
  ASSERT_EQ(r.observations.size(),1U);EXPECT_EQ(r.observations[0].source_mask,2);
}
TEST(UnifiedPassageObservation, SameCameraEventAllowsIndependentProducerCounters) {
  auto a=assessment();a.source_frame_index=98;
  auto partial_state=state_for(a);
  auto full_identity=a;full_identity.source_frame_index=100;
  auto full_state=state_for(full_identity);
  auto c=converted(batch(full_identity),full_state);
  ASSERT_TRUE(c.accepted());
  auto result=merge_passage_observations(a,c,partial_state);
  ASSERT_EQ(result.status,PassageObservationStatus::Accepted);
  ASSERT_EQ(result.observations.size(),1U);
  EXPECT_EQ(result.observations[0].source_mask,3);
  EXPECT_EQ(a.source_frame_index,98U);
  EXPECT_EQ(c.source_frame_index(),100U);
  EXPECT_EQ(result.observations[0].full_source.source_frame_index,100U);
}
TEST(UnifiedPassageObservation,FullSourceKeepsItsOwnPlaneWhenPartialPlaneDiffers) {
  auto a=assessment();auto s=state_for(a);auto c=converted(batch(a),s);
  a.plane_pose.position.z+=.04;
  a.target_point.z+=.04;a.preferred_point.z+=.04;
  for(auto& p:a.feasible_polygon)p.z+=.04;
  const auto r=merge_passage_observations(a,c,s);
  ASSERT_EQ(r.status,PassageObservationStatus::Accepted);
  ASSERT_EQ(r.observations.size(),1U);
  const auto& e=r.observations[0];
  EXPECT_NEAR(e.region.center.z(),2.04,1e-12);
  EXPECT_EQ(e.full_source.version,1);
  EXPECT_DOUBLE_EQ(e.full_source.plane_pose.position.z,2.);
  EXPECT_GT(e.full_source.normal_error_rad,0.);
  EXPECT_LT(e.normal_error_rad,0.);
  for(const auto& p:e.full_source.opening_region)EXPECT_DOUBLE_EQ(p.z,2.);
}
TEST(UnifiedPassageObservation, DifferentCameraEventsCannotBeJoinedEvenWithSameCounter) {
  auto a=assessment();auto s=state_for(a);
  auto other=a;other.header.stamp.nanosec=1;
  auto other_state=state_for(other);
  auto c=converted(batch(other),other_state);
  ASSERT_TRUE(c.accepted());
  EXPECT_EQ(merge_passage_observations(a,c,s).status,PassageObservationStatus::InvalidInput);
}
TEST(UnifiedPassageObservation, BindsTransformByExactEventWithoutChangingEitherProducerCounter) {
  auto a=assessment();a.source_frame_index=98;auto s=state_for(a);
  auto b=batch(a);b.source_frame_index=100;
  auto transform=full_passage_event_transform(b,s);
  ASSERT_TRUE(transform);EXPECT_EQ(transform->source_frame_index,100U);
  EXPECT_EQ(s.source_frame_index(),98U);EXPECT_EQ(b.source_frame_index,100U);
  EXPECT_EQ(transform->target_from_source,s.global_from_camera().target_from_source);
  b.header.stamp.nanosec+=1;EXPECT_FALSE(full_passage_event_transform(b,s));
  b.header=a.header;b.header.frame_id="other_camera";EXPECT_FALSE(full_passage_event_transform(b,s));
  b.header=a.header;auto moved=std::move(s);EXPECT_FALSE(full_passage_event_transform(b,s));
  EXPECT_TRUE(full_passage_event_transform(b,moved));
}

using P=racing_interfaces::msg::PartialPassageAssessmentBatch;
A absence(A a) {
  a.status=A::STATUS_NO_REGION;a.region_candidate_count=0;a.feasible_polygon.clear();
  a.plane_pose=geometry_msgs::msg::Pose();a.plane_pose.orientation.w=0.;
  a.target_point=geometry_msgs::msg::Point();a.preferred_point=geometry_msgs::msg::Point();return a;
}
A shifted(A a,double dz) {
  a.plane_pose.position.z+=dz;a.target_point.z+=dz;a.preferred_point.z+=dz;
  for(auto& p:a.feasible_polygon)p.z+=dz;return a;
}
P partial_batch(std::vector<A> regions) {
  P p;p.context=absence(regions.empty()?assessment():regions.front());
  p.region_candidate_count=regions.size();p.regions.assign(regions.begin(),regions.end());return p;
}
TEST(UnifiedPassageObservation,TwoPartialRectanglesSurviveBatchIngressWithTheirOwnTargets) {
  auto a=assessment(),b=shifted(a,2.);a.target_point.x=.2;b.target_point.x=-.2;
  auto p=partial_batch({a,b});auto s=state_for(a);auto detections=batch(a);detections.detections.clear();
  auto r=merge_passage_observations(p,converted(detections,s),s);
  ASSERT_EQ(r.status,PassageObservationStatus::Accepted);ASSERT_EQ(r.observations.size(),2U);
  EXPECT_DOUBLE_EQ(r.observations[0].region.target.x(),.2);
  EXPECT_DOUBLE_EQ(r.observations[1].region.target.x(),-.2);
  for(const auto& e:r.observations) {EXPECT_EQ(e.source_mask,2);EXPECT_FALSE(e.region.complete_frame);}
}
TEST(UnifiedPassageObservation,EachPartialMergesWithOnlyItsMatchingCompleteGate) {
  auto a=assessment(),b=shifted(a,2.);auto p=partial_batch({a,b});auto s=state_for(a);
  auto detections=batch(a);detections.detections.push_back(batch(b).detections.front());
  auto r=merge_passage_observations(p,converted(detections,s),s);
  ASSERT_EQ(r.status,PassageObservationStatus::Accepted);ASSERT_EQ(r.observations.size(),2U);
  for(size_t i=0;i<2;++i) {
    EXPECT_EQ(r.observations[i].source_mask,3);
    EXPECT_EQ(r.observations[i].full_source.version,1);
    EXPECT_DOUBLE_EQ(r.observations[i].full_source.plane_pose.position.z,2.+2.*i);
    EXPECT_TRUE(valid_full_passage_source(r.observations[i]));
  }
}
TEST(UnifiedPassageObservation,PartialBatchRejectsMixedEventsProfilesCountsAndDuplicateRegions) {
  auto a=assessment(),b=shifted(a,2.);auto s=state_for(a);
  auto detections=batch(a);detections.detections.clear();auto c=converted(detections,s);
  for(int fault=0;fault<7;++fault) {
    auto p=partial_batch({a,b});
    if(fault==0)p.regions[1].header.stamp.nanosec++;
    if(fault==1)p.regions[1].source_frame_index++;
    if(fault==2)p.regions[1].target_epoch++;
    if(fault==3)p.regions[1].assumed_pose_error_m+=.001;
    if(fault==4)p.region_candidate_count++;
    if(fault==5)p.context.status=A::STATUS_STALE;
    if(fault==6)p.regions[1]=p.regions[0];
    const auto r=merge_passage_observations(p,c,s);
    EXPECT_NE(r.status,PassageObservationStatus::Accepted)<<fault;EXPECT_TRUE(r.observations.empty());
  }
}
TEST(UnifiedPassageObservation,EmptyPartialBatchStillAdmitsFullObservations) {
  auto p=partial_batch({});auto s=state_for(p.context);
  const auto r=merge_passage_observations(p,converted(batch(assessment()),s),s);
  ASSERT_EQ(r.status,PassageObservationStatus::Accepted);ASSERT_EQ(r.observations.size(),1U);
  EXPECT_EQ(r.observations[0].source_mask,1);
}

TEST(UnifiedPassageObservation,TwoCurrentPartialUpdatesRetainTheirOwnHistoricalFullSource) {
  UnifiedPassageStore store;store.reset(1);PassageStoreResult records;
  for(uint32_t i=1;i<=4;++i) {
    auto a=assessment();a.source_frame_index=i;a.header.stamp.nanosec=i*100000000;
    auto b=shifted(a,2.);auto state=state_for(a);auto full=batch(a);
    full.detections.push_back(batch(b).detections.front());
    auto partial=partial_batch({});partial.context=absence(a);
    if(i==4) {
      full.detections.clear();a.target_point.x=.2;b.target_point.x=-.2;
      partial=partial_batch({a,b});
    }
    auto merged=merge_passage_observations(partial,converted(full,state),state);
    ASSERT_EQ(merged.status,PassageObservationStatus::Accepted);
    records=store.observe(state.world_header(),i,1,merged.observations,Eigen::Vector3d::Zero(),
      10.+i*.1,i*.1,1,{1,1});
  }
  ASSERT_EQ(records.prefix.size(),2U);
  for(size_t i=0;i<2;++i) {
    const auto& g=records.prefix[i];EXPECT_EQ(g.support_samples,4U);
    EXPECT_EQ(g.evidence.source_mask,2);EXPECT_EQ(g.evidence.full_source.version,2);
    EXPECT_EQ(g.evidence.full_source.header.stamp.nanosec,300000000U);
    EXPECT_EQ(g.evidence.region.header.stamp.nanosec,400000000U);
    EXPECT_DOUBLE_EQ(g.evidence.full_source.plane_pose.position.z,2.+2.*i);
    EXPECT_DOUBLE_EQ(g.evidence.region.target.x(),i?-.2:.2);
    EXPECT_TRUE(valid_full_passage_source(g.evidence));
  }
}
TEST(UnifiedPassageObservation,TwoSeparatedPartialRegionsCannotShareOneFullObservation) {
  auto a=assessment(),b=a;
  const auto dx=[](A& x,double offset) {
    x.plane_pose.position.x+=offset;x.target_point.x+=offset;x.preferred_point.x+=offset;
    for(auto& v:x.feasible_polygon)v.x+=offset;
  };
  dx(a,-.2);dx(b,.2);auto s=state_for(a);
  auto r=merge_passage_observations(partial_batch({a,b}),converted(batch(assessment()),s),s);
  EXPECT_EQ(r.status,PassageObservationStatus::Ambiguous);EXPECT_TRUE(r.observations.empty());
}
} // namespace
