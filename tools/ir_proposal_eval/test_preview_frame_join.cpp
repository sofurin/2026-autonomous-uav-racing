#include "preview_frame_join.hpp"
#include <gtest/gtest.h>
using namespace ir_preview;
constexpr int64_t S=1000000000;
Batch baseline(int64_t t) {Batch b;b.header.stamp.sec=t/S;b.header.stamp.nanosec=t%S;
 b.header.frame_id="camera_depth_optical_frame";b.source_image_width=848;b.source_image_height=480;
 b.roi.width=848;b.roi.height=480;b.is_full_frame=true;b.evaluated_shape_mask=3;b.valid_depth_fraction=.5;
 return b;}
Gate circle(double x) {Gate d;d.shape=2;d.pose.position.x=x;d.pose.position.z=2.;
 d.pose.orientation.x=1.;d.pose.orientation.w=0.;d.geometry_confidence=.8;d.detection_quality=.8;
 d.measured_ring_radius_m=.5;d.nominal_opening_radius_m=.5;d.plane_rms_m=.01;return d;}
Batch extra(int64_t t) {auto b=baseline(t);b.is_truncated=true;b.detections.push_back(circle(1.));return b;}
TEST(PreviewJoin, ExactSourceAndSingleDeliveryForEitherArrivalOrder) {
 for(bool ir_first:{true,false}){FrameJoin j;j.reset(S);
  auto b=baseline(2*S),e=extra(2*S);
  if(ir_first)j.supplement(e,2*S+10000000);else j.baseline(b,2*S+10000000);
  if(ir_first)j.baseline(b,2*S+12000000);else j.supplement(e,2*S+12000000);
  auto out=j.drain(2*S+12000000);ASSERT_EQ(out.size(),1u);ASSERT_EQ(out[0].detections.size(),1u);
  EXPECT_EQ(out[0].header,b.header);EXPECT_EQ(out[0].source_frame_index,b.source_frame_index);
  j.baseline(b,2*S+15000000);j.supplement(e,2*S+15000000);EXPECT_TRUE(j.drain(2*S+50000000).empty());
 }}
TEST(PreviewJoin, MissingLateOrMismatchedIrFallsBackWithoutReplay) {
 FrameJoin j;j.reset(S);auto b=baseline(2*S);b.detections.push_back(circle(-1));
 j.baseline(b,2*S+10000000);j.supplement(extra(2*S+1),2*S+12000000);
 EXPECT_TRUE(j.drain(2*S+29999999).empty());
 auto out=j.drain(2*S+30000000);ASSERT_EQ(out.size(),1u);EXPECT_EQ(out[0],b);
 j.supplement(extra(2*S),2*S+31000000);EXPECT_TRUE(j.drain(2*S+40000000).empty());
}
TEST(PreviewJoin, PreservesBaselineAndRejectsDuplicatesConflictsAndInvalidGeometry) {
 FrameJoin j;j.reset(S);auto b=baseline(2*S);b.detections.push_back(circle(1.));
 auto e=extra(2*S);auto bad=circle(3.);bad.is_partial=true;e.detections.push_back(bad);
 bad=circle(4.);bad.pose.orientation.x=0.;e.detections.push_back(bad);
 e.detections.push_back(circle(2.));e.detections.push_back(circle(2.01));
 j.baseline(b,2*S);j.supplement(e,2*S);auto out=j.drain(2*S);
 ASSERT_EQ(out.size(),1u);ASSERT_EQ(out[0].detections.size(),2u);EXPECT_EQ(out[0].detections[0],b.detections[0]);
 EXPECT_DOUBLE_EQ(out[0].detections[1].pose.position.x,2.);
}
TEST(PreviewJoin, EpochClockAndResetBoundariesCannotReusePendingEvidence) {
 FrameJoin j;j.reset(S);j.supplement(extra(2*S),2*S+10000000);j.reset(2*S+15000000);
 j.baseline(baseline(2*S),2*S+20000000);EXPECT_TRUE(j.drain(2*S+50000000).empty());
 j.baseline(baseline(3*S),3*S);j.reset(S);EXPECT_TRUE(j.drain(S).empty());
 j.baseline(baseline(2*S),2*S);j.supplement(extra(2*S),2*S);EXPECT_EQ(j.drain(2*S).size(),1u);
}
TEST(PreviewJoin, NeverConvertsUnknownOrIncompleteBaselineToNegativeEvidence) {
 for(int mode=0;mode<3;++mode){FrameJoin j;j.reset(S);auto b=baseline(2*S);
  if(mode==0)b.is_truncated=true;if(mode==1)b.status_flags=1;if(mode==2)b.is_full_frame=false;
  j.baseline(b,2*S);j.supplement(extra(2*S),2*S);auto out=j.drain(2*S+20000000);
  ASSERT_EQ(out.size(),1u);EXPECT_EQ(out[0],b);
 }}
TEST(PreviewJoin, OrderedBoundedAndStaleOutputIsDropped) {
 FrameJoin j;j.reset(S);j.baseline(baseline(2*S),2*S);j.baseline(baseline(2*S+10000000),2*S+10000000);
 j.supplement(extra(2*S+10000000),2*S+11000000);EXPECT_TRUE(j.drain(2*S+11000000).empty());
 auto out=j.drain(2*S+20000000);ASSERT_EQ(out.size(),2u);
 EXPECT_LT(stamp(out[0]),stamp(out[1]));
 j.baseline(baseline(3*S),3*S);EXPECT_TRUE(j.drain(3*S+150000001).empty());
}

TEST(PreviewJoin, LateSupplementCannotBeatAnOverdueTimer) {
 FrameJoin j;j.reset(S);auto b=baseline(2*S);j.baseline(b,2*S);
 // Executor was delayed; the supplement callback runs before the overdue timer.
 j.supplement(extra(2*S),2*S+25000000);auto out=j.drain(2*S+25000000);
 ASSERT_EQ(out.size(),1u);EXPECT_EQ(out[0],b);
}

TEST(PreviewJoin, NearlyExpiredBaselineIsNotHeldUntilItBecomesStale) {
 FrameJoin j;j.reset(S);auto b=baseline(2*S);j.baseline(b,2*S+140000000);
 auto out=j.drain(2*S+140000000);ASSERT_EQ(out.size(),1u);EXPECT_EQ(out[0],b);
}
