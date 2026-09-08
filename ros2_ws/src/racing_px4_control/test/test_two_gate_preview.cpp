#include <gtest/gtest.h>
#include "racing_px4_control/two_gate_preview.hpp"
#include <cmath>
#include <limits>
#include <fstream>
using namespace racing_px4_control;
namespace {
std::array<PlannerObservation,2> gates() {
  std::array<PlannerObservation,2> g;
  for(int i=0;i<2;++i) {g[i].track_id=i+1;g[i].epoch=i;g[i].source_time_s=10.;
    g[i].complete_frame=true;g[i].normal={-1.,0.,0.};}
  g[0].target={1.35,0.,-1.1};g[1].target={3.25,.3,-1.65};return g;
}
PlannerCrossingPolicy limits() {
  PlannerCrossingPolicy p;p.allow_controller_aligned_trial=true;p.cross_track_feedback=true;
  p.maximum_speed_m_s=1.;p.maximum_acceleration_m_s2=1.5;p.post_distance_m=.8;
  p.maximum_duration_s=20.;return p;
}
}
TEST(TwoGatePreview, HigherNextGateIsPassedWithoutStoppingAtIntermediateGate) {
  racing_planning::TrajectoryState start;start.position={0.,0.,-1.1};
  const auto g=gates();auto r=build_two_gate_preview(g,start,0.,10.05,limits());
  ASSERT_TRUE(r.witness)<<r.reason;
  ASSERT_LT(r.gate_times_s[0],r.gate_times_s[1]);
  for(int i=0;i<2;++i) {
    auto p=r.witness->trajectory().sample_at(r.gate_times_s[i]);ASSERT_TRUE(p);
    for(int j=0;j<3;++j) EXPECT_NEAR(p->translation.position[j],g[i].target[j],1e-7);
    EXPECT_GT(p->translation.velocity[0],.3);
  }
  const auto& w=*r.witness;
  EXPECT_LE(w.bounds().maximum_returned_velocity_field_norm_m_s,.8);
  EXPECT_LE(w.bounds().maximum_returned_acceleration_field_norm_m_s2,1.);
  auto end=w.trajectory().sample_at(w.trajectory().duration_s());ASSERT_TRUE(end);
  EXPECT_NEAR(end->translation.velocity[0],0.,1e-7);
}

#include "racing_px4_control/forward_gate_preview_tracker.hpp"
TEST(ForwardGatePreviewTracker, FourConsistentImagesConfirmAndSingleOrRepeatedImageCannot) {
  ForwardGatePreviewTracker tracker;
  PreviewDetection d;d.gate=gates()[1];d.shape=1;d.quality=.8;
  tracker.observe(0,gates()[0].target,0.,10.,10.05,{d});
  EXPECT_FALSE(tracker.confirmed(10.05));
  for(int i=0;i<6;++i) tracker.observe(0,gates()[0].target,0.,10.,10.05,{d});
  EXPECT_FALSE(tracker.confirmed(10.05));
  for(double t:{10.2,10.4,10.5}) tracker.observe(0,gates()[0].target,0.,t,t+.05,{d});
  ASSERT_TRUE(tracker.confirmed(10.55));
  EXPECT_EQ(tracker.confirmed(10.55)->epoch,1U);
  EXPECT_FALSE(tracker.confirmed(11.31));
}

TEST(TwoGatePreview, RejectsStaleDuplicateReverseTurnAndLateStart) {
  racing_planning::TrajectoryState s;s.position={0.,0.,-1.1};
  for(int bad=0;bad<7;++bad) {
    auto g=gates();auto p=limits();auto start=s;
    if(bad==0)g[1].source_time_s=9.;
    if(bad==1)g[1].track_id=g[0].track_id;
    if(bad==2)g[1].epoch=0;
    if(bad==3)g[1].normal={0.,1.,0.};
    if(bad==4)start.position={1.4,0.,-1.1};
    if(bad==5)g[1].target[0]=.1;
    if(bad==6)g[1].target[2]=std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(build_two_gate_preview(g,start,0.,10.05,p).witness)<<bad;
  }
}
TEST(TwoGatePreview, MatchesMovingStartPvaAndKeepsSpeedBudget) {
  racing_planning::TrajectoryState s;s.position={0.,0.,-1.1};s.velocity={.5,0.,0.};s.acceleration={.05,0.,0.};
  auto r=build_two_gate_preview(gates(),s,0.,10.05,limits());ASSERT_TRUE(r.witness)<<r.reason;
  const auto a=r.witness->trajectory().sample_at(0.);ASSERT_TRUE(a);
  for(int i=0;i<3;++i) {EXPECT_NEAR(a->translation.position[i],s.position[i],1e-7);
    EXPECT_NEAR(a->translation.velocity[i],s.velocity[i],1e-7);EXPECT_NEAR(a->translation.acceleration[i],s.acceleration[i],1e-7);}
}
TEST(ForwardGatePreviewTracker, RejectsAmbiguousPartialWrongShapeAndConflictingFrames) {
  for(int bad=0;bad<5;++bad) {
    ForwardGatePreviewTracker tr;PreviewDetection d;d.gate=gates()[1];d.shape=1;d.quality=.8;
    for(double t:{10.,10.2,10.4,10.5}) {
      auto v=d;std::vector<PreviewDetection> batch;
      if(bad==0)v.partial=true;
      if(bad==1)v.shape=2;
      if(bad==2)v.quality=.4;
      if(bad==3 && t>10.3)v.gate.target[2]+=.4;
      batch.push_back(v);if(bad==4)batch.push_back(v);
      tr.observe(0,gates()[0].target,0.,t,t+.05,batch);
    }
    EXPECT_FALSE(tr.confirmed(10.55))<<bad;
  }
}
TEST(ForwardGatePreviewTracker, EpochAndLocalizationResetDiscardOldEvidence) {
  ForwardGatePreviewTracker tr;PreviewDetection d;d.gate=gates()[1];d.shape=1;d.quality=.8;
  for(double t:{10.,10.2,10.4,10.5})tr.observe(0,gates()[0].target,0.,t,t+.05,{d});
  ASSERT_TRUE(tr.confirmed(10.55));
  tr.reset(10.6);tr.observe(0,gates()[0].target,0.,10.5,10.61,{d});EXPECT_FALSE(tr.confirmed(10.61));
  tr.observe(1,gates()[0].target,0.,10.62,10.63,{d});EXPECT_FALSE(tr.confirmed(10.63));
}

TEST(TwoGatePreview, RotatedCourseStillBuildsWithSameSpeedAndAccelerationLimits) {
  auto g=gates();const double yaw=1.48,c=std::cos(yaw),s=std::sin(yaw);
  auto rotate=[&](std::array<double,3>& a) {const auto old=a;a[0]=c*old[0]-s*old[1];a[1]=s*old[0]+c*old[1];};
  for(auto& gate:g) {rotate(gate.target);rotate(gate.normal);}
  racing_planning::TrajectoryState start;start.position={0.,0.,-1.1};
  auto r=build_two_gate_preview(g,start,yaw,10.05,limits());ASSERT_TRUE(r.witness)<<r.reason;
  EXPECT_LE(r.witness->bounds().maximum_returned_velocity_field_norm_m_s,.8);
  EXPECT_LE(r.witness->bounds().maximum_returned_acceleration_field_norm_m_s2,1.);
}
TEST(ForwardGatePreviewTracker, NewConflictInvalidatesRecentlyConfirmedGateEvenAfterWindowGap) {
  ForwardGatePreviewTracker tr;PreviewDetection d;d.gate=gates()[1];d.shape=1;d.quality=.8;
  for(double t:{10.,10.2,10.4,10.5})tr.observe(0,gates()[0].target,0.,t,t+.05,{d});
  ASSERT_TRUE(tr.confirmed(10.55));
  d.gate.target[2]+=.5;
  tr.observe(0,gates()[0].target,0.,11.15,11.16,{d});
  EXPECT_FALSE(tr.confirmed(11.16));
}

TEST(ForwardGatePreviewTracker, RecordedFramesConfirmOnlyAfterFirstGatePlaneAndBeforeClearance) {
  std::ifstream in(RACING_PREVIEW_TEST_DATA);ASSERT_TRUE(in);
  std::array<double,3> center,normal,start;double yaw,clear_time;
  for(auto& x:center)in>>x;for(auto& x:normal)in>>x;in>>yaw;for(auto& x:start)in>>x;in>>clear_time;
  ForwardGatePreviewTracker tracker;double source,now;std::size_t count;bool confirmed=false;
  while(in>>source>>now>>count) {
    ASSERT_LE(count,32U);std::array<double,3> pos;for(auto& x:pos)in>>x;
    std::vector<PreviewDetection> batch(count);
    for(auto& d:batch) {in>>d.shape>>d.quality>>d.partial;
      for(auto& x:d.gate.target)in>>x;for(auto& x:d.gate.normal)in>>x;d.gate.complete_frame=!d.partial;}
    ASSERT_TRUE(in);tracker.observe(0,center,yaw,source,now,batch);
    if(auto gate=tracker.confirmed(now)) {
      EXPECT_NEAR(now,1788859834.8048558,1e-5);
      double remaining=0.;for(int i=0;i<3;++i)remaining+=(center[i]-pos[i])*(-normal[i]);
      EXPECT_LT(remaining,0.);EXPECT_NEAR(clear_time-now,.3642139435,1e-5);
      EXPECT_EQ(gate->epoch,1U);confirmed=true;break;
    }
  }
  EXPECT_TRUE(confirmed);
}
