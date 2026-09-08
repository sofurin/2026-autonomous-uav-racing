#include <gtest/gtest.h>
#include "racing_px4_control/two_gate_preview.hpp"
#include <cmath>
#include <limits>
#include <fstream>
#include "racing_px4_control/stopping_tail_preview.hpp"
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

TEST(ForwardGatePreviewTracker, HighRateImagesRetainEnoughTimeSpanToConfirm) {
  ForwardGatePreviewTracker tracker;
  PreviewDetection d;d.gate=gates()[1];d.shape=1;d.quality=.8;
  for(int i=0;i<55;++i) {double t=10.+i*.01;tracker.observe(0,gates()[0].target,0.,t,t+.005,{d});}
  EXPECT_TRUE(tracker.confirmed(10.55));
}

// 20:30:32 bag: four complete second-gate observations before first clearance.
// Geometry is reconstructed on the source-time local optical convention.
TEST(ForwardGatePreviewTracker, RecordedShortConsistentWindowConfirmsBeforeClearance) {
  ForwardGatePreviewTracker tracker;
  const std::array<double,3> center{-.15,1.4,-1.2};
  const double yaw=1.67;
  const double times[]{0.,.1000531,.1667552,.2001062};
  const std::array<double,3> targets[]{
    {-.4315958035,3.2462340790,-1.7538122171},
    {-.4258320775,3.2282481721,-1.7453742419},
    {-.4429482761,3.2206590950,-1.7167339085},
    {-.4358011044,3.2370097064,-1.6907155774}};
  const std::array<double,3> normals[]{
    {.0975795397,-.9843943201,.1464447197},
    {.1092993257,-.9811906852,.1591178703},
    {.0925502065,-.9856403665,.1412357154},
    {.1017257365,-.9891460478,.1060281599}};
  for(int i=0;i<4;++i) {
    PreviewDetection d;d.shape=1;d.quality=.8;d.gate.complete_frame=true;
    d.gate.target=targets[i];d.gate.normal=normals[i];
    tracker.observe(0,center,yaw,10.+times[i],10.+times[i]+.02,{d});
    if(i<3) EXPECT_FALSE(tracker.confirmed(10.+times[i]+.02));
  }
  const auto confirmed=tracker.confirmed(10.2201062);ASSERT_TRUE(confirmed);
  EXPECT_NEAR(confirmed->source_time_s,10.2001062,1e-8);
  EXPECT_EQ(confirmed->epoch,1U);
  EXPECT_FALSE(confirmed->error_region_checked); // No fabricated aperture proof.
}

TEST(ForwardGatePreviewTracker, FastWindowRequiresTighterGeometryAndRealTimeSpan) {
  for(int bad=0;bad<5;++bad) {
    ForwardGatePreviewTracker tracker;
    PreviewDetection d;d.shape=1;d.quality=.8;d.gate=gates()[1];
    for(int i=0;i<4;++i) {
      auto v=d;double t=10.+i*.07;
      if(bad==0 && i==3)v.gate.target[2]+=.09;
      if(bad==1 && i==3)v.gate.normal={-std::cos(.12),std::sin(.12),0.};
      if(bad==2)t=10.+i*.06;
      if(bad==3 && i==3)t=10.+2*.07;
      if(bad==4)v.partial=true;
      tracker.observe(0,gates()[0].target,0.,t,t+.01,{v});
    }
    EXPECT_FALSE(tracker.confirmed(10.23))<<bad;
  }
}

TEST(ForwardGatePreviewTracker, NoisierGeometryStillUsesOriginalLongWindow) {
  ForwardGatePreviewTracker tracker;
  PreviewDetection d;d.shape=1;d.quality=.8;d.gate=gates()[1];
  for(int i=0;i<4;++i) {
    auto v=d;if(i%2)v.gate.target[2]+=.09;
    const double t=10.+i*.07;
    tracker.observe(0,gates()[0].target,0.,t,t+.01,{v});
  }
  EXPECT_FALSE(tracker.confirmed(10.23));
  tracker.observe(0,gates()[0].target,0.,10.41,10.42,{d});
  EXPECT_TRUE(tracker.confirmed(10.42));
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

TEST(StoppingTailPreview, PreservesActivePrefixAndMatchesMovingSeamToHigherGate) {
  auto g=gates();auto p=limits();
  racing_planning::TrajectoryState start;start.position={0.,0.,-1.1};
  ControllerCrossingEnvelope ref;ref.center=g[0].target;ref.direction={1.,0.,0.};
  ref.terminal={2.15,0.,-1.1};
  auto active=build_planner_crossing(g[0],start,0.,0,10.05,p,&ref);ASSERT_TRUE(active.witness);
  const auto& path=active.witness->trajectory();double seam=0.;
  while(seam<path.duration_s() && path.sample_at(seam)->translation.position[0]<1.62)seam+=.01;
  const auto before=path.sample_at(seam);ASSERT_TRUE(before);
  auto tail=prepare_stopping_tail_preview(*active.witness,g[0],g[1],seam-.4,.4,10.05,p);
  ASSERT_TRUE(tail.witness)<<tail.reason;
  auto after=tail.witness->trajectory().sample_at(0.);ASSERT_TRUE(after);
  for(int i=0;i<3;++i) {
    EXPECT_NEAR(after->translation.position[i],before->translation.position[i],1e-7);
    EXPECT_NEAR(after->translation.velocity[i],before->translation.velocity[i],1e-7);
    EXPECT_NEAR(after->translation.acceleration[i],before->translation.acceleration[i],1e-7);
  }
  EXPECT_GT(std::hypot(after->translation.velocity[0],after->translation.velocity[1],after->translation.velocity[2]),.3);
  EXPECT_FALSE(tail.observation_fresh_at_seam);
  EXPECT_NEAR(tail.observation_age_at_seam_s,.45,1e-7);
  EXPECT_EQ(path.sample_at(seam)->translation.position,before->translation.position);
}

TEST(StoppingTailPreview, RejectsUnclearedStoppedStaleWrongEpochAndInvalidLead) {
  auto g=gates();auto p=limits();
  racing_planning::TrajectoryState start;start.position={0.,0.,-1.1};
  ControllerCrossingEnvelope ref;ref.center=g[0].target;ref.direction={1.,0.,0.};ref.terminal={2.15,0.,-1.1};
  auto active=build_planner_crossing(g[0],start,0.,0,10.05,p,&ref);ASSERT_TRUE(active.witness);
  const auto& path=active.witness->trajectory();double seam=0.;
  while(seam<path.duration_s() && path.sample_at(seam)->translation.position[0]<1.62)seam+=.01;
  for(int bad=0;bad<8;++bad) {
    auto next=g[1];double elapsed=seam-.05,lead=.05;
    if(bad==0)elapsed=0.;
    if(bad==1)elapsed=path.duration_s()-.05;
    if(bad==2)next.source_time_s=9.;
    if(bad==3)next.epoch=0;
    if(bad==4)lead=0.;
    if(bad==5)lead=.7;
    if(bad==6)elapsed=std::numeric_limits<double>::quiet_NaN();
    if(bad==7)next.target[2]-=2.;
    EXPECT_FALSE(prepare_stopping_tail_preview(*active.witness,g[0],next,elapsed,lead,10.05,p).witness)<<bad;
  }
  auto ready=prepare_stopping_tail_preview(*active.witness,g[0],g[1],seam-.05,.05,10.05,p);
  ASSERT_TRUE(ready.witness)<<ready.reason;EXPECT_TRUE(ready.observation_fresh_at_seam);
  for(const auto& point:ready.witness->trajectory().translation_control_points_m())EXPECT_GE(point[0],1.60-1e-9);
}

TEST(StoppingTailPreview, RecordedReferenceCanBePlannedEarlyButItsObservationExpiresBeforeSeam) {
  std::ifstream in(RACING_PREVIEW_TEST_DATA);ASSERT_TRUE(in);
  std::array<double,3> center,normal,start;double yaw,clear_time;
  for(auto& x:center)in>>x;for(auto& x:normal)in>>x;in>>yaw;for(auto& x:start)in>>x;in>>clear_time;
  ForwardGatePreviewTracker tracker;std::optional<PlannerObservation> next;
  double source,now;std::size_t count;
  while(in>>source>>now>>count) {
    ASSERT_LE(count,32U);std::array<double,3> position;for(auto& x:position)in>>x;
    std::vector<PreviewDetection> batch(count);
    for(auto& d:batch) {in>>d.shape>>d.quality>>d.partial;
      for(auto& x:d.gate.target)in>>x;for(auto& x:d.gate.normal)in>>x;d.gate.complete_frame=!d.partial;}
    ASSERT_TRUE(in);tracker.observe(0,center,yaw,source,now,batch);
    next=tracker.confirmed(now);if(next)break;
  }
  ASSERT_TRUE(next);
  const std::string fixture=RACING_PREVIEW_TEST_DATA;
  std::ifstream ref(fixture.substr(0,fixture.find_last_of('/'))+"/tail_1728_reference.txt");
  double prepare_time,seam_time; racing_planning::TrajectoryState state;
  ref>>prepare_time>>seam_time;
  for(auto& x:state.position)ref>>x;for(auto& x:state.velocity)ref>>x;
  for(auto& x:state.acceleration)ref>>x;ref>>yaw;ASSERT_TRUE(ref);
  auto r=build_forward_gate_preview(*next,state,yaw,prepare_time,limits());ASSERT_TRUE(r.witness)<<r.reason;
  const auto seam=r.witness->trajectory().sample_at(0.);ASSERT_TRUE(seam);
  for(int i=0;i<3;++i) {
    EXPECT_NEAR(seam->translation.position[i],state.position[i],1e-7);
    EXPECT_NEAR(seam->translation.velocity[i],state.velocity[i],1e-7);
    EXPECT_NEAR(seam->translation.acceleration[i],state.acceleration[i],1e-7);
  }
  EXPECT_LE(r.witness->bounds().maximum_returned_velocity_field_norm_m_s,.8);
  EXPECT_LE(r.witness->bounds().maximum_returned_acceleration_field_norm_m_s2,1.);
  EXPECT_LT(r.witness->trajectory().duration_s(),6.);
  EXPECT_GT(seam_time-next->source_time_s,limits().maximum_age_s);
  EXPECT_FALSE(build_forward_gate_preview(*next,state,yaw,seam_time,limits()).witness);
}
