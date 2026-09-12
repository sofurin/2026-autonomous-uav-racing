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
TEST(ForwardGatePreviewTracker, TwoBriefViewsAllowApproachButCannotConfirmPassage) {
  ForwardGatePreviewTracker tracker;
  PreviewDetection d;d.gate=gates()[1];d.shape=1;d.quality=.8;
  tracker.observe(0,gates()[0].target,0.,10.,10.02,{d});
  EXPECT_FALSE(tracker.approach_candidate(10.02));
  tracker.observe(0,gates()[0].target,0.,10.033,10.05,{d});
  ASSERT_TRUE(tracker.approach_candidate(10.05));
  EXPECT_FALSE(tracker.confirmed(10.05));
  const auto id=tracker.approach_candidate(10.05)->track_id;
  EXPECT_NE(id,0U);
  EXPECT_FALSE(tracker.approach_candidate(10.84));
  d.gate.target[1]+=.3;
  tracker.observe(0,gates()[0].target,0.,10.10,10.12,{d});
  EXPECT_FALSE(tracker.approach_candidate(10.12));
}

TEST(CandidateGateApproach, StopsBeforeNextGateWithOriginalPvaAndDynamics) {
  const auto g=gates();
  racing_planning::TrajectoryState start;
  start.position={1.70,0.,-1.10};start.velocity={.65,0.,0.};start.acceleration={-.30,0.,0.};
  auto next=g[1];next.target[1]=.10;
  const auto result=build_candidate_gate_approach(g[0],next,start,0.,10.05,limits());
  ASSERT_TRUE(result.witness)<<result.reason;
  const auto& trajectory=result.witness->trajectory();
  auto first=trajectory.sample_at(0.),last=trajectory.sample_at(trajectory.duration_s());
  ASSERT_TRUE(first);ASSERT_TRUE(last);
  for(int i=0;i<3;++i) {
    EXPECT_NEAR(first->translation.position[i],start.position[i],1e-7);
    EXPECT_NEAR(first->translation.velocity[i],start.velocity[i],1e-7);
    EXPECT_NEAR(first->translation.acceleration[i],start.acceleration[i],1e-7);
    EXPECT_NEAR(last->translation.velocity[i],0.,1e-7);
    EXPECT_NEAR(last->translation.acceleration[i],0.,1e-7);
  }
  EXPECT_NEAR(last->translation.position[2],next.target[2],1e-7);
  EXPECT_NEAR(last->translation.position[0],next.target[0]-.90,1e-7);
  for(const auto& cp:trajectory.translation_control_points_m()) {
    EXPECT_GE(cp[0],g[0].target[0]+.25-1e-7);
    EXPECT_LE(cp[0],next.target[0]-.90+1e-7);
  }
  EXPECT_LE(result.witness->bounds().maximum_returned_velocity_field_norm_m_s,.8);
  EXPECT_LE(result.witness->bounds().maximum_returned_acceleration_field_norm_m_s2,1.);
}

TEST(CandidateGateApproach, CannotUseStaleCueOrStartInsideCandidateStandoff) {
  const auto g=gates();racing_planning::TrajectoryState start;
  start.position={1.7,0.,-1.1};start.velocity={.65,0.,0.};
  EXPECT_FALSE(build_candidate_gate_approach(g[0],g[1],start,0.,10.3,limits()).witness);
  start.position[0]=g[1].target[0]-.7;
  EXPECT_FALSE(build_candidate_gate_approach(g[0],g[1],start,0.,10.05,limits()).witness);
}

TEST(CandidateGateApproach, RecordedTwoFrameViewCanAdjustHeightBeforeSecondGate) {
  // 20:49 bag: frames 2312/2313 and nominal PVA at first-clear + 60 ms.
  // Current normal is reconstructed from the stopping endpoint and frozen
  // center; this is a recorded-geometry check, not an exact node replay.
  using V=Eigen::Vector3d;
  PlannerObservation current;current.epoch=0;current.track_id=1;
  current.target={-.01227044795,1.41479831787,-1.15139874309};
  const V forward=(V(-.10857022554,2.20773124695,-1.10686099529)-V(current.target.data())).normalized();
  current.normal={-forward.x(),-forward.y(),-forward.z()};
  ForwardGatePreviewTracker tracker;
  const V centers[]{V(.0984361,3.3166131,-1.7599143),V(.0970178,3.3149489,-1.7528168)};
  const V normals[]{V(-.0417718,-.9857256,.1630953).normalized(),V(-.0438457,-.9841276,.1719607).normalized()};
  for(int i=0;i<2;++i) {
    PreviewDetection d;d.shape=1;d.quality=.8;d.gate.complete_frame=true;
    d.gate.target={centers[i].x(),centers[i].y(),centers[i].z()};
    d.gate.normal={normals[i].x(),normals[i].y(),normals[i].z()};
    tracker.observe(0,current.target,1.589493513,10.+i*.03335,10.02+i*.03335,{d});
  }
  const auto cue=tracker.approach_candidate(10.06);ASSERT_TRUE(cue);
  EXPECT_FALSE(tracker.confirmed(10.06));
  racing_planning::TrajectoryState start;
  start.position={-.04155667126,1.79707396030,-1.15725648403};
  start.velocity={-.07523647751,.58576623661,.03822250704};
  start.acceleration={-.00176030774,-.35600596422,.05498894966};
  const auto result=build_candidate_gate_approach(current,*cue,start,1.589493513,10.06,limits());
  ASSERT_TRUE(result.witness)<<result.reason;
  const auto& path=result.witness->trajectory();
  auto end=path.sample_at(path.duration_s());ASSERT_TRUE(end);
  // The pitched gate normal is not a desired altitude offset. There is enough
  // movement budget here to reach gate-center height while retaining standoff.
  EXPECT_NEAR(end->translation.position[2],cue->target[2],1e-7);
  // Recover the observation height while still moving, not only at the
  // stopping endpoint. This is a height/progress proxy, not a camera proof.
  double height_ready=-1.,forward_at_height=0.;
  for(double t=0.;t<path.duration_s();t+=.005) {
    const auto at=path.sample_at(t);
    if(std::abs(at->translation.position[2]-cue->target[2])<=.10) {
      height_ready=t;forward_at_height=V(at->translation.velocity.data()).dot(forward);break;
    }
  }
  std::cout<<"height_ready="<<height_ready<<" forward_at_height="<<forward_at_height<<std::endl;
  ASSERT_GE(height_ready,0.);
  // Explicit synthetic visibility model: a fresh, correctly associated gate
  // can be observed after reaching this height. This does not prove camera
  // visibility, nor does the old two-frame cue itself authorize crossing.
  // Allow 0.4 s of fresh confirmation, plus the existing 40 ms pose-wait
  // budget. Test every 20 ms control tick across that delivery window.
  constexpr double confirmation_s=.40,delivery_window_s=.04,tick_s=.02;
  ASSERT_LT(height_ready+confirmation_s+delivery_window_s,path.duration_s());
  for(double t=height_ready;t<=height_ready+confirmation_s+delivery_window_s;t+=.005) {
    const auto at=path.sample_at(t);ASSERT_TRUE(at);
    EXPECT_LE(std::abs(at->translation.position[2]-cue->target[2]),.10+1e-7);
  }
  ControllerCrossingEnvelope reference;reference.center=cue->target;
  for(int axis=0;axis<3;++axis) {
    reference.direction[axis]=-cue->normal[axis];
    reference.terminal[axis]=reference.center[axis]+limits().post_distance_m*reference.direction[axis];
  }
  for(int tick=0;tick<=2;++tick) {
    const double seam_s=height_ready+confirmation_s+tick*tick_s;
    SCOPED_TRACE(::testing::Message()<<"confirmed handoff time="<<seam_s);
    const auto seam=path.sample_at(seam_s);ASSERT_TRUE(seam);
    const double now=10.06+seam_s;
    EXPECT_FALSE(build_planner_crossing(*cue,seam->translation,1.589493513,
      1U,now,limits(),&reference,true).witness); // Original cue is stale.
    auto fresh=*cue;fresh.source_time_s=now-.02; // Synthetic fresh input.
    const auto crossing=build_planner_crossing(fresh,seam->translation,1.589493513,
      1U,now,limits(),&reference,true);
    ASSERT_TRUE(crossing.witness)<<crossing.reason;
    const auto& suffix=crossing.witness->trajectory();
    const auto joined=suffix.sample_at(0.);ASSERT_TRUE(joined);
    for(int axis=0;axis<3;++axis) {
      EXPECT_NEAR(joined->translation.position[axis],seam->translation.position[axis],1e-7);
      EXPECT_NEAR(joined->translation.velocity[axis],seam->translation.velocity[axis],1e-7);
      EXPECT_NEAR(joined->translation.acceleration[axis],seam->translation.acceleration[axis],1e-7);
    }
    // Record complete gate-arrival timing; a higher speed at one instant
    // must not be mistaken for faster traversal. ROS tests own mission-state
    // admission and the full-transition performance threshold.
    double at_plane=-1.,minimum_forward=std::numeric_limits<double>::infinity();
    for(double t=0.;t<=suffix.duration_s();t+=.005) {
      const auto at=suffix.sample_at(t);ASSERT_TRUE(at);
      minimum_forward=std::min(minimum_forward,
        V(at->translation.velocity.data()).dot(V(reference.direction.data())));
      if((V(at->translation.position.data())-V(reference.center.data())).dot(
          V(reference.direction.data()))>=0.) {at_plane=t;break;}
    }
    ASSERT_GE(at_plane,0.);
    std::cout<<"confirmed_handoff="<<seam_s<<" remaining_approach="<<path.duration_s()-seam_s
      <<" gate_arrival="<<seam_s+at_plane<<" minimum_crossing_forward="<<minimum_forward<<std::endl;
  }
  for(const auto& cp:path.translation_control_points_m()) {
    EXPECT_GE((V(cp.data())-V(current.target.data())).dot(forward),.25-1e-7);
    EXPECT_GE((V(cp.data())-V(cue->target.data())).dot(V(cue->normal.data())),.90-1e-7);
  }
  std::cout<<"recorded_candidate_approach duration="<<path.duration_s()
    <<" end_z="<<end->translation.position[2]<<std::endl;
}

TEST(CandidateGateApproach, PitchedNormalsKeepGateHeightUnderYawRotation) {
  using V=Eigen::Vector3d;
  for(double pitch:{-.17,.17}) for(double yaw:{0.,1.48}) {
    SCOPED_TRACE(::testing::Message()<<"pitch="<<pitch<<" yaw="<<yaw);
    auto g=gates();g[1].target[1]=.10;
    g[1].normal={-std::cos(pitch),0.,std::sin(pitch)};
    racing_planning::TrajectoryState start;
    start.position={1.70,0.,-1.10};start.velocity={.65,0.,0.};
    start.acceleration={-.30,0.,0.};
    const auto rotate=[&](std::array<double,3>& a) {
      const auto old=a;
      a[0]=std::cos(yaw)*old[0]-std::sin(yaw)*old[1];
      a[1]=std::sin(yaw)*old[0]+std::cos(yaw)*old[1];
    };
    for(auto& gate:g) {rotate(gate.target);rotate(gate.normal);}
    rotate(start.position);rotate(start.velocity);rotate(start.acceleration);
    const auto result=build_candidate_gate_approach(g[0],g[1],start,yaw,10.05,limits());
    ASSERT_TRUE(result.witness)<<result.reason;
    const auto& path=result.witness->trajectory();
    const auto first=path.sample_at(0.),end=path.sample_at(path.duration_s());
    ASSERT_TRUE(first);ASSERT_TRUE(end);
    EXPECT_NEAR(end->translation.position[2],g[1].target[2],1e-7);
    EXPECT_LE((V(end->translation.position.data())-V(start.position.data())).norm(),1.2+1e-7);
    for(int axis=0;axis<3;++axis) {
      EXPECT_NEAR(first->translation.position[axis],start.position[axis],1e-7);
      EXPECT_NEAR(first->translation.velocity[axis],start.velocity[axis],1e-7);
      EXPECT_NEAR(first->translation.acceleration[axis],start.acceleration[axis],1e-7);
      EXPECT_NEAR(end->translation.velocity[axis],0.,1e-7);
      EXPECT_NEAR(end->translation.acceleration[axis],0.,1e-7);
    }
    for(const auto& cp:path.translation_control_points_m()) {
      EXPECT_GE((V(cp.data())-V(g[0].target.data())).dot(-V(g[0].normal.data())),.25-1e-7);
      EXPECT_GE((V(cp.data())-V(g[1].target.data())).dot(V(g[1].normal.data())),.90-1e-7);
    }
    EXPECT_LE(result.witness->bounds().maximum_returned_velocity_field_norm_m_s,.8);
    EXPECT_LE(result.witness->bounds().maximum_returned_acceleration_field_norm_m_s2,1.);
  }
}

TEST(CandidateGateApproach, DistantGateUsesMovementBudgetForHeightBeforeHorizontalAdvance) {
  using V=Eigen::Vector3d;
  for(double height_offset:{-.55,.55}) {
    SCOPED_TRACE(height_offset);
    auto g=gates();g[1].target={4.30,0.,g[0].target[2]+height_offset};
    g[1].normal={-std::cos(.17),0.,std::sin(.17)};
    racing_planning::TrajectoryState start;
    start.position={1.70,0.,-1.10};start.velocity={.50,0.,0.};
    start.acceleration={-.20,0.,0.};
    const auto result=build_candidate_gate_approach(g[0],g[1],start,0.,10.05,limits());
    ASSERT_TRUE(result.witness)<<result.reason;
    const auto& path=result.witness->trajectory();
    const auto end=path.sample_at(path.duration_s());ASSERT_TRUE(end);
    const V movement=V(end->translation.position.data())-V(start.position.data());
    EXPECT_NEAR(end->translation.position[2],g[1].target[2],1e-7);
    EXPECT_LE(movement.norm(),1.2+1e-7);
    EXPECT_GT(movement.x(),1.0); // Spend the remaining budget on useful approach.
    for(const auto& cp:path.translation_control_points_m()) {
      EXPECT_GE(cp[0],g[0].target[0]+.25-1e-7);
      EXPECT_GE((V(cp.data())-V(g[1].target.data())).dot(V(g[1].normal.data())),.90-1e-7);
    }
    EXPECT_LE(result.witness->bounds().maximum_returned_velocity_field_norm_m_s,.8);
    EXPECT_LE(result.witness->bounds().maximum_returned_acceleration_field_norm_m_s2,1.);
  }
}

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


TEST(ForwardGatePreviewTracker, MatchedPartialRefreshesOnlyBoundedApproach) {
  ForwardGatePreviewTracker tracker;
  auto g=gates();g[1].target[1]=.10; PreviewDetection d;d.gate=g[1];d.shape=1;d.quality=.8;
  tracker.observe(0,g[0].target,0.,10.,10.,{d});
  tracker.observe(0,g[0].target,0.,10.04,10.04,{d});
  auto partial=g[1];partial.complete_frame=false;partial.error_region_checked=true;
  partial.error_region_nonempty=false;partial.center_error_m=.10;partial.target[2]-=.08;
  partial.source_time_s=10.90;
  tracker.observe_partial(partial,10.90);
  EXPECT_FALSE(tracker.approach_candidate(10.90));
  partial.source_time_s=10.94;tracker.observe_partial(partial,10.94);
  auto cue=tracker.approach_candidate(10.95);ASSERT_TRUE(cue);
  EXPECT_FALSE(cue->complete_frame);EXPECT_FALSE(cue->error_region_nonempty);
  EXPECT_DOUBLE_EQ(cue->source_time_s,10.94);
  EXPECT_DOUBLE_EQ(cue->target[2],partial.target[2]);
  EXPECT_FALSE(tracker.confirmed(10.95));
  racing_planning::TrajectoryState start;start.position={1.70,0.,-1.1};start.velocity={.65,0.,0.};start.acceleration={-.30,0.,0.};
  auto approach=build_candidate_gate_approach(g[0],*cue,start,0.,10.95,limits());
  ASSERT_TRUE(approach.witness)<<approach.reason;
  const auto end=approach.witness->trajectory().realized_terminal_knot();
  EXPECT_NEAR(end.translation.position[2],partial.target[2],1e-7);
  EXPECT_NEAR(end.translation.velocity[0],0.,1e-7);
  for(const auto& cp:approach.witness->trajectory().translation_control_points_m())
    EXPECT_LE(cp[0],partial.target[0]-.90+1e-7);
  EXPECT_FALSE(build_forward_gate_preview(*cue,start,0.,10.95,limits()).witness);
  EXPECT_FALSE(tracker.approach_candidate(11.15));
  // Repeated partials cannot keep a full anchor alive indefinitely.
  for(double t=11.;t<12.3;t+=.04) {partial.source_time_s=t;tracker.observe_partial(partial,t);}
  EXPECT_FALSE(tracker.approach_candidate(12.3));
}

TEST(ForwardGatePreviewTracker, PartialNeedsAnchorFreshnessIdentityAndConsistency) {
  for(int fault=0;fault<8;++fault) {
    SCOPED_TRACE(fault);ForwardGatePreviewTracker tracker;
    auto g=gates();PreviewDetection d;d.gate=g[1];d.shape=1;d.quality=.8;
    if(fault!=0) {
      tracker.observe(0,g[0].target,0.,10.,10.,{d});
      tracker.observe(0,g[0].target,0.,10.04,10.04,{d});
    }
    auto p=g[1];p.complete_frame=false;p.error_region_checked=true;p.center_error_m=.1;
    for(int i=0;i<2;++i) {
      p.source_time_s=10.90+.04*i;
      if(fault==1)p.target[2]=g[1].target[2]-.30;
      if(fault==2)p.epoch=2;
      if(fault==3)p.center_error_m=-1.;
      if(fault==4)p.normal={0.,-1.,0.};
      if(fault==5 && i)p.target[2]-=.12;
      tracker.observe_partial(p,p.source_time_s+(fault==6 ? .21 : fault==7 ? -.01 : 0.));
    }
    EXPECT_FALSE(tracker.approach_candidate(10.95));
    EXPECT_FALSE(tracker.confirmed(10.95));
  }
}

TEST(ForwardGatePreviewTracker, HighRatePartialsRetainDistinctObservationSpan) {
  ForwardGatePreviewTracker tracker;auto g=gates();
  PreviewDetection d;d.gate=g[1];d.shape=1;d.quality=.8;
  tracker.observe(0,g[0].target,0.,10.,10.,{d});
  tracker.observe(0,g[0].target,0.,10.04,10.04,{d});
  auto p=g[1];p.complete_frame=false;p.error_region_checked=true;p.center_error_m=.10;
  for(int i=0;i<7;++i) {p.source_time_s=10.9+.01*i;tracker.observe_partial(p,p.source_time_s);}
  ASSERT_TRUE(tracker.approach_candidate(10.97));
  EXPECT_FALSE(tracker.approach_candidate(10.97)->complete_frame);
  tracker.reset(11.);
  p.source_time_s=11.01;tracker.observe_partial(p,11.01);
  EXPECT_FALSE(tracker.approach_candidate(11.01));
}

TEST(ForwardGatePreviewTracker, PartialWindowRejectsAccumulatedDriftAndFutureStampDoesNotPoisonIt) {
  ForwardGatePreviewTracker tracker;auto g=gates();
  PreviewDetection d;d.gate=g[1];d.shape=1;d.quality=.8;
  tracker.observe(0,g[0].target,0.,10.,10.,{d});
  tracker.observe(0,g[0].target,0.,10.04,10.04,{d});
  auto p=g[1];p.complete_frame=false;p.error_region_checked=true;p.center_error_m=.10;
  for(int i=0;i<4;++i) {
    p.source_time_s=10.90+i*.0105;p.target[1]=g[1].target[1]-.105+i*.07;
    tracker.observe_partial(p,p.source_time_s);
  }
  EXPECT_FALSE(tracker.approach_candidate(10.95));
  p.source_time_s=99.;tracker.observe_partial(p,11.);
  p.target=g[1].target;
  p.source_time_s=11.;tracker.observe_partial(p,11.);
  p.source_time_s=11.04;tracker.observe_partial(p,11.04);
  EXPECT_TRUE(tracker.approach_candidate(11.04));
}
TEST(ForwardGatePreviewTracker, ContradictoryFullViewInvalidatesOlderPartialAnchor) {
  ForwardGatePreviewTracker tracker;auto g=gates();
  PreviewDetection d;d.gate=g[1];d.shape=1;d.quality=.8;
  tracker.observe(0,g[0].target,0.,10.,10.,{d});
  tracker.observe(0,g[0].target,0.,10.04,10.04,{d});
  d.gate.target[1]+=.30;
  tracker.observe(0,g[0].target,0.,10.90,10.90,{d});
  auto p=g[1];p.complete_frame=false;p.error_region_checked=true;p.center_error_m=.1;
  for(int i=0;i<2;++i) {p.source_time_s=11.+.04*i;tracker.observe_partial(p,p.source_time_s);}
  EXPECT_FALSE(tracker.approach_candidate(11.04));
}

TEST(ForwardGatePreviewTracker, EveryOrdinalSupportsRequestedRectangleOrCircle) {
  for(unsigned epoch:{0U,1U,2U,4U,12U}) for(unsigned shape:{1U,2U}) {
    SCOPED_TRACE(::testing::Message()<<epoch<<":"<<shape);
    ForwardGatePreviewTracker tracker;
    PreviewDetection d;d.gate=gates()[1];d.shape=shape;d.quality=.8;
    for(double t:{10.,10.08,10.16,10.24,10.32})
      tracker.observe(epoch,gates()[0].target,0.,t,t+.01,{d},shape);
    const auto confirmed=tracker.confirmed(10.34);ASSERT_TRUE(confirmed);
    EXPECT_EQ(confirmed->epoch,epoch+1);
    EXPECT_FALSE(tracker.confirmed(11.2));
  }
}
TEST(StoppingTailPreview, AdjacentLaterGatesKeepMovingSeamAndRejectSkippedOrder) {
  auto g=gates();auto p=limits();p.maximum_gate_count=64;
  racing_planning::TrajectoryState start;start.position={0.,0.,-1.1};
  ControllerCrossingEnvelope ref;ref.center=g[0].target;ref.direction={1.,0.,0.};ref.terminal={2.15,0.,-1.1};
  auto active=build_planner_crossing(g[0],start,0.,0,10.05,p,&ref);ASSERT_TRUE(active.witness);
  const auto& path=active.witness->trajectory();double seam=0.;
  while(seam<path.duration_s() && path.sample_at(seam)->translation.position[0]<1.62)seam+=.01;
  for(unsigned epoch:{1U,2U,4U,12U}) {
    g[0].epoch=epoch;g[1].epoch=epoch+1;
    auto r=prepare_stopping_tail_preview(*active.witness,g[0],g[1],seam-.1,.1,10.05,p);
    ASSERT_TRUE(r.witness)<<epoch<<":"<<r.reason;
    for(int axis=0;axis<3;++axis) EXPECT_NEAR(
      r.witness->trajectory().sample_at(0.)->translation.velocity[axis],
      path.sample_at(seam)->translation.velocity[axis],1e-7);
    g[1].epoch+=1;
    EXPECT_FALSE(prepare_stopping_tail_preview(*active.witness,g[0],g[1],seam-.1,.1,10.05,p).witness);
  }
}

TEST(ForwardGatePreviewTracker, ChangingOrdinalOrShapeCannotReusePreviousGateEvidence) {
  ForwardGatePreviewTracker tracker;PreviewDetection d;d.gate=gates()[1];d.shape=1;d.quality=.8;
  for(double t:{10.,10.08,10.16,10.24})tracker.observe(3,gates()[0].target,0.,t,t+.01,{d},1);
  ASSERT_TRUE(tracker.confirmed(10.25));
  const auto old=*tracker.confirmed(10.25);
  tracker.observe(4,gates()[0].target,0.,10.3,10.31,{d},2);
  EXPECT_FALSE(tracker.confirmed(10.31)); // Old rectangle is not the requested circle.
  d.shape=2;
  for(double t:{10.4,10.48,10.56,10.64})tracker.observe(4,gates()[0].target,0.,t,t+.01,{d},2);
  ASSERT_TRUE(tracker.confirmed(10.65));
  EXPECT_EQ(tracker.confirmed(10.65)->epoch,5U);
  EXPECT_NE(tracker.confirmed(10.65)->track_id,old.track_id);
  auto duplicate=d;duplicate.gate.target[1]+=.3;
  tracker.observe(4,gates()[0].target,0.,10.7,10.71,{d,duplicate},2);
  EXPECT_FALSE(tracker.confirmed(10.71));
  tracker.observe(std::numeric_limits<unsigned>::max(),gates()[0].target,0.,10.8,10.81,{d},2);
  EXPECT_FALSE(tracker.confirmed(10.81));
}

TEST(ForwardGatePreviewTracker, StableIdentitySurvivesTemporaryLossOfTightCandidate) {
  for(unsigned shape:{1u,2u}) {
    SCOPED_TRACE(shape);ForwardGatePreviewTracker tracker;
    PreviewDetection d;d.gate=gates()[1];d.shape=shape;d.quality=.8;
    const auto observe=[&](double t,double dz) {
      auto v=d;v.gate.target[2]+=dz;
      tracker.observe(0,gates()[0].target,0.,t,t+.01,{v},shape);
    };
    observe(10.,0.);observe(10.04,0.);
    const auto candidate=tracker.approach_candidate(10.05);ASSERT_TRUE(candidate);
    observe(10.10,.09); // Too noisy for 8 cm candidate, still same 15 cm track.
    EXPECT_FALSE(tracker.approach_candidate(10.11));
    EXPECT_FALSE(tracker.confirmed(10.11));
    observe(10.42,.09); // Existing 0.4 s/4-view confirmation, unchanged.
    const auto confirmed=tracker.confirmed(10.43);ASSERT_TRUE(confirmed);
    EXPECT_EQ(confirmed->track_id,candidate->track_id);
    EXPECT_DOUBLE_EQ(confirmed->source_time_s,10.42);
    EXPECT_FALSE(tracker.approach_candidate(10.43));
    EXPECT_FALSE(tracker.confirmed(11.23));
  }
}

TEST(ForwardGatePreviewTracker, BrokenEvidenceCannotReuseCandidateIdentity) {
  for(int fault=0;fault<6;++fault) {
    SCOPED_TRACE(fault);ForwardGatePreviewTracker tracker;
    PreviewDetection d;d.gate=gates()[1];d.shape=1;d.quality=.8;
    for(double t:{10.,10.04})tracker.observe(0,gates()[0].target,0.,t,t+.01,{d});
    const auto old=tracker.approach_candidate(10.05);ASSERT_TRUE(old);
    unsigned epoch=0;double start=10.2;
    if(fault==0) d.gate.target[2]+=.20; // Conflicting geometry.
    if(fault==1)tracker.observe(0,gates()[0].target,0.,10.1,10.11,{d,d});
    if(fault==2)tracker.reset(10.1);
    if(fault==3)epoch=1;
    if(fault==5)d.shape=2; // Changed expected shape.
    if(fault==4)start=10.9; // No surviving sample/confirmation.
    tracker.observe(epoch,gates()[0].target,0.,start,start+.01,{d},d.shape);
    tracker.observe(epoch,gates()[0].target,0.,start+.04,start+.05,{d},d.shape);
    const auto next=tracker.approach_candidate(start+.05);ASSERT_TRUE(next);
    EXPECT_NE(next->track_id,old->track_id);
    EXPECT_FALSE(tracker.confirmed(start+.05));
  }
}
