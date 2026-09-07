#include "racing_perception_cpp/frame_boundary_tracker.hpp"
#include <gtest/gtest.h>

namespace racing_perception_cpp {
namespace {
const BoundaryTrackContext context{2,1,"depth_optical","vio_world","calibration-a"};
constexpr uint64_t second = 1000000000;

BoundaryTrackCandidate corner(double xshift=0., double depth=2., double ystart=-.4) {
  BoundaryTrackCandidate c;
  c.optical.plane_origin={xshift,0.,depth};
  c.optical.plane_normal={0.,0.,-1.};
  c.optical.supported_side_mask=FrameRight|FrameBottom;
  c.world_origin=c.optical.plane_origin;
  c.world_normal=c.optical.plane_normal;
  c.position_error_m=.01; c.normal_error_rad=.01;
  for(int i=0;i<40;++i) {
    c.world_support.push_back({xshift+.4,ystart+.02*i,depth});
    c.world_support.push_back({xshift-.4+.02*i,ystart+.78,depth});
  }
  return c;
}
BoundaryTrackBatch batch(uint64_t time, std::vector<BoundaryTrackCandidate> candidates) {
  return {context,time,time,time, time, std::move(candidates)};
}
void seed(FrameBoundaryTracker &tracker) {
  tracker.reset(context,second);
  EXPECT_EQ(tracker.update(batch(second,{corner()})).status,BoundaryTrackStatus::Tentative);
  EXPECT_EQ(tracker.update(batch(second+10000000,{corner()})).status,BoundaryTrackStatus::Tentative);
  EXPECT_EQ(tracker.update(batch(second+20000000,{corner()})).status,BoundaryTrackStatus::Observed);
}

TEST(FrameBoundaryTracker, RequiresDistinctFramesForConfirmation) {
  FrameBoundaryTracker tracker; tracker.reset(context,second);
  auto a=tracker.update(batch(second,{corner()}));
  EXPECT_EQ(a.status,BoundaryTrackStatus::Tentative);
  EXPECT_FALSE(a.current_index);
  EXPECT_EQ(tracker.update(batch(second,{corner()})).status,BoundaryTrackStatus::Rejected);
  EXPECT_EQ(tracker.update(batch(second+10000000,{corner()})).status,BoundaryTrackStatus::Tentative);
  a=tracker.update(batch(second+20000000,{corner()}));
  EXPECT_EQ(a.status,BoundaryTrackStatus::Observed);
  ASSERT_TRUE(a.current_index); EXPECT_EQ(*a.current_index,0u);
}
TEST(FrameBoundaryTracker, VisibleMeanCanMoveWhileWorldSupportStaysOnSameStructure) {
  FrameBoundaryTracker tracker; seed(tracker);
  auto c=corner(0.,2.,-.1);
  c.optical.plane_origin={.8,-.7,1.3};
  c.optical.supported_side_mask=FrameRight|FrameTop;
  c.world_origin={.3,.5,2.}; // Different visible patch on the same plane.
  const auto a=tracker.update(batch(second+30000000,{c}));
  EXPECT_EQ(a.status,BoundaryTrackStatus::Observed);
  EXPECT_EQ(a.hypothesis_id,1u);
  ASSERT_TRUE(a.current_index); EXPECT_EQ(*a.current_index,0u);
}
TEST(FrameBoundaryTracker, RearAndCoplanarNeighbourCannotRefreshAnAnchor) {
  for (const auto &c : {corner(0.,2.4),corner(2.,2.)}) {
    FrameBoundaryTracker tracker; seed(tracker);
    const auto a=tracker.update(batch(second+30000000,{c}));
    EXPECT_EQ(a.status,BoundaryTrackStatus::Unmatched);
    EXPECT_FALSE(a.current_index);
    EXPECT_EQ(tracker.poll(2*second,2*second).status,BoundaryTrackStatus::Expired);
  }
}
TEST(FrameBoundaryTracker, AnchorDoesNotWalkToANeighbourWithIncrementalUpdates) {
  FrameBoundaryTracker tracker; seed(tracker);
  for(int i=1;i<=20;++i) {
    auto c=corner(.04*i,2.);
    const auto a=tracker.update(batch(second+20000000+1000000*i,{c}));
    if(i==20) { EXPECT_EQ(a.status,BoundaryTrackStatus::Unmatched); EXPECT_FALSE(a.current_index); }
  }
}
TEST(FrameBoundaryTracker, MissingFramesNeverReturnHeldGeometryOrRefreshExpiry) {
  FrameBoundaryTracker tracker; seed(tracker);
  for (uint64_t dt : {100000000u,300000000u,490000000u}) {
    const auto a=tracker.update(batch(second+dt,{}));
    EXPECT_EQ(a.status,BoundaryTrackStatus::Missing); EXPECT_FALSE(a.current_index);
  }
  const auto a=tracker.poll(second+530000000,second+530000000);
  EXPECT_EQ(a.status,BoundaryTrackStatus::Expired); EXPECT_FALSE(a.current_index);
  auto again=tracker.update(batch(second+540000000,{corner()}));
  EXPECT_EQ(again.status,BoundaryTrackStatus::Tentative); EXPECT_EQ(again.hypothesis_id,2u);
}
TEST(FrameBoundaryTracker, ReacquisitionAfterShortGapNeedsAStableWindow) {
  FrameBoundaryTracker tracker; seed(tracker);
  tracker.update(batch(second+30000000,{}));
  const auto a=tracker.update(batch(second+40000000,{corner()}));
  EXPECT_EQ(a.status,BoundaryTrackStatus::Tentative); EXPECT_EQ(a.hypothesis_id,1u);
  EXPECT_FALSE(a.current_index);
}
TEST(FrameBoundaryTracker, TwoMatchesRevokeIdentityWithoutChoosingInputOrder) {
  FrameBoundaryTracker tracker; seed(tracker);
  auto a=tracker.update(batch(second+30000000,{corner(),corner(.01)}));
  EXPECT_EQ(a.status,BoundaryTrackStatus::Ambiguous); EXPECT_FALSE(a.current_index);
  a=tracker.update(batch(second+40000000,{corner()}));
  EXPECT_EQ(a.status,BoundaryTrackStatus::Tentative); EXPECT_EQ(a.hypothesis_id,2u);
}
TEST(FrameBoundaryTracker, UniqueMatchingCandidateIgnoresUnrelatedRearStructure) {
  FrameBoundaryTracker tracker; seed(tracker);
  const auto a=tracker.update(batch(second+30000000,{corner(0.,3.),corner()}));
  EXPECT_EQ(a.status,BoundaryTrackStatus::Observed);
  ASSERT_TRUE(a.current_index); EXPECT_EQ(*a.current_index,1u);
}
TEST(FrameBoundaryTracker, NewTargetAndWorldOrCalibrationChangesInvalidateHistory) {
  for(int change=0;change<3;++change) {
    FrameBoundaryTracker tracker; seed(tracker);
    auto next=context;
    if(change==0) ++next.target_epoch;
    if(change==1) ++next.world_epoch;
    if(change==2) next.calibration_id="calibration-b";
    tracker.reset(next,second+100000000);
    EXPECT_EQ(tracker.update(batch(second+110000000,{corner()})).status,BoundaryTrackStatus::Rejected);
    auto b=batch(second+120000000,{corner()});b.context=next;
    auto a=tracker.update(b);
    EXPECT_EQ(a.status,BoundaryTrackStatus::Tentative); EXPECT_EQ(a.hypothesis_id,2u);
  }
}
TEST(FrameBoundaryTracker, RejectsDelayedPreEpochAndIncorrectPoseEvents) {
  FrameBoundaryTracker tracker; tracker.reset(context,second);
  EXPECT_EQ(tracker.update(batch(second-1,{corner()})).status,BoundaryTrackStatus::Rejected);
  auto b=batch(second,{corner()}); b.pose_source_ns++;
  EXPECT_EQ(tracker.update(b).status,BoundaryTrackStatus::Rejected);
  b=batch(second,{corner()}); b.source_now_ns+=second;
  EXPECT_EQ(tracker.update(b).status,BoundaryTrackStatus::Rejected);
  b=batch(second,{corner()}); b.source_now_ns--;
  EXPECT_EQ(tracker.update(b).status,BoundaryTrackStatus::Rejected);
}
TEST(FrameBoundaryTracker, SourceClockExpiryAlsoRejectsRapidlyReplayedOldObservations) {
  FrameBoundaryTracker tracker; seed(tracker);
  EXPECT_EQ(tracker.poll(2*second,second+21000000).status,BoundaryTrackStatus::Expired);
}
TEST(FrameBoundaryTracker, InvalidGeometryCannotBecomeAnAssociation) {
  for(int failure=0;failure<4;++failure) {
    FrameBoundaryTracker tracker; tracker.reset(context,second);
    auto c=corner();
    if(failure==0) c.world_support[0].x()=NAN;
    if(failure==1) c.world_normal.setZero();
    if(failure==2) c.position_error_m=-1.;
    if(failure==3) c.world_support.resize(2);
    EXPECT_EQ(tracker.update(batch(second,{c})).status,BoundaryTrackStatus::Rejected);
  }
}
TEST(FrameBoundaryTracker, FastDistinctTimestampsDoNotReplaceMinimumObservationSpan) {
  FrameBoundaryTracker tracker; tracker.reset(context,second);
  for(int i=0;i<10;++i)
    EXPECT_EQ(tracker.update(batch(second+i,{corner()})).status,BoundaryTrackStatus::Tentative);
  EXPECT_EQ(tracker.update(batch(second+20000000,{corner()})).status,BoundaryTrackStatus::Observed);
}
TEST(FrameBoundaryTracker, InvalidNewFrameBreaksTheConsecutiveWindow) {
  FrameBoundaryTracker tracker; tracker.reset(context,second);
  tracker.update(batch(second,{corner()}));
  tracker.update(batch(second+10000000,{corner()}));
  auto c=corner(); c.world_support[0].x()=NAN;
  tracker.update(batch(second+20000000,{c}));
  const auto a=tracker.update(batch(second+30000000,{corner()}));
  EXPECT_EQ(a.status,BoundaryTrackStatus::Tentative); EXPECT_FALSE(a.current_index);
}
TEST(FrameBoundaryTracker, WatchdogClockRollbackRevokesTheAnchor) {
  FrameBoundaryTracker tracker; seed(tracker);
  EXPECT_EQ(tracker.poll(second,second).status,BoundaryTrackStatus::Rejected);
  const auto a=tracker.update(batch(second+30000000,{corner()}));
  EXPECT_EQ(a.status,BoundaryTrackStatus::Tentative); EXPECT_EQ(a.hypothesis_id,2u);
}
TEST(FrameBoundaryTracker, ActualRigidPoseCompensatesPointSupportAndNormal) {
  auto c=corner();
  const Eigen::Quaterniond rotation(Eigen::AngleAxisd(.3,Eigen::Vector3d::UnitZ()));
  const Eigen::Vector3d translation(.2,-.3,.1);
  auto world=c.world_support;
  world.insert(world.end(),c.world_support.begin(),c.world_support.end());
  std::vector<Eigen::Vector3d> optical;
  for(const auto &p:world) optical.push_back(rotation.conjugate()*(p-translation));
  c.optical.plane_origin=rotation.conjugate()*(c.world_origin-translation);
  c.optical.plane_normal=rotation.conjugate()*c.world_normal;
  auto converted=make_boundary_track_candidate(c.optical,optical,rotation,translation,.01,.01,.01,.01);
  ASSERT_TRUE(converted);
  EXPECT_LT((converted->world_origin-c.world_origin).norm(),1e-10);
  EXPECT_LT((converted->world_normal-c.world_normal).norm(),1e-10);
  EXPECT_LT((converted->world_support.front()-world.front()).norm(),1e-10);
  EXPECT_LT((converted->world_support.back()-world.back()).norm(),1e-10);
  EXPECT_LE(converted->world_support.size(),128u);
  EXPECT_GT(converted->position_error_m,.02);
  FrameBoundaryTracker tracker; seed(tracker);
  EXPECT_EQ(tracker.update(batch(second+30000000,{*converted})).status,BoundaryTrackStatus::Observed);
  EXPECT_FALSE(make_boundary_track_candidate(c.optical,optical,rotation,translation,0.,.01,.01,.01));
}
TEST(FrameBoundaryTracker, AmbiguousInitialBatchDoesNotChooseTheFirstCandidate) {
  FrameBoundaryTracker tracker; tracker.reset(context,second);
  const auto a=tracker.update(batch(second,{corner(),corner(2.)}));
  EXPECT_EQ(a.status,BoundaryTrackStatus::Ambiguous);
  EXPECT_EQ(a.hypothesis_id,0u); EXPECT_FALSE(a.current_index);
}
TEST(FrameBoundaryTracker, CombinedUncertaintyCannotBeIgnoredToForceAssociation) {
  FrameBoundaryTracker tracker; tracker.reset(context,second);
  auto c=corner();c.position_error_m=.09;
  tracker.update(batch(second,{c}));
  EXPECT_EQ(tracker.update(batch(second+20000000,{c})).status,BoundaryTrackStatus::Unmatched);
}
TEST(FrameBoundaryTracker, DuplicateAndOutOfOrderPacketsCannotRefreshConfirmedHistory) {
  FrameBoundaryTracker tracker; seed(tracker);
  for(uint64_t timestamp:{second,second+20000000}) {
    auto b=batch(timestamp,{corner()}); b.source_now_ns=second+400000000;b.steady_now_ns=b.source_now_ns;
    const auto a=tracker.update(b);
    EXPECT_EQ(a.status,BoundaryTrackStatus::Rejected); EXPECT_FALSE(a.current_index);
  }
  EXPECT_EQ(tracker.poll(second+530000000,second+530000000).status,BoundaryTrackStatus::Expired);
}
TEST(FrameBoundaryTracker, NewFrameWithRegressingSteadyClockRevokesItsAnchor) {
  FrameBoundaryTracker tracker; seed(tracker);
  auto b=batch(second+30000000,{corner()});b.steady_now_ns=second;
  EXPECT_EQ(tracker.update(b).status,BoundaryTrackStatus::Rejected);
  EXPECT_EQ(tracker.update(batch(second+40000000,{corner()})).hypothesis_id,2u);
}
TEST(FrameBoundaryTracker, OfflineWiderBudgetStillRejectsDistinctRearAndSideStructures) {
  BoundaryTrackConfig config;config.plane_distance_m=.35;config.support_distance_m=.35;
  for(const auto &other:{corner(0.,2.4),corner(2.,2.)}) {
    FrameBoundaryTracker tracker(config);seed(tracker);
    const auto a=tracker.update(batch(second+30000000,{other}));
    EXPECT_EQ(a.status,BoundaryTrackStatus::Unmatched);EXPECT_FALSE(a.current_index);
  }
}
} // namespace
} // namespace racing_perception_cpp
