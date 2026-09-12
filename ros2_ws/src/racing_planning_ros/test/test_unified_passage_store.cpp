#include "racing_planning_ros/unified_passage_store.hpp"
#include <gtest/gtest.h>
#include <limits>

namespace {
using namespace racing_planning_ros;
PassageEvidence gate(double z,bool complete=false) {
  PassageEvidence e;e.shape=1;e.source_mask=complete?1:2;e.model_key="rectangle-profile";
  e.quality=1.;e.region.complete_frame=complete;e.region.header.frame_id="global";
  e.region.center={0.,0.,z};e.region.target=e.region.center;
  e.region.orientation=Eigen::Quaterniond(0.,1.,0.,0.);
  for(const Eigen::Vector3d & p:std::vector<Eigen::Vector3d>{{-.3,-.1,0.},{.3,-.1,0.},{.3,.1,0.},{-.3,.1,0.}})
    e.region.polygon.push_back(e.region.center+e.region.orientation*p);
  return e;
}
PassageStoreResult observe(UnifiedPassageStore & s,uint32_t i,std::vector<PassageEvidence> v,
    uint32_t epoch=1,double steady=-1.) {
  std_msgs::msg::Header h;h.frame_id="global";h.stamp.sec=10+i/10;h.stamp.nanosec=(i%10)*100000000U;
  for(auto & o:v)o.region.header=h;
  return s.observe(h,i,epoch,v,Eigen::Vector3d::Zero(),10.+i*.1,
    steady<0?i*.1:steady);
}
TEST(UnifiedPassageStore, PartialFullPartialShareOneIdentityAndConfirmationHistory) {
  UnifiedPassageStore s;s.reset(1);
  EXPECT_EQ(observe(s,1,{gate(1.)}).status,PassageStoreStatus::Waiting);
  EXPECT_EQ(observe(s,2,{gate(1.)}).status,PassageStoreStatus::Waiting);
  const auto third=observe(s,3,{gate(1.)});ASSERT_EQ(third.prefix.size(),1U);
  const auto id=third.prefix[0].id;
  auto full=observe(s,4,{gate(1.,true)});ASSERT_EQ(full.prefix.size(),1U);
  EXPECT_EQ(full.prefix[0].id,id);EXPECT_EQ(full.prefix[0].support_samples,4U);
  EXPECT_TRUE(full.prefix[0].evidence.region.complete_frame);
  auto partial=observe(s,5,{gate(1.)});ASSERT_EQ(partial.prefix.size(),1U);
  EXPECT_EQ(partial.prefix[0].id,id);EXPECT_EQ(partial.prefix[0].support_samples,5U);
}
TEST(UnifiedPassageStore, DuplicateSourceCannotConfirmAndMissingTargetCannotSwitch) {
  UnifiedPassageStore s;s.reset(1);observe(s,1,{gate(1.)});observe(s,2,{gate(1.)});
  EXPECT_EQ(observe(s,2,{gate(1.,true)}).status,PassageStoreStatus::InvalidInput);
  EXPECT_TRUE(observe(s,3,{gate(1.)}).prefix.empty());
  observe(s,4,{gate(1.)});auto r=observe(s,5,{gate(1.)});ASSERT_EQ(r.prefix.size(),1U);
  const auto id=r.prefix[0].id;
  EXPECT_TRUE(observe(s,6,{gate(2.967,true)}).prefix.empty());
  auto restored=observe(s,7,{gate(1.,true)});ASSERT_EQ(restored.prefix.size(),1U);
  EXPECT_EQ(restored.prefix[0].id,id);
}
TEST(UnifiedPassageStore, PrefixGrowsWithConfirmedVisibleGatesAndTruncatesOnAbsence) {
  UnifiedPassageStore s;s.reset(1);
  for(uint32_t i=1;i<=3;++i)observe(s,i,{gate(1.),gate(2.,true),gate(3.,true)});
  auto r=observe(s,4,{gate(1.,true),gate(2.,true),gate(3.,true)});
  ASSERT_EQ(r.prefix.size(),3U);
  EXPECT_NE(r.prefix[0].id,r.prefix[1].id);
  EXPECT_EQ(observe(s,5,{gate(1.)}).prefix.size(),1U);
  EXPECT_TRUE(observe(s,6,{}).prefix.empty());
}
TEST(UnifiedPassageStore, AmbiguousAssignmentsAndShapeConflictsWithdraw) {
  UnifiedPassageStore s;s.reset(1);
  for(uint32_t i=1;i<=3;++i)observe(s,i,{gate(1.)});
  EXPECT_EQ(observe(s,4,{gate(1.),gate(1.1,true)}).status,PassageStoreStatus::Ambiguous);
  auto circle=gate(1.,true);circle.shape=2;
  EXPECT_EQ(observe(s,5,{circle}).status,PassageStoreStatus::Ambiguous);
}
TEST(UnifiedPassageStore, UnconfirmedIntermediateGateCannotBeSkippedInPrefix) {
  UnifiedPassageStore s;s.reset(1);
  for(uint32_t i=1;i<=3;++i)observe(s,i,{gate(1.),gate(3.,true)});
  auto r=observe(s,4,{gate(1.),gate(2.,true),gate(3.,true)});
  ASSERT_EQ(r.prefix.size(),1U);
}
TEST(UnifiedPassageStore, ResetExpiryAndBadGeometryCannotReuseCandidate) {
  UnifiedPassageStore s;s.reset(1);
  for(uint32_t i=1;i<=3;++i)observe(s,i,{gate(1.)});
  auto r=observe(s,4,{gate(1.)});auto id=r.prefix[0].id;
  EXPECT_EQ(s.poll(11.,1.).status,PassageStoreStatus::Stale);
  EXPECT_TRUE(observe(s,11,{gate(1.)},1,1.1).prefix.empty());
  s.reset(2);
  EXPECT_TRUE(observe(s,12,{gate(1.)},1,1.2).prefix.empty());
  for(uint32_t i=13;i<=15;++i)r=observe(s,i,{gate(1.)},2,1.3+(i-13)*.1);
  ASSERT_EQ(r.prefix.size(),1U);EXPECT_NE(r.prefix[0].id,id);
  auto bad=gate(1.);bad.region.polygon[0].z()+=.1;
  EXPECT_EQ(observe(s,16,{bad},2,1.7).status,PassageStoreStatus::InvalidInput);
}
TEST(UnifiedPassageStore, PartialCircleOnlyContinuesAConfirmedCircle) {
  auto full=gate(1.,true);full.shape=2;full.model_key="circle-profile";
  auto partial=full;partial.region.complete_frame=false;partial.source_mask=2;
  UnifiedPassageStore s;s.reset(1);
  for(uint32_t i=1;i<=4;++i)EXPECT_TRUE(observe(s,i,{partial}).prefix.empty());
  for(uint32_t i=5;i<=7;++i)observe(s,i,{full});
  auto r=observe(s,8,{partial});ASSERT_EQ(r.prefix.size(),1U);
  EXPECT_FALSE(r.prefix[0].evidence.region.complete_frame);
  EXPECT_EQ(r.prefix[0].support_samples,4U);
  EXPECT_EQ(s.poll(11.5,1.5).status,PassageStoreStatus::Stale);
  for(uint32_t i=16;i<=19;++i)EXPECT_TRUE(observe(s,i,{partial}).prefix.empty());
}
TEST(UnifiedPassageStore, ExpiredBackgroundHypothesesDoNotExhaustTrackCapacity) {
  UnifiedPassageStore s;s.reset(1);
  for(uint32_t i=1;i<=3;++i)observe(s,i,{gate(1.)});
  const auto initial=observe(s,4,{gate(1.)});ASSERT_EQ(initial.prefix.size(),1U);
  const auto id=initial.target_id;
  for(uint32_t i=5;i<=30;++i) {
    auto clutter=gate(4.+i,true);clutter.quality=.1;
    auto r=observe(s,i,{gate(1.),clutter});
    ASSERT_EQ(r.status,PassageStoreStatus::Ready);EXPECT_EQ(r.target_id,id);
    EXPECT_LE(r.tracked_obstacles,8U);
  }
}
TEST(UnifiedPassageStore,ChangedBudgetCannotReuseConfirmedIdentityEvenIfModelKeyMatches) {
  auto e=gate(1.,true);auto& b=e.nominal_budget;
  b.version=1;b.body_width_m=.4;b.body_height_m=.2;b.tracking_error_m=.02;b.safety_margin_m=.05;
  UnifiedPassageStore store;store.reset(1);
  for(uint32_t i=1;i<=3;++i)observe(store,i,{e});
  auto ready=observe(store,4,{e});ASSERT_EQ(ready.status,PassageStoreStatus::Ready);
  ASSERT_EQ(ready.prefix.size(),1U);EXPECT_EQ(ready.prefix[0].evidence.nominal_budget,b);
  b.tracking_error_m=.03;
  EXPECT_EQ(observe(store,5,{e}).status,PassageStoreStatus::Ambiguous);
  store.reset(2);EXPECT_TRUE(observe(store,6,{e},2).prefix.empty());
}
TEST(UnifiedPassageStore,MalformedDeclaredBudgetWithdrawsOutput) {
  for(int fault=0;fault<5;++fault) {
    auto e=gate(1.,true);auto& b=e.nominal_budget;
    b.version=1;b.body_width_m=.4;b.body_height_m=.2;b.tracking_error_m=.02;b.safety_margin_m=.05;
    if(fault==0)b.version=2;
    if(fault==1)b.tracking_error_m=-.02;
    if(fault==2)b.body_height_m=0.;
    if(fault==3)b.safety_margin_m=std::numeric_limits<double>::quiet_NaN();
    if(fault==4)b.version=0; // unknown must not claim a nonzero margin
    UnifiedPassageStore store;store.reset(1);
    EXPECT_EQ(observe(store,1,{e}).status,PassageStoreStatus::InvalidInput)<<fault;
  }
}
} // namespace
