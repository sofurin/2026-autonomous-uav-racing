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
    uint32_t epoch=1,double steady=-1.,const std::vector<uint8_t>& sequence={}) {
  std_msgs::msg::Header h;h.frame_id="global";h.stamp.sec=10+i/10;h.stamp.nanosec=(i%10)*100000000U;
  for(auto & o:v) {
    o.region.header=h;
    if(o.full_source.version==1) {o.full_source.header=h;o.full_source.source_frame_index=1000+i;}
  }
  return s.observe(h,i,epoch,v,Eigen::Vector3d::Zero(),10.+i*.1,
    steady<0?i*.1:steady,0,sequence);
}
PassageEvidence source_gate(double z) {
  auto e=gate(z,true);e.center_error_m=.05;e.normal_error_rad=.03;
  e.error_region_checked=e.error_region_nonempty=true;e.opening_region_version=1;
  auto& b=e.nominal_budget;b.version=1;b.body_width_m=.4;b.body_height_m=.2;
  b.tracking_error_m=.02;b.safety_margin_m=.05;
  auto& s=e.full_source;s.version=1;s.shape=e.shape;s.model_key=e.model_key;
  s.nominal_budget=b;s.quality=e.quality;s.center_error_m=e.center_error_m;
  s.normal_error_rad=e.normal_error_rad;s.in_plane_error_rad=-1.;
  s.error_region_checked=s.error_region_nonempty=true;
  s.plane_pose.position.z=z;s.plane_pose.orientation.x=1.;s.plane_pose.orientation.w=0.;
  s.crossing_target.z=z;
  for(const auto& p:e.region.polygon) {
    geometry_msgs::msg::Point v;v.x=p.x();v.y=p.y();v.z=p.z();s.nominal_region.push_back(v);
    const Eigen::Vector3d raw=e.region.center+3.*(p-e.region.center);e.opening_region.push_back(raw);
    v.x=raw.x();v.y=raw.y();v.z=raw.z();s.opening_region.push_back(v);
  }
  return e;
}
PassageEvidence partial_from_source(double z) {
  auto e=source_gate(z);e.region.complete_frame=false;e.source_mask=2;
  e.full_source=racing_interfaces::msg::FullPassageSource{};e.opening_region_version=0;e.opening_region.clear();
  e.center_error_m=.09;e.normal_error_rad=e.in_plane_error_rad=-1.;
  return e;
}
TEST(UnifiedPassageStore,PartialUpdatesKeepOriginalFullSourceTimeAndExpireWithoutRefresh) {
  UnifiedPassageStore store;store.reset(1);
  for(uint32_t i=1;i<=3;++i)observe(store,i,{source_gate(1.)});
  auto partial=partial_from_source(1.);
  partial.region.center.x()+=.02;partial.region.target.x()+=.02;
  for(auto& p:partial.region.polygon)p.x()+=.02;
  uint64_t id=0;
  for(uint32_t i=4;i<=9;++i) {
    auto r=observe(store,i,{partial});ASSERT_EQ(r.prefix.size(),1U);
    const auto& g=r.prefix.front();if(!id)id=g.id;EXPECT_EQ(g.id,id);
    EXPECT_DOUBLE_EQ(g.evidence.region.center.x(),.02);
    EXPECT_LT(g.evidence.normal_error_rad,0.);
    EXPECT_FALSE(g.evidence.region.complete_frame);
    EXPECT_EQ(g.evidence.opening_region_version,0);
    if(i<=8) {
      EXPECT_EQ(g.evidence.full_source.version,2);
      EXPECT_EQ(g.evidence.full_source.header.stamp.nanosec,300000000U);
      EXPECT_EQ(g.evidence.full_source.source_frame_index,1003U);
      EXPECT_DOUBLE_EQ(g.evidence.full_source.plane_pose.position.x,0.);
    } else EXPECT_EQ(g.evidence.full_source.version,0);
  }
}
TEST(UnifiedPassageStore,MemoryStaysWithItsGateAndCannotBeInjectedAsNewEvidence) {
  UnifiedPassageStore store;store.reset(1);
  for(uint32_t i=1;i<=3;++i)observe(store,i,{source_gate(1.),source_gate(3.)});
  auto r=observe(store,4,{partial_from_source(1.),partial_from_source(3.)});
  ASSERT_EQ(r.prefix.size(),2U);
  for(size_t i=0;i<2;++i) {
    EXPECT_EQ(r.prefix[i].evidence.full_source.version,2);
    EXPECT_DOUBLE_EQ(r.prefix[i].evidence.full_source.plane_pose.position.z,1.+2.*i);
  }
  auto injected=r.prefix.front().evidence;
  EXPECT_EQ(observe(store,5,{injected}).status,PassageStoreStatus::InvalidInput);
}
TEST(UnifiedPassageStore,FaultResetAndWallTimeExpiryClearFullMemory) {
  for(int mode=0;mode<4;++mode) {
    UnifiedPassageStore store;store.reset(1);
    for(uint32_t i=1;i<=3;++i)observe(store,i,{source_gate(1.)});
    uint32_t epoch=1;
    if(mode==0)store.invalidate();
    if(mode==1) {store.reset(2);epoch=2;}
    if(mode==2)EXPECT_EQ(observe(store,4,{gate(1.),gate(1.1)}).status,PassageStoreStatus::Ambiguous);
    PassageStoreResult r;
    for(uint32_t i=5;i<=7;++i)
      r=observe(store,i,{partial_from_source(1.)},epoch,mode==3?1.+i*.1:i*.1);
    ASSERT_EQ(r.prefix.size(),1U)<<mode;
    EXPECT_EQ(r.prefix.front().evidence.full_source.version,0)<<mode;
  }
}
TEST(UnifiedPassageStore,PollExpiresReferenceWhilePartialCandidateRemainsFresh) {
  for(bool wall_only:{false,true}) {
    UnifiedPassageStore store;store.reset(1);
    for(uint32_t i=1;i<=3;++i)observe(store,i,{source_gate(1.)});
    for(uint32_t i=4;i<=7;++i)observe(store,i,{partial_from_source(1.)});
    auto r=store.poll(10.8,.8);ASSERT_EQ(r.prefix.size(),1U);
    EXPECT_EQ(r.prefix.front().evidence.full_source.version,2);
    r=store.poll(wall_only?10.8:10.800001,wall_only?.800001:.8);
    ASSERT_EQ(r.status,PassageStoreStatus::Ready);ASSERT_EQ(r.prefix.size(),1U);
    EXPECT_EQ(r.prefix.front().evidence.full_source.version,0);
  }
}
TEST(UnifiedPassageStore,RememberedSourceRejectsFutureExpiredAndChangedIdentity) {
  UnifiedPassageStore store;store.reset(1);
  for(uint32_t i=1;i<=3;++i)observe(store,i,{source_gate(1.)});
  const auto r=observe(store,4,{partial_from_source(1.)});ASSERT_EQ(r.prefix.size(),1U);
  const auto valid=r.prefix.front().evidence;ASSERT_TRUE(valid_full_passage_source(valid));
  for(int fault=0;fault<6;++fault) {
    auto e=valid;
    if(fault==0)e.full_source.header=e.region.header;
    if(fault==1)e.full_source.header.stamp.nanosec=500000000U;
    if(fault==2) {e.full_source.header.stamp.sec=9;e.full_source.header.stamp.nanosec=899999999U;}
    if(fault==3)e.full_source.model_key="different-opening";
    if(fault==4)e.full_source.nominal_budget.tracking_error_m+=.01;
    if(fault==5)e.region.complete_frame=true;
    EXPECT_FALSE(valid_full_passage_source(e))<<fault;
  }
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
TEST(UnifiedPassageStore,RetainsFreshFullFutureWithoutInventingANewObservation) {
  UnifiedPassageStore s;s.reset(1);
  PassageStoreResult r;
  for(uint32_t i=1;i<=3;++i)r=observe(s,i,{source_gate(1.),source_gate(3.)});
  ASSERT_EQ(r.prefix.size(),2U);const auto id=r.prefix[1].id;
  r=observe(s,4,{source_gate(1.)});ASSERT_EQ(r.prefix.size(),2U);
  EXPECT_EQ(r.prefix[1].id,id);
  EXPECT_EQ(r.prefix[1].support_samples,3U);
  EXPECT_EQ(r.prefix[1].evidence.region.header.stamp.nanosec,300000000U);
  for(uint32_t i=5;i<=9;++i)r=observe(s,i,{source_gate(1.)});
  EXPECT_EQ(r.prefix.size(),1U);
}
TEST(UnifiedPassageStore,OffsetGatesAreNotRequiredToBeCollinear) {
  UnifiedPassageStore s;s.reset(1);auto next=gate(3.,true);
  next.region.center.y()=.6;next.region.target.y()=.6;
  for(auto& p:next.region.polygon)p.y()+=.6;
  PassageStoreResult r;
  for(uint32_t i=1;i<=3;++i)r=observe(s,i,{gate(1.),next});
  ASSERT_EQ(r.prefix.size(),2U);
}

TEST(UnifiedPassageStore,SequentialCrossingRetainsFutureIdentityButRestartDoesNot) {
  UnifiedPassageStore s;s.reset(1);PassageStoreResult r;
  for(uint32_t i=1;i<=3;++i)r=observe(s,i,{source_gate(1.),source_gate(3.)});
  ASSERT_EQ(r.prefix.size(),2U);const auto future=r.prefix[1].id;
  s.advance_epoch(2);
  r=observe(s,4,{source_gate(3.)},2);ASSERT_EQ(r.prefix.size(),1U);
  EXPECT_EQ(r.target_id,future);EXPECT_EQ(r.prefix[0].support_samples,4U);
  s.advance_epoch(4); // Epoch jump is not evidence of one crossing.
  EXPECT_TRUE(observe(s,5,{source_gate(3.)},4).prefix.empty());
  s.reset(1);
  EXPECT_TRUE(observe(s,6,{source_gate(3.)},1).prefix.empty());
}

TEST(UnifiedPassageStore,KnownCourseDoesNotSkipAnUnseenIntermediateShape) {
  UnifiedPassageStore s;s.reset(1);auto circle=gate(3.,true);circle.shape=2;
  PassageStoreResult r;
  for(uint32_t i=1;i<=3;++i)r=observe(s,i,{gate(1.),circle},1,-1.,{1,1,2});
  EXPECT_EQ(r.prefix.size(),1U);
  s.reset(1);
  for(uint32_t i=4;i<=6;++i)r=observe(s,i,{gate(1.),gate(2.,true),circle},1,-1.,{1,1,2});
  EXPECT_EQ(r.prefix.size(),3U);
}
TEST(UnifiedPassageStore,PollDoesNotKeepAnExpiredFutureInAFreshCurrentPrefix) {
  UnifiedPassageStore s;s.reset(1);
  for(uint32_t i=1;i<=3;++i)observe(s,i,{source_gate(1.),source_gate(3.)});
  for(uint32_t i=4;i<=7;++i)observe(s,i,{source_gate(1.)});
  EXPECT_EQ(s.poll(10.71,.71).prefix.size(),2U);
  EXPECT_EQ(s.poll(10.81,.81).prefix.size(),1U);
}

TEST(UnifiedPassageStore,BriefMissingCurrentDoesNotEraseFreshFutureSource) {
  UnifiedPassageStore s;s.reset(1);
  for(uint32_t i=1;i<=3;++i)observe(s,i,{source_gate(1.),source_gate(3.)});
  EXPECT_EQ(observe(s,4,{}).status,PassageStoreStatus::Missing);
  const auto r=observe(s,5,{source_gate(1.)});
  ASSERT_EQ(r.prefix.size(),2U);
  EXPECT_EQ(r.prefix[1].support_samples,3U);
  EXPECT_EQ(r.prefix[1].evidence.region.header.stamp.nanosec,300000000U);
}

TEST(UnifiedPassageStore,ConfiguredCourseConstrainsCurrentGateWhenLiveShapeIsUnknown) {
  UnifiedPassageStore s;s.reset(1);auto circle=gate(1.,true);circle.shape=2;
  for(uint32_t i=1;i<=3;++i)EXPECT_TRUE(observe(s,i,{circle},1,-1.,{1,1,2}).prefix.empty());
  s.reset(2);
  PassageStoreResult r;
  for(uint32_t i=4;i<=6;++i)r=observe(s,i,{gate(1.)},2,-1.,{1,1,2});
  ASSERT_EQ(r.prefix.size(),1U);EXPECT_EQ(r.prefix[0].evidence.shape,1U);
}


TEST(UnifiedPassageStore,ConfirmationToleratesMeasuredSourceGapButStillExpires) {
  for(uint8_t shape:{1,2})for(int64_t gap_ns:{300182000LL,350000000LL,350001000LL}) {
    UnifiedPassageStore s;s.reset(1);
    const auto at=[&](uint32_t index,int64_t offset_ns) {
      std_msgs::msg::Header h;h.frame_id="global";h.stamp.sec=10;
      h.stamp.nanosec=static_cast<uint32_t>(offset_ns);
      auto a=source_gate(1.),b=source_gate(3.);
      for(auto* e:{&a,&b}) {
        e->shape=shape;e->full_source.shape=shape;
        e->region.header=h;e->full_source.header=h;
        e->full_source.source_frame_index=index;
      }
      const double offset=offset_ns*1e-9;
      return s.observe(h,index,1,{a,b},Eigen::Vector3d::Zero(),10.+offset,offset,shape,{shape,shape});
    };
    EXPECT_TRUE(at(1,100000000).prefix.empty());
    EXPECT_TRUE(at(2,233415000).prefix.empty());
    auto r=at(3,233415000+gap_ns);
    if(gap_ns<=350000000) {
      ASSERT_EQ(r.prefix.size(),2U)<<int(shape)<<":"<<gap_ns;
      EXPECT_EQ(r.prefix[1].support_samples,3U);
    } else EXPECT_TRUE(r.prefix.empty());
  }
}

TEST(UnifiedPassageStore,BackgroundAmbiguityDoesNotEraseUnrelatedFullSources) {
  UnifiedPassageStore s;s.reset(1);PassageStoreResult r;
  for(uint32_t i=1;i<=3;++i)r=observe(s,i,{source_gate(1.),source_gate(3.),source_gate(5.)});
  ASSERT_EQ(r.prefix.size(),3U);const auto active=r.target_id;
  auto duplicate=source_gate(5.1);
  r=observe(s,4,{source_gate(1.),source_gate(5.),duplicate});
  EXPECT_EQ(r.status,PassageStoreStatus::Ambiguous);EXPECT_TRUE(r.prefix.empty());
  r=observe(s,5,{partial_from_source(1.),partial_from_source(3.)});
  ASSERT_EQ(r.prefix.size(),2U);EXPECT_EQ(r.target_id,active);
  for(const auto& view:r.prefix) {
    EXPECT_EQ(view.evidence.full_source.version,2);
    EXPECT_EQ(view.evidence.full_source.header.stamp.nanosec,300000000U);
  }
  // Neither duplicate is allowed to contribute support to the conflicted gate.
  r=observe(s,6,{source_gate(1.),source_gate(3.),source_gate(5.)});
  ASSERT_EQ(r.prefix.size(),3U);
  EXPECT_EQ(r.prefix[2].support_samples,4U);
}

TEST(UnifiedPassageStore,ActiveConflictClearsOnlyItsFullMemory) {
  UnifiedPassageStore s;s.reset(1);
  for(uint32_t i=1;i<=3;++i)observe(s,i,{source_gate(1.),source_gate(3.)});
  auto changed=source_gate(1.);changed.shape=2;changed.full_source.shape=2;
  EXPECT_EQ(observe(s,4,{changed}).status,PassageStoreStatus::Ambiguous);
  auto r=observe(s,5,{partial_from_source(1.)});ASSERT_EQ(r.prefix.size(),2U);
  EXPECT_EQ(r.prefix[0].support_samples,4U);
  EXPECT_EQ(r.prefix[0].evidence.full_source.version,0);
  EXPECT_EQ(r.prefix[1].evidence.full_source.header.stamp.nanosec,300000000U);
}

} // namespace
