#include "racing_px4_control/planner_frame_adapter.hpp"
#include <gtest/gtest.h>
#include <limits>
#include <fstream>
using namespace racing_px4_control;
namespace {
using V=Eigen::Vector3d;using Q=Eigen::Quaterniond;
const Eigen::Matrix3d flip=(V(1.,-1.,-1.)).asDiagonal();
Q rotation(double roll,double pitch,double yaw) {
  return Q(Eigen::AngleAxisd(yaw,V::UnitZ())*Eigen::AngleAxisd(pitch,V::UnitY())*Eigen::AngleAxisd(roll,V::UnitX()));
}
PlannerFrameAdapter adapter(){return PlannerFrameAdapter(V(.06,.035,-.007),Q(.5,-.5,.5,-.5));}
void add(PlannerFrameAdapter& a,double t,const V& p,const Q& q,const Eigen::Matrix3d& world_to_local,const V& origin) {
  const Q attitude(world_to_local*q.toRotationMatrix()*flip);
  a.add_vio({t,p,q});
  a.add_local({t,world_to_local*p+origin,std::atan2(attitude.toRotationMatrix()(1,0),attitude.toRotationMatrix()(0,0))});
  a.add_attitude({t,attitude});
}
}
TEST(PhysicalPlannerFrame,StationaryWorldGateDoesNotMoveWhenBodyTilts) {
  auto a=adapter();const Eigen::Matrix3d w=rotation(0.,0.,.4).toRotationMatrix()*flip;
  const V origin(3.,-2.,-.4),gate(2.,.3,1.);
  double legacy_error=0.;
  for(int k=0;k<3;++k) {
    const double t=10.+k*.1;const V p(.1*k,0.,0.);const auto q=rotation(.12*k,.10*k,0.);
    add(a,t,p,q,w,origin);add(a,t+.02,p,q,w,origin);
    auto physical=a.physical_at(t+.01);ASSERT_TRUE(physical);
    EXPECT_LT((physical->point(gate)-(w*gate+origin)).norm(),1e-10);
    auto old=a.at(t+.01);ASSERT_TRUE(old);legacy_error=std::max(legacy_error,(old->point(gate)-(w*gate+origin)).norm());
  }
  EXPECT_GT(legacy_error,.2);
}
TEST(PhysicalPlannerFrame,OpticalOriginIncludesCameraLeverArm) {
  auto a=adapter();const Eigen::Matrix3d w=flip;const V p(.2,.4,1.),origin(0.,0.,0.);
  const Q q=rotation(.1,.2,.3);
  add(a,10.,p,q,w,origin);add(a,10.02,p,q,w,origin);
  auto optical=a.physical_optical_at(10.01);auto global=a.physical_at(10.01);
  ASSERT_TRUE(optical);ASSERT_TRUE(global);
  const V cam(.06,.035,-.007),ray(.3,.1,2.);const Q e(.5,-.5,.5,-.5);
  EXPECT_LT((optical->point(V::Zero())-w*(p+q*cam)).norm(),1e-10);
  EXPECT_LT((optical->point(ray)-global->point(p+q*(cam+e*ray))).norm(),1e-10);
}
TEST(PhysicalPlannerFrame,RequiresAttitudeBracketAndResetClearsAllHistories) {
  auto a=adapter();a.add_vio({10.,V::Zero(),Q::Identity()});a.add_vio({10.02,V::Zero(),Q::Identity()});
  a.add_local({10.,V::Zero(),0.});a.add_local({10.02,V::Zero(),0.});
  EXPECT_FALSE(a.physical_at(10.01));EXPECT_TRUE(a.at(10.01));
  a.add_attitude({10.,Q::Identity()});a.add_attitude({10.02,Q::Identity()});EXPECT_TRUE(a.physical_at(10.01));
  EXPECT_FALSE(a.physical_at(10.03));
  auto generation=a.generation();a.add_attitude({10.03,Q(0.,0.,0.,0.)});
  EXPECT_GT(a.generation(),generation);EXPECT_FALSE(a.physical_at(10.01));EXPECT_FALSE(a.at(10.01));
}
TEST(PhysicalPlannerFrame,InterpolatesAttitudeOnItsOwnSourceTimeBracket) {
  auto a=adapter();a.add_local({10.,V(1.,2.,3.),0.});a.add_local({10.04,V(1.,2.,3.),0.});
  a.add_attitude({10.,rotation(0.,0.,0.)});a.add_attitude({10.04,rotation(0.,.4,0.)});
  auto t=a.physical_optical_at(10.02);ASSERT_TRUE(t);
  EXPECT_LT((t->point(V::Zero())-(V(1.,2.,3.)+rotation(0.,.2,0.)*flip*V(.06,.035,-.007))).norm(),1e-10);
}

TEST(PhysicalPlannerFrame,RejectsWideBracketInvalidExtrinsicAndOutOfOrderAttitude) {
  auto a=adapter();a.add_local({10.,V::Zero(),0.});a.add_local({10.1,V::Zero(),0.});
  a.add_attitude({10.,Q::Identity()});a.add_attitude({10.1,Q::Identity()});
  EXPECT_FALSE(a.physical_optical_at(10.05));
  PlannerFrameAdapter bad(V::Zero(),Q(2.,0.,0.,0.));
  bad.add_local({10.,V::Zero(),0.});bad.add_local({10.02,V::Zero(),0.});
  bad.add_attitude({10.,Q::Identity()});bad.add_attitude({10.02,Q::Identity()});
  EXPECT_FALSE(bad.physical_optical_at(10.01));
  auto generation=a.generation();a.add_attitude({10.05,Q::Identity()});
  EXPECT_GT(a.generation(),generation);EXPECT_FALSE(a.physical_optical_at(10.05));
  EXPECT_FALSE(a.physical_optical_at(std::numeric_limits<double>::quiet_NaN()));
}

TEST(PhysicalPlannerFrame,Recorded151SourceSnapshotsMatchIndependentFrameCalculation) {
  std::ifstream input(PHYSICAL_FRAME_FIXTURE);ASSERT_TRUE(input.good());
  double time;unsigned count=0;double greatest_difference=0.;
  while(input>>time) {
    const auto vector=[&]() {V v;input>>v.x()>>v.y()>>v.z();return v;};
    const auto quaternion=[&]() {double x,y,z,w;input>>x>>y>>z>>w;return Q(w,x,y,z);};
    const V vp=vector();const Q vq=quaternion();const V lp=vector();double yaw;input>>yaw;
    const Q attitude=quaternion();const V gate=vector(),physical=vector(),legacy=vector();ASSERT_TRUE(input.good());
    PlannerFrameAdapter a(V(.061641473439,.035563242774,-.007424960323),
      Q(.500869291954,-.503052412427,.499995823483,-.496056850802));
    for(double t:{time-.005,time+.005}) {
      a.add_vio({t,vp,vq});a.add_local({t,lp,yaw});a.add_attitude({t,attitude});
    }
    auto calculated=a.physical_at(time);auto old=a.at(time);ASSERT_TRUE(calculated);ASSERT_TRUE(old);
    EXPECT_LT((calculated->point(gate)-physical).norm(),1e-7)<<count;
    EXPECT_LT((old->point(gate)-legacy).norm(),1e-7)<<count;
    greatest_difference=std::max(greatest_difference,(physical-legacy).norm());++count;
  }
  EXPECT_EQ(count,151U);EXPECT_NEAR(greatest_difference,.137843833046495,1e-7);
}
