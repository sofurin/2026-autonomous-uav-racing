#include "racing_px4_control/first_gate_approach.hpp"
#include <gtest/gtest.h>
#include <Eigen/Core>
#include <cmath>
#include <limits>
namespace racing_px4_control {
namespace {
FirstGateCrossingRequest request() {
  FirstGateCrossingRequest r;
  r.id=1;r.requested_s=10.;r.activation_s=10.1;
  r.observation.epoch=0;r.observation.track_id=7;
  r.observation.complete_frame=true;r.observation.source_time_s=9.95;
  r.observation.target={2.,0.,-1.};r.observation.normal={-1.,0.,0.};
  r.start.position={0.,0.,-.6};r.start.velocity={.15,0.,-.10};
  r.policy.allow_controller_aligned_trial=true;
  r.policy.maximum_age_s=.2;r.policy.maximum_speed_m_s=1.;
  r.policy.maximum_acceleration_m_s2=1.5;r.policy.cross_track_feedback=true;
  return r;
}
void check(const FirstGateCrossingRequest& r,const PlannerCrossingResult& result) {
  ASSERT_TRUE(result.witness) << result.reason;
  const auto& p=result.witness->trajectory();
  const auto& start=p.realized_start_knot().translation;
  EXPECT_EQ(start.position,r.start.position);
  for(int i=0;i<3;++i) {
    EXPECT_NEAR(start.velocity[i],r.start.velocity[i],1e-8);
    EXPECT_NEAR(start.acceleration[i],r.start.acceleration[i],1e-8);
  }
  const auto& end=p.realized_terminal_knot().translation;
  EXPECT_NEAR(end.position[2],r.observation.target[2],1e-8);
  EXPECT_LE((Eigen::Vector3d(end.position.data())-Eigen::Vector3d(r.start.position.data())).norm(),1.2+1e-8);
  for(double v:end.velocity) EXPECT_NEAR(v,0.,1e-8);
  for(double a:end.acceleration) EXPECT_NEAR(a,0.,1e-8);
  EXPECT_LE(p.duration_s(),r.policy.maximum_duration_s);
  const Eigen::Vector3d low=Eigen::Vector3d(r.start.position.data()).cwiseMin(Eigen::Vector3d(end.position.data()))-Eigen::Vector3d::Constant(.12);
  const Eigen::Vector3d high=Eigen::Vector3d(r.start.position.data()).cwiseMax(Eigen::Vector3d(end.position.data()))+Eigen::Vector3d::Constant(.12);
  for(const auto& cp:p.translation_control_points_m()) {
    const Eigen::Vector3d delta=Eigen::Vector3d(cp.data())-Eigen::Vector3d(r.observation.target.data());
    EXPECT_GE(delta.dot(Eigen::Vector3d(r.observation.normal.data())),.9-1e-8);
    const Eigen::Vector3d from_head=Eigen::Vector3d(cp.data())-Eigen::Vector3d(r.start.position.data());
    EXPECT_GE(from_head.dot(-Eigen::Vector3d(r.observation.normal.data())),-.05-1e-8);
    for(int axis=0;axis<3;++axis) {
      EXPECT_GE(cp[axis],low[axis]-1e-8);EXPECT_LE(cp[axis],high[axis]+1e-8);
    }
  }
  for(double t=0.;t<p.duration_s();t+=.01) {
    const auto sample=p.sample_at(t);
    EXPECT_LE(Eigen::Vector3d(sample->translation.velocity.data()).norm(),r.policy.maximum_speed_m_s-planner_feedback_speed_reserve(r.policy)+1e-8);
    EXPECT_LE(Eigen::Vector3d(sample->translation.acceleration.data()).norm(),r.policy.maximum_acceleration_m_s2*2./3.+1e-8);
  }
}
}
TEST(FirstGateApproach,FullSingleObservationProducesStoppingForwardClimbAndDescent) {
  for(double z:{-.6,-1.4}) {
    auto r=request();r.start.position[2]=z;r.start.velocity[2]=(z> -1.)?-.10:.10;
    check(r,prepare_first_gate_approach(r));
  }
}
TEST(FirstGateApproach,SmallReverseDriftAndRealAccelerationRemainBounded) {
  auto r=request();r.start.velocity[0]=-.05;r.start.acceleration={.04,0.,-.03};
  check(r,prepare_first_gate_approach(r));
}
TEST(FirstGateApproach,RejectsTooClosePartialStaleFutureAndWrongIdentity) {
  auto base=request();
  for(int fault=0;fault<9;++fault) {
    auto r=base;
    if(fault==0)r.start.position[0]=1.05;
    if(fault==1)r.observation.complete_frame=false;
    if(fault==2)r.observation.source_time_s=9.;
    if(fault==3)r.observation.source_time_s=10.01;
    if(fault==4)r.observation.track_id=0;
    if(fault==5)r.observation.epoch=1;
    if(fault==6)r.start.velocity[0]=-.061;
    if(fault==7)r.yaw=.21;
    if(fault==8)r.policy.tracking_allowance_m=.90;
    EXPECT_FALSE(prepare_first_gate_approach(r).witness)<<fault;
  }
}
TEST(FirstGateApproach,ReachesAcquisitionHeightWithForwardMotion) {
  auto r=request();auto result=prepare_first_gate_approach(r);
  ASSERT_TRUE(result.witness)<<result.reason;
  const auto& p=result.witness->trajectory();bool flowing=false;
  for(double t=0.;t<p.duration_s();t+=.005) {
    const auto s=p.sample_at(t);
    if(std::abs(s->translation.position[2]+1.)<=.1 && s->translation.velocity[0]>=.2)flowing=true;
  }
  EXPECT_TRUE(flowing);
}
TEST(FirstGateApproach,RejectsHeightBudgetAndDurationAndNonfiniteState) {
  auto r=request();r.start.position[2]=.21;EXPECT_FALSE(prepare_first_gate_approach(r).witness);
  r=request();r.policy.maximum_duration_s=.5;EXPECT_FALSE(prepare_first_gate_approach(r).witness);
  r=request();r.start.velocity[1]=std::numeric_limits<double>::quiet_NaN();EXPECT_FALSE(prepare_first_gate_approach(r).witness);
}
TEST(FirstGateApproach,DistantTargetCapsDisplacementWithoutSacrificingHeight) {
  auto r=request();r.observation.target[0]=4.;
  auto result=prepare_first_gate_approach(r);check(r,result);
  ASSERT_TRUE(result.witness);
  EXPECT_LT(result.witness->trajectory().realized_terminal_knot().translation.position[0],1.2);
}
TEST(FirstGateApproach,TiltedNormalStillStopsAtCenterHeightBeforePlane) {
  auto r=request();r.observation.normal={-std::cos(.1),0.,std::sin(.1)};
  check(r,prepare_first_gate_approach(r));
}

TEST(FirstGateApproach,BrakesFastClimbWithinExistingRouteBounds) {
  for(double height_gap:{.25,.30,.35}) {
    SCOPED_TRACE(height_gap);auto r=request();
    r.start.position={0.,0.,-.8};r.start.velocity={.02,0.,-.57};
    r.observation.target={2.,0.,-.8-height_gap};
    check(r,prepare_first_gate_approach(r));
  }
}

TEST(FirstGateApproach,FastClimbCannotBypassImpossibleHeightBrakeOrDurationBounds) {
  auto r=request();r.start.position={0.,0.,-1.};r.start.velocity={0.,0.,-.7};
  // With at most 1 m/s^2 acceleration, stopping .7 m/s takes >=.245 m;
  // the unchanged route permits only .12 m above this starting height.
  r.observation.target[2]=-1.;
  EXPECT_FALSE(prepare_first_gate_approach(r).witness);
  r=request();r.start.position={0.,0.,-.8};r.start.velocity={.02,0.,-.57};
  r.observation.target={2.,0.,-1.1};r.policy.maximum_duration_s=1.;
  EXPECT_FALSE(prepare_first_gate_approach(r).witness);
}

TEST(FirstGateApproach,Recorded195851InitialClimbCanBrakeBeforeUnconfirmedGate) {
  // Reconstructed from source-time VIO/local interpolation and deployment's
  // camera transform; start includes the controller's 0.10 s activation lead.
  auto r=request();
  r.requested_s=1789041626.129974;r.activation_s=1789041626.2299738;
  r.observation.source_time_s=1789041626.0777078;
  r.observation.target={0.3183310672393168,1.4233127310207525,-1.156816171739919};
  r.observation.normal={-0.045206438292318796,-0.9945350890271105,0.09410810077118857};
  r.start.position={-0.0625848911702633,-0.0046602513641119,-0.9177492439746857};r.start.velocity={-0.0352322980761528,-0.015757324174046516,-0.5700536370277405};
  r.yaw=1.365572214126587;r.policy.maximum_age_s=.5;
  r.policy.tracking_allowance_m=.16;r.policy.tracking_full_speed_fraction=.6;
  r.policy.tracking_hold_fraction=.9;
  check(r,prepare_first_gate_approach(r));
}

}
