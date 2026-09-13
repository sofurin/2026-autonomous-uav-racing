#include "racing_px4_control/joint_aperture_execution.hpp"
#include "racing_px4_control/remembered_aperture.hpp"
#include <racing_planning/global_spline_minimum_jerk_candidate.hpp>
#include <gtest/gtest.h>
#include <cmath>
using namespace racing_px4_control;
namespace {
PlannerCrossingPolicy policy() {
  PlannerCrossingPolicy p;p.independent_aperture=p.geometry_verified=true;
  p.maximum_speed_m_s=2.;p.maximum_acceleration_m_s2=2.;
  p.maximum_duration_s=30.;p.post_distance_m=1.;return p;
}
std::vector<PlannerObservation> gates(double time=10.) {
  std::vector<PlannerObservation> out;
  for(unsigned i=0;i<3;++i) {
    PlannerObservation o;o.track_id=i+1;o.epoch=i;o.source_time_s=time;
    o.complete_frame=o.error_region_checked=o.error_region_nonempty=true;
    o.normal={-1.,0.,0.};o.center_error_m=.01;o.normal_error_rad=o.in_plane_error_rad=.001;
    const double x=2.+2.*i;o.target={x,.2,-1.};o.measured_center=std::array<double,3>{x,0.,-1.};
    o.nominal_budget={1,.4,.4,0.,.05};o.geometry_valid_until_s=time+30.;
    o.polygon={{x,-.6,-1.4},{x,.6,-1.4},{x,.6,-.6},{x,-.6,-.6}};
    out.push_back(o);
  }
  return out;
}
racing_planning::GlobalQuinticBsplineTrajectory path() {
  racing_planning::MinimumJerkCandidateRequest r;
  r.start.translation.position={0.,.2,-1.};
  r.terminal.translation.position={7.,.2,-1.};
  r.interior_positions_m={{2.,.2,-1.},{4.,.2,-1.},{6.,.2,-1.}};
  r.interior_yaw_states.resize(3);r.piece_durations_s={5.,3.,3.,4.};
  return racing_planning::build_uncertified_global_spline_minimum_jerk_candidate(r).candidate->trajectory();
}
}
TEST(JointApertureExecution,ExactCurvePassesThreeGatesWithNonzeroInteriorSpeed) {
  auto curve=path();auto result=check_joint_aperture_execution(curve,gates(),{1,1,2},0,10.05,policy());
  ASSERT_TRUE(result.plan)<<result.reason;
  ASSERT_EQ(result.plan->crossing_times_s.size(),3U);
  for(double t:result.plan->crossing_times_s) {
    auto s=result.plan->witness.trajectory().sample_at(t);ASSERT_TRUE(s);
    EXPECT_GT(s->translation.velocity[0],.05);
  }
  for(double t=0.;t<=15.;t+=.031) {
    auto a=curve.sample_at(t),b=result.plan->witness.trajectory().sample_at(t);
    for(int k=0;k<3;++k) {
      EXPECT_NEAR(a->translation.position[k],b->translation.position[k],1e-8);
      EXPECT_NEAR(a->translation.velocity[k],b->translation.velocity[k],1e-8);
      EXPECT_NEAR(a->translation.acceleration[k],b->translation.acceleration[k],1e-8);
    }
  }
}
TEST(JointApertureExecution,CurrentPartialUsesOriginalFullTimestampAndRestrictsWholePath) {
  auto observations=gates();
  for(auto& full:observations) {
    full.geometry_valid_until_s.reset();
    auto partial=full;partial.source_time_s=10.1;partial.complete_frame=false;
    for(auto& v:partial.polygon)v[1]=v[1]<0.?.1:.3;
    auto prepared=prepare_remembered_aperture(full,partial,{.005,.001,.001,40.},10.11,policy());
    ASSERT_TRUE(prepared.geometry)<<prepared.reason;full=*prepared.geometry;
    EXPECT_DOUBLE_EQ(full.source_time_s,10.);
  }
  auto accepted=check_joint_aperture_execution(path(),observations,{1,1,2},0,10.11,policy());
  ASSERT_TRUE(accepted.plan)<<accepted.reason;
  for(auto& v:observations[1].selection_polygon)v[1]+=.3;
  EXPECT_FALSE(check_joint_aperture_execution(path(),observations,{1,1,2},0,10.11,policy()).plan);
}
TEST(JointApertureExecution,RejectsUnboundOrderDynamicsExpiryAndUnknownGeometry) {
  for(int fault=0;fault<7;++fault) {
    auto o=gates();auto p=policy();
    if(fault==0)o[1].track_id=o[0].track_id;
    if(fault==1)o[1].epoch=2;
    if(fault==2)o[1].source_time_s=9.;
    if(fault==3)o[1].in_plane_error_rad=-1.;
    if(fault==4)o[1].geometry_valid_until_s=14.;
    if(fault==5)p.maximum_speed_m_s=.2;
    if(fault==6)o[1].target[1]=.4;
    EXPECT_FALSE(check_joint_aperture_execution(path(),o,{1,1,2},0,10.05,p).plan)<<fault;
  }
}
