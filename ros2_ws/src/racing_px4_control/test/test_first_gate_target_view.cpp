#include "racing_px4_control/first_gate_approach.hpp"
#include "racing_px4_control/trial_gate_geometry.hpp"
#include <gtest/gtest.h>
#include <limits>
#include <fstream>
#include <sstream>
using namespace racing_px4_control;
namespace {
PlannerObservation gate() {
  PlannerObservation o;o.epoch=0;o.track_id=2;o.source_time_s=10.;o.complete_frame=true;
  o.target={1.,.26,-1.};o.measured_center=std::array<double,3>{1.,0.,-1.};
  o.normal={-1.,0.,0.};o.polygon={{1.,-.33,-1.08},{1.,.33,-1.08},{1.,.33,-.92},{1.,-.33,-.92}};return o;
}
}
TEST(FirstGateTargetView,ProposalOffsetDoesNotChangeFullGeometryAnchor) {
  auto o=gate();auto original=o;ASSERT_TRUE(anchor_first_gate_geometry(o));
  EXPECT_EQ(o.target,*original.measured_center);EXPECT_EQ(o.source_time_s,original.source_time_s);
  EXPECT_EQ(o.track_id,original.track_id);EXPECT_EQ(o.polygon,original.polygon);
  o=original;o.complete_frame=false;EXPECT_FALSE(anchor_first_gate_geometry(o));EXPECT_EQ(o.target,original.target);
}
TEST(FirstGateTargetView,FlightScaleSmallVerticalMismatchCanUseSameNominalRegionAndTube) {
  auto o=gate();ASSERT_TRUE(anchor_first_gate_geometry(o));
  racing_planning::TrajectoryState start;start.position={.12,0.,-.95};
  ControllerCrossingEnvelope ref{{1.,0.,-.95},{1.,0.,0.},{1.8,0.,-.95}};
  PlannerCrossingPolicy p;p.allow_controller_aligned_trial=true;p.cross_track_feedback=true;
  p.maximum_speed_m_s=1.;p.maximum_acceleration_m_s2=1.5;p.post_distance_m=.8;
  auto result=build_planner_crossing(o,start,0.,0,10.05,p,&ref);
  ASSERT_TRUE(result.witness)<<result.reason;
  bool crossing=false;
  for(std::size_t i=1;i<result.witness->trajectory().piece_count();++i) {
    auto at=result.witness->trajectory().sample_at(result.witness->trajectory().break_time_s(i));
    if(std::abs(at->translation.position[0]-1.)<1e-7) {
      crossing=true;EXPECT_NEAR(at->translation.position[2],-.95,1e-7);
    }
  }
  EXPECT_TRUE(crossing);
  for(const auto& cp:result.witness->trajectory().translation_control_points_m()) {
    EXPECT_GE(cp[1],-.04-1e-8);EXPECT_LE(cp[1],.04+1e-8);
    EXPECT_GE(cp[2],-.99-1e-8);EXPECT_LE(cp[2],-.91+1e-8);
  }
}
TEST(FirstGateTargetView,RetargetingCannotBypassIdentityRegionFreshnessOrCompleteFrame) {
  for(int fault=0;fault<5;++fault) {
    auto o=gate();anchor_first_gate_geometry(o);
    racing_planning::TrajectoryState start;start.position={.12,0.,-.95};
    ControllerCrossingEnvelope ref{{1.,0.,-.95},{1.,0.,0.},{1.8,0.,-.95}};
    PlannerCrossingPolicy p;p.allow_controller_aligned_trial=true;
    p.maximum_speed_m_s=1.;p.maximum_acceleration_m_s2=1.5;p.post_distance_m=.8;
    if(fault==0)o.source_time_s=9.;
    if(fault==1){ref.center[2]=-.8;ref.terminal[2]=-.8;}
    if(fault==2)o.complete_frame=false;
    if(fault==3)o.polygon[0][0]=1.02;
    if(fault==4)o.epoch=1;
    EXPECT_FALSE(build_planner_crossing(o,start,0.,0,10.05,p,&ref).witness)<<fault;
  }
}
TEST(FirstGateTargetView,ViewDistanceScalesWithMeasuredExtentAndCameraIntrinsics) {
  GateViewIntrinsics k{848.,480.,425.8776,425.8776,424.743,248.156};
  const Eigen::Matrix3d q=Eigen::Matrix3d::Identity();
  auto a=rectangle_view_standoff(k,1.6,1.0,q,.16);
  auto b=rectangle_view_standoff(k,1.6,1.4,q,.16);
  ASSERT_TRUE(a);ASSERT_TRUE(b);EXPECT_GT(*a,1.3);EXPECT_GT(*b,*a);
  k.fy*=1.2;EXPECT_GT(*rectangle_view_standoff(k,1.6,1.0,q,.16),*a);
  k.fy=0.;EXPECT_FALSE(rectangle_view_standoff(k,1.6,1.,q,.16));
}
TEST(FirstGateTargetView,ApproachRespectsMeasuredViewDistanceWithoutMovingCloserWhenAlreadyInside) {
  FirstGateCrossingRequest r;r.id=1;r.requested_s=10.;r.activation_s=10.1;
  r.observation=gate();anchor_first_gate_geometry(r.observation);r.observation.target[0]=2.;
  r.observation.minimum_view_standoff_m=1.4;r.start.position={0.,0.,-1.};
  r.policy.allow_controller_aligned_trial=true;r.policy.maximum_speed_m_s=1.;
  r.policy.maximum_acceleration_m_s2=1.5;r.policy.maximum_age_s=.2;
  auto result=prepare_first_gate_approach(r);ASSERT_TRUE(result.witness)<<result.reason;
  EXPECT_NEAR(result.witness->trajectory().realized_terminal_knot().translation.position[0],.6,1e-7);
  for(const auto& cp:result.witness->trajectory().translation_control_points_m())EXPECT_LE(cp[0],.6+1e-8);
  r.start.position[0]=.8;EXPECT_FALSE(prepare_first_gate_approach(r).witness);
  r.start.position[0]=0.;r.observation.minimum_view_standoff_m=std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(prepare_first_gate_approach(r).witness);
}

TEST(FirstGateTargetView,AngledGateFitsAtActualHorizontalNormalApproachEndpoint) {
  GateViewIntrinsics k{848.,480.,425.8776,425.8776,424.743,248.156};
  const Eigen::Matrix3d rotation=Eigen::AngleAxisd(.18,Eigen::Vector3d::UnitY()).toRotationMatrix();
  const auto distance=rectangle_view_standoff(k,1.6,.7,rotation,.16);ASSERT_TRUE(distance);
  const auto n=rotation.col(2).eval();const Eigen::Vector3d center=*distance*Eigen::Vector3d(n.x(),0.,n.z())/(n.x()*n.x()+n.z()*n.z());
  for(double x:{-.5,.5})for(double y:{-.5,.5}) {
    const Eigen::Vector3d corner=center+rotation*Eigen::Vector3d(x*1.6,y*.7,0.);
    EXPECT_LE(k.fx*(corner.x()+.16)/(corner.z()-.16)+k.cx,k.width-1.-24.+1e-7);
    EXPECT_GE(k.fx*(corner.x()-.16)/(corner.z()-.16)+k.cx,24.-1e-7);
    EXPECT_LE(k.fy*(corner.y()+.16)/(corner.z()-.16)+k.cy,k.height-1.-24.+1e-7);
    EXPECT_GE(k.fy*(corner.y()-.16)/(corner.z()-.16)+k.cy,24.-1e-7);
  }
}

TEST(FirstGateTargetView,RecordedFullFramesKeepIdentityEvenWhenFeasibleRegionExcludesCenter) {
  std::ifstream input(FIRST_GATE_GEOMETRY_FIXTURE);ASSERT_TRUE(input.good());
  std::string line;unsigned frames=0,off_center_regions=0;
  while(std::getline(input,line)) {
    std::istringstream row(line);PlannerObservation o;std::array<double,3> center;std::size_t count;
    row>>o.source_time_s>>o.track_id;
    for(auto& v:o.target)row>>v;
    for(auto& v:center)row>>v;
    for(auto& v:o.normal)row>>v;
    row>>count;ASSERT_GE(count,3U);ASSERT_LE(count,32U);
    o.polygon.resize(count);for(auto& p:o.polygon)for(auto& v:p)row>>v;
    ASSERT_FALSE(row.fail());o.complete_frame=true;o.measured_center=center;
    const bool center_inside=inside_nominal_gate_region(o,center);
    if(!center_inside)++off_center_regions;
    const auto polygon=o.polygon;
    ASSERT_TRUE(anchor_first_gate_geometry(o))<<frames;
    EXPECT_EQ(o.target,center);EXPECT_EQ(o.polygon,polygon);
    ControllerCrossingEnvelope ref;ref.center=center;
    EXPECT_EQ(controller_trial_gate_target(o,ref).has_value(),center_inside);
    ++frames;
  }
  EXPECT_EQ(frames,79U);EXPECT_EQ(off_center_regions,40U);
}

TEST(FirstGateTargetView,ViewUsesPlannedNormalAndMeasuredCenterOffset) {
  GateViewIntrinsics k{848.,480.,425.8776,425.8776,424.743,248.156};
  const Eigen::Vector3d normal(-std::sin(.18),0.,-std::cos(.18)),offset(.06,0.,0.);
  auto distance=rectangle_view_standoff(k,1.6,.7,Eigen::Matrix3d::Identity(),.16,
    GateViewApproach{normal,offset});ASSERT_TRUE(distance);
  const Eigen::Vector3d center=-*distance*normal;
  for(double x:{-.5,.5})for(double y:{-.5,.5}) {
    const Eigen::Vector3d corner=center+offset+Eigen::Vector3d(x*1.6,y*.7,0.);
    EXPECT_LE(k.fx*(corner.x()+.16)/(corner.z()-.16)+k.cx,k.width-25.+1e-7);
    EXPECT_GE(k.fx*(corner.x()-.16)/(corner.z()-.16)+k.cx,24.-1e-7);
  }
}
