#include <gtest/gtest.h>
#include "racing_px4_control/planner_crossing.hpp"
#include <limits>

using namespace racing_px4_control;
namespace {
PlannerObservation gate() {
  PlannerObservation o;
  o.epoch=0; o.track_id=1; o.source_time_s=10.; o.complete_frame=true;
  o.error_region_checked=true; o.error_region_nonempty=true;
  o.center_error_m=.02; o.normal_error_rad=.02; o.in_plane_error_rad=.02;
  o.target={1.,0.,-1.}; o.normal={-1.,0.,0.};
  o.polygon={{1.,-.4,-1.4},{1.,-.4,-.6},{1.,.4,-.6},{1.,.4,-1.4}};
  return o;
}
PlannerCrossingPolicy policy() {
  PlannerCrossingPolicy p; p.geometry_verified=true; return p;
}
racing_planning::TrajectoryState start() {
  racing_planning::TrajectoryState s; s.position={0.,0.,-1.}; return s;
}
TEST(PlannerCrossing, RejectsUnverifiedGeometryAndEmptyOrUnknownErrorRegion) {
  auto o=gate(); auto p=policy(); p.geometry_verified=false;
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,0,10.05,p).witness);
  p=policy(); o.error_region_nonempty=false;
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,0,10.05,p).witness);
  o=gate(); o.normal_error_rad=-1.;
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,0,10.05,p).witness);
}
TEST(PlannerCrossing, RejectsStaleFutureWrongEpochAndFourthGate) {
  EXPECT_FALSE(build_planner_crossing(gate(),start(),0.,0,11.,policy()).witness);
  EXPECT_FALSE(build_planner_crossing(gate(),start(),0.,0,9.,policy()).witness);
  EXPECT_FALSE(build_planner_crossing(gate(),start(),0.,1,10.05,policy()).witness);
  auto o=gate(); o.epoch=3;
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,3,10.05,policy()).witness);
}
TEST(PlannerCrossing, RejectsPartialMalformedAndWrongSide) {
  auto o=gate(); o.complete_frame=false;
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,0,10.05,policy()).witness);
  o=gate(); o.target[0]=std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,0,10.05,policy()).witness);
  o=gate(); o.normal={1.,0.,0.};
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,0,10.05,policy()).witness);
  o=gate(); o.polygon[0][0]=1.1;
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,0,10.05,policy()).witness);
}
TEST(PlannerCrossing, RebuildsMincoWithContinuousDynamicsAndCorridorWitness) {
  auto result=build_planner_crossing(gate(),start(),0.,0,10.05,policy());
  ASSERT_TRUE(result.witness) << result.reason;
  const auto & w=*result.witness;
  EXPECT_LE(w.bounds().maximum_returned_velocity_field_norm_m_s,.65);
  EXPECT_LE(w.bounds().maximum_returned_acceleration_field_norm_m_s2,.6);
  auto a=w.trajectory().sample_at(0.);
  auto b=w.trajectory().sample_at(w.trajectory().duration_s());
  ASSERT_TRUE(a); ASSERT_TRUE(b);
  EXPECT_NEAR(a->translation.position[0],0.,1e-8);
  EXPECT_NEAR(b->translation.position[0],1.5,1e-8);
  EXPECT_NEAR(b->translation.velocity[0],0.,1e-8);
  EXPECT_GT(w.trajectory().duration_s(),3.);
}
TEST(PlannerCrossing, RejectsStartOutsideErodedApertureTube) {
  auto s=start(); s.position[1]=.5;
  EXPECT_FALSE(build_planner_crossing(gate(),s,0.,0,10.05,policy()).witness);
}
}
