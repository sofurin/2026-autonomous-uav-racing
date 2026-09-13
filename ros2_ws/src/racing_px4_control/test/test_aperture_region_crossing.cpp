#include "racing_px4_control/aperture_region_crossing.hpp"
#include "racing_px4_control/remembered_aperture.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <Eigen/Geometry>
#include "racing_px4_control/body_envelope_support.hpp"
#include <random>
using namespace racing_px4_control;
namespace {
PlannerObservation gate(unsigned epoch=0) {
  PlannerObservation o;o.epoch=epoch;o.track_id=epoch+1;o.source_time_s=10.;
  o.nominal_budget={1,.4,.4,0.,.05};
  o.complete_frame=o.error_region_checked=o.error_region_nonempty=true;
  o.measured_center=std::array<double,3>{2.,0.,-1.};o.target=*o.measured_center;
  o.normal={-1.,0.,0.};o.center_error_m=.01;o.normal_error_rad=o.in_plane_error_rad=0.;
  o.polygon={{2.,-.6,-1.4},{2.,.6,-1.4},{2.,.6,-.6},{2.,-.6,-.6}};return o;
}
PlannerCrossingPolicy policy() {
  PlannerCrossingPolicy p;p.independent_aperture=true;p.geometry_verified=true;
  p.maximum_speed_m_s=1.;p.maximum_acceleration_m_s2=1.5;p.post_distance_m=.8;p.tracking_allowance_m=.08;
  return p;
}
}
TEST(RememberedAperture,PartialSelectionUsesBoundedFullGeometryAndOriginalTime) {
  auto full=gate();auto partial=full;partial.source_time_s=10.1;partial.complete_frame=false;
  partial.measured_center.reset();partial.normal_error_rad=partial.in_plane_error_rad=-1.;
  partial.polygon={{2.,.2,-1.3},{2.,.45,-1.3},{2.,.45,-.7},{2.,.2,-.7}};
  RelativeApertureErrorBounds error{.01,.005,.005,30.};
  auto p=policy();const auto prepared=prepare_remembered_aperture(full,partial,error,10.11,p);
  ASSERT_TRUE(prepared.geometry)<<prepared.reason;
  EXPECT_DOUBLE_EQ(prepared.geometry->source_time_s,10.);
  EXPECT_DOUBLE_EQ(prepared.full_source_time_s,10.);
  EXPECT_DOUBLE_EQ(prepared.partial_source_time_s,10.1);
  EXPECT_DOUBLE_EQ(prepared.geometry->center_error_m,.02);
  EXPECT_LT(partial.normal_error_rad,0.);
  racing_planning::TrajectoryState start;start.position={0.,.35,-1.};
  const auto result=build_planner_crossing(*prepared.geometry,start,0.,0,10.11,p);
  ASSERT_TRUE(result.witness)<<result.reason;ASSERT_TRUE(result.crossing);
  EXPECT_GT(result.crossing->point[1],.2);EXPECT_LT(result.crossing->point[1],.45);
  EXPECT_TRUE(aperture_path_admitted(*prepared.geometry,p,result.witness->trajectory()));
  auto expired=*prepared.geometry;expired.geometry_valid_until_s=10.2;
  EXPECT_FALSE(build_planner_crossing(expired,start,0.,0,10.11,p).witness);
  EXPECT_FALSE(build_planner_crossing(*prepared.geometry,start,0.,0,10.21,p).witness);
}
TEST(RememberedAperture,SelectionDoesNotReplaceBodyClearanceOrDoubleErodePartialRegion) {
  auto full=gate();auto p=policy();p.aperture_body_envelope=true;
  p.body_attitude_error_rad=.02;p.gate_half_thickness_m=.03;
  full.opening_region_version=1;
  full.opening_polygon={{2.,-.6,-1.35},{2.,.6,-1.35},{2.,.6,-.65},{2.,-.6,-.65}};
  auto partial=full;partial.complete_frame=false;partial.source_time_s=10.1;
  partial.normal_error_rad=partial.in_plane_error_rad=-1.;
  partial.polygon={{2.,-.1,-1.04},{2.,.1,-1.04},{2.,.1,-.96},{2.,-.1,-.96}};
  RelativeApertureErrorBounds error{.01,.001,.001,30.};
  const auto prepared=prepare_remembered_aperture(full,partial,error,10.11,p);
  ASSERT_TRUE(prepared.geometry)<<prepared.reason;
  racing_planning::TrajectoryState start;start.position={0.,0.,-1.};
  const auto result=build_planner_crossing(*prepared.geometry,start,0.,0,10.11,p);
  ASSERT_TRUE(result.witness)<<result.reason;
  auto larger=p;larger.body_dimensions_m[2]=1.;
  EXPECT_FALSE(aperture_path_admitted(*prepared.geometry,larger,result.witness->trajectory()));
  for(auto& v:partial.polygon)v[1]+=2.;
  EXPECT_FALSE(prepare_remembered_aperture(full,partial,error,10.11,p).geometry);
}
TEST(RememberedAperture,UnknownExpiredChangedOrNonoverlappingEvidenceCannotCreateRegion) {
  for(int fault=0;fault<9;++fault) {
    auto full=gate();auto partial=full;partial.complete_frame=false;partial.source_time_s=10.1;
    auto p=policy();RelativeApertureErrorBounds error{.01,.005,.005,10.2};
    if(fault==0)full.in_plane_error_rad=-1.;
    if(fault==1)error.normal_rad=-1.;
    if(fault==2)error.valid_until_s=10.10;
    if(fault==3)full.source_time_s=9.8;
    if(fault==4)partial.track_id++;
    if(fault==5)partial.epoch++;
    if(fault==6)partial.nominal_budget.safety_margin_m+=.01;
    if(fault==7)for(auto& v:partial.polygon)v[1]+=2.;
    if(fault==8)partial.source_time_s=10.;
    EXPECT_FALSE(prepare_remembered_aperture(full,partial,error,10.11,p).geometry)<<fault;
  }
}
TEST(ApertureRegionCrossing,ChoosesOffCenterRouteWithoutAnyControllerReference) {
  racing_planning::TrajectoryState start;start.position={0.,.35,-1.};
  auto o=gate();auto p=policy();auto r=build_planner_crossing(o,start,0.,0,10.05,p);
  ASSERT_TRUE(r.witness)<<r.reason;ASSERT_TRUE(r.crossing);
  EXPECT_NEAR(r.crossing->point[1],.35,1e-5);EXPECT_EQ(r.crossing->plane_center,*o.measured_center);
  EXPECT_TRUE(aperture_path_admitted(o,p,r.witness->trajectory()));
  for(auto& point:r.witness->trajectory().translation_control_points_m())EXPECT_NEAR(point[1],.35,1e-5);
}
TEST(ApertureRegionCrossing,MovingEntryAndLaterEpochUseSameIndependentPlanner) {
  auto o=gate(1);auto p=policy();racing_planning::TrajectoryState start;
  start.position={.5,.30,-1.};start.velocity={.5,0.,0.};
  auto r=build_planner_crossing(o,start,0.,1,10.05,p,nullptr,true);
  ASSERT_TRUE(r.witness)<<r.reason;ASSERT_TRUE(r.crossing);
  auto head=r.witness->trajectory().realized_start_knot().translation;
  for(int i=0;i<3;++i) {EXPECT_NEAR(head.position[i],start.position[i],1e-7);EXPECT_NEAR(head.velocity[i],start.velocity[i],1e-7);}
  EXPECT_GT(r.crossing->point[1],.2);
}
TEST(ApertureRegionCrossing,ApproachMayStartOutsideApertureProjection) {
  auto o=gate();auto p=policy();racing_planning::TrajectoryState start;start.position={0.,.7,-1.};
  auto r=build_planner_crossing(o,start,0.,0,10.05,p);
  ASSERT_TRUE(r.witness)<<r.reason;ASSERT_TRUE(r.crossing);
  EXPECT_LE(r.crossing->point[1],.51+1e-6);EXPECT_GE(r.crossing->point[1],-.51-1e-6);
  EXPECT_TRUE(aperture_path_admitted(o,p,r.witness->trajectory()));
}
TEST(ApertureRegionCrossing,NominalUnknownStaleWrongEpochOrEmptyRegionCannotAuthorize) {
  for(int fault=0;fault<7;++fault) {
    auto o=gate();auto p=policy();racing_planning::TrajectoryState start;start.position={0.,0.,-1.};
    if(fault==0)p.geometry_verified=false;
    if(fault==1)o.error_region_nonempty=false;
    if(fault==2)o.normal_error_rad=-1.;
    if(fault==3)o.source_time_s=9.;
    if(fault==4)o.epoch=1;
    if(fault==5)p.tracking_allowance_m=.6;
    if(fault==6)o.complete_frame=false;
    EXPECT_FALSE(build_planner_crossing(o,start,0.,0,10.05,p).witness)<<fault;
  }
}
TEST(ApertureRegionCrossing,OldReferenceCannotConstrainOrAuthorizeIndependentRoute) {
  auto o=gate();auto p=policy();racing_planning::TrajectoryState start;start.position={0.,.35,-1.};
  ControllerCrossingEnvelope legacy{{2.,-.4,-1.},{1.,0.,0.},{2.8,-.4,-1.}};
  auto a=build_planner_crossing(o,start,0.,0,10.05,p);
  auto b=build_planner_crossing(o,start,0.,0,10.05,p,&legacy);
  ASSERT_TRUE(a.witness);ASSERT_TRUE(b.witness);EXPECT_EQ(a.crossing->point,b.crossing->point);
  p.allow_controller_aligned_trial=true;EXPECT_FALSE(valid_planner_policy(p));
}

TEST(ApertureRegionCrossing,OffCenterRouteDoesNotLoseTimeToLegacyCenterDetour) {
  auto o=gate();auto p=policy();racing_planning::TrajectoryState start;start.position={0.,.35,-1.};
  auto independent=build_planner_crossing(o,start,0.,0,10.05,p);
  p.independent_aperture=false;p.allow_controller_aligned_trial=true;
  ControllerCrossingEnvelope old{{2.,0.,-1.},{1.,0.,0.},{2.8,0.,-1.}};
  auto legacy=build_planner_crossing(o,start,0.,0,10.05,p,&old);
  ASSERT_TRUE(independent.witness);ASSERT_TRUE(legacy.witness)<<legacy.reason;
  EXPECT_LT(independent.witness->trajectory().duration_s(),legacy.witness->trajectory().duration_s());
  RecordProperty("independent_duration_s",std::to_string(independent.witness->trajectory().duration_s()));
  RecordProperty("legacy_duration_s",std::to_string(legacy.witness->trajectory().duration_s()));
}
TEST(ApertureRegionCrossing,RotatedAndReversedWindingRegionKeepsEquivalentRoute) {
  auto o=gate();auto p=policy();
  Eigen::Matrix3d rotation=Eigen::AngleAxisd(.18,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  Eigen::Vector3d offset(3.,4.,.2);
  auto transform=[&](const std::array<double,3>& a){const Eigen::Vector3d v=rotation*Eigen::Vector3d(a.data())+offset;
    return std::array<double,3>{v.x(),v.y(),v.z()};};
  o.target=transform(o.target);o.measured_center=transform(*o.measured_center);
  Eigen::Vector3d n=rotation*Eigen::Vector3d(o.normal.data());o.normal={n.x(),n.y(),n.z()};
  for(auto& v:o.polygon)v=transform(v);std::reverse(o.polygon.begin(),o.polygon.end());
  racing_planning::TrajectoryState start;start.position=transform({0.,.35,-1.});
  auto result=build_planner_crossing(o,start,.18,0,10.05,p);ASSERT_TRUE(result.witness)<<result.reason;
  auto expected=transform({2.,.35,-1.});
  for(int i=0;i<3;++i)EXPECT_NEAR(result.crossing->point[i],expected[i],1e-5);
}
TEST(ApertureRegionCrossing,PointInsideDoesNotReplaceTheWholeSlabCheck) {
  auto o=gate();auto p=policy();racing_planning::TrajectoryState start;start.position={0.,.7,-1.};
  auto result=build_planner_crossing(o,start,0.,0,10.05,p);ASSERT_TRUE(result.witness);
  const double y=result.crossing->point[1];
  // The exact crossing point remains inside, but the earlier lateral motion
  // cannot fit a newly narrowed gate slab after erosion.
  o.polygon={{2.,y-.105,-1.4},{2.,y+.105,-1.4},{2.,y+.105,-.6},{2.,y-.105,-.6}};
  EXPECT_FALSE(aperture_path_admitted(o,p,result.witness->trajectory()));
}

TEST(ApertureRegionCrossing,ThirdCircularRegionAlsoChoosesOffCenter) {
  auto o=gate(2);auto p=policy();o.polygon.clear();
  for(int k=0;k<32;++k){const double angle=2.*std::acos(-1.)*k/32.;o.polygon.push_back({2.,.6*std::cos(angle),-1.+.6*std::sin(angle)});}
  racing_planning::TrajectoryState start;start.position={0.,.3,-1.};
  auto r=build_planner_crossing(o,start,0.,2,10.05,p);ASSERT_TRUE(r.witness)<<r.reason;
  EXPECT_NEAR(r.crossing->point[1],.3,1e-5);EXPECT_TRUE(aperture_path_admitted(o,p,r.witness->trajectory()));
}

TEST(ApertureRegionCrossing,EmbeddedTrackingIsCreditedExactlyOnce) {
  auto o=gate();auto p=policy();p.tracking_allowance_m=.16;
  o.nominal_budget.tracking_error_m=.02;
  o.polygon={{2.,-.5,-1.16},{2.,.5,-1.16},{2.,.5,-.84},{2.,-.5,-.84}};
  // 0.16 half-height - 0.01 pose - (0.16 required - 0.02 embedded) > 0.
  EXPECT_TRUE(aperture_region_admitted(o,p));
  o.nominal_budget.tracking_error_m=0.;EXPECT_FALSE(aperture_region_admitted(o,p));
  o.nominal_budget.tracking_error_m=.02;o.center_error_m=.03;
  EXPECT_FALSE(aperture_region_admitted(o,p)); // pose is still fully reserved
}
TEST(ApertureRegionCrossing,ExcessEmbeddedTrackingNeverExpandsThePolygon) {
  auto o=gate();auto p=policy();o.nominal_budget.tracking_error_m=.3;
  o.polygon={{2.,-.5,-1.009},{2.,.5,-1.009},{2.,.5,-.991},{2.,-.5,-.991}};
  EXPECT_FALSE(aperture_region_admitted(o,p)); // pose alone consumes the opening
}
TEST(ApertureRegionCrossing,MissingOrMalformedBudgetCannotAuthorizeIndependentRoute) {
  for(int fault=0;fault<7;++fault) {
    auto o=gate();auto p=policy();
    if(fault==0)o.nominal_budget.version=0;
    if(fault==1)o.nominal_budget.version=2;
    if(fault==2)o.nominal_budget.tracking_error_m=-.01;
    if(fault==3)o.nominal_budget.body_height_m=0.;
    if(fault==4)o.nominal_budget.safety_margin_m=-.01;
    if(fault==5)o.nominal_budget.body_width_m=std::numeric_limits<double>::quiet_NaN();
    if(fault==6)o.nominal_budget.tracking_error_m=std::numeric_limits<double>::infinity();
    EXPECT_FALSE(aperture_region_admitted(o,p))<<fault;
  }
}

TEST(ApertureRegionCrossing,ThreeDimensionalBodyFitsWhereFixedPlaneBudgetIsEmpty) {
  auto o=gate();auto p=policy();p.aperture_body_envelope=true;
  p.body_attitude_error_rad=.02;p.gate_half_thickness_m=.03;
  p.tracking_allowance_m=.04;o.center_error_m=.10;
  o.nominal_budget={1,.4,.4,.02,.05};
  o.polygon={{2.,-.33,-1.08},{2.,.33,-1.08},{2.,.33,-.92},{2.,-.33,-.92}};
  o.error_region_nonempty=false; // Diagnostic on the OLD body-eroded polygon.
  o.opening_region_version=1;
  o.opening_polygon={{2.,-.6,-1.35},{2.,.6,-1.35},{2.,.6,-.65},{2.,-.6,-.65}};
  racing_planning::TrajectoryState start;start.position={0.,0.,-1.};
  auto r=build_planner_crossing(o,start,0.,0,10.05,p);
  ASSERT_TRUE(r.witness)<<r.reason;
  EXPECT_TRUE(aperture_path_admitted(o,p,r.witness->trajectory()));
  p.aperture_body_envelope=false;EXPECT_FALSE(aperture_region_admitted(o,p));
}
TEST(ApertureRegionCrossing,BodyRouteRequiresExplicitOpeningAndBodyAssumptions) {
  auto o=gate();auto p=policy();p.aperture_body_envelope=true;
  EXPECT_FALSE(aperture_region_admitted(o,p));
  p.body_attitude_error_rad=.02;p.gate_half_thickness_m=.03;
  EXPECT_FALSE(aperture_region_admitted(o,p));
}

TEST(ApertureRegionCrossing,BoxSupportMatchesAxesAndBoundsRotatingCorners) {
  auto p=policy();p.aperture_body_envelope=true;p.body_attitude_error_rad=.02;p.gate_half_thickness_m=.03;
  EXPECT_NEAR(body_box_support(p,Eigen::Vector3d::UnitZ(),0.,0.),.1,1e-12);
  EXPECT_NEAR(body_box_support(p,Eigen::Vector3d::UnitX(),0.,0.),.2,1e-12);
  p.body_center_offset_m={.03,-.01,.04};
  std::mt19937 gen(421);std::uniform_real_distribution<double> random(-1.,1.);
  for(int sample=0;sample<500;++sample) {
    Eigen::Vector3d axis(random(gen),random(gen),random(gen));axis.normalize();
    Eigen::Vector3d spin(random(gen),random(gen),random(gen));spin.normalize();
    const double yaw=.7,angle=.2*std::abs(random(gen));
    const Eigen::Matrix3d rotation=Eigen::AngleAxisd(angle,spin).toRotationMatrix()*
      Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const double bound=body_box_support(p,axis,yaw,.2);
    for(int mask=0;mask<8;++mask) {
      Eigen::Vector3d corner;
      for(int k=0;k<3;++k)corner[k]=p.body_center_offset_m[k]+((mask>>k)&1?.5:-.5)*p.body_dimensions_m[k];
      EXPECT_LE(axis.dot(rotation*corner),bound+1e-12);
    }
  }
}
TEST(ApertureRegionCrossing,WholeBodyMustClearAndTiltOrOffsetCanRejectSameCenterPath) {
  auto o=gate();auto p=policy();p.aperture_body_envelope=true;
  p.body_attitude_error_rad=.02;p.gate_half_thickness_m=.03;p.tracking_allowance_m=.04;
  o.center_error_m=.1;o.nominal_budget={1,.4,.4,.02,.05};o.opening_region_version=1;
  o.opening_polygon={{2.,-.6,-1.35},{2.,.6,-1.35},{2.,.6,-.65},{2.,-.6,-.65}};
  racing_planning::TrajectoryState start;start.position={0.,0.,-1.};
  auto r=build_planner_crossing(o,start,0.,0,10.05,p);ASSERT_TRUE(r.witness)<<r.reason;
  auto changed=p;changed.body_attitude_error_rad=.30;
  EXPECT_FALSE(aperture_path_admitted(o,changed,r.witness->trajectory()));
  changed=p;changed.body_center_offset_m[2]=.25;
  EXPECT_FALSE(aperture_path_admitted(o,changed,r.witness->trajectory()));
  changed=p;changed.body_dimensions_m[0]=1.6;
  // Center ends 0.8 m past the gate, but the longer body + errors has not cleared.
  EXPECT_FALSE(aperture_path_admitted(o,changed,r.witness->trajectory()));
}
