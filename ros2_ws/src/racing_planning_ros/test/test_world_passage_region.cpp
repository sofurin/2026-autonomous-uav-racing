#include "racing_planning_ros/world_passage_region.hpp"
#include <gtest/gtest.h>

namespace {
using namespace racing_planning_ros;
WorldPassageRegion rectangle(Eigen::Vector3d c={0.,0.,0.}, double tilt=0.) {
  WorldPassageRegion r;
  r.header.frame_id="global";r.center=c;r.target=c;
  r.orientation=Eigen::AngleAxisd(tilt,Eigen::Vector3d::UnitX());
  for(const Eigen::Vector3d & v:std::vector<Eigen::Vector3d>{
      {-.3,-.1,0.},{.3,-.1,0.},{.3,.1,0.},{-.3,.1,0.}})
    r.polygon.push_back(c+r.orientation*v);
  return r;
}
TEST(WorldPassageRegion, FullAndPartialUseSameRegionAndComparison) {
  auto partial=rectangle(),full=rectangle({.05,0.,.05});
  full.complete_frame=true;
  auto r=common_nominal_passage_region(partial,full);
  ASSERT_EQ(r.status,ConditionalRegionStatus::Nonempty);
  EXPECT_NEAR(r.area_m2,.11,1e-10);
  EXPECT_FALSE(partial.complete_frame);EXPECT_TRUE(full.complete_frame);
}
TEST(WorldPassageRegion, TiltedFrameUsesCrossingDirectionProjection) {
  auto a=rectangle(),b=rectangle({0.,0.,.05},.1);
  auto r=common_nominal_passage_region(a,b);
  ASSERT_EQ(r.status,ConditionalRegionStatus::Nonempty);
  EXPECT_NEAR(r.area_m2,.12*std::cos(.1),1e-10);
}
TEST(WorldPassageRegion, SharedRigidTransformLeavesRelativeRegionUnchanged) {
  auto a=rectangle(),b=rectangle({.05,0.,.05});
  Eigen::Quaterniond rotation(Eigen::AngleAxisd(.6,Eigen::Vector3d(1.,2.,3.).normalized()));
  const Eigen::Vector3d translation(100.,-50.,25.);
  for(auto * r:{&a,&b}) {
    r->center=rotation*r->center+translation;r->target=rotation*r->target+translation;
    r->orientation=rotation*r->orientation;
    for(auto & v:r->polygon)v=rotation*v+translation;
  }
  EXPECT_NEAR(common_nominal_passage_region(a,b).area_m2,.11,1e-10);
}
TEST(WorldPassageRegion, WrongPlaneScopeAndNextGateCannotSupplyCommonRegion) {
  auto a=rectangle(),b=rectangle({0.,0.,1.967});
  EXPECT_EQ(common_nominal_passage_region(a,b).status,ConditionalRegionStatus::InvalidInput);
  b=rectangle();b.header.frame_id="different";
  EXPECT_EQ(common_nominal_passage_region(a,b).status,ConditionalRegionStatus::InvalidInput);
  b=rectangle({},3.141592653589793);
  EXPECT_EQ(common_nominal_passage_region(a,b).status,ConditionalRegionStatus::InvalidInput);
  b=rectangle();b.polygon[0].z()=.01;
  EXPECT_EQ(common_nominal_passage_region(a,b).status,ConditionalRegionStatus::InvalidInput);
}
} // namespace
