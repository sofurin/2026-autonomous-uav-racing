#include "racing_planning_ros/conditional_region_overlap.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <limits>

namespace {
using namespace racing_planning_ros;
ConditionalPlaneRegion rectangle(double x, double y, double hx, double hy, double error) {
  return {{{x-hx,y-hy},{x+hx,y-hy},{x+hx,y+hy},{x-hx,y+hy}},error};
}
TEST(ConditionalRegionOverlap, TwoRegionsUseBothBudgetsAndActualIntersection) {
  const auto r=intersect_conditional_regions({rectangle(0,0,.5,.3,.05),
      rectangle(.4,0,.5,.3,.1)});
  ASSERT_EQ(r.status,ConditionalRegionStatus::Nonempty);
  EXPECT_NEAR(r.area_m2,.18,1e-10);
  for(const auto & v:r.vertices) {EXPECT_GE(v[0],-1e-10);EXPECT_LE(v[0],.45);}
  EXPECT_EQ(intersect_conditional_regions({rectangle(0,0,.5,.3,.05),
      rectangle(1,0,.5,.3,.05)}).status,ConditionalRegionStatus::Empty);
}
TEST(ConditionalRegionOverlap, RecordedNarrowRegionFailsAdditionalTransformBudget) {
  EXPECT_EQ(intersect_conditional_regions({rectangle(0,0,.2,.01,.0533)}).status,
      ConditionalRegionStatus::Empty);
  EXPECT_EQ(intersect_conditional_regions({rectangle(0,0,.2,.01,0)}).status,
      ConditionalRegionStatus::Nonempty);
  const auto r=intersect_conditional_regions({rectangle(0,0,.2,.01,.01)});
  EXPECT_EQ(r.status,ConditionalRegionStatus::Empty);
  EXPECT_TRUE(r.vertices.empty());EXPECT_EQ(r.area_m2,0.);
}
TEST(ConditionalRegionOverlap, WindingAndTranslatedPlaneCoordinatesDoNotChangeArea) {
  auto a=rectangle(100,200,.5,.3,.05),b=rectangle(100.4,200,.5,.3,.1);
  std::reverse(a.vertices.begin(),a.vertices.end());
  EXPECT_NEAR(intersect_conditional_regions({b,a}).area_m2,.18,1e-9);
}
TEST(ConditionalRegionOverlap, InvalidAndNonconvexPolygonsAreNotPassages) {
  auto a=rectangle(0,0,.5,.3,.05);
  a.vertices.insert(a.vertices.begin()+2,{0.,0.});
  EXPECT_EQ(intersect_conditional_regions({a}).status,ConditionalRegionStatus::InvalidInput);
  a=rectangle(0,0,.5,.3,-.1);
  EXPECT_EQ(intersect_conditional_regions({a}).status,ConditionalRegionStatus::InvalidInput);
  a.additional_error_m=std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(intersect_conditional_regions({a}).status,ConditionalRegionStatus::InvalidInput);
  EXPECT_EQ(intersect_conditional_regions({}).status,ConditionalRegionStatus::InvalidInput);
  EXPECT_EQ(intersect_conditional_regions({a,a,a}).status,ConditionalRegionStatus::InvalidInput);
  a=rectangle(0,0,.5,.3,0);a.vertices[0][0]=std::numeric_limits<double>::infinity();
  EXPECT_EQ(intersect_conditional_regions({a}).status,ConditionalRegionStatus::InvalidInput);
  a=rectangle(0,0,.5,.3,0);a.vertices[1]=a.vertices[0];
  EXPECT_EQ(intersect_conditional_regions({a}).status,ConditionalRegionStatus::InvalidInput);
  a.vertices.resize(33);
  EXPECT_EQ(intersect_conditional_regions({a}).status,ConditionalRegionStatus::InvalidInput);
}
TEST(ConditionalRegionOverlap, RotatedDiamondUsesPerpendicularErrorDistance) {
  ConditionalPlaneRegion diamond{{{1.,0.},{0.,1.},{-1.,0.},{0.,-1.}},.1};
  const auto r=intersect_conditional_regions({diamond});
  ASSERT_EQ(r.status,ConditionalRegionStatus::Nonempty);
  EXPECT_NEAR(r.area_m2,2.*std::pow(1.-std::sqrt(2.)*.1,2),1e-10);
}
} // namespace
