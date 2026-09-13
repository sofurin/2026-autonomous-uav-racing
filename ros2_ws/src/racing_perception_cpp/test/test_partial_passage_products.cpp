#include "racing_perception_cpp/partial_passage_products.hpp"
#include <gtest/gtest.h>
namespace racing_perception_cpp {
namespace {
using A=racing_interfaces::msg::PartialPassageAssessment;
A context() {
  A a;a.header.frame_id="camera";a.header.stamp.sec=10;a.source_frame_index=8;a.target_epoch=2;
  a.status=A::STATUS_NO_REGION;a.assessment_only=true;a.model_profile="assumed";
  a.plane_pose.orientation.w=0.;return a;
}
ConditionalPassageGeometry region(double z) {
  ConditionalPassageGeometry g;g.reference.center={0.,0.,z};
  g.reference.axis_x={1.,0.,0.};g.reference.normal={0.,0.,-1.};
  g.target={.1,0.,z};g.preferred=g.target;
  g.polygon={{-.2,.1,z},{.2,.1,z},{.2,-.1,z},{-.2,-.1,z}};return g;
}
TEST(PartialPassageProducts,MultipleRegionsRemainSeparateWhileScalarStaysAmbiguous) {
  auto out=make_partial_passage_products(context(),{region(1.),region(3.)},true);
  EXPECT_EQ(out.scalar.status,A::STATUS_AMBIGUOUS);EXPECT_TRUE(out.scalar.feasible_polygon.empty());
  ASSERT_EQ(out.batch.regions.size(),2U);EXPECT_EQ(out.batch.region_candidate_count,2U);
  EXPECT_EQ(out.batch.context.status,A::STATUS_NO_REGION);
  EXPECT_EQ(out.batch.context.region_candidate_count,0U);
  for(size_t i=0;i<2;++i) {
    const auto& a=out.batch.regions[i];EXPECT_EQ(a.status,A::STATUS_CONDITIONAL_REGION);
    EXPECT_EQ(a.region_candidate_count,1U);EXPECT_EQ(a.header,context().header);
    EXPECT_EQ(a.source_frame_index,8U);EXPECT_EQ(a.target_epoch,2U);
    EXPECT_DOUBLE_EQ(a.target_point.x,.1);EXPECT_DOUBLE_EQ(a.target_point.z,1.+2.*i);
  }
}
TEST(PartialPassageProducts,FutureRectanglesArePublishedEvenWhenScalarShapeIsCircle) {
  auto out=make_partial_passage_products(context(),{region(3.)},false);
  EXPECT_EQ(out.scalar.status,A::STATUS_NO_REGION);EXPECT_EQ(out.scalar.region_candidate_count,0U);
  ASSERT_EQ(out.batch.regions.size(),1U);EXPECT_DOUBLE_EQ(out.batch.regions[0].plane_pose.position.z,3.);
}
TEST(PartialPassageProducts,OverflowCannotSilentlySelectEightOfNineCandidates) {
  auto out=make_partial_passage_products(context(),std::vector<ConditionalPassageGeometry>(9,region(1.)),true);
  EXPECT_EQ(out.batch.context.status,A::STATUS_AMBIGUOUS);
  EXPECT_EQ(out.batch.region_candidate_count,9U);EXPECT_TRUE(out.batch.regions.empty());
}
TEST(PartialPassageProducts,SingleRegionScalarMatchesTheBatchAndAbsenceClearsBoth) {
  auto out=make_partial_passage_products(context(),{region(1.)},true);
  ASSERT_EQ(out.batch.regions.size(),1U);EXPECT_EQ(out.scalar,out.batch.regions.front());
  out=make_partial_passage_products(context(),{},true);
  EXPECT_EQ(out.scalar.status,A::STATUS_NO_REGION);EXPECT_EQ(out.batch.context,context());
  EXPECT_TRUE(out.batch.regions.empty());EXPECT_EQ(out.batch.region_candidate_count,0U);
}
}
}
