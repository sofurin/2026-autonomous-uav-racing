#include "racing_planning_ros/partial_full_association_probe.hpp"
#include <gtest/gtest.h>
#include <limits>

namespace {
using namespace racing_planning_ros;
using racing_planning::GateObservation;
using racing_planning::GateShape;
const std::array<double,3> center{1.,2.,3.}, normal{0.,0.,1.};
GateObservation rectangle(double shift=0.07) {
  GateObservation o;
  o.shape=GateShape::Rectangle;o.center={1.+shift,2.,3.};o.normal=normal;
  o.quality=.4;o.center_uncertainty_m=.22;o.normal_angle_uncertainty_rad=.08;
  return o;
}
TEST(PartialFullAssociationProbe, NominalMatchDoesNotRequirePlanningQualityOrShrinkErrors) {
  const auto o=rectangle();
  const auto result=probe_partial_full_geometry(center,normal,{o});
  EXPECT_EQ(result.status,PartialFullProbeStatus::UniqueNominalMatch);
  EXPECT_EQ(result.observation_index,0U);
  EXPECT_EQ(result.compatible_rectangles,1U);
  EXPECT_NEAR(result.center_distance_m,.07,1e-12);
  EXPECT_DOUBLE_EQ(o.center_uncertainty_m,.22);
}
TEST(PartialFullAssociationProbe, SecondGateAndReversedNormalDoNotMatch) {
  EXPECT_EQ(probe_partial_full_geometry(center,normal,{rectangle(1.967)}).status,
      PartialFullProbeStatus::NoCompatibleFull);
  auto o=rectangle();o.normal={0.,0.,-1.};
  EXPECT_EQ(probe_partial_full_geometry(center,normal,{o}).status,
      PartialFullProbeStatus::NoCompatibleFull);
}
TEST(PartialFullAssociationProbe, TwoNearbyRectanglesAreAmbiguousInEitherOrder) {
  for (const auto & v:{std::vector<GateObservation>{rectangle(.07),rectangle(.15)},
      std::vector<GateObservation>{rectangle(.15),rectangle(.07)}}) {
    const auto r=probe_partial_full_geometry(center,normal,v);
    EXPECT_EQ(r.status,PartialFullProbeStatus::Ambiguous);
    EXPECT_EQ(r.compatible_rectangles,2U);
    EXPECT_EQ(r.observation_index,std::numeric_limits<size_t>::max());
  }
}
TEST(PartialFullAssociationProbe, NearbyCircleBlocksRectangleHandoffButDistantCircleDoesNot) {
  auto circle=rectangle();circle.shape=GateShape::Circle;
  EXPECT_EQ(probe_partial_full_geometry(center,normal,{circle}).status,
      PartialFullProbeStatus::ShapeConflict);
  EXPECT_EQ(probe_partial_full_geometry(center,normal,{rectangle(),circle}).status,
      PartialFullProbeStatus::Ambiguous);
  circle.center[2]+=1.;
  EXPECT_EQ(probe_partial_full_geometry(center,normal,{rectangle(),circle}).status,
      PartialFullProbeStatus::UniqueNominalMatch);
}
TEST(PartialFullAssociationProbe, PartialDetectionsCannotBecomeFullEvidence) {
  auto o=rectangle();o.partial=true;
  EXPECT_EQ(probe_partial_full_geometry(center,normal,{o}).status,
      PartialFullProbeStatus::NoCompatibleFull);
}
TEST(PartialFullAssociationProbe, NonfiniteAndOversizedInputsFailClosed) {
  auto o=rectangle();o.center[0]=std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(probe_partial_full_geometry(center,normal,{rectangle(),o}).status,
      PartialFullProbeStatus::InvalidInput);
  EXPECT_EQ(probe_partial_full_geometry(center,{0.,0.,0.},{rectangle()}).status,
      PartialFullProbeStatus::InvalidInput);
  EXPECT_EQ(probe_partial_full_geometry(center,normal,std::vector<GateObservation>(65,rectangle())).status,
      PartialFullProbeStatus::InvalidInput);
}
} // namespace
