#include "supplemental_geometry.hpp"
#include <gtest/gtest.h>
#include <limits>

namespace {
namespace rp = racing_perception_cpp;
namespace sg = supplemental_geometry;
rp::Obstacle fit(rp::ObstacleKind kind, double x, double y, double z) {
  rp::Obstacle o;
  o.kind = kind;
  o.center = {x,y,z};
  return o;
}
const auto square = rp::ObstacleKind::SquareFrame;
const auto circle = rp::ObstacleKind::CircularRing;
}

TEST(SupplementalGeometry, SameKindNearbyIsDuplicate) {
  auto result = sg::classify(fit(circle,0,0,2), {fit(circle,0.1,0,2)}, .25);
  EXPECT_EQ(result.status, sg::Status::Duplicate);
  EXPECT_EQ(result.baseline_indices, std::vector<std::size_t>({0}));
}
TEST(SupplementalGeometry, OppositeShapeNearbyIsConflictEvenForPartialBaseline) {
  auto baseline = fit(square,0,0,2);
  baseline.partial = true;
  auto result = sg::classify(fit(circle,0.02,0,2), {baseline}, .25);
  EXPECT_EQ(result.status, sg::Status::ShapeConflict);
  EXPECT_EQ(result.baseline_indices, std::vector<std::size_t>({0}));
}
TEST(SupplementalGeometry, AlignedGatesAtDifferentDepthsAreNotDuplicates) {
  auto result = sg::classify(fit(circle,0,0,3), {fit(circle,0,0,2)}, .25);
  EXPECT_EQ(result.status, sg::Status::NovelUnverified);
  EXPECT_TRUE(result.baseline_indices.empty());
}
TEST(SupplementalGeometry, UsesEuclideanDistanceAndIncludesExactBoundary) {
  const auto baseline = fit(square,0,0,0);
  EXPECT_EQ(sg::classify(fit(square,.3,.4,0), {baseline}, .5).status,
            sg::Status::Duplicate);
  EXPECT_EQ(sg::classify(fit(square,.3,.4,0), {baseline}, .499).status,
            sg::Status::NovelUnverified);
}
TEST(SupplementalGeometry, ConflictTakesPriorityRegardlessOfOrder) {
  auto result = sg::classify(fit(circle,0,0,2),
      {fit(circle,.01,0,2), fit(square,.02,0,2)}, .25);
  EXPECT_EQ(result.status, sg::Status::ShapeConflict);
  EXPECT_EQ(result.baseline_indices, std::vector<std::size_t>({0,1}));
  result = sg::classify(fit(circle,0,0,2),
      {fit(square,.02,0,2), fit(circle,.01,0,2)}, .25);
  EXPECT_EQ(result.status, sg::Status::ShapeConflict);
}
TEST(SupplementalGeometry, EmptyBaselineRemainsUnverified) {
  EXPECT_EQ(sg::classify(fit(circle,0,0,2), {}, .25).status,
            sg::Status::NovelUnverified);
}
TEST(SupplementalGeometry, DoesNotChangeBaselineOrCandidate) {
  auto observation = fit(circle,0,0,2);
  observation.radius = .7;
  std::vector<rp::Obstacle> baseline{fit(square,.01,0,2)};
  baseline[0].partial = true;
  baseline[0].quality = .123;
  sg::classify(observation, baseline, .25);
  EXPECT_EQ(baseline.size(),1u);
  EXPECT_EQ(baseline[0].kind,square);
  EXPECT_DOUBLE_EQ(baseline[0].center.x(),.01);
  EXPECT_DOUBLE_EQ(baseline[0].quality,.123);
  EXPECT_TRUE(baseline[0].partial);
  EXPECT_EQ(observation.kind,circle);
  EXPECT_DOUBLE_EQ(observation.radius,.7);
}
TEST(SupplementalGeometry, InvalidCenterKindOrRadiusFailsExplicitly) {
  auto valid = fit(square,0,0,2);
  auto invalid = valid;
  invalid.center.x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(sg::classify(invalid,{},.25),std::invalid_argument);
  EXPECT_THROW(sg::classify(valid,{invalid},.25),std::invalid_argument);
  invalid = valid;
  invalid.kind = static_cast<rp::ObstacleKind>(42);
  EXPECT_THROW(sg::classify(invalid,{},.25),std::invalid_argument);
  EXPECT_THROW(sg::classify(valid,{invalid},.25),std::invalid_argument);
  for (double radius : {0.0,-.25,std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity()})
    EXPECT_THROW(sg::classify(valid,{},radius),std::invalid_argument);
}
TEST(SupplementalGeometry, ValidatesEntireBaselineBeforeReturningConflict) {
  auto invalid = fit(square,0,0,2);
  invalid.center.z() = std::numeric_limits<double>::infinity();
  EXPECT_THROW(sg::classify(fit(circle,0,0,2),
      {fit(square,0,0,2),invalid},.25),std::invalid_argument);
}
