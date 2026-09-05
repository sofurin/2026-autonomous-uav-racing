#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "racing_perception_cpp/passage_region.hpp"

namespace racing_perception_cpp {
namespace {

constexpr double kTolerance = 1e-9;
constexpr double kPi = 3.14159265358979323846;

PassageHypothesis aperture(double x, double y, double width, double height,
                           double angle = 0.0) {
  PassageHypothesis result;
  result.center = {x, y};
  result.opening_width_m = width;
  result.opening_height_m = height;
  result.angle_rad = angle;
  return result;
}

PassageFootprint small_envelope() {
  PassageFootprint result;
  result.width_m = 0.4;
  result.height_m = 0.2;
  result.tracking_error_m = {0.05, 0.03};
  result.safety_margin_m = 0.02;
  return result;
}

std::vector<PassageHypothesis> different_apertures() {
  auto first = aperture(0.0, 0.0, 2.0, 1.4);
  first.center_error_m = {0.02, 0.01};
  auto second = aperture(0.4, 0.2, 1.6, 1.2);
  second.center_error_m = {0.03, 0.04};
  return {first, second};
}

double area(const PassageRegion &region) {
  double twice_area = 0.0;
  for (size_t i = 0; i < region.vertices.size(); ++i) {
    const auto &a = region.vertices[i];
    const auto &b = region.vertices[(i + 1) % region.vertices.size()];
    twice_area += a.x() * b.y() - a.y() * b.x();
  }
  return 0.5 * std::abs(twice_area);
}

void expect_bounds(const PassageRegion &region, double left, double right,
                   double bottom, double top) {
  ASSERT_GE(region.vertices.size(), 3u);
  Eigen::Vector2d minimum = region.vertices.front();
  Eigen::Vector2d maximum = minimum;
  for (const auto &vertex : region.vertices) {
    EXPECT_TRUE(vertex.allFinite());
    minimum = minimum.cwiseMin(vertex);
    maximum = maximum.cwiseMax(vertex);
  }
  EXPECT_NEAR(minimum.x(), left, kTolerance);
  EXPECT_NEAR(maximum.x(), right, kTolerance);
  EXPECT_NEAR(minimum.y(), bottom, kTolerance);
  EXPECT_NEAR(maximum.y(), top, kTolerance);
}

TEST(CommonPassageRegion, IntersectsDifferentCentersSizesAndUncertaintyBounds) {
  const auto result = common_passage_region(
      different_apertures(), small_envelope(), Eigen::Vector2d::Zero());
  ASSERT_TRUE(result);
  // Independently eroded rectangles are [-.71,.71] x [-.54,.54]
  // and [-.10,.90] x [-.21,.61]. Only their shared aperture is valid.
  expect_bounds(*result, -0.10, 0.71, -0.21, 0.54);
  EXPECT_NEAR(area(*result), 0.81 * 0.75, kTolerance);
}

TEST(CommonPassageRegion, KeepsAnAlreadySafeOffCenterPreference) {
  const Eigen::Vector2d preferred(0.5, 0.3);
  const auto result = common_passage_region(
      different_apertures(), small_envelope(), preferred);
  ASSERT_TRUE(result);
  EXPECT_NEAR((result->target - preferred).norm(), 0.0, kTolerance);
}

TEST(CommonPassageRegion, ProjectsAnOutsidePreferenceToTheNearestCorner) {
  const auto result = common_passage_region(
      different_apertures(), small_envelope(), Eigen::Vector2d(1.0, -1.0));
  ASSERT_TRUE(result);
  EXPECT_NEAR(result->target.x(), 0.71, kTolerance);
  EXPECT_NEAR(result->target.y(), -0.21, kTolerance);
}

TEST(CommonPassageRegion, ProjectsAnOutsidePreferenceToTheNearestEdgeInterior) {
  const auto result = common_passage_region(
      different_apertures(), small_envelope(), Eigen::Vector2d(1.0, 0.2));
  ASSERT_TRUE(result);
  EXPECT_NEAR(result->target.x(), 0.71, kTolerance);
  EXPECT_NEAR(result->target.y(), 0.2, kTolerance);
}

TEST(CommonPassageRegion, RotatedOpeningUsesBodyAndTrackingProjections) {
  auto model = aperture(0.0, 0.0, 2.0, 1.4, kPi / 4.0);
  model.center_error_m = {0.03, 0.07};
  auto body = small_envelope();
  body.width_m = 0.8;
  body.height_m = 0.2;
  body.tracking_error_m = {0.10, 0.02};
  body.safety_margin_m = 0.05;
  const auto result = common_passage_region({model}, body, {2.0, 0.0});
  ASSERT_TRUE(result);
  const double diagonal = std::sqrt(0.5);
  // Body half sizes plus tracking bounds contribute (.4+.1+.1+.02)/sqrt(2)
  // on EACH rotated axis. The model's center errors stay on its local axes.
  const double half_x = 1.0 - 0.62 * diagonal - 0.05 - 0.03;
  const double half_y = 0.7 - 0.62 * diagonal - 0.05 - 0.07;
  EXPECT_NEAR(area(*result), 4.0 * half_x * half_y, kTolerance);
  for (const auto &vertex : result->vertices) {
    EXPECT_LE(std::abs(diagonal * (vertex.x() + vertex.y())),
              half_x + kTolerance);
    EXPECT_LE(std::abs(diagonal * (-vertex.x() + vertex.y())),
              half_y + kTolerance);
  }
  EXPECT_NEAR(result->target.x(), diagonal * (half_x + half_y), kTolerance);
  EXPECT_NEAR(result->target.y(), diagonal * (half_x - half_y), kTolerance);
}

TEST(CommonPassageRegion, IntersectsDifferentlyRotatedModelsIntoAnOctagon) {
  auto body = small_envelope();
  body.width_m = body.height_m = 0.2;
  body.tracking_error_m.setZero();
  body.safety_margin_m = 0.05;
  const auto result = common_passage_region(
      {aperture(0.0, 0.0, 2.0, 2.0),
       aperture(0.0, 0.0, 2.0, 2.0, kPi / 4.0)},
      body, {1.0, 1.0});
  ASSERT_TRUE(result);
  // An axis-aligned square is clipped at all four corners by a diamond.
  const double square_half = 0.85;
  const double diamond_extent = 0.95 * std::sqrt(2.0) - 0.2;
  const double cut_leg = 2.0 * square_half - diamond_extent;
  expect_bounds(*result, -square_half, square_half, -square_half, square_half);
  EXPECT_NEAR(area(*result), 4.0 * square_half * square_half -
                                2.0 * cut_leg * cut_leg, kTolerance);
  for (const auto &vertex : result->vertices) {
    EXPECT_LE(std::abs(vertex.x()) + std::abs(vertex.y()),
              diamond_extent + kTolerance);
  }
  EXPECT_NEAR(result->target.x(), diamond_extent / 2.0, kTolerance);
  EXPECT_NEAR(result->target.y(), diamond_extent / 2.0, kTolerance);
}

TEST(CommonPassageRegion, RejectsEmptyDisjointLineAndPointIntersections) {
  auto body = small_envelope();
  body.height_m = 0.4;
  body.tracking_error_m.setZero();
  body.safety_margin_m = 0.1;
  const auto first = aperture(0.0, 0.0, 2.0, 2.0);
  EXPECT_FALSE(common_passage_region({}, body, {0.0, 0.0}));
  for (const auto &offset : std::vector<Eigen::Vector2d>{
           {1.5, 0.0}, {1.4, 0.0}, {1.4, 1.4}}) {
    SCOPED_TRACE(offset.transpose());
    const auto second = aperture(offset.x(), offset.y(), 2.0, 2.0);
    EXPECT_FALSE(common_passage_region({first, second}, body, {0.0, 0.0}));
  }
  EXPECT_FALSE(common_passage_region(
      {aperture(0.0, 0.0, 0.6, 2.0)}, body, {0.0, 0.0}));
}

TEST(CommonPassageRegion, RejectsBadHypothesisInsteadOfDroppingIt) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const auto valid = aperture(0.0, 0.0, 2.0, 2.0);
  std::vector<PassageHypothesis> invalid;
  for (double value : {-1.0, 0.0, nan, inf}) {
    auto bad_width = valid;
    bad_width.opening_width_m = value;
    invalid.push_back(bad_width);
    auto bad_height = valid;
    bad_height.opening_height_m = value;
    invalid.push_back(bad_height);
  }
  for (double value : {nan, inf}) {
    auto bad_center = valid;
    bad_center.center.y() = value;
    invalid.push_back(bad_center);
    auto bad_angle = valid;
    bad_angle.angle_rad = value;
    invalid.push_back(bad_angle);
  }
  for (double value : {-0.01, nan, inf}) {
    for (int axis = 0; axis < 2; ++axis) {
      auto bad_error = valid;
      bad_error.center_error_m[axis] = value;
      invalid.push_back(bad_error);
    }
  }
  for (size_t i = 0; i < invalid.size(); ++i) {
    SCOPED_TRACE(i);
    EXPECT_FALSE(common_passage_region(
        {valid, invalid[i]}, small_envelope(), {0.0, 0.0}));
    EXPECT_FALSE(common_passage_region(
        {invalid[i], valid}, small_envelope(), {0.0, 0.0}));
  }
}

TEST(CommonPassageRegion, RejectsInvalidEnvelopeMarginAndPreference) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const auto model = aperture(0.0, 0.0, 2.0, 2.0);
  for (double value : {-1.0, 0.0, nan, inf}) {
    for (int field = 0; field < 3; ++field) {
      SCOPED_TRACE(field);
      auto bad = small_envelope();
      if (field == 0) bad.width_m = value;
      if (field == 1) bad.height_m = value;
      if (field == 2) bad.safety_margin_m = value;
      EXPECT_FALSE(common_passage_region({model}, bad, {0.0, 0.0}));
    }
  }
  for (double value : {-0.01, nan, inf}) {
    for (int axis = 0; axis < 2; ++axis) {
      auto bad = small_envelope();
      bad.tracking_error_m[axis] = value;
      EXPECT_FALSE(common_passage_region({model}, bad, {0.0, 0.0}));
    }
  }
  for (double value : {nan, inf}) {
    EXPECT_FALSE(common_passage_region({model}, small_envelope(), {value, 0.0}));
    EXPECT_FALSE(common_passage_region({model}, small_envelope(), {0.0, value}));
  }
}

TEST(CommonPassageRegion, LargerErrorBoundsCanOnlyShrinkTheCommonRegion) {
  const auto loose_models = different_apertures();
  auto tight_models = loose_models;
  tight_models[0].center_error_m += Eigen::Vector2d(0.04, 0.06);
  tight_models[1].center_error_m += Eigen::Vector2d(0.03, 0.05);
  const auto loose_body = small_envelope();
  auto tight_body = loose_body;
  tight_body.tracking_error_m += Eigen::Vector2d(0.02, 0.01);
  tight_body.safety_margin_m += 0.01;
  const auto loose = common_passage_region(loose_models, loose_body, {0.0, 0.0});
  const auto tight = common_passage_region(tight_models, tight_body, {0.0, 0.0});
  ASSERT_TRUE(loose);
  ASSERT_TRUE(tight);
  EXPECT_LT(area(*tight), area(*loose));
  for (const auto &vertex : tight->vertices) {
    EXPECT_GE(vertex.x(), -0.10 - kTolerance);
    EXPECT_LE(vertex.x(), 0.71 + kTolerance);
    EXPECT_GE(vertex.y(), -0.21 - kTolerance);
    EXPECT_LE(vertex.y(), 0.54 + kTolerance);
  }
}

} // namespace
} // namespace racing_perception_cpp
