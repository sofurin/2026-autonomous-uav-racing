#include "racing_perception_cpp/clipped_frame_geometry.hpp"
#include "racing_perception_cpp/depth_geometry.hpp"
#include <gtest/gtest.h>
#include <fstream>
#include <limits>

namespace racing_perception_cpp {
namespace {
using DepthImage = Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic>;
const CameraIntrinsics sensor{425.8776245117, 425.8776245117,
                              424.7430114746, 248.1562805176};
constexpr int width_px = 848, height_px = 480;

struct PhysicalFrame {
  double width = 1.6;
  double height = 1.0;
  double thickness = 0.08;
  Eigen::Vector3d center{0.025, 0.0, 1.0};
  bool top = true, bottom = true, left = true, right = true;
  bool solid = false;
};

DetectorConfig model_test_config(const PhysicalFrame &frame) {
  DetectorConfig config;
  config.pixel_stride = 4;
  config.min_cluster_points = 25;
  config.max_depth_m = 3.0;
  config.min_frame_score = 0.18;
  config.expected_opening_width_m = frame.width - 2.0 * frame.thickness;
  config.expected_opening_height_m = frame.height - 2.0 * frame.thickness;
  config.max_aspect_ratio_log_error = 0.25;
  config.min_outer_opening_scale = 1.0;
  return config;
}

std::vector<Eigen::Vector3d> observed_frame_points(const PhysicalFrame &frame) {
  DepthImage depth = DepthImage::Zero(height_px, width_px);
  for (int v = 0; v < height_px; ++v) {
    for (int u = 0; u < width_px; ++u) {
      const double x = (u - sensor.cx) * frame.center.z() / sensor.fx - frame.center.x();
      const double y = (v - sensor.cy) * frame.center.z() / sensor.fy - frame.center.y();
      if (std::abs(x) > frame.width / 2.0 || std::abs(y) > frame.height / 2.0)
        continue;
      if (frame.solid ||
          (frame.top && y <= -frame.height / 2.0 + frame.thickness) ||
          (frame.bottom && y >= frame.height / 2.0 - frame.thickness) ||
          (frame.left && x <= -frame.width / 2.0 + frame.thickness) ||
          (frame.right && x >= frame.width / 2.0 - frame.thickness))
        depth(v, u) = static_cast<uint16_t>(std::lround(frame.center.z() * 1000.0));
    }
  }
  return depth_to_point_cloud(depth, sensor, 0.5, 3.0, 4).first;
}

PhysicalFrame clipped_frame(bool upper_missing, double width = 1.6,
                            double height = 1.0, double thickness = 0.08,
                            double depth = 1.0) {
  PhysicalFrame frame;
  frame.width = width;
  frame.height = height;
  frame.thickness = thickness;
  frame.center.z() = depth;
  // Place the visible outer crossbar at pixel row 360 (lower bar) or 120
  // (upper bar), then derive the actual frame centre from its physical size.
  const double visible_row = upper_missing ? 360.0 : 120.0;
  const double visible_y = (visible_row - sensor.cy) * depth / sensor.fy;
  frame.center.y() = visible_y + (upper_missing ? -0.5 : 0.5) * height;
  return frame;
}

std::optional<ModeledFrameEstimate> model_estimate(const PhysicalFrame &frame,
                                                 KnownFrameDimensions dimensions) {
  return estimate_modeled_clipped_frame(observed_frame_points(frame), dimensions, sensor,
      width_px, height_px, model_test_config(frame));
}

TEST(ModeledFrame, CurrentThreeSidedDepthLocatesUpperClippedFramesOfDifferentSizes) {
  const double physical_cases[][4] = {
      {1.4, 0.9, 0.07, 0.88}, {1.6, 1.0, 0.08, 1.0},
      {1.8, 1.2, 0.12, 1.10}, {2.0, 1.4, 0.10, 1.25}};
  for (const auto &p : physical_cases) {
    SCOPED_TRACE(::testing::Message() << "width=" << p[0] << " height=" << p[1]
                                     << " thickness=" << p[2]);
    const auto frame = clipped_frame(true, p[0], p[1], p[2], p[3]);
    const double inner_upper_y = frame.center.y() - frame.height / 2.0 + frame.thickness;
    ASSERT_LT(sensor.cy + sensor.fy * inner_upper_y / frame.center.z(), 0.0);
    const auto estimate = model_estimate(frame, {frame.width, frame.height});
    EXPECT_TRUE(estimate.has_value());
    if (!estimate) continue;
    EXPECT_TRUE(estimate->upper_missing);
    EXPECT_NEAR((estimate->center - frame.center).norm(), 0.0, 0.07);
    EXPECT_NEAR(estimate->measured_width_m, frame.width, 0.06);
    EXPECT_DOUBLE_EQ(estimate->modeled_height_m, frame.height);
    EXPECT_GT(estimate->quality, 0.0);
    EXPECT_LT(estimate->plane_rms, 0.01);
    EXPECT_LT(estimate->normal.z(), -0.95);
  }
}

TEST(ModeledFrame, CurrentThreeSidedDepthLocatesLowerClippedFramesOfDifferentSizes) {
  const double physical_cases[][4] = {
      {1.4, 0.9, 0.07, 0.88}, {1.6, 1.0, 0.08, 1.0},
      {1.8, 1.2, 0.12, 1.10}, {2.0, 1.4, 0.10, 1.25}};
  for (const auto &p : physical_cases) {
    SCOPED_TRACE(::testing::Message() << "width=" << p[0] << " height=" << p[1]
                                     << " thickness=" << p[2]);
    const auto frame = clipped_frame(false, p[0], p[1], p[2], p[3]);
    const double inner_lower_y = frame.center.y() + frame.height / 2.0 - frame.thickness;
    ASSERT_GT(sensor.cy + sensor.fy * inner_lower_y / frame.center.z(), height_px - 1.0);
    const auto estimate = model_estimate(frame, {frame.width, frame.height});
    EXPECT_TRUE(estimate.has_value());
    if (!estimate) continue;
    EXPECT_FALSE(estimate->upper_missing);
    EXPECT_NEAR((estimate->center - frame.center).norm(), 0.0, 0.07);
    EXPECT_NEAR(estimate->measured_width_m, frame.width, 0.06);
    EXPECT_DOUBLE_EQ(estimate->modeled_height_m, frame.height);
    EXPECT_GT(estimate->quality, 0.0);
  }
}

TEST(ModeledFrame, ModelHeightMustRespectConfiguredPhysicalSizeLimits) {
  const auto frame = clipped_frame(true);
  EXPECT_FALSE(model_estimate(frame, {frame.width, 10.0}).has_value());
}

TEST(ModeledFrame, MeasuredWidthMustAgreeWithProvidedPhysicalModel) {
  const auto frame = clipped_frame(true);
  EXPECT_FALSE(model_estimate(frame, {1.2, frame.height}).has_value());
  EXPECT_FALSE(model_estimate(frame, {2.0, frame.height}).has_value());
}

TEST(ModeledFrame, InvalidDimensionsCannotProduceAnEstimate) {
  const double invalid[] = {-1.0, 0.0, std::numeric_limits<double>::quiet_NaN(),
                            std::numeric_limits<double>::infinity()};
  const auto frame = clipped_frame(true);
  for (const double value : invalid) {
    SCOPED_TRACE(value);
    EXPECT_FALSE(model_estimate(frame, {value, frame.height}).has_value());
    EXPECT_FALSE(model_estimate(frame, {frame.width, value}).has_value());
  }
}

TEST(ModeledFrame, TwoPostsWithoutACrossbarCannotLocateVerticalCenter) {
  auto frame = clipped_frame(true);
  frame.top = false;
  frame.bottom = false;
  ASSERT_GT(observed_frame_points(frame).size(), 100U);
  EXPECT_FALSE(model_estimate(frame, {frame.width, frame.height}).has_value());
}

TEST(ModeledFrame, OnePostCannotEstablishMeasuredOpeningWidth) {
  auto frame = clipped_frame(true);
  frame.right = false;
  ASSERT_GT(observed_frame_points(frame).size(), 100U);
  EXPECT_FALSE(model_estimate(frame, {frame.width, frame.height}).has_value());
}

TEST(ModeledFrame, MissingCrossbarInsideSensorCannotBeExplainedByImageClipping) {
  for (const bool missing_top : {true, false}) {
    SCOPED_TRACE(missing_top);
    PhysicalFrame frame;
    frame.center = Eigen::Vector3d(0.0, 0.0, 1.5);
    frame.top = !missing_top;
    frame.bottom = missing_top;
    ASSERT_GT(sensor.cy - sensor.fy * frame.height / (2.0 * frame.center.z()), 0.0);
    ASSERT_LT(sensor.cy + sensor.fy * frame.height / (2.0 * frame.center.z()), height_px - 1.0);
    EXPECT_FALSE(model_estimate(frame, {frame.width, frame.height}).has_value());
  }
}

TEST(ModeledFrame, SolidClippedPanelCannotSupplyAFrameAperture) {
  auto frame = clipped_frame(true);
  frame.solid = true;
  EXPECT_FALSE(model_estimate(frame, {frame.width, frame.height}).has_value());
}

TEST(ModeledFrame, TrueClippedCircleCannotBorrowASquareHeightModel) {
  DepthImage depth = DepthImage::Zero(height_px, width_px);
  const Eigen::Vector3d center(0.0, -0.30, 1.20);
  for (int v = 0; v < height_px; ++v) {
    for (int u = 0; u < width_px; ++u) {
      const double x = (u - sensor.cx) * center.z() / sensor.fx - center.x();
      const double y = (v - sensor.cy) * center.z() / sensor.fy - center.y();
      const double radius = std::hypot(x, y);
      if (radius >= 0.72 && radius <= 0.80)
        depth(v, u) = 1200;
    }
  }
  const auto points = depth_to_point_cloud(depth, sensor, 0.5, 3.0, 4).first;
  ASSERT_GT(points.size(), 100U);
  PhysicalFrame square_model;
  square_model.width = 1.6;
  square_model.height = 1.6;
  EXPECT_FALSE(estimate_modeled_clipped_frame(points, {1.6, 1.6}, sensor,
      width_px, height_px, model_test_config(square_model)).has_value());
}

TEST(ModeledFrame, RecordedSecondFrameProducesOnlyAnExplicitlyConditionedHeightEstimate) {
  const std::pair<const char *, std::size_t> fixtures[] = {
      {"second_square_20260905_t291_837.txt", 1066U},
      {"second_square_20260905_t292_432.txt", 928U},
      {"second_square_20260905_t296_436.txt", 1462U}};
  // These dimensions are a stated input assumption, not surveyed gate truth.
  // The assertion verifies the conditional API and its explicit model label;
  // it does not certify centre accuracy, a complete observation, or flight use.
  const KnownFrameDimensions assumed_model{1.6, 1.0};
  DetectorConfig config;
  config.expected_opening_width_m = 1.2;  // Recorded software shape priors.
  config.expected_opening_height_m = 0.7;
  config.max_aspect_ratio_log_error = 0.25;
  config.min_outer_opening_scale = 1.1;
  config.min_frame_score = 0.18;
  for (const auto &fixture : fixtures) {
    SCOPED_TRACE(fixture.first);
    std::ifstream input(std::string(RACING_PERCEPTION_TEST_DATA_DIR) + "/" + fixture.first);
    ASSERT_TRUE(input.good());
    CameraIntrinsics recorded_camera;
    ASSERT_TRUE(static_cast<bool>(input >> recorded_camera.fx >> recorded_camera.fy
                                        >> recorded_camera.cx >> recorded_camera.cy));
    std::vector<Eigen::Vector3d> points;
    int u, v, depth_mm;
    while (input >> u >> v >> depth_mm) {
      const double z = depth_mm * 0.001;
      points.emplace_back((u - recorded_camera.cx) * z / recorded_camera.fx,
                          (v - recorded_camera.cy) * z / recorded_camera.fy, z);
    }
    ASSERT_TRUE(input.eof());
    ASSERT_EQ(points.size(), fixture.second);
    const auto estimate = estimate_modeled_clipped_frame(
        points, assumed_model, recorded_camera, width_px, height_px, config);
    EXPECT_TRUE(estimate.has_value());
    if (!estimate) continue;
    EXPECT_TRUE(estimate->center.allFinite());
    EXPECT_TRUE(estimate->normal.allFinite());
    EXPECT_TRUE(estimate->axis_x.allFinite());
    EXPECT_GT(estimate->measured_width_m, 0.0);
    EXPECT_DOUBLE_EQ(estimate->modeled_height_m, assumed_model.outer_height_m);
    EXPECT_TRUE(estimate->upper_missing);
    EXPECT_GT(estimate->quality, 0.0);
  }
}

} // namespace
} // namespace racing_perception_cpp
