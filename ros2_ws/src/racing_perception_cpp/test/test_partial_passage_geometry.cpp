#include <gtest/gtest.h>

#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>

#include "racing_perception_cpp/partial_passage_geometry.hpp"

namespace racing_perception_cpp {
namespace {

PartialPassageProfile conditional_profile(double error = 0.02) {
  PartialPassageProfile profile;
  profile.name = "test_assumption_not_measured_gate_dimensions";
  profile.outer_width_m = 1.6;
  profile.outer_heights_m = {0.9, 1.0, 1.1};
  profile.opening_width_m = 1.2;
  profile.opening_height_m = 0.7;
  profile.pose_error_m = error;
  profile.footprint.width_m = 0.4;
  profile.footprint.height_m = 0.4;
  profile.footprint.tracking_error_m = {error, error};
  profile.footprint.safety_margin_m = 0.05;
  return profile;
}

DetectorConfig recorded_config() {
  DetectorConfig config;
  config.expected_opening_width_m = 1.2;
  config.expected_opening_height_m = 0.7;
  config.max_aspect_ratio_log_error = 0.25;
  config.min_outer_opening_scale = 1.1;
  config.min_frame_score = 0.18;
  return config;
}

struct RecordedCluster {
  CameraIntrinsics camera;
  std::vector<Eigen::Vector3d> points;
};

RecordedCluster load_cluster(const char *name) {
  std::ifstream input(std::string(RACING_PERCEPTION_TEST_DATA_DIR) + "/" + name);
  if (!input.good()) throw std::runtime_error("missing recorded cluster fixture");
  RecordedCluster result;
  if (!(input >> result.camera.fx >> result.camera.fy >> result.camera.cx >> result.camera.cy))
    throw std::runtime_error("missing recorded calibration");
  int u, v, depth_mm;
  while (input >> u >> v >> depth_mm) {
    const double z = 0.001 * depth_mm;
    result.points.emplace_back((u - result.camera.cx) * z / result.camera.fx,
                               (v - result.camera.cy) * z / result.camera.fy, z);
  }
  if (!input.eof() || result.points.empty())
    throw std::runtime_error("invalid recorded cluster fixture");
  return result;
}

const char *const recorded_names[] = {
    "second_square_20260905_t291_837.txt",
    "second_square_20260905_t292_432.txt",
    "second_square_20260905_t296_436.txt"};

TEST(PartialPassageGeometry, RequiresExplicitCompleteProfileParameters) {
  EXPECT_THROW(validate_partial_passage_profile({}), std::invalid_argument);
  const auto valid = conditional_profile();
  EXPECT_NO_THROW(validate_partial_passage_profile(valid));
  for (int missing = 0; missing < 10; ++missing) {
    SCOPED_TRACE(missing);
    auto profile = valid;
    if (missing == 0) profile.name.clear();
    if (missing == 1) profile.outer_width_m = 0.0;
    if (missing == 2) profile.outer_heights_m.clear();
    if (missing == 3) profile.opening_width_m = 0.0;
    if (missing == 4) profile.opening_height_m = 0.0;
    if (missing == 5) profile.pose_error_m = -1.0;
    if (missing == 6) profile.footprint.width_m = 0.0;
    if (missing == 7) profile.footprint.height_m = 0.0;
    if (missing == 8) profile.footprint.safety_margin_m = 0.0;
    if (missing == 9) profile.footprint.tracking_error_m.x() = -1.0;
    EXPECT_THROW(validate_partial_passage_profile(profile), std::invalid_argument);
  }
}

TEST(PartialPassageGeometry, RejectsUnsortedDuplicateAndNonFiniteHeightModels) {
  for (const auto &heights : std::vector<std::vector<double>>{
           {1.0, 0.9}, {0.9, 1.0, 1.0}, {0.9, 0.0}, {0.9, -1.0},
           {0.9, std::numeric_limits<double>::quiet_NaN()},
           {0.9, std::numeric_limits<double>::infinity()}}) {
    auto profile = conditional_profile();
    profile.outer_heights_m = heights;
    EXPECT_THROW(validate_partial_passage_profile(profile), std::invalid_argument);
  }
}

TEST(PartialPassageGeometry, RejectsNonFiniteDimensionsAndNegativeErrorBounds) {
  for (double value : {-0.01, std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::infinity()}) {
    for (int field = 0; field < 9; ++field) {
      SCOPED_TRACE(field);
      auto profile = conditional_profile();
      if (field == 0) profile.outer_width_m = value;
      if (field == 1) profile.opening_width_m = value;
      if (field == 2) profile.opening_height_m = value;
      if (field == 3) profile.pose_error_m = value;
      if (field == 4) profile.footprint.width_m = value;
      if (field == 5) profile.footprint.height_m = value;
      if (field == 6) profile.footprint.tracking_error_m.x() = value;
      if (field == 7) profile.footprint.tracking_error_m.y() = value;
      if (field == 8) profile.footprint.safety_margin_m = value;
      EXPECT_THROW(validate_partial_passage_profile(profile), std::invalid_argument);
    }
  }
}

TEST(PartialPassageGeometry, RecordedClustersGiveACoplanarConditionalRegion) {
  // All dimensions/error bounds here are explicit assumptions, not measured
  // ground truth. A geometric polygon is not a free-space or flight certificate.
  for (const auto *name : recorded_names) {
    SCOPED_TRACE(name);
    const auto cluster = load_cluster(name);
    const auto result = assess_partial_cluster(cluster.points, cluster.camera,
        848, 480, recorded_config(), conditional_profile());
    ASSERT_TRUE(result);
    ASSERT_GE(result->polygon.size(), 3u);
    EXPECT_TRUE(result->target.allFinite());
    EXPECT_TRUE(result->preferred.allFinite());
    EXPECT_DOUBLE_EQ(result->reference.modeled_height_m, 1.0);
    const auto &normal = result->reference.normal;
    const auto &center = result->reference.center;
    EXPECT_NEAR(normal.dot(result->target - center), 0.0, 1e-8);
    EXPECT_NEAR(normal.dot(result->preferred - center), 0.0, 1e-8);
    Eigen::Vector3d area_vector = Eigen::Vector3d::Zero();
    for (size_t i = 0; i < result->polygon.size(); ++i) {
      const auto &vertex = result->polygon[i];
      EXPECT_TRUE(vertex.allFinite());
      EXPECT_NEAR(normal.dot(vertex - center), 0.0, 1e-8);
      area_vector += (vertex - center).cross(
          result->polygon[(i + 1) % result->polygon.size()] - center);
    }
    EXPECT_GT(area_vector.norm(), 1e-8);
  }
}

TEST(PartialPassageGeometry, IncreasedAssumedErrorsLeaveNoCommonRegion) {
  for (const auto *name : recorded_names) {
    SCOPED_TRACE(name);
    const auto cluster = load_cluster(name);
    EXPECT_FALSE(assess_partial_cluster(cluster.points, cluster.camera,
        848, 480, recorded_config(), conditional_profile(0.03)));
  }
}

TEST(PartialPassageGeometry, AFailedHeightModelCannotBeSilentlyDiscarded) {
  const auto cluster = load_cluster(recorded_names[0]);
  auto good = conditional_profile();
  good.outer_heights_m = {1.0};
  ASSERT_TRUE(assess_partial_cluster(cluster.points, cluster.camera,
      848, 480, recorded_config(), good));
  // The short height would place the supposedly missing upper beam in view.
  // It is a valid profile value, but cannot explain this current observation.
  auto unavailable = good;
  unavailable.outer_heights_m = {0.71};
  ASSERT_NO_THROW(validate_partial_passage_profile(unavailable));
  ASSERT_FALSE(assess_partial_cluster(cluster.points, cluster.camera,
      848, 480, recorded_config(), unavailable));
  auto combined = good;
  combined.outer_heights_m = {0.71, 1.0};
  EXPECT_FALSE(assess_partial_cluster(cluster.points, cluster.camera,
      848, 480, recorded_config(), combined));
}

TEST(PartialPassageGeometry, OneModelIsAllowedAsAnExplicitConditionalProfile) {
  auto profile = conditional_profile();
  profile.outer_heights_m = {1.0};
  EXPECT_NO_THROW(validate_partial_passage_profile(profile));
  for (const auto *name : recorded_names) {
    SCOPED_TRACE(name);
    const auto cluster = load_cluster(name);
    const auto result = assess_partial_cluster(cluster.points, cluster.camera,
        848, 480, recorded_config(), profile);
    ASSERT_TRUE(result);
    EXPECT_DOUBLE_EQ(result->reference.modeled_height_m, 1.0);
    EXPECT_TRUE(result->target.allFinite());
  }
}

TEST(PartialPassageGeometry, KeepsEveryHeightAcrossRecordedClippingTransition) {
  for (const char *name : {"second_transition_20260905_t298_072.txt",
                           "second_transition_20260905_t299_306.txt"}) {
    SCOPED_TRACE(name);
    const auto cluster = load_cluster(name);
    const auto config = recorded_config();
    auto profile = conditional_profile();
    // The shortest hypothesis no longer proves that the absent beam is out
    // of view. That is not evidence that this possible height ceased to exist.
    ASSERT_FALSE(estimate_modeled_clipped_frame(cluster.points, {1.6, 0.9},
        cluster.camera, 848, 480, config));
    ASSERT_TRUE(estimate_modeled_clipped_frame(cluster.points, {1.6, 1.1},
        cluster.camera, 848, 480, config));
    ModeledFrameEvidence evidence;
    ASSERT_FALSE(estimate_modeled_clipped_frame(cluster.points, {1.6, 0.9},
        cluster.camera, 848, 480, config, &evidence));
    EXPECT_EQ(evidence.visibility[0], FrameClippingEvidence::InViewUnresolved);
    ASSERT_TRUE(evidence.candidates[0]);
    EXPECT_DOUBLE_EQ(evidence.candidates[0]->modeled_height_m, 0.9);
    const auto result = assess_partial_cluster(cluster.points, cluster.camera,
        848, 480, config, profile);
    ASSERT_TRUE(result);
    // Height uncertainty spans 0.2m, hence aperture-centre uncertainty 0.1m.
    // The common vertical interval must retain ALL models: .7-.4-2*.09-.1=.02m.
    const Eigen::Vector3d axis_y = result->reference.normal.cross(result->reference.axis_x);
    double low = 1e9, high = -1e9;
    for (const auto &p : result->polygon) {
      const double y = axis_y.dot(p-result->reference.center);
      low = std::min(low, y);
      high = std::max(high, y);
    }
    EXPECT_NEAR(high-low, 0.02, 1e-8);
    EXPECT_DOUBLE_EQ(result->reference.modeled_height_m, 1.0);
    EXPECT_GE(axis_y.dot(result->target-result->reference.center),low-1e-9);
    EXPECT_LE(axis_y.dot(result->target-result->reference.center),high+1e-9);
    EXPECT_FALSE(assess_partial_cluster(cluster.points, cluster.camera,
        848, 480, config, conditional_profile(0.03)));
    profile.outer_heights_m = {0.9};
    EXPECT_FALSE(assess_partial_cluster(cluster.points, cluster.camera,
        848, 480, config, profile)); // No independently verified clipping anchor.
  }
}

TEST(PartialPassageGeometry, SameUncertaintyRetentionWorksForLowerClipping) {
  auto cluster = load_cluster("second_transition_20260905_t298_072.txt");
  for (auto &p : cluster.points) p.y() = -p.y();
  cluster.camera.cy = 479.0-cluster.camera.cy;
  const auto result = assess_partial_cluster(cluster.points, cluster.camera, 848, 480,
      recorded_config(), conditional_profile());
  ASSERT_TRUE(result);
  EXPECT_FALSE(result->reference.upper_missing);
  EXPECT_DOUBLE_EQ(result->reference.modeled_height_m, 1.0);
}

} // namespace
} // namespace racing_perception_cpp
