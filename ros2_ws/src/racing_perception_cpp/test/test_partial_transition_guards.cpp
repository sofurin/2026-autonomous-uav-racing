#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <string>

#include "racing_perception_cpp/partial_passage_geometry.hpp"

namespace racing_perception_cpp {
namespace {
const CameraIntrinsics camera{425.8776245117, 425.8776245117,
                              424.7430114746, 248.1562805176};

PartialPassageProfile transition_profile() {
  PartialPassageProfile p;
  p.name = "synthetic_dimensions_and_envelope_not_flight_clearance";
  p.outer_width_m = 1.6;
  p.outer_heights_m = {0.9, 1.0, 1.1};
  p.opening_width_m = 1.2;
  p.opening_height_m = 0.7;
  p.pose_error_m = 0.02;
  p.footprint.width_m = p.footprint.height_m = 0.4;
  p.footprint.tracking_error_m = {0.02, 0.02};
  p.footprint.safety_margin_m = 0.05;
  return p;
}

DetectorConfig transition_config() {
  DetectorConfig c;
  c.expected_opening_width_m = 1.2;
  c.expected_opening_height_m = 0.7;
  c.max_aspect_ratio_log_error = 0.25;
  c.min_outer_opening_scale = 1.1;
  c.min_frame_score = 0.18;
  return c;
}

// A lower beam and two posts, sampled exactly as current depth observations.
std::vector<Eigen::Vector3d> u_points(double depth = 1.0, double lower_row = 320,
                                    double physical_height = 1.0, bool solid = false) {
  const double bottom = (lower_row - camera.cy) * depth / camera.fy;
  std::vector<Eigen::Vector3d> points;
  for (int v = 0; v < 480; v += 4) {
    for (int u = 0; u < 848; u += 4) {
      const double x = (u - camera.cx) * depth / camera.fx;
      const double y = (v - camera.cy) * depth / camera.fy;
      if (std::abs(x) <= 0.8 && y <= bottom && y >= bottom - physical_height &&
          (solid || std::abs(x) >= 0.72 || y >= bottom - 0.08))
        points.emplace_back(x, y, depth);
    }
  }
  return points;
}

auto assess(const std::vector<Eigen::Vector3d> &points) {
  return assess_partial_cluster(points, camera, 848, 480,
                                transition_config(), transition_profile());
}

TEST(PartialTransitionGuards, InViewUSupportCannotBorrowATallerClippedHeight) {
  const double depth = 1.1, lower_row = 420, actual_height = 0.65;
  ASSERT_GT(lower_row - actual_height * camera.fy / depth, 0.0);
  ASSERT_LT(lower_row - 1.1 * camera.fy / depth, 0.0);
  // The highest model predicts clipping, but both observed post ends are in view.
  const auto points = u_points(depth, lower_row, actual_height);
  ASSERT_GT(points.size(), 100u);
  EXPECT_FALSE(assess(points));
}

TEST(PartialTransitionGuards, LosingPostSupportAtImageBoundaryRemovesRegion) {
  auto points = u_points();
  ASSERT_TRUE(assess(points));
  points.erase(std::remove_if(points.begin(), points.end(), [](const auto &p) {
    return camera.cy + camera.fy * p.y() / p.z() < 80;
  }), points.end());
  ASSERT_GT(points.size(), 100u);
  EXPECT_FALSE(assess(points));
}

TEST(PartialTransitionGuards, FilledObservedApertureCannotProduceRegion) {
  ASSERT_TRUE(assess(u_points()));
  EXPECT_FALSE(assess(u_points(1.0, 320, 1.0, true)));
}

TEST(PartialTransitionGuards, OnePostCannotProduceRegionAcrossMultipleHeights) {
  auto points = u_points();
  ASSERT_TRUE(assess(points));
  points.erase(std::remove_if(points.begin(), points.end(), [](const auto &p) {
    const double bottom = (320 - camera.cy) / camera.fy;
    return p.x() >= 0.72 && p.y() < bottom - 0.08;
  }), points.end());
  ASSERT_GT(points.size(), 100u);
  EXPECT_FALSE(assess(points));
}

TEST(PartialTransitionGuards, TwoPostsWithoutBeamCannotProduceRegion) {
  auto points = u_points();
  points.erase(std::remove_if(points.begin(), points.end(), [](const auto &p) {
    return std::abs(p.x()) < 0.72;
  }), points.end());
  ASSERT_GT(points.size(), 100u);
  EXPECT_FALSE(assess(points));
}

TEST(PartialTransitionGuards, RecordedClippedRingsCannotBorrowFrameHeightModels) {
  for (const char *name : {"fourth_ring_20260905_t345_768.txt",
                          "fourth_ring_20260905_t346_678.txt",
                          "fourth_ring_20260905_t351_095.txt",
                          "fourth_ring_20260905_t362_127.txt"}) {
    SCOPED_TRACE(name);
    std::ifstream input(std::string(RACING_PERCEPTION_TEST_DATA_DIR) + "/" + name);
    ASSERT_TRUE(input.good());
    CameraIntrinsics recorded;
    ASSERT_TRUE(static_cast<bool>(input >> recorded.fx >> recorded.fy
                                       >> recorded.cx >> recorded.cy));
    std::vector<Eigen::Vector3d> points;
    int u, v, depth_mm;
    while (input >> u >> v >> depth_mm) {
      const double z = 0.001 * depth_mm;
      points.emplace_back((u - recorded.cx) * z / recorded.fx,
                          (v - recorded.cy) * z / recorded.fy, z);
    }
    ASSERT_TRUE(input.eof());
    ASSERT_GT(points.size(), 100u);
    EXPECT_FALSE(assess_partial_cluster(points, recorded, 848, 480,
                                       transition_config(), transition_profile()));
  }
}

TEST(PartialTransitionGuards, NonFiniteBeamProjectionCannotSupplyConditionalCandidate) {
  auto invalid_projection_camera = camera;
  // Inputs are finite, but extrapolated beam projection overflows. This must
  // not be interpreted as positive clipping or a merely unresolved in-view beam.
  invalid_projection_camera.fy = std::numeric_limits<double>::max();
  ModeledFrameEvidence evidence;
  EXPECT_FALSE(estimate_modeled_clipped_frame(u_points(), {1.6, 2.5},
      invalid_projection_camera, 848, 480, transition_config(), &evidence));
  EXPECT_FALSE(evidence.candidates[0]);
  EXPECT_FALSE(evidence.candidates[1]);
}
} // namespace
} // namespace racing_perception_cpp
