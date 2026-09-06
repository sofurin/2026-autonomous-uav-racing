#include "racing_perception_cpp/obs_detector.hpp"
#include <gtest/gtest.h>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace racing_perception_cpp {
namespace {
using DepthImage = Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic>;

DetectorConfig component_course_config() {
  DetectorConfig config;
  config.max_depth_m = 3.0;
  config.pixel_stride = 6;
  config.min_cluster_points = 25;
  config.min_frame_score = 0.18;
  config.expected_opening_width_m = 1.2;
  config.expected_opening_height_m = 0.7;
  config.max_aspect_ratio_log_error = 0.25;
  config.min_outer_opening_scale = 1.1;
  return config;
}

std::pair<DepthImage, CameraIntrinsics> recorded_frame_depth(const char *name) {
  const std::string path = std::string(RACING_PERCEPTION_TEST_DATA_DIR) + "/" + name;
  std::ifstream input(path);
  if (!input)
    throw std::runtime_error("Cannot open component fixture: " + path);
  CameraIntrinsics camera;
  input >> camera.fx >> camera.fy >> camera.cx >> camera.cy;
  if (!input || camera.fx <= 0.0 || camera.fy <= 0.0)
    throw std::runtime_error("Invalid component fixture calibration: " + path);
  DepthImage depth = DepthImage::Zero(480, 848);
  int u, v, z;
  while (input >> u >> v >> z) {
    if (u < 0 || u >= depth.cols() || v < 0 || v >= depth.rows() || z <= 0 || z > 65535)
      throw std::runtime_error("Invalid component fixture pixel: " + path);
    depth(v, u) = static_cast<uint16_t>(z);
  }
  if (!input.eof())
    throw std::runtime_error("Invalid component fixture row: " + path);
  return {depth, camera};
}

std::vector<Obstacle> complete_squares(const std::vector<Obstacle> &obstacles) {
  std::vector<Obstacle> result;
  for (const auto &obstacle : obstacles)
    if (obstacle.kind == ObstacleKind::SquareFrame && !obstacle.partial)
      result.push_back(obstacle);
  return result;
}

TEST(FrameComponents, RecordedFirstFrameReconnectsItsMeasuredUpperCrossbar) {
  const auto [depth, camera] =
      recorded_frame_depth("first_frame_fragments_20260905_t286_828.txt");
  const auto obstacles = detect_obstacles(depth, camera, component_course_config(),
      {ObstacleKind::SquareFrame, ObstacleKind::CircularRing});
  const auto squares = complete_squares(obstacles);
  ASSERT_EQ(squares.size(), 1U);
  EXPECT_TRUE(is_guidance_eligible(squares.front(), 0.30));
  EXPECT_NEAR(squares.front().center.x(), 0.0, 0.12);
  EXPECT_NEAR(squares.front().center.y(), 0.0, 0.15);
  EXPECT_NEAR(squares.front().center.z(), 1.43, 0.10);
}

TEST(FrameComponents, RecordedFabricFrameScoreDoesNotCollapseWhenOuterSidesBecomeSupported) {
  const auto [first, camera]=recorded_frame_depth("rectangle_score_1001_20260905.txt");
  const auto [next, next_camera]=recorded_frame_depth("rectangle_score_1003_20260905.txt");
  const auto before=complete_squares(detect_obstacles(first,camera,component_course_config()));
  const auto after=complete_squares(detect_obstacles(next,next_camera,component_course_config()));
  ASSERT_EQ(before.size(),1U);ASSERT_EQ(after.size(),1U);
  EXPECT_GT(before[0].quality,.6);EXPECT_GT(after[0].quality,.6);
  EXPECT_LT(std::abs(before[0].quality-after[0].quality),.15);
  // Correcting the score must not move the measured pose or outer dimensions.
  EXPECT_NEAR(after[0].center.x(),.0575803312852,1e-9);
  EXPECT_NEAR(after[0].center.y(),-.0795648484564,1e-9);
  EXPECT_NEAR(after[0].center.z(),1.04181836802,1e-9);
  EXPECT_NEAR(after[0].width,1.57059992316,1e-9);
  EXPECT_NEAR(after[0].height,1.00071024138,1e-9);
}

TEST(FrameComponents, FabricScoreCannotCompleteAFrameAfterTheUpperBeamIsRemoved) {
  auto [depth,camera]=recorded_frame_depth("rectangle_score_1003_20260905.txt");
  depth.topRows(90).setZero();
  EXPECT_TRUE(complete_squares(detect_obstacles(depth,camera,component_course_config())).empty());
}

TEST(FrameComponents, RecordedSecondFrameReconnectsItsMeasuredUpperCrossbar) {
  const auto [depth, camera] =
      recorded_frame_depth("second_frame_fragments_20260905_t301_836.txt");
  const auto obstacles = detect_obstacles(depth, camera, component_course_config(),
      {ObstacleKind::SquareFrame, ObstacleKind::CircularRing});
  const auto squares = complete_squares(obstacles);
  ASSERT_EQ(squares.size(), 1U);
  EXPECT_TRUE(is_guidance_eligible(squares.front(), 0.30));
  EXPECT_NEAR(squares.front().center.x(), 0.0, 0.12);
  EXPECT_NEAR(squares.front().center.y(), 0.0, 0.12);
  EXPECT_NEAR(squares.front().center.z(), 0.95, 0.10);
}

const CameraIntrinsics synthetic_camera{200.0, 200.0, 424.0, 240.0};

DepthImage incomplete_frame_depth() {
  DepthImage depth = DepthImage::Zero(480, 848);
  for (int v = 0; v < depth.rows(); ++v) {
    for (int u = 0; u < depth.cols(); ++u) {
      const double x = (u - synthetic_camera.cx) * 2.0 / synthetic_camera.fx;
      const double y = (v - synthetic_camera.cy) * 2.0 / synthetic_camera.fy;
      if (std::abs(x) <= 0.8 + 1e-9 && y >= -0.35 - 1e-9 && y <= 0.5 + 1e-9 &&
          (std::abs(x) >= 0.7 - 1e-9 || y >= 0.4 - 1e-9))
        depth(v, u) = 2000;
    }
  }
  return depth;
}

void add_upper_crossbar(DepthImage &depth, double z) {
  for (int v = 0; v < depth.rows(); ++v) {
    for (int u = 0; u < depth.cols(); ++u) {
      const double x = (u - synthetic_camera.cx) * z / synthetic_camera.fx;
      const double y = (v - synthetic_camera.cy) * z / synthetic_camera.fy;
      if (std::abs(x) <= 0.8 + 1e-9 && y >= -0.5 - 1e-9 && y <= -0.44 + 1e-9)
        depth(v, u) = static_cast<uint16_t>(std::lround(z * 1000.0));
    }
  }
}

DetectorConfig synthetic_component_config() {
  auto config = component_course_config();
  config.pixel_stride = 1;
  return config;
}

TEST(FrameComponents, DepthHolesAtUpperCornersDoNotDiscardACompleteFrame) {
  // A measured 1.6 x 1.0 m frame with 9 cm depth holes below the upper bar.
  // All four sides are observed at one depth; the missing corner samples
  // should not turn the aperture into an unlocated three-sided obstacle.
  auto depth = incomplete_frame_depth();
  add_upper_crossbar(depth, 2.0);
  const auto obstacles = detect_obstacles(depth, synthetic_camera, synthetic_component_config(),
      {ObstacleKind::SquareFrame, ObstacleKind::CircularRing});
  const auto squares = complete_squares(obstacles);
  ASSERT_EQ(squares.size(), 1U);
  EXPECT_TRUE(is_guidance_eligible(squares.front(), 0.30));
  EXPECT_NEAR(squares.front().center.x(), 0.0, 0.08);
  EXPECT_NEAR(squares.front().center.y(), 0.0, 0.08);
  EXPECT_NEAR(squares.front().center.z(), 2.0, 0.02);
}

TEST(FrameComponents, MissingUpperCrossbarCannotBeInventedFromUShapedSupports) {
  const auto obstacles = detect_obstacles(incomplete_frame_depth(), synthetic_camera,
      synthetic_component_config(), {ObstacleKind::SquareFrame, ObstacleKind::CircularRing});
  EXPECT_TRUE(complete_squares(obstacles).empty());
  for (const auto &obstacle : obstacles)
    EXPECT_FALSE(is_guidance_eligible(obstacle, 0.30));
}

TEST(FrameComponents, RearCrossbarCannotCompleteAForegroundOpening) {
  auto depth = incomplete_frame_depth();
  add_upper_crossbar(depth, 2.35);
  const auto obstacles = detect_obstacles(depth, synthetic_camera, synthetic_component_config(),
      {ObstacleKind::SquareFrame, ObstacleKind::CircularRing});
  EXPECT_TRUE(complete_squares(obstacles).empty());
  for (const auto &obstacle : obstacles)
    EXPECT_FALSE(is_guidance_eligible(obstacle, 0.30));
}

TEST(FrameComponents, CompleteIndependentFrameCannotDonateItsBarToAnotherOpening) {
  auto depth = incomplete_frame_depth();
  // A complete second frame sits above the U-shaped fragment. Its lower
  // bar is near the U's posts, but belongs to an independently valid gate.
  for (int v = 0; v < depth.rows(); ++v) {
    for (int u = 0; u < depth.cols(); ++u) {
      const double x = (u - synthetic_camera.cx) * 2.0 / synthetic_camera.fx;
      const double y = (v - synthetic_camera.cy) * 2.0 / synthetic_camera.fy + 0.95;
      if (std::abs(x) <= 0.8 + 1e-9 && std::abs(y) <= 0.5 + 1e-9 &&
          (std::abs(x) >= 0.7 - 1e-9 || std::abs(y) >= 0.4 - 1e-9))
        depth(v, u) = 2000;
    }
  }
  const auto obstacles = detect_obstacles(depth, synthetic_camera, synthetic_component_config(),
      {ObstacleKind::SquareFrame, ObstacleKind::CircularRing});
  const auto squares = complete_squares(obstacles);
  ASSERT_EQ(squares.size(), 1U);
  EXPECT_NEAR(squares.front().center.y(), -0.95, 0.08);
  EXPECT_TRUE(is_guidance_eligible(squares.front(), 0.30));
}

TEST(FrameComponents, IndependentCircleBesideAFrameFragmentKeepsItsOwnGeometry) {
  auto depth = incomplete_frame_depth();
  // A real small ring lies just above the right post. Its lower arc is
  // separated from that post by about 10 cm of missing depth, but belongs
  // to a different complete obstacle and must retain its own geometry.
  for (int v = 0; v < depth.rows(); ++v) {
    for (int u = 0; u < depth.cols(); ++u) {
      const double x = (u - synthetic_camera.cx) * 2.0 / synthetic_camera.fx;
      const double y = (v - synthetic_camera.cy) * 2.0 / synthetic_camera.fy;
      const double radius = std::hypot(x - 0.75, y + 0.87);
      if (radius >= 0.39 && radius <= 0.41)
        depth(v, u) = 2000;
    }
  }
  const auto obstacles = detect_obstacles(depth, synthetic_camera, synthetic_component_config(),
      {ObstacleKind::SquareFrame, ObstacleKind::CircularRing});
  EXPECT_TRUE(complete_squares(obstacles).empty());
  std::vector<Obstacle> rings;
  for (const auto &obstacle : obstacles)
    if (obstacle.kind == ObstacleKind::CircularRing)
      rings.push_back(obstacle);
  ASSERT_EQ(rings.size(), 1U);
  EXPECT_NEAR(rings.front().center.x(), 0.75, 0.03);
  EXPECT_NEAR(rings.front().center.y(), -0.87, 0.03);
  EXPECT_NEAR(rings.front().radius, 0.40, 0.02);
  EXPECT_TRUE(is_guidance_eligible(rings.front(), 0.30));
}

TEST(FrameComponents, ReconnectedPanelFragmentsDoNotCreateAnOpeningThroughSolidDepth) {
  // Most of the lower component is a solid panel, not empty aperture.
  // The detached upper strip supplies four exterior sides, but must not
  // make the occupied centre publishable as a full gate. Exercise both
  // coplanar pieces and a nearby independent strip 6 cm farther away.
  for (const double fill_from_y : {-0.20, -0.10, 0.0, 0.10}) {
    for (const double strip_depth : {2.0, 2.06}) {
      SCOPED_TRACE(::testing::Message() << "fill_from_y=" << fill_from_y
                                       << " strip_depth=" << strip_depth);
      auto depth = incomplete_frame_depth();
      for (int v = 0; v < depth.rows(); ++v) {
        for (int u = 0; u < depth.cols(); ++u) {
          const double x = (u - synthetic_camera.cx) * 2.0 / synthetic_camera.fx;
          const double y = (v - synthetic_camera.cy) * 2.0 / synthetic_camera.fy;
          if (std::abs(x) <= 0.8 + 1e-9 && y >= fill_from_y - 1e-9 && y <= 0.5 + 1e-9)
            depth(v, u) = 2000;
        }
      }
      add_upper_crossbar(depth, strip_depth);
      const auto obstacles = detect_obstacles(depth, synthetic_camera, synthetic_component_config(),
          {ObstacleKind::SquareFrame, ObstacleKind::CircularRing});
      EXPECT_TRUE(complete_squares(obstacles).empty());
      for (const auto &obstacle : obstacles)
        EXPECT_FALSE(is_guidance_eligible(obstacle, 0.30));
    }
  }
}

TEST(FrameComponents, SolidPanelWithFourExteriorSidesIsNotAFrameAperture) {
  DepthImage depth = DepthImage::Zero(480, 848);
  for (int v = 0; v < depth.rows(); ++v) {
    for (int u = 0; u < depth.cols(); ++u) {
      const double x = (u - synthetic_camera.cx) * 2.0 / synthetic_camera.fx;
      const double y = (v - synthetic_camera.cy) * 2.0 / synthetic_camera.fy;
      if (std::abs(x) <= 0.8 + 1e-9 && std::abs(y) <= 0.5 + 1e-9)
        depth(v, u) = 2000;
    }
  }
  const auto obstacles = detect_obstacles(depth, synthetic_camera, synthetic_component_config(),
      {ObstacleKind::SquareFrame, ObstacleKind::CircularRing});
  EXPECT_TRUE(complete_squares(obstacles).empty());
  for (const auto &obstacle : obstacles)
    EXPECT_FALSE(is_guidance_eligible(obstacle, 0.30));
}

TEST(FrameComponents, AdjacentUShapedFragmentsStillDoNotHaveAnUpperCrossbar) {
  DepthImage depth = DepthImage::Zero(480, 848);
  for (int v = 0; v < depth.rows(); ++v) {
    for (int u = 0; u < depth.cols(); ++u) {
      const double x = (u - synthetic_camera.cx) * 2.0 / synthetic_camera.fx;
      const double y = (v - synthetic_camera.cy) * 2.0 / synthetic_camera.fy;
      for (const double center_x : {-0.45, 0.45}) {
        const double local_x = x - center_x;
        if (std::abs(local_x) <= 0.4 + 1e-9 && y >= -0.35 - 1e-9 && y <= 0.5 + 1e-9 &&
            (std::abs(local_x) >= 0.32 - 1e-9 || y >= 0.4 - 1e-9))
          depth(v, u) = 2000;
      }
    }
  }
  const auto obstacles = detect_obstacles(depth, synthetic_camera, synthetic_component_config(),
      {ObstacleKind::SquareFrame, ObstacleKind::CircularRing});
  EXPECT_TRUE(complete_squares(obstacles).empty());
  for (const auto &obstacle : obstacles)
    EXPECT_FALSE(is_guidance_eligible(obstacle, 0.30));
}

} // namespace
} // namespace racing_perception_cpp
