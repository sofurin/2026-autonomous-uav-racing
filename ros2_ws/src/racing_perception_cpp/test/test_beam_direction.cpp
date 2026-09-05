#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "racing_perception_cpp/partial_passage_geometry.hpp"

namespace racing_perception_cpp {
namespace {
const CameraIntrinsics sensor{425.8776245117, 425.8776245117,
                              424.7430114746, 248.1562805176};

DetectorConfig direction_config() {
  DetectorConfig c;
  c.expected_opening_width_m = 1.2;
  c.expected_opening_height_m = 0.7;
  c.max_aspect_ratio_log_error = 0.25;
  c.min_outer_opening_scale = 1.1;
  c.min_frame_score = 0.18;
  return c;
}

PartialPassageProfile direction_profile() {
  PartialPassageProfile p;
  p.name = "direction_test_assumptions_not_measured_clearance";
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

struct Observation {
  CameraIntrinsics camera = sensor;
  std::vector<Eigen::Vector3d> points;
};

Observation recorded(const char *name) {
  std::ifstream input(std::string(RACING_PERCEPTION_TEST_DATA_DIR) + "/" + name);
  Observation result;
  if (!(input >> result.camera.fx >> result.camera.fy >> result.camera.cx >> result.camera.cy))
    throw std::runtime_error("missing beam direction fixture calibration");
  int u, v, depth_mm;
  while (input >> u >> v >> depth_mm) {
    const double z = depth_mm * 0.001;
    result.points.emplace_back((u-result.camera.cx)*z/result.camera.fx,
                               (v-result.camera.cy)*z/result.camera.fy, z);
  }
  if (!input.eof() || result.points.empty())
    throw std::runtime_error("invalid beam direction fixture");
  return result;
}

Observation mirrored(Observation observation) {
  for (auto &p : observation.points) p.y() = -p.y();
  observation.camera.cy = 479.0 - observation.camera.cy;
  return observation;
}

auto assess(const Observation &observation) {
  return assess_partial_cluster(observation.points, observation.camera, 848, 480,
                                direction_config(), direction_profile());
}

// Rasterize a lower beam at row 320 and each post's physical extent on either
// side. Camera Y increases downward. The upper beam is genuinely out of view.
// Short lower extensions represent ordinary support legs, not another opening.
Observation physical_posts(double left_up, double right_up,
                           double left_down = 0.0, double right_down = 0.0) {
  Observation result;
  const double bottom = (320.0-sensor.cy)/sensor.fy;
  constexpr double beam_thickness = 0.08;
  for (int v = 0; v < 480; v += 4) {
    for (int u = 0; u < 848; u += 4) {
      const double x = (u-sensor.cx)/sensor.fx;
      const double y = (v-sensor.cy)/sensor.fy;
      if (std::abs(x) > 0.8) continue;
      const double up = x < 0.0 ? left_up : right_up;
      const double down = x < 0.0 ? left_down : right_down;
      const bool beam = y >= bottom-beam_thickness && y <= bottom;
      const bool post = std::abs(x) >= 0.72 && y >= bottom-up && y <= bottom+down;
      if (beam || post) result.points.emplace_back(x, y, 1.0);
    }
  }
  return result;
}

TEST(BeamDirection, RecordedReversedLowerCompletionMustNotPublishARegion) {
  const auto observation = recorded("second_direction_20260905_t306_277.txt");
  ASSERT_EQ(observation.points.size(), 2027u);
  // Both posts mainly extend above the observed lower beam. The old estimate
  // instead called it an upper beam and placed the opening below it. The valid
  // direction currently lacks boundary support: abstention is the right result.
  EXPECT_FALSE(assess(observation));
}

TEST(BeamDirection, MirroredRecordedReversedUpperCompletionMustNotPublishARegion) {
  const auto observation = mirrored(recorded("second_direction_20260905_t306_277.txt"));
  ASSERT_EQ(observation.points.size(), 2027u);
  EXPECT_FALSE(assess(observation));
}

TEST(BeamDirection, NeighboringRecordedLowerBeamKeepsItsUpperOpening) {
  const auto observation = recorded("second_direction_20260905_t306_210.txt");
  ASSERT_EQ(observation.points.size(), 2024u);
  const auto result = assess(observation);
  ASSERT_TRUE(result);
  EXPECT_TRUE(result->reference.upper_missing);
}

TEST(BeamDirection, ExplicitHeightMirroredNeighborKeepsItsLowerOpening) {
  const auto observation = mirrored(recorded("second_direction_20260905_t306_210.txt"));
  // The fitted beam band is 0.1916m after reflection (0.1788m before), so the
  // 0.9m hypothesis fails its pre-existing 0.18m beam-thickness limit before
  // direction is evaluated. This is a fit asymmetry, not direction evidence.
  // Do not silently drop that height from the declared three-height profile.
  EXPECT_FALSE(estimate_modeled_clipped_frame(observation.points, {1.6, 0.9},
      observation.camera, 848, 480, direction_config()));
  EXPECT_FALSE(assess(observation));
  // Declare a separate single-height assumption explicitly for this positive
  // direction test. It must satisfy the unchanged geometry/clipping checks.
  auto profile = direction_profile();
  profile.outer_heights_m = {1.1};
  const auto result = assess_partial_cluster(observation.points, observation.camera,
      848, 480, direction_config(), profile);
  ASSERT_TRUE(result);
  EXPECT_FALSE(result->reference.upper_missing);
  EXPECT_DOUBLE_EQ(result->reference.modeled_height_m, 1.1);
}

TEST(BeamDirection, InitialPostFragmentsCannotInitializeAnOpening) {
  const std::pair<const char *, std::size_t> fixtures[] = {
      {"first_direction_20260905_t270_489.txt", 445u},
      {"first_direction_20260905_t270_722.txt", 643u}};
  for (const auto &fixture : fixtures) {
    SCOPED_TRACE(fixture.first);
    const auto observation = recorded(fixture.first);
    ASSERT_EQ(observation.points.size(), fixture.second);
    // The first fragment's beam thickness must not stand in for post extension.
    // The other fragment has substantial posts on the opposite side as well:
    // neither observation establishes the proposed direction of the aperture.
    EXPECT_FALSE(assess(observation));
    EXPECT_FALSE(assess(mirrored(observation)));
  }
}

TEST(BeamDirection, OrdinaryThreeSidedFramesKeepBothClippingDirections) {
  for (bool mirror : {false, true}) {
    SCOPED_TRACE(mirror);
    auto observation = physical_posts(1.0, 1.0);
    if (mirror) observation = mirrored(observation);
    const auto result = assess(observation);
    ASSERT_TRUE(result);
    EXPECT_EQ(result->reference.upper_missing, !mirror);
  }
}

TEST(BeamDirection, ShortSupportLegsDoNotReverseOrDiscardTheOpening) {
  for (bool mirror : {false, true}) {
    SCOPED_TRACE(mirror);
    auto observation = physical_posts(1.0, 1.0, 0.12, 0.10);
    if (mirror) observation = mirrored(observation);
    const auto result = assess(observation);
    ASSERT_TRUE(result);
    EXPECT_EQ(result->reference.upper_missing, !mirror);
  }
}

TEST(BeamDirection, DominantPostExtensionCannotSupportTheOppositeCompletion) {
  for (bool mirror : {false, true}) {
    SCOPED_TRACE(mirror);
    auto observation = physical_posts(1.0, 1.0, 0.16, 0.16);
    if (mirror) observation = mirrored(observation);
    ModeledFrameEvidence evidence;
    estimate_modeled_clipped_frame(observation.points, {1.6, 1.0},
        observation.camera, 848, 480, direction_config(), &evidence);
    // Evidence exposed to the multi-height consumer must not retain the
    // contradictory direction, even if another check rejects the final result.
    EXPECT_FALSE(evidence.candidates[mirror ? 0 : 1]);
  }
}

TEST(BeamDirection, OpposingLeftAndRightPostDirectionsCannotDefineAnOpening) {
  for (bool mirror : {false, true}) {
    SCOPED_TRACE(mirror);
    auto observation = physical_posts(1.0, 0.13, 0.10, 1.0);
    if (mirror) observation = mirrored(observation);
    EXPECT_FALSE(assess(observation));
  }
}

} // namespace
} // namespace racing_perception_cpp
