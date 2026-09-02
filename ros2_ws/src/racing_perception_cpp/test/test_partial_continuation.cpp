#include "racing_perception_cpp/obs_detector.hpp"
#include "racing_perception_cpp/obs_guidance.hpp"
#include "racing_perception_cpp/obs_tracker.hpp"

#include <gtest/gtest.h>

namespace racing_perception_cpp {
namespace {

class PartialContinuation : public ::testing::Test {
protected:
  void SetUp() override {
    config_.expected_opening_width_m = 1.2;
    config_.expected_opening_height_m = 0.7;
    config_.max_aspect_ratio_log_error = 0.25;
    config_.min_outer_opening_scale = 1.10;
    config_.min_frame_score = 0.18;
    config_.min_partial_frame_post_length_m = 0.20;
    config_.min_partial_frame_crossbar_coverage = 0.60;

    // A previously measured full gate established this identity before the
    // current partial view. Do not seed it from the candidate under test.
    Obstacle full_gate;
    full_gate.kind = ObstacleKind::SquareFrame;
    full_gate.center = Eigen::Vector3d(0.0, 0.0, 2.0);
    full_gate.normal = Eigen::Vector3d(0.0, 0.0, -1.0);
    full_gate.width = 1.6;
    full_gate.height = 1.0;
    full_gate.quality = 0.90;
    ASSERT_TRUE(lock_.select_target({full_gate}).has_value());
    for (int frame = 0; frame < 3; ++frame) {
      const auto track = tracker_.update(full_gate.center, 0.1 * frame);
      lock_.observe(full_gate, track.confirmed);
    }
    ASSERT_TRUE(lock_.locked());
  }

  DetectorConfig config_;
  ObsCenterTracker tracker_{TrackerConfig{0.35, 0.45, 3, 0.7}};
  ObsTargetLock lock_{TargetLockConfig{0.35, 0.75, 0.35, 0.18, false}};
};

TEST_F(PartialContinuation,
       CrossbarAndDownwardPostsCannotRenewConfirmedGateGuidance) {
  // The same 1.6 x 1.0 m support geometry as the acquisition regression:
  // all three sides are visible, but their bounding-box center is not an
  // established aperture. It is spatially admissible to the prior identity.
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i <= 160; ++i) {
    const double x = -0.8 + 1.6 * i / 160.0;
    points.emplace_back(x, -0.5, 2.0);
  }
  for (int i = 0; i <= 100; ++i) {
    const double y = -0.5 + 1.0 * i / 100.0;
    points.emplace_back(-0.8, y, 2.0);
    points.emplace_back(0.8, y, 2.0);
  }

  std::vector<Obstacle> candidates;
  if (const auto obstacle = detect_square_frame(points, config_))
    candidates.push_back(*obstacle);

  // Keeping a raw candidate for diagnostics is permitted. Promoting it to
  // a selected continuation or fresh control-facing observation is not.
  const auto selection = lock_.select_target(candidates);
  EXPECT_FALSE(selection.has_value())
      << "A confirmed identity must not make support geometry an aperture";

  ObservationValidity publication;
  if (selection) {
    const auto &candidate = candidates.at(selection->index);
    const auto track = tracker_.update(candidate.center, 0.3);
    publication = observation_validity(
        true, track.confirmed && track.observation_accepted,
        is_guidance_eligible(candidate, 0.30));
    EXPECT_FALSE(publication.guidance_valid)
        << "partial=" << candidate.partial << " quality=" << candidate.quality
        << " center=" << candidate.center.transpose();
  }
  EXPECT_FALSE(publication.valid);
  EXPECT_FALSE(publication.guidance_valid);
}

TEST_F(PartialContinuation,
       ModelCompletedMissingEdgeContinuesConfirmedGateGuidance) {
  // Only 0.35 m of the 0.70 m opening height is visible. The known opening
  // completes the missing extent; the visible bounding-box center is -0.175 m.
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i <= 80; ++i) {
    const double x = -0.6 + 1.2 * i / 80.0;
    points.emplace_back(x, -0.35, 2.0);
  }
  for (int i = 0; i <= 40; ++i) {
    const double y = -0.35 + 0.35 * i / 40.0;
    points.emplace_back(-0.6, y, 2.0);
    points.emplace_back(0.6, y, 2.0);
  }

  const auto obstacle = detect_square_frame(points, config_);
  ASSERT_TRUE(obstacle.has_value());
  ASSERT_TRUE(obstacle->partial);
  EXPECT_GE(obstacle->width, 1.2);
  EXPECT_GE(obstacle->height, 0.7);
  EXPECT_NEAR(obstacle->center.x(), 0.0, 0.08);
  EXPECT_NEAR(obstacle->center.y(), 0.0, 0.08);
  EXPECT_NEAR(obstacle->center.z(), 2.0, 1e-6);

  const auto selection = lock_.select_target({*obstacle});
  ASSERT_TRUE(selection.has_value());
  EXPECT_EQ(selection->index, 0);
  EXPECT_FALSE(selection->restart_confirmation);
  const auto track = tracker_.update(obstacle->center, 0.3);
  EXPECT_TRUE(track.observation_accepted);
  EXPECT_TRUE(track.confirmed);
  EXPECT_EQ(track.confirmations, 4);

  const auto publication = observation_validity(
      true, track.confirmed && track.observation_accepted,
      is_guidance_eligible(*obstacle, 0.30));
  EXPECT_TRUE(publication.valid);
  EXPECT_TRUE(publication.guidance_valid);
}

} // namespace
} // namespace racing_perception_cpp
