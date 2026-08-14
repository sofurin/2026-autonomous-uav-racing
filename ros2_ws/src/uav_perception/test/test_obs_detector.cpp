#include "uav_perception/obs_guidance.hpp"
#include "uav_perception/obs_tracker.hpp"
#include "uav_perception/obs_detector.hpp"

#include <gtest/gtest.h>

namespace uav_perception {
namespace {

TEST(ObsDetector, AcceptsCameraFacingFrameMatchingPrior) {
  SquareFrameEstimate estimate;
  estimate.normal = Eigen::Vector3d(0.0, 0.0, -1.0);
  estimate.width = 1.50;
  estimate.height = 0.90;

  DetectorConfig config;
  config.expected_opening_width_m = 1.20;
  config.expected_opening_height_m = 0.70;
  config.max_aspect_ratio_log_error = 0.25;
  config.min_outer_opening_scale = 1.10;
  config.min_facing_normal_z = 0.50;

  const auto [accepted, aspect_error, quality] =
      frame_matches_prior(estimate, config);
  EXPECT_TRUE(accepted);
  EXPECT_LT(aspect_error, config.max_aspect_ratio_log_error);
  EXPECT_GT(quality, 0.0);
}

TEST(ObsDetector, RejectsFrameFacingAwayFromCamera) {
  SquareFrameEstimate estimate;
  estimate.normal = Eigen::Vector3d(0.0, 0.0, 1.0);

  DetectorConfig config;
  config.min_facing_normal_z = 0.50;

  EXPECT_FALSE(std::get<0>(frame_matches_prior(estimate, config)));
}

TEST(ObsDetector, EmptyDepthImageProducesNoDetection) {
  Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic> depth(24, 32);
  depth.setZero();

  CameraIntrinsics intrinsics{100.0, 100.0, 16.0, 12.0};
  DetectorConfig config;
  config.pixel_stride = 2;
  config.min_cluster_points = 3;

  EXPECT_TRUE(detect_obstacle_frames(depth, intrinsics, config).empty());
}

TEST(ObsDetector, GuidanceUsesAirframeClearance) {
  const PassageEnvelope passage{1.20, 0.70, 0.40, 0.30, 0.05};
  EXPECT_NEAR(passage.safe_half_width_m(), 0.35, 1e-9);
  EXPECT_NEAR(passage.safe_half_height_m(), 0.15, 1e-9);

  const auto centered = evaluate_guidance(
      Eigen::Vector3d(0.10, 0.05, 1.50), 0.0, 0.0, passage);
  EXPECT_TRUE(centered.centered);

  const auto outside = evaluate_guidance(
      Eigen::Vector3d(0.40, 0.00, 1.50), 0.0, 0.0, passage);
  EXPECT_FALSE(outside.centered);
}

TEST(ObsDetector, LostTrackReleasesTargetLockForReacquisition) {
  ObsCenterTracker tracker{TrackerConfig{0.35, 0.45, 2, 0.5}};
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35}};

  const Eigen::Vector3d first(0.0, 0.0, 1.5);
  auto track = tracker.update(first, 0.0);
  lock.observe(track.center, track.confirmed);
  track = tracker.update(first, 0.1);
  lock.observe(track.center, track.confirmed);
  ASSERT_TRUE(lock.locked());

  ASSERT_TRUE(tracker.miss(0.7));
  lock.reset();
  EXPECT_FALSE(lock.locked());

  const std::vector<Eigen::Vector3d> replacement{
      Eigen::Vector3d(1.0, 0.0, 2.0)};
  ASSERT_TRUE(lock.select_index(replacement).has_value());
  EXPECT_EQ(*lock.select_index(replacement), 0);
}

}  // namespace
}  // namespace uav_perception
