#include "racing_perception_cpp/clipped_frame_geometry.hpp"
#include "racing_perception_cpp/obs_detector.hpp"
#include "racing_perception_cpp/obs_tracker.hpp"
#include <gtest/gtest.h>

namespace racing_perception_cpp {
namespace {
using DepthImage = Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic>;
const CameraIntrinsics camera{425.8776245117, 425.8776245117,
                              424.7430114746, 248.1562805176};
constexpr int image_width = 848;
constexpr int image_height = 480;

DetectorConfig course_config() {
  DetectorConfig config;
  config.pixel_stride = 4;
  config.max_depth_m = 3.0;
  config.min_cluster_points = 25;
  config.min_frame_score = 0.18;
  config.expected_opening_width_m = 1.2;
  config.expected_opening_height_m = 0.7;
  config.max_aspect_ratio_log_error = 0.25;
  config.min_outer_opening_scale = 1.1;
  return config;
}

Obstacle confirmed_reference() {
  Obstacle reference;
  reference.kind = ObstacleKind::SquareFrame;
  reference.center = Eigen::Vector3d(0.0, 0.0, 1.5);
  reference.normal = Eigen::Vector3d(0.0, 0.0, -1.0);
  reference.axis_x = Eigen::Vector3d::UnitX();
  reference.width = 1.6;
  reference.height = 1.0;
  reference.quality = 0.8;
  reference.guidance_confidence = 0.8;
  reference.partial = false;
  return reference;
}

struct Surface {
  Eigen::Vector3d center{0.06, -0.20, 1.0};
  double width = 1.6;
  double height = 1.0;
  bool top = true;
  bool bottom = true;
  bool left = true;
  bool right = true;
  bool solid = false;
};

DepthImage render_surface(const Surface &surface) {
  DepthImage depth = DepthImage::Zero(image_height, image_width);
  constexpr double bar_width = 0.08;
  for (int v = 0; v < image_height; ++v) {
    for (int u = 0; u < image_width; ++u) {
      const double x = (u - camera.cx) * surface.center.z() / camera.fx - surface.center.x();
      const double y = (v - camera.cy) * surface.center.z() / camera.fy - surface.center.y();
      if (std::abs(x) > surface.width / 2.0 || std::abs(y) > surface.height / 2.0)
        continue;
      if (surface.solid ||
          (surface.left && x <= -surface.width / 2.0 + bar_width) ||
          (surface.right && x >= surface.width / 2.0 - bar_width) ||
          (surface.top && y <= -surface.height / 2.0 + bar_width) ||
          (surface.bottom && y >= surface.height / 2.0 - bar_width))
        depth(v, u) = static_cast<uint16_t>(std::lround(surface.center.z() * 1000.0));
    }
  }
  return depth;
}

std::vector<Eigen::Vector3d> sampled_points(const DepthImage &depth) {
  const auto config = course_config();
  return depth_to_point_cloud(depth, camera, config.min_depth_m, config.max_depth_m,
                              config.pixel_stride).first;
}

std::optional<Obstacle> continuation(const Surface &surface,
                                      const Obstacle &reference = confirmed_reference()) {
  return continue_clipped_square_frame(sampled_points(render_surface(surface)), reference,
      camera, image_width, image_height, course_config());
}

TEST(ClippedFrame, UpperCrossbarOutsideImageKeepsTheMeasuredApertureCenter) {
  const Surface surface;
  // Even the inner edge of the upper bar lies above the actual image.
  ASSERT_LT(camera.cy + camera.fy * (surface.center.y() - 0.42) / surface.center.z(), 0.0);
  const auto result = continuation(surface);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->kind, ObstacleKind::SquareFrame);
  EXPECT_TRUE(result->partial);
  EXPECT_NEAR(result->center.x(), surface.center.x(), 0.06);
  EXPECT_NEAR(result->center.y(), surface.center.y(), 0.06);
  EXPECT_NEAR(result->center.z(), surface.center.z(), 0.03);
  EXPECT_GT(obstacle_guidance_confidence(*result), 0.0);
}

TEST(ClippedFrame, LowerCrossbarOutsideImageKeepsTheMeasuredApertureCenter) {
  Surface surface;
  surface.center.y() = 0.20;
  ASSERT_GT(camera.cy + camera.fy * (surface.center.y() + 0.42) / surface.center.z(),
            image_height - 1.0);
  const auto result = continuation(surface);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->kind, ObstacleKind::SquareFrame);
  EXPECT_TRUE(result->partial);
  EXPECT_NEAR(result->center.x(), surface.center.x(), 0.06);
  EXPECT_NEAR(result->center.y(), surface.center.y(), 0.06);
  EXPECT_NEAR(result->center.z(), surface.center.z(), 0.03);
  EXPECT_GT(obstacle_guidance_confidence(*result), 0.0);
}

TEST(ClippedFrame, ClippedObservationsCannotAcquireAnUnconfirmedTarget) {
  for (const double center_y : {-0.20, 0.20}) {
    SCOPED_TRACE(center_y);
    Surface surface;
    surface.center.y() = center_y;
    const auto obstacles = detect_obstacles(render_surface(surface), camera, course_config(),
        {ObstacleKind::SquareFrame, ObstacleKind::CircularRing});
    ObsTargetLock lock;
    EXPECT_FALSE(lock.select_target(obstacles).has_value());
  }
}

TEST(ClippedFrame, AbsentCrossbarInsideTheImageIsNotExplainedByClipping) {
  for (const bool missing_top : {true, false}) {
    SCOPED_TRACE(missing_top);
    Surface surface;
    surface.center = Eigen::Vector3d(0.0, 0.0, 1.5);
    surface.top = !missing_top;
    surface.bottom = missing_top;
    ASSERT_GT(camera.cy - camera.fy * 0.5 / 1.5, 0.0);
    ASSERT_LT(camera.cy + camera.fy * 0.5 / 1.5, image_height - 1.0);
    EXPECT_FALSE(continuation(surface).has_value());
  }
}

TEST(ClippedFrame, OnePostAndOneCrossbarCannotLocateTheKnownOpening) {
  Surface surface;
  surface.right = false;
  EXPECT_FALSE(continuation(surface).has_value());
}

TEST(ClippedFrame, TwoPostsWithoutEitherCrossbarCannotDetermineVerticalCenter) {
  Surface surface;
  surface.center = Eigen::Vector3d(0.0, (239.5 - camera.cy) * 0.735 / camera.fy, 0.735);
  // Both bars genuinely leave the image at this close range. Knowing the
  // previous size alone does not locate the current vertical centre.
  ASSERT_LT(camera.cy + camera.fy * (surface.center.y() - 0.42) / surface.center.z(), 0.0);
  ASSERT_GT(camera.cy + camera.fy * (surface.center.y() + 0.42) / surface.center.z(),
            image_height - 1.0);
  const auto points = sampled_points(render_surface(surface));
  ASSERT_GT(points.size(), 100U);
  ASSERT_GT(std::count_if(points.begin(), points.end(),
                         [](const auto &point) { return point.x() < 0.0; }), 20);
  ASSERT_GT(std::count_if(points.begin(), points.end(),
                         [](const auto &point) { return point.x() > 0.0; }), 20);
  EXPECT_FALSE(continuation(surface).has_value());
}

TEST(ClippedFrame, MeasuredPostSpacingMustMatchTheConfirmedFrame) {
  Surface surface;
  surface.width = 1.30;
  EXPECT_FALSE(continuation(surface).has_value());
}

TEST(ClippedFrame, ClippedSolidPanelDoesNotBecomeAnOpening) {
  Surface surface;
  surface.solid = true;
  EXPECT_FALSE(continuation(surface).has_value());
}

TEST(ClippedFrame, PartialStructuralReferenceCannotAuthorizeContinuation) {
  auto reference = confirmed_reference();
  reference.partial = true;
  reference.guidance_confidence = 0.0;
  EXPECT_FALSE(continuation(Surface{}, reference).has_value());
}

TEST(ClippedFrame, SoftwareRoiCannotPretendTheCrossbarLeftTheSensorImage) {
  Surface surface;
  surface.center = Eigen::Vector3d(0.0, 0.0, 1.5);
  auto depth = render_surface(surface);
  // Discard the upper rows as a software ROI would. The calibrated sensor
  // still includes the expected upper bar, so this is insufficient evidence
  // for a continuation based on a physical image-edge crossing.
  depth.topRows(170).setZero();
  const auto points = sampled_points(depth);
  ASSERT_GT(points.size(), 100U);
  EXPECT_FALSE(continue_clipped_square_frame(points, confirmed_reference(), camera,
      image_width, image_height, course_config()).has_value());
}

TEST(ClippedFrame, ConfirmedCircleCannotSupplySquareDimensions) {
  auto reference = confirmed_reference();
  reference.kind = ObstacleKind::CircularRing;
  reference.radius = 0.75;
  EXPECT_FALSE(continuation(Surface{}, reference).has_value());
}

TEST(ClippedFrameLifecycle, ConfirmationMustBeFreshAtTheCurrentImageTimestamp) {
  ObsCenterTracker tracker{TrackerConfig{0.35, 0.45, 3, 0.50}};
  const Eigen::Vector3d center(0.0, 0.0, 1.5);
  EXPECT_FALSE(tracker.confirmed_at(0.0));
  tracker.update(center, 0.0);
  EXPECT_FALSE(tracker.confirmed_at(0.0));
  tracker.update(center, 0.125);
  EXPECT_FALSE(tracker.confirmed_at(0.125));
  tracker.update(center, 0.25);
  EXPECT_TRUE(tracker.confirmed_at(0.25));
  EXPECT_TRUE(tracker.confirmed_at(0.75));
  EXPECT_FALSE(tracker.confirmed_at(0.750001));
  EXPECT_FALSE(tracker.confirmed_at(0.249));
  EXPECT_FALSE(tracker.confirmed_at(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(tracker.confirmed_at(std::numeric_limits<double>::infinity()));
  EXPECT_TRUE(tracker.miss(0.80));
  EXPECT_FALSE(tracker.confirmed_at(0.80));
}

TEST(ClippedFrameLifecycle, TrackerResetRequiresFreshConfirmationEvidence) {
  ObsCenterTracker tracker{TrackerConfig{0.35, 0.45, 3, 0.50}};
  const auto center = confirmed_reference().center;
  tracker.update(center, 0.0);
  tracker.update(center, 0.125);
  tracker.update(center, 0.25);
  ASSERT_TRUE(tracker.confirmed_at(0.25));
  tracker.reset();
  EXPECT_FALSE(tracker.confirmed_at(0.25));
  tracker.update(center, 0.375);
  EXPECT_FALSE(tracker.confirmed_at(0.375));
}

TEST(ClippedFrameLifecycle, OnlyConfirmedFullSquaresEstablishDimensions) {
  ObsTargetLock lock;
  const auto full = confirmed_reference();
  EXPECT_FALSE(lock.confirmed_square_reference().has_value());
  lock.observe(full, false);
  EXPECT_FALSE(lock.confirmed_square_reference().has_value());
  lock.observe(full, true);
  const auto reference = lock.confirmed_square_reference();
  ASSERT_TRUE(reference.has_value());
  EXPECT_FALSE(reference->partial);
  EXPECT_EQ(reference->kind, ObstacleKind::SquareFrame);
  EXPECT_DOUBLE_EQ(reference->width, full.width);
  EXPECT_DOUBLE_EQ(reference->height, full.height);
}

TEST(ClippedFrameLifecycle, PartialContinuationUpdatesCenterWithoutShrinkingReference) {
  ObsTargetLock lock;
  const auto full = confirmed_reference();
  lock.observe(full, true);
  auto partial = full;
  partial.partial = true;
  partial.center = Eigen::Vector3d(0.05, -0.10, 1.35);
  partial.width = 1.42;
  partial.height = 0.60;
  partial.guidance_confidence = 0.50;
  lock.observe(partial, true);
  const auto reference = lock.confirmed_square_reference();
  ASSERT_TRUE(reference.has_value());
  EXPECT_FALSE(reference->partial);
  EXPECT_NEAR((reference->center - partial.center).norm(), 0.0, 1e-9);
  EXPECT_DOUBLE_EQ(reference->width, full.width);
  EXPECT_DOUBLE_EQ(reference->height, full.height);
}

TEST(ClippedFrameLifecycle, PartialAndCircularObservationsCannotInventFullSquareHistory) {
  ObsTargetLock lock;
  auto partial = confirmed_reference();
  partial.partial = true;
  lock.observe(partial, true);
  EXPECT_FALSE(lock.confirmed_square_reference().has_value());
  lock.reset();
  auto circle = confirmed_reference();
  circle.kind = ObstacleKind::CircularRing;
  circle.radius = 0.75;
  lock.observe(circle, true);
  EXPECT_FALSE(lock.confirmed_square_reference().has_value());
}

TEST(ClippedFrameLifecycle, ReleaseResetAndReclassificationInvalidateSizeReference) {
  for (int action = 0; action < 3; ++action) {
    SCOPED_TRACE(action);
    ObsTargetLock lock;
    const auto full = confirmed_reference();
    lock.observe(full, true);
    EXPECT_TRUE(lock.confirmed_square_reference().has_value());
    if (action == 0)
      lock.release_tracking_reference();
    else if (action == 1)
      lock.reset();
    else
      lock.begin_reclassification(full);
    EXPECT_FALSE(lock.confirmed_square_reference().has_value());
    auto partial = full;
    partial.partial = true;
    partial.width = 1.42;
    partial.height = 0.60;
    partial.guidance_confidence = 0.50;
    lock.observe(partial, true);
    EXPECT_FALSE(lock.confirmed_square_reference().has_value())
        << "Partial observations cannot resurrect dimensions from a released lifecycle";
  }
}

TEST(ClippedFrameRoi, ObservedSidePostsAndLowerCrossbarRemainInsideSoftwareRoi) {
  const std::array<double, 4> base{0.15, 0.85, 0.0, 0.9};
  for (const double center_x : {-0.14, 0.14}) {
    SCOPED_TRACE(center_x);
    auto reference = confirmed_reference();
    reference.center = Eigen::Vector3d(center_x, 0.10, 1.20);
    const auto roi = frame_preserving_roi(base, reference, camera, image_width, image_height);
    EXPECT_LE(roi[0], base[0]);
    EXPECT_GE(roi[1], base[1]);
    EXPECT_LE(roi[2], base[2]);
    EXPECT_GE(roi[3], base[3]);
    for (const double side : {-0.5, 0.5}) {
      const double u = (camera.cx + camera.fx *
          (reference.center.x() + side * reference.width) / reference.center.z()) / image_width;
      const double v = (camera.cy + camera.fy *
          (reference.center.y() + side * reference.height) / reference.center.z()) / image_height;
      ASSERT_GT(u, 0.0);
      ASSERT_LT(u, 1.0);
      ASSERT_GT(v, 0.0);
      ASSERT_LT(v, 1.0);
      EXPECT_LT(roi[0], u);
      EXPECT_GT(roi[1], u);
      EXPECT_LT(roi[2], v);
      EXPECT_GT(roi[3], v);
    }
  }
}

TEST(ClippedFrameRoi, ProjectionBeyondSensorIsClampedToTheRealImage) {
  const std::array<double, 4> base{0.15, 0.85, 0.0, 0.9};
  auto reference = confirmed_reference();
  reference.center = Eigen::Vector3d(0.0, 0.0, 0.5);
  const auto roi = frame_preserving_roi(base, reference, camera, image_width, image_height);
  EXPECT_EQ(roi, (std::array<double, 4>{0.0, 1.0, 0.0, 1.0}));
}

TEST(ClippedFrameRoi, DistantFrameAlreadyInsideBaseRoiDoesNotExpandIt) {
  const std::array<double, 4> base{0.15, 0.85, 0.0, 0.9};
  auto reference = confirmed_reference();
  reference.center = Eigen::Vector3d(0.0, 0.0, 3.0);
  EXPECT_EQ(frame_preserving_roi(base, reference, camera, image_width, image_height), base);
}

TEST(ClippedFrameRoi, RotatedFramePreservesAllFourProjectedCorners) {
  const std::array<double, 4> base{0.15, 0.85, 0.0, 0.9};
  auto reference = confirmed_reference();
  reference.center = Eigen::Vector3d(0.0, 0.0, 1.7);
  reference.axis_x = Eigen::Vector3d(std::cos(M_PI / 6.0), std::sin(M_PI / 6.0), 0.0);
  const Eigen::Vector3d axis_y = reference.normal.cross(reference.axis_x).normalized();
  const auto roi = frame_preserving_roi(base, reference, camera, image_width, image_height);
  for (const double sx : {-0.5, 0.5}) {
    for (const double sy : {-0.5, 0.5}) {
      const Eigen::Vector3d corner = reference.center + sx * reference.width * reference.axis_x +
                                     sy * reference.height * axis_y;
      const double u = (camera.cx + camera.fx * corner.x() / corner.z()) / image_width;
      const double v = (camera.cy + camera.fy * corner.y() / corner.z()) / image_height;
      EXPECT_LT(roi[0], u);
      EXPECT_GT(roi[1], u);
      EXPECT_LT(roi[2], v);
      EXPECT_GT(roi[3], v);
    }
  }
}

TEST(ClippedFrameLifecycle, ZeroGuidanceConfidenceCannotEstablishReliableDimensions) {
  ObsTargetLock lock;
  auto full = confirmed_reference();
  full.guidance_confidence = 0.0;
  lock.observe(full, true);
  EXPECT_FALSE(lock.confirmed_square_reference().has_value());
}

TEST(ClippedFrameLifecycle, UnreliableFullEstimateCannotReplaceKnownReliableDimensions) {
  ObsTargetLock lock;
  const auto good = confirmed_reference();
  lock.observe(good, true);
  auto unreliable = good;
  unreliable.width = 2.1;
  unreliable.height = 1.3;
  unreliable.guidance_confidence = 0.0;
  lock.observe(unreliable, true);
  const auto reference = lock.confirmed_square_reference();
  ASSERT_TRUE(reference.has_value());
  EXPECT_DOUBLE_EQ(reference->width, good.width);
  EXPECT_DOUBLE_EQ(reference->height, good.height);
  EXPECT_DOUBLE_EQ(reference->guidance_confidence, good.guidance_confidence);
}

void confirm_from_rendered_depth(ObsCenterTracker &tracker, ObsTargetLock &lock) {
  Surface initial;
  initial.center = Eigen::Vector3d(0.0, 0.0, 1.5);
  for (const double stamp : {0.0, 0.1, 0.2}) {
    const auto obstacles = detect_obstacles(render_surface(initial), camera, course_config(),
        {ObstacleKind::SquareFrame, ObstacleKind::CircularRing});
    const auto selected = lock.select_target(obstacles);
    ASSERT_TRUE(selected.has_value());
    const auto &observed = obstacles[selected->index];
    ASSERT_EQ(observed.kind, ObstacleKind::SquareFrame);
    ASSERT_FALSE(observed.partial);
    const auto state = tracker.update(observed.center, stamp);
    ASSERT_TRUE(state.observation_accepted);
    lock.observe(observed, state.confirmed);
  }
}

TEST(ClippedFramePipeline, ConfirmedFullDepthTransitionsToFreshGuidedClippedPose) {
  for (const double direction : {-1.0, 1.0}) {
    SCOPED_TRACE(direction);
    // Keep the production jump limit. Alpha=1 exposes the accepted current
    // measurement directly, allowing this test to detect replayed old poses.
    ObsCenterTracker tracker{TrackerConfig{1.0, 0.45, 3, 0.50}};
    ObsTargetLock lock;
    confirm_from_rendered_depth(tracker, lock);
    ASSERT_TRUE(tracker.confirmed_at(0.2));
    ASSERT_TRUE(lock.confirmed_square_reference().has_value());

    Surface approaching;
    approaching.center = Eigen::Vector3d(0.02, direction * 0.05, 1.25);
    const auto full_obstacles = detect_obstacles(render_surface(approaching), camera, course_config(),
        {ObstacleKind::SquareFrame, ObstacleKind::CircularRing});
    const auto full_selection = lock.select_target(full_obstacles);
    ASSERT_TRUE(full_selection.has_value());
    const auto &full = full_obstacles[full_selection->index];
    ASSERT_FALSE(full.partial);
    const auto full_state = tracker.update(full.center, 0.3);
    ASSERT_TRUE(full_state.observation_accepted);
    lock.observe(full, full_state.confirmed);

    Surface clipped;
    clipped.center = Eigen::Vector3d(0.06, direction * 0.20, 1.0);
    ASSERT_TRUE(tracker.confirmed_at(0.4));
    const auto reference = lock.confirmed_square_reference();
    ASSERT_TRUE(reference.has_value());
    const FrameContinuationContext context{*reference, camera, image_width, image_height};
    const auto obstacles = detect_obstacles(render_surface(clipped), camera, course_config(),
        {ObstacleKind::SquareFrame, ObstacleKind::CircularRing}, nullptr, nullptr, &context);
    const auto selected = lock.select_target(obstacles);
    ASSERT_TRUE(selected.has_value());
    const auto &observed = obstacles[selected->index];
    EXPECT_EQ(observed.kind, ObstacleKind::SquareFrame);
    EXPECT_TRUE(observed.partial);
    EXPECT_TRUE(is_guidance_eligible(observed, 0.30));
    EXPECT_GT((observed.center - full.center).norm(), 0.15);
    EXPECT_NEAR((observed.center - clipped.center).norm(), 0.0, 0.07);
    const auto state = tracker.update(observed.center, 0.4);
    ASSERT_TRUE(state.observation_accepted);
    EXPECT_TRUE(state.confirmed);
    EXPECT_NEAR((state.center - clipped.center).norm(), 0.0, 0.07);
    lock.observe(observed, state.confirmed);
    EXPECT_TRUE(lock.confirmed_square_reference().has_value());
  }
}

TEST(ClippedFramePipeline, ExpiredOrReleasedHistoryCannotEnableGuidedContinuation) {
  for (const bool released : {false, true}) {
    SCOPED_TRACE(released);
    ObsCenterTracker tracker{TrackerConfig{1.0, 0.45, 3, 0.50}};
    ObsTargetLock lock;
    confirm_from_rendered_depth(tracker, lock);
    ASSERT_TRUE(lock.confirmed_square_reference().has_value());
    if (released)
      lock.release_tracking_reference();
    const double image_stamp = released ? 0.3 : 1.0;
    const auto reference = lock.confirmed_square_reference();
    std::optional<FrameContinuationContext> context;
    if (tracker.confirmed_at(image_stamp) && reference)
      context = FrameContinuationContext{*reference, camera, image_width, image_height};
    ASSERT_FALSE(context.has_value());
    const auto obstacles = detect_obstacles(render_surface(Surface{}), camera, course_config(),
        {ObstacleKind::SquareFrame, ObstacleKind::CircularRing}, nullptr, nullptr,
        context ? &*context : nullptr);
    EXPECT_FALSE(lock.select_target(obstacles).has_value());
    for (const auto &obstacle : obstacles)
      EXPECT_FALSE(is_guidance_eligible(obstacle, 0.30));
  }
}

} // namespace
} // namespace racing_perception_cpp
