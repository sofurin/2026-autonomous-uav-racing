#include "racing_perception_cpp/gate_detection_batch.hpp"

#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <racing_interfaces/msg/gate_detection.hpp>
#include <racing_interfaces/msg/gate_detection_array.hpp>

#include <cmath>
#include <limits>
#include <vector>

namespace racing_perception_cpp {
namespace {

GateDetectionBatchConfig test_config() {
  GateDetectionBatchConfig config;
  config.rectangle_opening_width_m = 1.2;
  config.rectangle_opening_height_m = 0.7;
  config.circle_opening_radius_m = 0.5;
  config.max_detections = 16;
  config.min_valid_depth_fraction = 0.05;
  return config;
}

DetectionPassMetadata full_frame_metadata() {
  DetectionPassMetadata metadata;
  metadata.source_frame_index = 17;
  metadata.source_image_width = 640;
  metadata.source_image_height = 480;
  metadata.roi.x_offset = 0;
  metadata.roi.y_offset = 0;
  metadata.roi.width = 640;
  metadata.roi.height = 480;
  metadata.is_full_frame = true;
  metadata.valid_depth_fraction = 0.75;
  metadata.evaluated_shape_mask =
      racing_interfaces::msg::GateDetectionArray::EVALUATED_RECTANGLE |
      racing_interfaces::msg::GateDetectionArray::EVALUATED_CIRCLE;
  return metadata;
}

std_msgs::msg::Header test_header() {
  std_msgs::msg::Header header;
  header.frame_id = "camera_depth_optical_frame";
  header.stamp.sec = 10;
  return header;
}

Obstacle rectangle_obstacle() {
  Obstacle obstacle;
  obstacle.kind = ObstacleKind::SquareFrame;
  obstacle.center = {0.25, -0.10, 2.0};
  obstacle.normal = {0.0, 0.0, -1.0};
  obstacle.axis_x = {1.0, 0.0, 0.0};
  obstacle.plane_rms = 0.02;
  obstacle.quality = 0.72;
  obstacle.guidance_confidence = 0.64;
  obstacle.width = 1.45;
  obstacle.height = 0.92;
  return obstacle;
}

Obstacle circle_obstacle() {
  Obstacle obstacle;
  obstacle.kind = ObstacleKind::CircularRing;
  obstacle.center = {-0.20, 0.15, 2.4};
  obstacle.normal = {0.10, 0.0, -0.995};
  obstacle.plane_rms = 0.03;
  obstacle.quality = 0.81;
  obstacle.radius = 0.61;
  return obstacle;
}

Eigen::Quaterniond message_quaternion(const geometry_msgs::msg::Quaternion &q) {
  return Eigen::Quaterniond(q.w, q.x, q.y, q.z);
}

TEST(GateDetectionBatch, RectangleCarriesAperturePoseAndDistinctDimensions) {
  const auto detection =
      try_make_gate_detection(rectangle_obstacle(), test_config());
  ASSERT_TRUE(detection.has_value());
  EXPECT_EQ(detection->shape,
            racing_interfaces::msg::GateDetection::SHAPE_RECTANGLE);
  EXPECT_DOUBLE_EQ(detection->pose.position.x, 0.25);
  EXPECT_DOUBLE_EQ(detection->pose.position.y, -0.10);
  EXPECT_DOUBLE_EQ(detection->pose.position.z, 2.0);
  EXPECT_FLOAT_EQ(detection->measured_outer_width_m, 1.45F);
  EXPECT_FLOAT_EQ(detection->measured_outer_height_m, 0.92F);
  EXPECT_FLOAT_EQ(detection->nominal_opening_width_m, 1.2F);
  EXPECT_FLOAT_EQ(detection->nominal_opening_height_m, 0.7F);
  EXPECT_FLOAT_EQ(detection->measured_ring_radius_m, 0.0F);
  EXPECT_FLOAT_EQ(detection->nominal_opening_radius_m, 0.0F);

  const Eigen::Quaterniond orientation =
      message_quaternion(detection->pose.orientation);
  EXPECT_TRUE((orientation * Eigen::Vector3d::UnitX() -
               Eigen::Vector3d::UnitX())
                  .norm() < 1e-9);
  EXPECT_TRUE((orientation * Eigen::Vector3d::UnitZ() +
               Eigen::Vector3d::UnitZ())
                  .norm() < 1e-9);
}

TEST(GateDetectionBatch, RejectsRectangleWithoutMeasuredOuterMargin) {
  auto obstacle = rectangle_obstacle();
  obstacle.width = test_config().rectangle_opening_width_m;
  obstacle.height = test_config().rectangle_opening_height_m;

  EXPECT_FALSE(try_make_gate_detection(obstacle, test_config()).has_value());
}

TEST(GateDetectionBatch, UnusablePartialCenterCannotRefreshShadowGeometry) {
  auto obstacle = rectangle_obstacle();
  obstacle.partial = true;
  obstacle.guidance_confidence = 0.0;
  const auto batch = make_gate_detection_array(
      test_header(), full_frame_metadata(), {obstacle}, test_config());
  EXPECT_TRUE(batch.detections.empty());
  EXPECT_NE(batch.status_flags &
                racing_interfaces::msg::GateDetectionArray::STATUS_FLAG_REJECTED_CANDIDATE,
            0U);
}

TEST(GateDetectionBatch, CircleUsesShapeSpecificRadiusAndFallbackConfidence) {
  auto obstacle = circle_obstacle();
  obstacle.guidance_confidence = std::numeric_limits<double>::quiet_NaN();
  const auto detection = try_make_gate_detection(obstacle, test_config());
  ASSERT_TRUE(detection.has_value());
  EXPECT_EQ(detection->shape,
            racing_interfaces::msg::GateDetection::SHAPE_CIRCLE);
  EXPECT_FLOAT_EQ(detection->measured_ring_radius_m, 0.61F);
  EXPECT_FLOAT_EQ(detection->nominal_opening_radius_m, 0.5F);
  EXPECT_FLOAT_EQ(detection->measured_outer_width_m, 0.0F);
  EXPECT_FLOAT_EQ(detection->nominal_opening_width_m, 0.0F);
  EXPECT_FLOAT_EQ(detection->geometry_confidence, 0.81F);

  const Eigen::Quaterniond orientation =
      message_quaternion(detection->pose.orientation);
  const Eigen::Vector3d expected_normal = obstacle.normal.normalized();
  EXPECT_TRUE((orientation * Eigen::Vector3d::UnitZ() - expected_normal).norm() <
              1e-9);
}

TEST(GateDetectionBatch, CircleContinuationKeepsItsPartialMarker) {
  auto obstacle=circle_obstacle();obstacle.partial=true;
  obstacle.guidance_confidence=.6;
  const auto detection=try_make_gate_detection(obstacle,test_config());
  ASSERT_TRUE(detection);EXPECT_TRUE(detection->is_partial);
  EXPECT_EQ(detection->shape,racing_interfaces::msg::GateDetection::SHAPE_CIRCLE);
}

TEST(GateDetectionBatch, InvalidCandidateIsDroppedAndMakesBatchDegraded) {
  auto invalid = rectangle_obstacle();
  invalid.center.x() = std::numeric_limits<double>::quiet_NaN();
  const auto header = test_header();
  const auto batch = make_gate_detection_array(
      header, full_frame_metadata(), {invalid}, test_config());

  EXPECT_TRUE(batch.detections.empty());
  EXPECT_EQ(batch.rejected_detection_count, 1U);
  EXPECT_NE(batch.status_flags &
                racing_interfaces::msg::GateDetectionArray::
                    STATUS_FLAG_REJECTED_CANDIDATE,
            0U);
}

TEST(GateDetectionBatch, BatchCapIsExplicitAndDoesNotCreateSelectionSemantics) {
  auto config = test_config();
  config.max_detections = 1;
  auto second = rectangle_obstacle();
  second.center.z() = 1.0;
  const auto header = test_header();
  const auto batch = make_gate_detection_array(
      header, full_frame_metadata(), {rectangle_obstacle(), second}, config);

  ASSERT_EQ(batch.detections.size(), 1U);
  EXPECT_TRUE(batch.is_truncated);
  // Input order is preserved; index zero is not silently re-ranked as a target.
  EXPECT_DOUBLE_EQ(batch.detections.front().pose.position.z, 2.0);
}

TEST(GateDetectionBatch, EmptyLowCoverageRoiIsNotNegativeEvidence) {
  auto metadata = full_frame_metadata();
  metadata.is_full_frame = false;
  metadata.roi.x_offset = 96;
  metadata.roi.y_offset = 24;
  metadata.roi.width = 448;
  metadata.roi.height = 432;
  metadata.valid_depth_fraction = 0.01;
  metadata.evaluated_shape_mask =
      racing_interfaces::msg::GateDetectionArray::EVALUATED_RECTANGLE;
  const auto header = test_header();
  const auto batch =
      make_gate_detection_array(header, metadata, {}, test_config());

  EXPECT_TRUE(batch.detections.empty());
  EXPECT_FALSE(batch.is_full_frame);
  EXPECT_EQ(batch.roi.x_offset, 96U);
  EXPECT_EQ(batch.roi.width, 448U);
  EXPECT_NE(batch.status_flags &
                racing_interfaces::msg::GateDetectionArray::
                    STATUS_FLAG_INSUFFICIENT_DEPTH,
            0U);
}

TEST(GateDetectionBatch, ValidDepthFractionUsesDetectorSampleGrid) {
  EXPECT_DOUBLE_EQ(sampled_valid_depth_fraction(3, 3, 5, 2), 0.5);
}

TEST(GateDetectionBatch, RejectsMissingGeometryFrame) {
  EXPECT_THROW(
      make_gate_detection_array(std_msgs::msg::Header{}, full_frame_metadata(),
                                {}, test_config()),
      std::invalid_argument);
}

TEST(GateDetectionBatch, DetectionPassPlanDescribesEveryExistingMode) {
  using Array = racing_interfaces::msg::GateDetectionArray;

  const auto unlocked_square =
      detection_pass_plan(false, std::nullopt, false, false);
  EXPECT_TRUE(unlocked_square.use_full_frame);
  EXPECT_EQ(unlocked_square.evaluated_shape_mask, Array::EVALUATED_RECTANGLE);

  const auto unlocked_both =
      detection_pass_plan(false, std::nullopt, true, false);
  EXPECT_TRUE(unlocked_both.use_full_frame);
  EXPECT_EQ(unlocked_both.evaluated_shape_mask,
            Array::EVALUATED_RECTANGLE | Array::EVALUATED_CIRCLE);

  const auto square_roi = detection_pass_plan(
      true, ObstacleKind::SquareFrame, true, false);
  EXPECT_FALSE(square_roi.use_full_frame);
  EXPECT_EQ(square_roi.evaluated_shape_mask, Array::EVALUATED_RECTANGLE);

  const auto square_lookahead = detection_pass_plan(
      true, ObstacleKind::SquareFrame, true, true);
  EXPECT_TRUE(square_lookahead.use_full_frame);
  EXPECT_EQ(square_lookahead.evaluated_shape_mask,
            Array::EVALUATED_RECTANGLE | Array::EVALUATED_CIRCLE);

  const auto circle_track = detection_pass_plan(
      true, ObstacleKind::CircularRing, true, false);
  EXPECT_TRUE(circle_track.use_full_frame);
  EXPECT_EQ(circle_track.evaluated_shape_mask, Array::EVALUATED_CIRCLE);

  const auto circle_lookahead = detection_pass_plan(
      true, ObstacleKind::CircularRing, true, true);
  EXPECT_TRUE(circle_lookahead.use_full_frame);
  EXPECT_EQ(circle_lookahead.evaluated_shape_mask,
            Array::EVALUATED_RECTANGLE | Array::EVALUATED_CIRCLE);
}

TEST(GateDetectionBatch, SupplementalFullScanOnlyFillsMissingCoverage) {
  using Array = racing_interfaces::msg::GateDetectionArray;
  const auto roi = detection_pass_plan(true, ObstacleKind::SquareFrame, true, false);
  const auto circle = detection_pass_plan(true, ObstacleKind::CircularRing, true, false);
  const auto full = detection_pass_plan(true, ObstacleKind::SquareFrame, true, true);
  EXPECT_FALSE(needs_full_frame_batch_pass(roi, false));
  EXPECT_TRUE(needs_full_frame_batch_pass(roi, true));
  EXPECT_TRUE(needs_full_frame_batch_pass(circle, true));
  EXPECT_FALSE(needs_full_frame_batch_pass(full, true));
  // Asking for a batch supplement cannot relabel the legacy ROI as full frame.
  EXPECT_FALSE(roi.use_full_frame);
  EXPECT_EQ(roi.evaluated_shape_mask, Array::EVALUATED_RECTANGLE);
}

} // namespace
} // namespace racing_perception_cpp
