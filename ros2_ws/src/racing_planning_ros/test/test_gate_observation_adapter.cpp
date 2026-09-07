#include "racing_planning_ros/gate_observation_adapter.hpp"
#include "racing_planning_ros/ros_event_time_token.hpp"

#include <gtest/gtest.h>

#include <racing_interfaces/msg/gate_detection.hpp>

#include <algorithm>
#include <atomic>
#include <cfenv>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <new>
#include <utility>

#if defined(__GLIBC__) && (defined(__x86_64__) || defined(__i386__))
#include <fenv.h>
#include <fpu_control.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace allocation_fault
{
std::atomic<bool> fail_next_allocation{false};
}

void * operator new(const std::size_t size)
{
  if (allocation_fault::fail_next_allocation.exchange(false)) {
    throw std::bad_alloc();
  }
  if (void * memory = std::malloc(size == 0U ? 1U : size)) {
    return memory;
  }
  throw std::bad_alloc();
}

void operator delete(void * memory) noexcept
{
  std::free(memory);
}

void operator delete(void * memory, std::size_t) noexcept
{
  std::free(memory);
}

namespace racing_planning_ros
{
namespace
{

using Array = racing_interfaces::msg::GateDetectionArray;
using Detection = racing_interfaces::msg::GateDetection;

static_assert(
  noexcept(try_make_gate_observation_batch(
    std::declval<const Array &>(),
    std::declval<const VerifiedRigidTransformAtBatch &>(),
    std::declval<const racing_planning::GateTrackManagerProvenance &>(),
    std::declval<const GateObservationAdapterConfig &>())));
static_assert(!std::is_copy_constructible_v<GateObservationBatchConversionResult>);
static_assert(!std::is_default_constructible_v<GateObservationBatchConversionResult>);
static_assert(!std::is_constructible_v<
  GateObservationBatchConversionResult,
  GateObservationBatchRejectionReason>);
static_assert(
  std::is_nothrow_move_constructible_v<GateObservationBatchConversionResult>);
static_assert(
  static_cast<std::uint8_t>(GateObservationBatchRejectionReason::None) == 0U);
static_assert(
  static_cast<std::uint8_t>(
    GateObservationBatchRejectionReason::InternalFailure) == 14U);
static_assert(
  static_cast<std::uint8_t>(
    GateObservationBatchRejectionReason::NumericEnvironmentUnsupported) == 15U);
static_assert(
  static_cast<std::uint8_t>(
    GateObservationBatchRejectionReason::InsufficientDepthCoverage) == 16U);

GateObservationAdapterConfig valid_config()
{
  GateObservationAdapterConfig config;
  config.world_frame_id = "map";
  config.required_evaluated_shape_mask =
    Array::EVALUATED_RECTANGLE | Array::EVALUATED_CIRCLE;
  config.maximum_detections_per_batch = 32U;
  config.maximum_image_width_px = 1920U;
  config.maximum_image_height_px = 1080U;
  config.minimum_valid_depth_fraction = 0.25;
  config.quaternion_norm_tolerance = 1e-9;
  config.rectangle = {0.08, 0.04};
  config.circle = {0.06, 0.03};
  return config;
}

Array valid_rectangle_batch()
{
  Array batch;
  batch.header.frame_id = "camera_depth_optical_frame";
  batch.header.stamp.sec = 12;
  batch.header.stamp.nanosec = 250000000U;
  batch.source_frame_index = 19U;
  batch.source_image_width = 640U;
  batch.source_image_height = 480U;
  batch.roi.width = 640U;
  batch.roi.height = 480U;
  batch.is_full_frame = true;
  batch.valid_depth_fraction = 0.75F;
  batch.status_flags = Array::STATUS_OK;
  batch.evaluated_shape_mask =
    Array::EVALUATED_RECTANGLE | Array::EVALUATED_CIRCLE;

  Detection detection;
  detection.shape = Detection::SHAPE_RECTANGLE;
  detection.pose.position.x = 1.0;
  detection.pose.position.y = 2.0;
  detection.pose.position.z = 3.0;
  // Gate-frame +Z points back toward the observing camera at the origin.
  detection.pose.orientation.x = 1.0;
  detection.pose.orientation.w = 0.0;
  detection.measured_outer_width_m = 1.4F;
  detection.measured_outer_height_m = 0.9F;
  detection.nominal_opening_width_m = 1.2F;
  detection.nominal_opening_height_m = 0.7F;
  detection.plane_rms_m = 0.02F;
  detection.detection_quality = 0.8F;
  detection.geometry_confidence = 0.6F;
  batch.detections.push_back(detection);
  return batch;
}

Detection valid_circle_detection()
{
  Detection detection;
  detection.shape = Detection::SHAPE_CIRCLE;
  detection.pose.position.x = -0.5;
  detection.pose.position.y = 0.25;
  detection.pose.position.z = 4.0;
  detection.pose.orientation.x = 1.0;
  detection.pose.orientation.w = 0.0;
  detection.measured_ring_radius_m = 0.7F;
  detection.nominal_opening_radius_m = 0.5F;
  detection.plane_rms_m = 0.01F;
  detection.detection_quality = 0.7F;
  detection.geometry_confidence = 0.9F;
  return detection;
}

VerifiedRigidTransformAtBatch valid_transform()
{
  VerifiedRigidTransformAtBatch transform;
  transform.source_frame_index = 19U;
  transform.target_from_source.header.frame_id = "map";
  transform.target_from_source.header.stamp.sec = 12;
  transform.target_from_source.header.stamp.nanosec = 250000000U;
  transform.target_from_source.child_frame_id = "camera_depth_optical_frame";
  // +90 degrees around world Z, then translate.
  transform.target_from_source.transform.rotation.z = std::sqrt(0.5);
  transform.target_from_source.transform.rotation.w = std::sqrt(0.5);
  transform.target_from_source.transform.translation.x = 10.0;
  transform.target_from_source.transform.translation.y = -1.0;
  transform.target_from_source.transform.translation.z = 0.5;
  transform.translation_uncertainty_m = 0.05;
  transform.rotation_uncertainty_rad = 0.01;
  return transform;
}

racing_planning::GateTrackManagerProvenance valid_provenance()
{
  return {101U, 202U, 303U};
}

void expect_rejection(
  const Array & batch, const VerifiedRigidTransformAtBatch & transform,
  const racing_planning::GateTrackManagerProvenance & provenance,
  const GateObservationAdapterConfig & config,
  const GateObservationBatchRejectionReason expected)
{
  const auto result = try_make_gate_observation_batch(
    batch, transform, provenance, config);
  EXPECT_FALSE(result.accepted());
  EXPECT_FALSE(result.batch().has_value());
  EXPECT_EQ(result.rejection_reason(), expected);
}

TEST(GateObservationAdapter, ConvertsFullThreeDimensionalGeometryAndBounds)
{
  const auto result = try_make_gate_observation_batch(
    valid_rectangle_batch(), valid_transform(), valid_provenance(), valid_config());

  ASSERT_TRUE(result.accepted());
  ASSERT_TRUE(result.batch().has_value());
  EXPECT_EQ(result.rejection_reason(), GateObservationBatchRejectionReason::None);
  EXPECT_EQ(result.batch()->target_tracker_source_instance, 101U);
  EXPECT_EQ(result.batch()->world_frame_epoch, 202U);
  EXPECT_EQ(result.batch()->monotonic_clock_epoch, 303U);
  EXPECT_DOUBLE_EQ(result.batch()->snapshot_time_s, 12.25);
  EXPECT_EQ(
    result.exact_event_time_token(),
    ros_event_time_token(valid_rectangle_batch().header.stamp));
  EXPECT_EQ(result.source_frame_index(), 19U);
  EXPECT_EQ(result.converted_world_frame_id(), "map");
  ASSERT_EQ(result.batch()->observations.size(), 1U);
  const auto & observation = result.batch()->observations.front();
  EXPECT_EQ(observation.shape, racing_planning::GateShape::Rectangle);
  EXPECT_NEAR(observation.center[0], 8.0, 1e-12);
  EXPECT_NEAR(observation.center[1], 0.0, 1e-12);
  EXPECT_NEAR(observation.center[2], 3.5, 1e-12);
  EXPECT_NEAR(observation.normal[0], 0.0, 1e-12);
  EXPECT_NEAR(observation.normal[1], 0.0, 1e-12);
  EXPECT_NEAR(observation.normal[2], -1.0, 1e-12);
  EXPECT_FLOAT_EQ(static_cast<float>(observation.quality), 0.6F);
  EXPECT_FALSE(observation.partial);
  EXPECT_DOUBLE_EQ(observation.stamp_s, result.batch()->snapshot_time_s);
  const double source_range = std::sqrt(14.0);
  EXPECT_GE(
    observation.center_uncertainty_m,
    0.08 + static_cast<double>(0.02F) + 0.05 + source_range * 0.01);
  EXPECT_GE(observation.normal_angle_uncertainty_rad, 0.04 + 0.01);
}

TEST(GateObservationAdapter, EqualEuclideanRangesHaveEqualRotationalEnvelopes)
{
  auto axis = valid_rectangle_batch();
  axis.detections.front().pose.position.x = 0.;
  axis.detections.front().pose.position.y = 0.;
  axis.detections.front().pose.position.z = 5.;
  auto diagonal = axis;
  diagonal.detections.front().pose.position.x = 3.;
  diagonal.detections.front().pose.position.z = 4.;
  auto a = try_make_gate_observation_batch(
    axis, valid_transform(), valid_provenance(), valid_config());
  auto b = try_make_gate_observation_batch(
    diagonal, valid_transform(), valid_provenance(), valid_config());
  ASSERT_TRUE(a.accepted());
  ASSERT_TRUE(b.accepted());
  // Direction can change arithmetic roundoff, not the geometric 5 m radius.
  EXPECT_NEAR(a.batch()->observations.front().center_uncertainty_m,
    b.batch()->observations.front().center_uncertainty_m, 1e-10);
}

TEST(GateObservationAdapter, TighterRangeStillEnclosesRotationAcrossScales)
{
  for (const double scale : {1e-150, 1e-5, 1., 1e6, 1e100}) {
    for (const double angle : {1e-10, .035, 1., 3.141592653589793}) {
      auto batch = valid_rectangle_batch();
      auto & p = batch.detections.front().pose.position;
      p.x = 3. * scale; p.y = -4. * scale; p.z = 12. * scale;
      auto transform = valid_transform();
      transform.rotation_uncertainty_rad = angle;
      auto result = try_make_gate_observation_batch(
        batch, transform, valid_provenance(), valid_config());
      ASSERT_TRUE(result.accepted());
      const long double norm = std::sqrt(
        static_cast<long double>(p.x)*p.x + static_cast<long double>(p.y)*p.y +
        static_cast<long double>(p.z)*p.z);
      const long double geometric_bound = .08L +
        static_cast<long double>(batch.detections.front().plane_rms_m) +
        static_cast<long double>(transform.translation_uncertainty_m) + norm*angle;
      const auto radius = result.batch()->observations.front().center_uncertainty_m;
      EXPECT_GE(static_cast<long double>(radius), geometric_bound);
      // Tightness regression prevents accidentally retaining the L1 envelope.
      EXPECT_LE(static_cast<long double>(radius), geometric_bound +
        1e-10L * std::max(1.L, norm));
      EXPECT_GE(static_cast<long double>(radius), 2.L*norm*std::sin(angle/2.L));
    }
  }
}

TEST(GateObservationAdapter, MovedFromAcceptedConversionIsNotReusable)
{
  auto source = try_make_gate_observation_batch(
    valid_rectangle_batch(), valid_transform(), valid_provenance(), valid_config());
  ASSERT_TRUE(source.accepted());

  auto destination = std::move(source);

  EXPECT_TRUE(destination.accepted());
  EXPECT_FALSE(source.accepted());
}

TEST(GateObservationAdapter, ApertureGeometryStaysPairedAfterObservationSort)
{
  auto batch=valid_rectangle_batch();
  auto second=batch.detections.front();
  second.pose.position.y=4.;second.nominal_opening_width_m=.9F;
  batch.detections.push_back(second);
  batch.detections.push_back(valid_circle_detection());
  auto result=try_make_gate_observation_batch(batch,valid_transform(),valid_provenance(),valid_config());
  ASSERT_TRUE(result.accepted());
  ASSERT_EQ(result.apertures().size(),result.batch()->observations.size());
  EXPECT_EQ(result.apertures()[0].source_detection_index,1U);
  for(size_t i=0;i<result.apertures().size();++i) {
    const auto & a=result.apertures()[i];
    const auto & original=batch.detections[a.source_detection_index];
    const auto & o=result.batch()->observations[i];
    EXPECT_DOUBLE_EQ(a.nominal_opening_width_m,original.nominal_opening_width_m);
    EXPECT_DOUBLE_EQ(a.nominal_opening_height_m,original.nominal_opening_height_m);
    EXPECT_NEAR(o.center[0],10.-original.pose.position.y,1e-12);
    EXPECT_NEAR(a.world_width_axis[1],1.,1e-12);
    EXPECT_NEAR(a.world_height_axis[0],1.,1e-12);
    EXPECT_GT(a.source_center_uncertainty_m,original.plane_rms_m);
    EXPECT_LT(a.in_plane_angle_uncertainty_rad,0.); // Missing is never perfect.
  }
  auto moved=std::move(result);
  EXPECT_TRUE(result.apertures().empty());
  EXPECT_EQ(moved.apertures().size(),3U);
  batch.detections.back().pose.orientation.w=42.;
  auto rejected=try_make_gate_observation_batch(batch,valid_transform(),valid_provenance(),valid_config());
  EXPECT_FALSE(rejected.accepted());EXPECT_TRUE(rejected.apertures().empty());
}

TEST(GateObservationAdapter, RejectsGateNormalPointingAwayFromObservingSensor)
{
  auto batch = valid_rectangle_batch();
  batch.detections.front().pose.orientation.x = 0.0;
  batch.detections.front().pose.orientation.w = 1.0;

  const auto result = try_make_gate_observation_batch(
    batch, valid_transform(), valid_provenance(), valid_config());

  EXPECT_FALSE(result.accepted());
  EXPECT_FALSE(result.batch().has_value());
  EXPECT_EQ(
    result.rejection_reason(),
    GateObservationBatchRejectionReason::InvalidDetection);
}

TEST(GateObservationAdapter, RejectsEveryZeroProvenanceComponent)
{
  for (std::size_t field = 0U; field < 3U; ++field) {
    auto provenance = valid_provenance();
    if (field == 0U) {
      provenance.tracker_source_instance = 0U;
    } else if (field == 1U) {
      provenance.world_frame_epoch = 0U;
    } else {
      provenance.monotonic_clock_epoch = 0U;
    }
    const auto result = try_make_gate_observation_batch(
      valid_rectangle_batch(), valid_transform(), provenance, valid_config());
    EXPECT_FALSE(result.accepted()) << field;
    EXPECT_EQ(
      result.rejection_reason(),
      GateObservationBatchRejectionReason::InvalidProvenance) << field;
  }
}

TEST(GateObservationAdapter, RejectsTransformForDifferentDetectorBatch)
{
  auto transform = valid_transform();
  ++transform.source_frame_index;

  const auto result = try_make_gate_observation_batch(
    valid_rectangle_batch(), transform, valid_provenance(), valid_config());

  EXPECT_EQ(
    result.rejection_reason(),
    GateObservationBatchRejectionReason::BatchIdentityMismatch);
  EXPECT_FALSE(result.batch().has_value());
}

TEST(GateObservationAdapter, RejectsZeroAndNonExactEventTimestamps)
{
  auto zero_batch = valid_rectangle_batch();
  zero_batch.header.stamp.sec = 0;
  zero_batch.header.stamp.nanosec = 0U;
  auto zero_transform = valid_transform();
  zero_transform.target_from_source.header.stamp = zero_batch.header.stamp;
  const auto zero_result = try_make_gate_observation_batch(
    zero_batch, zero_transform, valid_provenance(), valid_config());
  EXPECT_EQ(
    zero_result.rejection_reason(),
    GateObservationBatchRejectionReason::InvalidTimestamp);
  EXPECT_FALSE(zero_result.batch().has_value());
  EXPECT_EQ(zero_result.exact_event_time_token(), 0U);

  auto shifted_transform = valid_transform();
  ++shifted_transform.target_from_source.header.stamp.nanosec;
  const auto shifted_result = try_make_gate_observation_batch(
    valid_rectangle_batch(), shifted_transform, valid_provenance(), valid_config());
  EXPECT_EQ(
    shifted_result.rejection_reason(),
    GateObservationBatchRejectionReason::InvalidTimestamp);
}

TEST(GateObservationAdapter, RequiresExactSourceAndWorldFrameIdentity)
{
  auto wrong_source = valid_transform();
  wrong_source.target_from_source.child_frame_id = "another_camera";
  expect_rejection(
    valid_rectangle_batch(), wrong_source, valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::FrameMismatch);

  auto wrong_world = valid_transform();
  wrong_world.target_from_source.header.frame_id = "odom";
  expect_rejection(
    valid_rectangle_batch(), wrong_world, valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::FrameMismatch);
}

TEST(GateObservationAdapter, RequiresAnExactUnrectifiedFullFrameRoi)
{
  auto cropped = valid_rectangle_batch();
  cropped.is_full_frame = false;
  cropped.roi.x_offset = 1U;
  --cropped.roi.width;
  expect_rejection(
    cropped, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::IncompleteFrame);

  auto inconsistent = valid_rectangle_batch();
  --inconsistent.roi.height;
  expect_rejection(
    inconsistent, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::IncompleteFrame);

  auto rectification_pending = valid_rectangle_batch();
  rectification_pending.roi.do_rectify = true;
  expect_rejection(
    rectification_pending, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::IncompleteFrame);
}

TEST(GateObservationAdapter, AdmitsValidDetectionsWhenAnotherCandidateWasDropped)
{
  auto batch = valid_rectangle_batch();
  batch.rejected_detection_count = 1U;
  batch.status_flags = Array::STATUS_FLAG_REJECTED_CANDIDATE;

  const auto result = try_make_gate_observation_batch(
    batch, valid_transform(), valid_provenance(), valid_config());

  ASSERT_TRUE(result.accepted());
  ASSERT_TRUE(result.batch().has_value());
  ASSERT_EQ(result.batch()->observations.size(), 1U);
  EXPECT_EQ(
    result.batch()->observations.front().shape,
    racing_planning::GateShape::Rectangle);
}

TEST(GateObservationAdapter, RejectsLossyOrInconsistentBatchStatus)
{
  auto truncated = valid_rectangle_batch();
  truncated.is_truncated = true;
  expect_rejection(
    truncated, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::DegradedDetectionBatch);

  auto missing_rejected_flag = valid_rectangle_batch();
  missing_rejected_flag.rejected_detection_count = 1U;
  expect_rejection(
    missing_rejected_flag, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::InvalidBatchMetadata);

  auto orphan_rejected_flag = valid_rectangle_batch();
  orphan_rejected_flag.status_flags = Array::STATUS_FLAG_REJECTED_CANDIDATE;
  expect_rejection(
    orphan_rejected_flag, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::InvalidBatchMetadata);

  auto insufficient = valid_rectangle_batch();
  insufficient.status_flags = Array::STATUS_FLAG_INSUFFICIENT_DEPTH;
  expect_rejection(
    insufficient, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::DegradedDetectionBatch);

  auto unknown = valid_rectangle_batch();
  unknown.status_flags = 0x80U;
  expect_rejection(
    unknown, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::DegradedDetectionBatch);
}

TEST(GateObservationAdapter, RequiresConfiguredShapeCoverageWithoutUnknownBits)
{
  auto missing_circle = valid_rectangle_batch();
  missing_circle.evaluated_shape_mask = Array::EVALUATED_RECTANGLE;
  expect_rejection(
    missing_circle, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::ShapeCoverageInsufficient);

  auto unknown_shape_bit = valid_rectangle_batch();
  unknown_shape_bit.evaluated_shape_mask |= 0x80U;
  expect_rejection(
    unknown_shape_bit, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::ShapeCoverageInsufficient);
}

TEST(GateObservationAdapter, RejectsInvalidBatchMetadataAndResourceOverruns)
{
  auto invalid_fraction = valid_rectangle_batch();
  invalid_fraction.valid_depth_fraction =
    std::numeric_limits<float>::quiet_NaN();
  expect_rejection(
    invalid_fraction, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::InvalidBatchMetadata);

  auto oversized_image = valid_rectangle_batch();
  oversized_image.source_image_width = 1921U;
  oversized_image.roi.width = 1921U;
  expect_rejection(
    oversized_image, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::ResourceLimitExceeded);

  auto two_detections = valid_rectangle_batch();
  two_detections.detections.push_back(two_detections.detections.front());
  auto one_detection_config = valid_config();
  one_detection_config.maximum_detections_per_batch = 1U;
  expect_rejection(
    two_detections, valid_transform(), valid_provenance(), one_detection_config,
    GateObservationBatchRejectionReason::ResourceLimitExceeded);
}

TEST(GateObservationAdapter, RejectsDepthCoverageBelowAuditedMinimum)
{
  auto zero_depth_empty_batch = valid_rectangle_batch();
  zero_depth_empty_batch.detections.clear();
  zero_depth_empty_batch.valid_depth_fraction = 0.0F;
  expect_rejection(
    zero_depth_empty_batch, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::InsufficientDepthCoverage);

  auto below_minimum = valid_rectangle_batch();
  below_minimum.valid_depth_fraction = 0.24F;
  expect_rejection(
    below_minimum, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::InsufficientDepthCoverage);

  auto exactly_minimum_empty_batch = valid_rectangle_batch();
  exactly_minimum_empty_batch.detections.clear();
  exactly_minimum_empty_batch.valid_depth_fraction = 0.25F;
  const auto accepted = try_make_gate_observation_batch(
    exactly_minimum_empty_batch, valid_transform(), valid_provenance(),
    valid_config());
  EXPECT_TRUE(accepted.accepted());
  ASSERT_TRUE(accepted.batch().has_value());
  EXPECT_TRUE(accepted.batch()->observations.empty());
}

TEST(GateObservationAdapter, OutputIsInvariantToDetectorCandidatePermutation)
{
  auto forward = valid_rectangle_batch();
  forward.detections.push_back(valid_circle_detection());
  auto reversed = forward;
  std::reverse(reversed.detections.begin(), reversed.detections.end());

  const auto forward_result = try_make_gate_observation_batch(
    forward, valid_transform(), valid_provenance(), valid_config());
  const auto reversed_result = try_make_gate_observation_batch(
    reversed, valid_transform(), valid_provenance(), valid_config());

  ASSERT_TRUE(forward_result.accepted());
  ASSERT_TRUE(reversed_result.accepted());
  ASSERT_EQ(
    forward_result.batch()->observations.size(),
    reversed_result.batch()->observations.size());
  for (std::size_t index = 0U;
    index < forward_result.batch()->observations.size(); ++index)
  {
    const auto & left = forward_result.batch()->observations[index];
    const auto & right = reversed_result.batch()->observations[index];
    EXPECT_EQ(left.shape, right.shape);
    EXPECT_EQ(left.center, right.center);
    EXPECT_EQ(left.normal, right.normal);
    EXPECT_EQ(left.quality, right.quality);
    EXPECT_EQ(left.partial, right.partial);
    EXPECT_EQ(left.stamp_s, right.stamp_s);
    EXPECT_EQ(left.center_uncertainty_m, right.center_uncertainty_m);
    EXPECT_EQ(
      left.normal_angle_uncertainty_rad,
      right.normal_angle_uncertainty_rad);
  }
}

TEST(GateObservationAdapter, UsesCircleSpecificBoundsAndPreservesPartialCircle)
{
  auto circle_batch = valid_rectangle_batch();
  circle_batch.detections.clear();
  circle_batch.detections.push_back(valid_circle_detection());
  const auto result = try_make_gate_observation_batch(
    circle_batch, valid_transform(), valid_provenance(), valid_config());
  ASSERT_TRUE(result.accepted());
  ASSERT_EQ(result.batch()->observations.size(), 1U);
  const auto & observation = result.batch()->observations.front();
  EXPECT_EQ(observation.shape, racing_planning::GateShape::Circle);
  EXPECT_GE(observation.center_uncertainty_m, 0.06 + 0.01 + 0.05);
  EXPECT_GE(observation.normal_angle_uncertainty_rad, 0.03 + 0.01);

  circle_batch.detections.front().is_partial = true;
  const auto partial=try_make_gate_observation_batch(
    circle_batch,valid_transform(),valid_provenance(),valid_config());
  ASSERT_TRUE(partial.accepted());EXPECT_TRUE(partial.batch()->observations.front().partial);
}

TEST(GateObservationAdapter, AcceptsFittedCircleRadiusBelowNominalOpeningRadius)
{
  auto circle_batch = valid_rectangle_batch();
  circle_batch.detections.clear();
  auto circle = valid_circle_detection();
  // The detector fits the thin ring/annulus centreline. It is not an outer
  // frame radius, so sensor bias and ring thickness do not establish an
  // ordering against the configured nominal opening radius. This reproduces
  // the 2026-09-01 flight/probe data shape (about 0.36 m versus 0.50 m).
  circle.measured_ring_radius_m = 0.36F;
  circle.nominal_opening_radius_m = 0.50F;
  circle_batch.detections.push_back(circle);

  const auto result = try_make_gate_observation_batch(
    circle_batch, valid_transform(), valid_provenance(), valid_config());

  ASSERT_TRUE(result.accepted());
  ASSERT_EQ(result.batch()->observations.size(), 1U);
  EXPECT_EQ(
    result.batch()->observations.front().shape,
    racing_planning::GateShape::Circle);
}

TEST(GateObservationAdapter, PreservesRectanglePartialMarkerWithoutGrantingAuthority)
{
  auto batch = valid_rectangle_batch();
  batch.detections.front().is_partial = true;

  const auto result = try_make_gate_observation_batch(
    batch, valid_transform(), valid_provenance(), valid_config());

  ASSERT_TRUE(result.accepted());
  ASSERT_EQ(result.batch()->observations.size(), 1U);
  EXPECT_TRUE(result.batch()->observations.front().partial);
}

TEST(GateObservationAdapter, RejectsInvalidShapeSpecificDimensions)
{
  auto rectangle_opening_too_large = valid_rectangle_batch();
  rectangle_opening_too_large.detections.front().nominal_opening_width_m =
    rectangle_opening_too_large.detections.front().measured_outer_width_m;
  expect_rejection(
    rectangle_opening_too_large, valid_transform(), valid_provenance(),
    valid_config(), GateObservationBatchRejectionReason::InvalidDetection);

  auto rectangle_with_radius = valid_rectangle_batch();
  rectangle_with_radius.detections.front().measured_ring_radius_m = 0.1F;
  expect_rejection(
    rectangle_with_radius, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::InvalidDetection);

  auto circle_with_rectangle_dimension = valid_rectangle_batch();
  circle_with_rectangle_dimension.detections.clear();
  auto circle = valid_circle_detection();
  circle.measured_outer_width_m = 1.0F;
  circle_with_rectangle_dimension.detections.push_back(circle);
  expect_rejection(
    circle_with_rectangle_dimension, valid_transform(), valid_provenance(),
    valid_config(), GateObservationBatchRejectionReason::InvalidDetection);
}

TEST(GateObservationAdapter, RejectsInvalidDetectionQuaternionAndQuality)
{
  auto zero_quaternion = valid_rectangle_batch();
  zero_quaternion.detections.front().pose.orientation.x = 0.0;
  expect_rejection(
    zero_quaternion, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::InvalidDetection);

  auto non_unit_quaternion = valid_rectangle_batch();
  non_unit_quaternion.detections.front().pose.orientation.x = 1.01;
  expect_rejection(
    non_unit_quaternion, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::InvalidDetection);

  auto invalid_quality = valid_rectangle_batch();
  invalid_quality.detections.front().geometry_confidence =
    std::numeric_limits<float>::quiet_NaN();
  expect_rejection(
    invalid_quality, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::InvalidDetection);
}

TEST(GateObservationAdapter, RejectsInvalidOrNonUnitWorldTransform)
{
  auto non_finite_translation = valid_transform();
  non_finite_translation.target_from_source.transform.translation.x =
    std::numeric_limits<double>::infinity();
  expect_rejection(
    valid_rectangle_batch(), non_finite_translation, valid_provenance(),
    valid_config(), GateObservationBatchRejectionReason::InvalidTransform);

  auto non_unit_rotation = valid_transform();
  non_unit_rotation.target_from_source.transform.rotation.z *= 1.01;
  non_unit_rotation.target_from_source.transform.rotation.w *= 1.01;
  expect_rejection(
    valid_rectangle_batch(), non_unit_rotation, valid_provenance(),
    valid_config(), GateObservationBatchRejectionReason::InvalidTransform);

  auto almost_unit_rotation = valid_transform();
  almost_unit_rotation.target_from_source.transform.rotation.z *= 1.0 + 5e-10;
  almost_unit_rotation.target_from_source.transform.rotation.w *= 1.0 + 5e-10;
  const auto accepted = try_make_gate_observation_batch(
    valid_rectangle_batch(), almost_unit_rotation, valid_provenance(),
    valid_config());
  EXPECT_TRUE(accepted.accepted());
}

TEST(GateObservationAdapter, RejectsMissingOrZeroUncertainty)
{
  const GateObservationAdapterConfig omitted_config;
  expect_rejection(
    valid_rectangle_batch(), valid_transform(), valid_provenance(),
    omitted_config, GateObservationBatchRejectionReason::InvalidConfiguration);

  auto zero_base = valid_config();
  zero_base.rectangle.center_m = 0.0;
  expect_rejection(
    valid_rectangle_batch(), valid_transform(), valid_provenance(), zero_base,
    GateObservationBatchRejectionReason::InvalidConfiguration);

  auto zero_depth_minimum = valid_config();
  zero_depth_minimum.minimum_valid_depth_fraction = 0.0;
  expect_rejection(
    valid_rectangle_batch(), valid_transform(), valid_provenance(),
    zero_depth_minimum,
    GateObservationBatchRejectionReason::InvalidConfiguration);

  auto zero_translation = valid_transform();
  zero_translation.translation_uncertainty_m = 0.0;
  expect_rejection(
    valid_rectangle_batch(), zero_translation, valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::InvalidUncertainty);

  auto zero_rotation = valid_transform();
  zero_rotation.rotation_uncertainty_rad = 0.0;
  expect_rejection(
    valid_rectangle_batch(), zero_rotation, valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::InvalidUncertainty);

  auto omitted_translation = valid_transform();
  omitted_translation.translation_uncertainty_m = -1.0;
  expect_rejection(
    valid_rectangle_batch(), omitted_translation, valid_provenance(),
    valid_config(), GateObservationBatchRejectionReason::InvalidUncertainty);
}

TEST(GateObservationAdapter, ClassifiesUncertaintyOverflowWithoutPartialOutput)
{
  auto config = valid_config();
  config.rectangle.center_m = std::numeric_limits<double>::max();

  expect_rejection(
    valid_rectangle_batch(), valid_transform(), valid_provenance(), config,
    GateObservationBatchRejectionReason::InvalidUncertainty);
}

TEST(GateObservationAdapter, InflatesBoundForLargeMagnitudeTransformRoundoff)
{
  auto huge_center = valid_rectangle_batch();
  huge_center.detections.front().pose.position.x = 1e16;
  huge_center.detections.front().plane_rms_m = 0.0F;
  auto tiny_config = valid_config();
  tiny_config.rectangle.center_m = std::numeric_limits<double>::denorm_min();
  tiny_config.rectangle.normal_angle_rad =
    std::numeric_limits<double>::denorm_min();
  auto tiny_transform = valid_transform();
  tiny_transform.translation_uncertainty_m =
    std::numeric_limits<double>::denorm_min();
  tiny_transform.rotation_uncertainty_rad =
    std::numeric_limits<double>::denorm_min();
  tiny_transform.target_from_source.transform.rotation.z = 0.0;
  tiny_transform.target_from_source.transform.rotation.w = 1.0;
  tiny_transform.target_from_source.transform.translation.x = 1.0;
  tiny_transform.target_from_source.transform.translation.y = 0.0;
  tiny_transform.target_from_source.transform.translation.z = 0.0;

  const auto result = try_make_gate_observation_batch(
    huge_center, tiny_transform, valid_provenance(), tiny_config);

  ASSERT_TRUE(result.accepted());
  ASSERT_EQ(result.batch()->observations.size(), 1U);
  // binary64 cannot represent 1e16 + 1, so the adapter's own arithmetic
  // envelope must dominate that lost metre instead of reporting tiny bounds.
  EXPECT_DOUBLE_EQ(result.batch()->observations.front().center[0], 1e16);
  EXPECT_GE(result.batch()->observations.front().center_uncertainty_m, 500.0);
  EXPECT_GE(
    result.batch()->observations.front().normal_angle_uncertainty_rad,
    256.0 * std::numeric_limits<double>::epsilon());
}

TEST(GateObservationAdapter, RejectsChangedFloatingPointRoundingMode)
{
  const auto batch = valid_rectangle_batch();
  const auto transform = valid_transform();
  const auto provenance = valid_provenance();
  const auto config = valid_config();
  const int original_rounding_mode = std::fegetround();
  if (original_rounding_mode == -1 || std::fesetround(FE_DOWNWARD) != 0) {
    GTEST_SKIP() << "runtime rounding mode cannot be controlled";
  }

  const auto result = try_make_gate_observation_batch(
    batch, transform, provenance, config);
  const int restore_result = std::fesetround(original_rounding_mode);

  if (restore_result != 0) {
    std::abort();
  }
  EXPECT_FALSE(result.accepted());
  EXPECT_EQ(
    result.rejection_reason(),
    GateObservationBatchRejectionReason::NumericEnvironmentUnsupported);
}

#if defined(__GLIBC__) && (defined(__x86_64__) || defined(__i386__))
class ScopedX87SinglePrecision final
{
public:
  ScopedX87SinglePrecision()
  {
    _FPU_GETCW(saved_);
    const fpu_control_t precision_mask = static_cast<fpu_control_t>(0x0300U);
    const fpu_control_t modified = static_cast<fpu_control_t>(
      (saved_ & ~precision_mask) | _FPU_SINGLE);
    _FPU_SETCW(modified);
  }

  ~ScopedX87SinglePrecision()
  {
    _FPU_SETCW(saved_);
  }

  ScopedX87SinglePrecision(const ScopedX87SinglePrecision &) = delete;
  ScopedX87SinglePrecision & operator=(const ScopedX87SinglePrecision &) = delete;

  fpu_control_t saved() const noexcept
  {
    return saved_;
  }

private:
  fpu_control_t saved_{0U};
};
#endif

TEST(GateObservationAdapter, RejectsChangedX87PrecisionControlAndRestoresTestState)
{
#if defined(__GLIBC__) && (defined(__x86_64__) || defined(__i386__))
  const auto batch = valid_rectangle_batch();
  const auto transform = valid_transform();
  const auto provenance = valid_provenance();
  const auto config = valid_config();
  fpu_control_t saved = 0U;
  {
    const ScopedX87SinglePrecision changed_precision;
    saved = changed_precision.saved();
    fpu_control_t observed = 0U;
    _FPU_GETCW(observed);
    EXPECT_EQ(
      observed & static_cast<fpu_control_t>(0x0300U),
      static_cast<fpu_control_t>(_FPU_SINGLE));

    const auto result = try_make_gate_observation_batch(
      batch, transform, provenance, config);
    EXPECT_FALSE(result.accepted());
    EXPECT_EQ(
      result.rejection_reason(),
      GateObservationBatchRejectionReason::NumericEnvironmentUnsupported);
  }
  fpu_control_t restored = 0U;
  _FPU_GETCW(restored);
  EXPECT_EQ(restored, saved);
#else
  GTEST_SKIP() << "x87 control-word probe is unavailable";
#endif
}

TEST(GateObservationAdapter, RejectsUnmaskedOverflowTrapWithoutExecutingArithmetic)
{
#if defined(__GLIBC__) && (defined(__x86_64__) || defined(__i386__))
  const auto batch = valid_rectangle_batch();
  const auto transform = valid_transform();
  const auto provenance = valid_provenance();
  const auto config = valid_config();
  const pid_t child = fork();
  ASSERT_NE(child, static_cast<pid_t>(-1));
  if (child == 0) {
    std::feclearexcept(FE_ALL_EXCEPT);
    if (feenableexcept(FE_OVERFLOW) == -1) {
      _exit(77);
    }
    const auto result = try_make_gate_observation_batch(
      batch, transform, provenance, config);
    _exit(
      !result.accepted() &&
      result.rejection_reason() ==
      GateObservationBatchRejectionReason::NumericEnvironmentUnsupported ?
      0 : 1);
  }

  int status = 0;
  ASSERT_EQ(waitpid(child, &status, 0), child);
  ASSERT_TRUE(WIFEXITED(status)) << "child terminated by signal " << WTERMSIG(status);
  if (WEXITSTATUS(status) == 77) {
    GTEST_SKIP() << "floating-point exception masks cannot be controlled";
  }
  EXPECT_EQ(WEXITSTATUS(status), 0);
#else
  GTEST_SKIP() << "floating-point exception-mask probe is unavailable";
#endif
}

TEST(GateObservationAdapter, TranslationNeverChangesTheTransformedNormal)
{
  auto first_transform = valid_transform();
  auto second_transform = valid_transform();
  second_transform.target_from_source.transform.translation.x = -500.0;
  second_transform.target_from_source.transform.translation.y = 700.0;
  second_transform.target_from_source.transform.translation.z = 900.0;

  const auto first = try_make_gate_observation_batch(
    valid_rectangle_batch(), first_transform, valid_provenance(), valid_config());
  const auto second = try_make_gate_observation_batch(
    valid_rectangle_batch(), second_transform, valid_provenance(), valid_config());

  ASSERT_TRUE(first.accepted());
  ASSERT_TRUE(second.accepted());
  EXPECT_EQ(
    first.batch()->observations.front().normal,
    second.batch()->observations.front().normal);
  EXPECT_NE(
    first.batch()->observations.front().center,
    second.batch()->observations.front().center);
}

TEST(GateObservationAdapter, PlaneRmsOnlyInflatesAnExistingPositiveBaseBound)
{
  auto zero_residual = valid_rectangle_batch();
  zero_residual.detections.front().plane_rms_m = 0.0F;
  auto measured_residual = valid_rectangle_batch();
  measured_residual.detections.front().plane_rms_m = 0.02F;

  const auto zero_result = try_make_gate_observation_batch(
    zero_residual, valid_transform(), valid_provenance(), valid_config());
  const auto measured_result = try_make_gate_observation_batch(
    measured_residual, valid_transform(), valid_provenance(), valid_config());

  ASSERT_TRUE(zero_result.accepted());
  ASSERT_TRUE(measured_result.accepted());
  const double zero_bound =
    zero_result.batch()->observations.front().center_uncertainty_m;
  const double measured_bound =
    measured_result.batch()->observations.front().center_uncertainty_m;
  EXPECT_GT(zero_bound, valid_config().rectangle.center_m);
  EXPECT_GT(measured_bound, zero_bound);
  EXPECT_GE(measured_bound - zero_bound, static_cast<double>(0.02F));
}

TEST(GateObservationAdapter, RejectsInvalidTimestampEncodingAndUnknownShape)
{
  auto invalid_nanoseconds = valid_rectangle_batch();
  invalid_nanoseconds.header.stamp.nanosec = 1000000000U;
  auto matching_transform = valid_transform();
  matching_transform.target_from_source.header.stamp =
    invalid_nanoseconds.header.stamp;
  expect_rejection(
    invalid_nanoseconds, matching_transform, valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::InvalidTimestamp);

  auto unknown_shape = valid_rectangle_batch();
  unknown_shape.detections.front().shape = 77U;
  expect_rejection(
    unknown_shape, valid_transform(), valid_provenance(), valid_config(),
    GateObservationBatchRejectionReason::InvalidDetection);
}

TEST(GateObservationAdapter, ConvertsAllocationFailureToInternalFailure)
{
  const auto batch = valid_rectangle_batch();
  const auto transform = valid_transform();
  const auto provenance = valid_provenance();
  const auto config = valid_config();

  allocation_fault::fail_next_allocation = true;
  const auto result = try_make_gate_observation_batch(
    batch, transform, provenance, config);
  allocation_fault::fail_next_allocation = false;

  EXPECT_FALSE(result.accepted());
  EXPECT_FALSE(result.batch().has_value());
  EXPECT_EQ(
    result.rejection_reason(),
    GateObservationBatchRejectionReason::InternalFailure);
}

}  // namespace
}  // namespace racing_planning_ros
