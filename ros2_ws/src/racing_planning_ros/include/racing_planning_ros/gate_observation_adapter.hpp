#pragma once

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <racing_interfaces/msg/gate_detection_array.hpp>
#include <racing_planning/gate_track_manager.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

namespace racing_planning_ros
{

// A transform lookup result tied to one detector callback. The adapter still
// verifies the raw batch index, source frame, target frame, and timestamp; the
// "verified" name does not grant authority when any of those fields disagree.
struct VerifiedRigidTransformAtBatch final
{
  std::uint32_t source_frame_index{0U};
  geometry_msgs::msg::TransformStamped target_from_source{};
  // Strictly positive conservative bounds. Negative defaults prevent omitted
  // transform uncertainty from silently becoming perfect knowledge.
  double translation_uncertainty_m{-1.0};
  double rotation_uncertainty_rad{-1.0};
};

struct ShapeDetectionUncertainty final
{
  // Strictly positive, independently reviewed detector/model bounds. The
  // observed plane RMS is only added as extra inflation; it is never accepted
  // as a replacement for either base bound.
  double center_m{-1.0};
  double normal_angle_rad{-1.0};
};

struct GateObservationAdapterConfig final
{
  std::string world_frame_id{};
  std::uint8_t required_evaluated_shape_mask{0U};
  // Configurable limits are also bounded by implementation hard caps.
  std::size_t maximum_detections_per_batch{0U};
  std::uint32_t maximum_image_width_px{0U};
  std::uint32_t maximum_image_height_px{0U};
  // Audited lower bound for treating a completed detector pass as negative
  // evidence. It must be in (0, 1]; lower-coverage batches are rejected and
  // therefore cannot age or delete persistent tracks.
  double minimum_valid_depth_fraction{-1.0};
  double quaternion_norm_tolerance{-1.0};
  ShapeDetectionUncertainty rectangle{};
  ShapeDetectionUncertainty circle{};
};

enum class GateObservationBatchRejectionReason : std::uint8_t
{
  None = 0U,
  InvalidConfiguration = 1U,
  InvalidProvenance = 2U,
  BatchIdentityMismatch = 3U,
  InvalidTimestamp = 4U,
  FrameMismatch = 5U,
  ResourceLimitExceeded = 6U,
  IncompleteFrame = 7U,
  DegradedDetectionBatch = 8U,
  ShapeCoverageInsufficient = 9U,
  InvalidBatchMetadata = 10U,
  InvalidTransform = 11U,
  InvalidUncertainty = 12U,
  InvalidDetection = 13U,
  InternalFailure = 14U,
  NumericEnvironmentUnsupported = 15U,
  InsufficientDepthCoverage = 16U,
};

struct GateObservationBatchConversionResult final
{
  GateObservationBatchRejectionReason rejection_reason{
    GateObservationBatchRejectionReason::InternalFailure};
  std::optional<racing_planning::GateObservationBatch> batch{};
  // Reversible ROS sec/nsec identity for the accepted event. It stays in the
  // ROS boundary envelope so the ROS-independent GateTrackSnapshot ABI does
  // not change. Zero means unavailable/rejected.
  std::uint64_t exact_event_time_token{0U};

  bool accepted() const noexcept
  {
    return rejection_reason == GateObservationBatchRejectionReason::None &&
           batch.has_value() && exact_event_time_token != 0U;
  }
};

// Pure conversion only: no subscriptions, publishing, TF lookup, or vehicle
// commands. Every external field is validated before the core batch is made.
// No exception is allowed to cross this ROS/core boundary.
GateObservationBatchConversionResult try_make_gate_observation_batch(
  const racing_interfaces::msg::GateDetectionArray & detections,
  const VerifiedRigidTransformAtBatch & transform,
  const racing_planning::GateTrackManagerProvenance & provenance,
  const GateObservationAdapterConfig & config) noexcept;

}  // namespace racing_planning_ros
