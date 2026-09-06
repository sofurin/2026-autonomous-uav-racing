#pragma once

#include "racing_perception_cpp/obs_guidance.hpp"
#include "racing_perception_cpp/types.hpp"

#include <geometry_msgs/msg/quaternion.hpp>
#include <racing_interfaces/msg/gate_detection.hpp>
#include <racing_interfaces/msg/gate_detection_array.hpp>
#include <sensor_msgs/msg/region_of_interest.hpp>
#include <std_msgs/msg/header.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <vector>

namespace racing_perception_cpp {

struct GateDetectionBatchConfig {
  double rectangle_opening_width_m = 0.0;
  double rectangle_opening_height_m = 0.0;
  double circle_opening_radius_m = 0.0;
  size_t max_detections = 16;
  double min_valid_depth_fraction = 0.05;
};

struct DetectionPassMetadata {
  uint32_t source_frame_index = 0;
  uint32_t source_image_width = 0;
  uint32_t source_image_height = 0;
  sensor_msgs::msg::RegionOfInterest roi;
  bool is_full_frame = false;
  double valid_depth_fraction = 0.0;
  uint8_t evaluated_shape_mask = 0;
};

struct DetectionPassPlan {
  bool use_full_frame = true;
  uint8_t evaluated_shape_mask = 0;
};

inline DetectionPassPlan
detection_pass_plan(bool target_locked,
                    std::optional<ObstacleKind> locked_kind,
                    bool enable_circle_detection, bool run_lookahead) {
  using Array = racing_interfaces::msg::GateDetectionArray;
  if (!target_locked) {
    return {true, static_cast<uint8_t>(
                      Array::EVALUATED_RECTANGLE |
                      (enable_circle_detection ? Array::EVALUATED_CIRCLE : 0))};
  }
  if (!locked_kind)
    throw std::invalid_argument("a locked target must have a gate kind");
  if (*locked_kind == ObstacleKind::SquareFrame) {
    if (enable_circle_detection && run_lookahead) {
      return {true, static_cast<uint8_t>(Array::EVALUATED_RECTANGLE |
                                        Array::EVALUATED_CIRCLE)};
    }
    return {false, Array::EVALUATED_RECTANGLE};
  }
  if (*locked_kind == ObstacleKind::CircularRing) {
    if (!enable_circle_detection)
      throw std::invalid_argument(
          "a circular target cannot be locked while circle detection is off");
    return {true,
            static_cast<uint8_t>(
                Array::EVALUATED_CIRCLE |
                (run_lookahead ? Array::EVALUATED_RECTANGLE : 0))};
  }
  throw std::invalid_argument("unsupported locked gate kind");
}

inline bool needs_full_frame_batch_pass(const DetectionPassPlan &legacy,
                                       bool enabled) {
  using Array = racing_interfaces::msg::GateDetectionArray;
  return enabled && (!legacy.use_full_frame || legacy.evaluated_shape_mask !=
      (Array::EVALUATED_RECTANGLE | Array::EVALUATED_CIRCLE));
}

inline bool finite_positive(double value) {
  return std::isfinite(value) && value > 0.0;
}

inline void validate_gate_detection_batch_config(
    const GateDetectionBatchConfig &config) {
  if (!finite_positive(config.rectangle_opening_width_m) ||
      !finite_positive(config.rectangle_opening_height_m) ||
      !finite_positive(config.circle_opening_radius_m))
    throw std::invalid_argument(
        "nominal gate opening dimensions must be finite and positive");
  if (config.max_detections == 0 || config.max_detections > 32)
    throw std::invalid_argument("max_detections must be between 1 and 32");
  if (!std::isfinite(config.min_valid_depth_fraction) ||
      config.min_valid_depth_fraction < 0.0 ||
      config.min_valid_depth_fraction > 1.0)
    throw std::invalid_argument(
        "min_valid_depth_fraction must be in [0, 1]");
}

inline double sampled_valid_depth_fraction(size_t valid_sample_count,
                                           size_t rows, size_t columns,
                                           int pixel_stride) {
  if (rows == 0 || columns == 0 || pixel_stride < 1)
    throw std::invalid_argument(
        "sampled depth dimensions and stride must be positive");
  const size_t stride = static_cast<size_t>(pixel_stride);
  const size_t sampled_rows = (rows + stride - 1) / stride;
  const size_t sampled_columns = (columns + stride - 1) / stride;
  const size_t sample_count = sampled_rows * sampled_columns;
  if (valid_sample_count > sample_count)
    throw std::invalid_argument(
        "valid depth sample count exceeds the sampled image size");
  return static_cast<double>(valid_sample_count) /
         static_cast<double>(sample_count);
}

inline std::optional<Eigen::Quaterniond>
gate_frame_orientation(const Obstacle &obstacle) {
  if (!obstacle.normal.allFinite() || obstacle.normal.norm() < 1e-6)
    return std::nullopt;
  const Eigen::Vector3d normal = obstacle.normal.normalized();
  // All current detections are expressed in a depth optical frame (+Z away
  // from the camera), so the signed gate normal must point back at the sensor.
  if (normal.z() >= -1e-6)
    return std::nullopt;

  Eigen::Vector3d axis_x;
  if (obstacle.kind == ObstacleKind::SquareFrame) {
    if (!obstacle.axis_x.allFinite())
      return std::nullopt;
    axis_x = obstacle.axis_x - normal * obstacle.axis_x.dot(normal);
  } else {
    axis_x = Eigen::Vector3d::UnitX() -
             normal * Eigen::Vector3d::UnitX().dot(normal);
    if (axis_x.norm() < 1e-6)
      axis_x = Eigen::Vector3d::UnitY() -
               normal * Eigen::Vector3d::UnitY().dot(normal);
  }
  if (axis_x.norm() < 1e-6)
    return std::nullopt;
  axis_x.normalize();

  // The fitted rectangle axis has an arbitrary eigenvector sign. Canonicalize
  // it against the optical-frame horizontal direction for stable tracking.
  Eigen::Vector3d reference = Eigen::Vector3d::UnitX() -
                              normal * Eigen::Vector3d::UnitX().dot(normal);
  if (reference.norm() < 1e-6)
    reference = Eigen::Vector3d::UnitY() -
                normal * Eigen::Vector3d::UnitY().dot(normal);
  reference.normalize();
  if (axis_x.dot(reference) < 0.0)
    axis_x = -axis_x;

  const Eigen::Vector3d axis_y = normal.cross(axis_x).normalized();
  Eigen::Matrix3d rotation;
  rotation.col(0) = axis_x;
  rotation.col(1) = axis_y;
  rotation.col(2) = normal;
  Eigen::Quaterniond orientation(rotation);
  orientation.normalize();
  return orientation;
}

inline std::optional<racing_interfaces::msg::GateDetection>
try_make_gate_detection(const Obstacle &obstacle,
                        const GateDetectionBatchConfig &config) {
  validate_gate_detection_batch_config(config);
  if (!obstacle.center.allFinite() || !std::isfinite(obstacle.plane_rms) ||
      obstacle.plane_rms < 0.0 || !std::isfinite(obstacle.quality) ||
      obstacle.quality < 0.0 || obstacle.quality > 1.0)
    return std::nullopt;

  const double geometry_confidence =
      obstacle_guidance_confidence(obstacle);
  if (!std::isfinite(geometry_confidence) || geometry_confidence < 0.0 ||
      geometry_confidence > 1.0)
    return std::nullopt;
  // A structural partial with no usable opening center must not refresh a
  // planning track. Keep it locally for foreground ordering, not as a pose.
  if (obstacle.partial && geometry_confidence == 0.0)
    return std::nullopt;
  const auto orientation = gate_frame_orientation(obstacle);
  if (!orientation)
    return std::nullopt;

  racing_interfaces::msg::GateDetection message;
  message.pose.position.x = obstacle.center.x();
  message.pose.position.y = obstacle.center.y();
  message.pose.position.z = obstacle.center.z();
  message.pose.orientation.x = orientation->x();
  message.pose.orientation.y = orientation->y();
  message.pose.orientation.z = orientation->z();
  message.pose.orientation.w = orientation->w();
  message.plane_rms_m = static_cast<float>(obstacle.plane_rms);
  message.detection_quality = static_cast<float>(obstacle.quality);
  message.geometry_confidence = static_cast<float>(geometry_confidence);

  if (obstacle.kind == ObstacleKind::SquareFrame) {
    if (!finite_positive(obstacle.width) || !finite_positive(obstacle.height) ||
        obstacle.width <= config.rectangle_opening_width_m ||
        obstacle.height <= config.rectangle_opening_height_m)
      return std::nullopt;
    message.shape = racing_interfaces::msg::GateDetection::SHAPE_RECTANGLE;
    message.measured_outer_width_m = static_cast<float>(obstacle.width);
    message.measured_outer_height_m = static_cast<float>(obstacle.height);
    message.nominal_opening_width_m =
        static_cast<float>(config.rectangle_opening_width_m);
    message.nominal_opening_height_m =
        static_cast<float>(config.rectangle_opening_height_m);
    message.is_partial = obstacle.partial;
  } else if (obstacle.kind == ObstacleKind::CircularRing) {
    if (obstacle.partial || !finite_positive(obstacle.radius))
      return std::nullopt;
    message.shape = racing_interfaces::msg::GateDetection::SHAPE_CIRCLE;
    message.measured_ring_radius_m = static_cast<float>(obstacle.radius);
    message.nominal_opening_radius_m =
        static_cast<float>(config.circle_opening_radius_m);
    message.is_partial = false;
  } else {
    return std::nullopt;
  }
  return message;
}

inline uint8_t evaluated_bit(ObstacleKind kind) {
  if (kind == ObstacleKind::SquareFrame)
    return racing_interfaces::msg::GateDetectionArray::EVALUATED_RECTANGLE;
  if (kind == ObstacleKind::CircularRing)
    return racing_interfaces::msg::GateDetectionArray::EVALUATED_CIRCLE;
  return 0;
}

inline void validate_detection_pass_metadata(
    const DetectionPassMetadata &metadata) {
  if (metadata.source_image_width == 0 || metadata.source_image_height == 0 ||
      metadata.roi.width == 0 || metadata.roi.height == 0)
    throw std::invalid_argument("source image and ROI dimensions must be positive");
  const uint64_t roi_right = static_cast<uint64_t>(metadata.roi.x_offset) +
                             static_cast<uint64_t>(metadata.roi.width);
  const uint64_t roi_bottom = static_cast<uint64_t>(metadata.roi.y_offset) +
                              static_cast<uint64_t>(metadata.roi.height);
  if (roi_right > metadata.source_image_width ||
      roi_bottom > metadata.source_image_height)
    throw std::invalid_argument("ROI must be contained in the source image");
  if (metadata.is_full_frame &&
      (metadata.roi.x_offset != 0 || metadata.roi.y_offset != 0 ||
       metadata.roi.width != metadata.source_image_width ||
       metadata.roi.height != metadata.source_image_height))
    throw std::invalid_argument("full-frame metadata must cover the source image");
  if (!std::isfinite(metadata.valid_depth_fraction) ||
      metadata.valid_depth_fraction < 0.0 ||
      metadata.valid_depth_fraction > 1.0)
    throw std::invalid_argument("valid_depth_fraction must be in [0, 1]");
  constexpr uint8_t known_mask =
      racing_interfaces::msg::GateDetectionArray::EVALUATED_RECTANGLE |
      racing_interfaces::msg::GateDetectionArray::EVALUATED_CIRCLE;
  if (metadata.evaluated_shape_mask == 0 ||
      (metadata.evaluated_shape_mask & ~known_mask) != 0)
    throw std::invalid_argument("evaluated_shape_mask is invalid");
}

inline racing_interfaces::msg::GateDetectionArray make_gate_detection_array(
    const std_msgs::msg::Header &header,
    const DetectionPassMetadata &metadata,
    const std::vector<Obstacle> &candidates,
    const GateDetectionBatchConfig &config) {
  validate_gate_detection_batch_config(config);
  validate_detection_pass_metadata(metadata);
  if (header.frame_id.empty())
    throw std::invalid_argument("gate detection frame_id must not be empty");

  racing_interfaces::msg::GateDetectionArray batch;
  batch.header = header;
  batch.source_frame_index = metadata.source_frame_index;
  batch.source_image_width = metadata.source_image_width;
  batch.source_image_height = metadata.source_image_height;
  batch.roi = metadata.roi;
  batch.is_full_frame = metadata.is_full_frame;
  batch.valid_depth_fraction =
      static_cast<float>(metadata.valid_depth_fraction);
  batch.evaluated_shape_mask = metadata.evaluated_shape_mask;
  if (metadata.valid_depth_fraction < config.min_valid_depth_fraction) {
    batch.status_flags |= racing_interfaces::msg::GateDetectionArray::
        STATUS_FLAG_INSUFFICIENT_DEPTH;
  }

  batch.detections.reserve(
      std::min(config.max_detections, candidates.size()));
  for (const auto &candidate : candidates) {
    const uint8_t bit = evaluated_bit(candidate.kind);
    const auto message = try_make_gate_detection(candidate, config);
    if (bit == 0 || (metadata.evaluated_shape_mask & bit) == 0 || !message) {
      ++batch.rejected_detection_count;
      batch.status_flags |= racing_interfaces::msg::GateDetectionArray::
          STATUS_FLAG_REJECTED_CANDIDATE;
      continue;
    }
    if (batch.detections.size() >= config.max_detections) {
      batch.is_truncated = true;
      continue;
    }
    batch.detections.push_back(*message);
  }
  return batch;
}

} // namespace racing_perception_cpp
