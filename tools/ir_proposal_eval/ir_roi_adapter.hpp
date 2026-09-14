#pragma once

/// @file ir_roi_adapter.hpp
/// @brief Bounded diagnostic adapter: teammate IR 2D gate proposals -> integer ROI
///        crops of the decoded depth image -> this project's own geometric
///        fitter (racing_perception_cpp::detect_obstacles).
///
/// Deliberate limits, not incidental ones:
///  * PREVIEW ONLY. Nothing here publishes a ROS message, touches a controller,
///    or emits a setpoint; the header has no ROS dependency at all.
///  * The caller must already have proven that the IR image and the depth image
///    share one rectified pixel grid (`registration_verified`). This adapter
///    never invents a pixel correspondence: it crops depth at the integer pixel
///    box of an IR proposal and nothing else. No synthetic registration truth.
///  * IR-only evidence (optical-axis normal, nominal opening size, proposal
///    quality) is NEVER turned into an Obstacle. Every Obstacle leaving this
///    adapter is a real geometric fit of measured depth.
///  * uav_perception::fuse_ir_candidate_with_depth() is deliberately NOT called:
///    that path would mint a pose from the IR optical axis.
///  * When the depth in an ROI supports no shape, the ROI simply reports zero
///    obstacles and the 2D proposal still stands on its own.

#include <opencv2/core.hpp>

#include <Eigen/Dense>

#include "racing_perception_cpp/obs_detector.hpp"
#include "uav_perception/ir_gate_detector.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace ir_roi_adapter {

/// Marks this experimental output; it is not flight authorization.
inline constexpr bool kPreviewOnly = true;

/// Two proposals whose clamped boxes overlap this much describe the same depth
/// region; only one of them may be attempted (no duplicate ROIs).
inline constexpr double kDuplicateRoiIou = 0.55;

struct AdapterConfig {
  /// Largest accepted |ir_stamp_s - depth_stamp_s|, seconds.
  double max_sync_delta_s = 0.04;
  /// Hard cap on attempted ROIs per frame.
  int max_rois = 4;
  /// Best proposals fitted first; the leftover budget is one rotating
  /// exploration slot chosen by frame id.
  int primary_roi_count = 3;
  // Compare measured shapes in the same ROI instead of trusting the IR tag.
  bool allow_geometry_shape_arbitration = false;
  /// Teammate IR proposal extractor.
  uav_perception::IrGateConfig ir{};
  /// This project's depth fitter.
  racing_perception_cpp::DetectorConfig depth{};
};

/// Structured, exhaustive refusal reasons. A refused input is never processed.
enum class RejectReason {
  None = 0,
  InvalidConfig,
  NonFiniteTimestamp,
  NegativeTimestamp,
  SyncDeltaExceeded,
  RegistrationNotVerified,
  ImageEmpty,
  ImageTypeMismatch,
  ImageSizeMismatch,
  NonFiniteIntrinsics,
  InvalidFocalLength,
};

inline const char * to_string(const RejectReason reason) {
  switch (reason) {
    case RejectReason::None: return "none";
    case RejectReason::InvalidConfig: return "invalid_config";
    case RejectReason::NonFiniteTimestamp: return "non_finite_timestamp";
    case RejectReason::NegativeTimestamp: return "negative_timestamp";
    case RejectReason::SyncDeltaExceeded: return "sync_delta_exceeded";
    case RejectReason::RegistrationNotVerified: return "registration_not_verified";
    case RejectReason::ImageEmpty: return "image_empty";
    case RejectReason::ImageTypeMismatch: return "image_type_mismatch";
    case RejectReason::ImageSizeMismatch: return "image_size_mismatch";
    case RejectReason::NonFiniteIntrinsics: return "non_finite_intrinsics";
    case RejectReason::InvalidFocalLength: return "invalid_focal_length";
  }
  return "unknown";
}

struct AdapterInput {
  cv::Mat ir;     ///< CV_8UC1, already rectified.
  cv::Mat depth;  ///< CV_16UC1, millimetres, already decoded and rectified.
  racing_perception_cpp::CameraIntrinsics intrinsics{};
  double ir_stamp_s = 0.0;
  double depth_stamp_s = 0.0;
  /// Numeric source frame counter; drives the rotating exploration slot.
  int64_t frame_id = 0;
  /// Verbatim source frame identifier, echoed into the result.
  std::string source_frame_id;
  /// Caller-proven: IR and depth live on one rectified pixel grid.
  bool registration_verified = false;
};

/// Half-open integer pixel box: x1/y1 are exclusive.
struct RoiBox {
  int x0 = 0;
  int y0 = 0;
  int x1 = 0;
  int y1 = 0;
  int width() const { return x1 - x0; }
  int height() const { return y1 - y0; }
  bool empty() const { return width() <= 0 || height() <= 0; }
};

/// Eigen depth container matching detect_obstacles (default column-major).
using DepthMatrix = Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic>;

struct RoiAttempt {
  int candidate_index = -1;
  RoiBox roi{};
  racing_perception_cpp::ObstacleKind kind =
      racing_perception_cpp::ObstacleKind::SquareFrame;
  double candidate_quality = 0.0;
  bool exploration_slot = false;
  /// Real geometric fits of measured depth only; empty when none exist.
  std::vector<racing_perception_cpp::Obstacle> obstacles;
};

struct AdapterResult {
  bool preview_only = kPreviewOnly;
  bool processed = false;
  RejectReason reject = RejectReason::None;
  /// Number of 2D proposals the teammate IR channel produced.
  int proposal_count = 0;
  int64_t frame_id = 0;
  std::string source_frame_id;
  double ir_stamp_s = 0.0;
  double depth_stamp_s = 0.0;
  double sync_delta_s = 0.0;
  std::vector<RoiAttempt> rois;
};

// ---------------------------------------------------------------------------
// Helpers, exposed so the ROI arithmetic can be tested in isolation.
// ---------------------------------------------------------------------------

/// Clamp a proposal box onto the image and normalise the corner order.
inline RoiBox clamp_candidate_box(const uav_perception::IrGateCandidate & c,
                                  const int cols, const int rows,
                                  const int sampling_stride = 1) {
  RoiBox box;
  box.x0 = std::clamp(c.x_min, 0, cols);
  box.x1 = std::clamp(c.x_max, 0, cols);
  box.y0 = std::clamp(c.y_min, 0, rows);
  box.y1 = std::clamp(c.y_max, 0, rows);
  if (box.x1 < box.x0) std::swap(box.x0, box.x1);
  if (box.y1 < box.y0) std::swap(box.y0, box.y1);
  if (box.empty()) return box;
  // Anchor subsampling to the full-image lattice, not each proposal's origin.
  const int stride = std::max(1, sampling_stride);
  box.x0 -= box.x0 % stride;
  box.y0 -= box.y0 % stride;
  box.x1 += std::min(cols - box.x1, (stride - box.x1 % stride) % stride);
  box.y1 += std::min(rows - box.y1, (stride - box.y1 % stride) % stride);
  return box;
}

inline bool boxes_duplicate(const RoiBox & a, const RoiBox & b) {
  const int ix = std::max(0, std::min(a.x1, b.x1) - std::max(a.x0, b.x0));
  const int iy = std::max(0, std::min(a.y1, b.y1) - std::max(a.y0, b.y0));
  const double intersection = static_cast<double>(ix) * static_cast<double>(iy);
  const double area_a = static_cast<double>(a.width()) * a.height();
  const double area_b = static_cast<double>(b.width()) * b.height();
  const double union_area = area_a + area_b - intersection;
  if (union_area <= 0.0) return true;
  return intersection / union_area >= kDuplicateRoiIou;
}

/// Copy a decoded CV_16UC1 depth image into the fitter's matrix type.
inline DepthMatrix to_depth_matrix(const cv::Mat & depth_mm) {
  DepthMatrix out(static_cast<Eigen::Index>(depth_mm.rows),
                  static_cast<Eigen::Index>(depth_mm.cols));
  for (int v = 0; v < depth_mm.rows; ++v) {
    const uint16_t * row = depth_mm.ptr<uint16_t>(v);
    for (int u = 0; u < depth_mm.cols; ++u) out(v, u) = row[u];
  }
  return out;
}

/// Integer-index ROI crop of the depth image. The principal point travels with
/// the crop so rays stay in the full-image frame: cx -= x0, cy -= y0. Focal
/// lengths, and therefore the pixel grid, are untouched: no resampling.
inline std::pair<DepthMatrix, racing_perception_cpp::CameraIntrinsics>
crop_depth_roi_pixels(const DepthMatrix & depth,
                      const racing_perception_cpp::CameraIntrinsics & intrinsics,
                      const RoiBox & roi) {
  racing_perception_cpp::CameraIntrinsics shifted = intrinsics;
  shifted.cx -= static_cast<double>(roi.x0);
  shifted.cy -= static_cast<double>(roi.y0);
  const DepthMatrix cropped(
      depth.block(roi.y0, roi.x0, roi.height(), roi.width()));
  return {cropped, shifted};
}

/// Map the teammate's shape tag onto this project's identical tag.
inline racing_perception_cpp::ObstacleKind map_kind(
    const uav_perception::ObstacleKind kind) {
  return kind == uav_perception::ObstacleKind::CircularRing
             ? racing_perception_cpp::ObstacleKind::CircularRing
             : racing_perception_cpp::ObstacleKind::SquareFrame;
}

inline int64_t positive_mod(const int64_t value, const int64_t modulus) {
  if (modulus <= 0) return 0;
  const int64_t remainder = value % modulus;
  return remainder < 0 ? remainder + modulus : remainder;
}

struct RoiSelection {
  /// Indices into the proposal vector, best first.
  std::vector<int> indices;
  /// indices[0, primary_count) are the high-priority slots; anything at or
  /// beyond primary_count is the rotating exploration slot.
  int primary_count = 0;
};

/// Pick at most max_rois distinct ROIs: the best primary_roi_count proposals,
/// then one exploration slot rotating with the frame id. Duplicate boxes are
/// dropped, so the same depth region is never fitted twice.
inline RoiSelection select_rois(
    const std::vector<uav_perception::IrGateCandidate> & candidates,
    const int cols, const int rows, const int64_t frame_id,
    const AdapterConfig & config) {
  RoiSelection selection;
  const int budget = std::max(0, config.max_rois);
  if (budget == 0) return selection;
  const int primary_budget = std::clamp(config.primary_roi_count, 0, budget);
  std::vector<RoiBox> taken;

  const auto admit = [&](const int index) {
    const RoiBox box =
        clamp_candidate_box(candidates[static_cast<size_t>(index)], cols, rows, config.depth.pixel_stride);
    if (box.empty()) return false;
    for (const RoiBox & other : taken)
      if (boxes_duplicate(box, other)) return false;
    selection.indices.push_back(index);
    taken.push_back(box);
    return true;
  };

  for (size_t i = 0;
       i < candidates.size() && static_cast<int>(selection.indices.size()) < primary_budget;
       ++i)
    admit(static_cast<int>(i));
  selection.primary_count = static_cast<int>(selection.indices.size());

  if (static_cast<int>(selection.indices.size()) >= budget) return selection;
  std::vector<int> pool;
  for (size_t i = 0; i < candidates.size(); ++i) {
    const int index = static_cast<int>(i);
    if (std::find(selection.indices.begin(), selection.indices.end(), index) !=
        selection.indices.end())
      continue;
    const RoiBox box = clamp_candidate_box(candidates[i], cols, rows, config.depth.pixel_stride);
    if (box.empty()) continue;
    bool duplicate = false;
    for (const RoiBox & other : taken)
      if (boxes_duplicate(box, other)) duplicate = true;
    if (!duplicate) pool.push_back(index);
  }
  if (!pool.empty())
    selection.indices.push_back(
        pool[static_cast<size_t>(positive_mod(frame_id, static_cast<int64_t>(pool.size())))]);
  return selection;
}

/// Cheap, exhaustive admission gate. Returns the first failing reason.
inline std::optional<RejectReason> validate_input(const AdapterInput & input,
                                                  const AdapterConfig & config) {
  if (!std::isfinite(config.max_sync_delta_s) || config.max_sync_delta_s < 0.0 ||
      config.max_rois < 0 || config.max_rois > 4 ||
      config.primary_roi_count < 0 || config.primary_roi_count > 3 ||
      config.depth.pixel_stride <= 0)
    return RejectReason::InvalidConfig;
  if (!std::isfinite(input.ir_stamp_s) || !std::isfinite(input.depth_stamp_s))
    return RejectReason::NonFiniteTimestamp;
  if (input.ir_stamp_s < 0.0 || input.depth_stamp_s < 0.0)
    return RejectReason::NegativeTimestamp;
  const double max_delta = config.max_sync_delta_s;
  if (std::abs(input.ir_stamp_s - input.depth_stamp_s) > max_delta)
    return RejectReason::SyncDeltaExceeded;
  if (!input.registration_verified) return RejectReason::RegistrationNotVerified;
  if (input.ir.empty() || input.depth.empty()) return RejectReason::ImageEmpty;
  if (input.ir.type() != CV_8UC1 || input.depth.type() != CV_16UC1)
    return RejectReason::ImageTypeMismatch;
  if (input.ir.size() != input.depth.size())
    return RejectReason::ImageSizeMismatch;
  const racing_perception_cpp::CameraIntrinsics & k = input.intrinsics;
  if (!std::isfinite(k.fx) || !std::isfinite(k.fy) || !std::isfinite(k.cx) ||
      !std::isfinite(k.cy))
    return RejectReason::NonFiniteIntrinsics;
  if (k.fx <= 0.0 || k.fy <= 0.0) return RejectReason::InvalidFocalLength;
  return std::nullopt;
}

// ---------------------------------------------------------------------------
// The adapter itself.
// ---------------------------------------------------------------------------

inline AdapterResult adapt_ir_gate_to_rois(const AdapterInput & input,
                                           const AdapterConfig & config = {}) {
  AdapterResult result;
  result.frame_id = input.frame_id;
  result.source_frame_id = input.source_frame_id;
  result.ir_stamp_s = input.ir_stamp_s;
  result.depth_stamp_s = input.depth_stamp_s;

  if (const std::optional<RejectReason> reason = validate_input(input, config)) {
    result.reject = *reason;
    return result;
  }
  result.processed = true;
  result.sync_delta_s = std::abs(input.ir_stamp_s - input.depth_stamp_s);

  // 1. 2D proposals, from IR pixels only.
  const cv::Mat & ir = input.ir;
  const std::vector<uav_perception::IrGateCandidate> proposals =
      uav_perception::detect_ir_gate_candidates(
          ir.data, ir.rows, ir.cols, static_cast<int>(ir.step), config.ir);
  result.proposal_count = static_cast<int>(proposals.size());
  if (proposals.empty()) return result;

  // 2. Decoded millimetres, already on the IR pixel grid.
  const DepthMatrix depth = to_depth_matrix(input.depth);

  // 3. Bounded ROI budget: best proposals first, then one exploration slot.
  const RoiSelection selection =
      select_rois(proposals, ir.cols, ir.rows, input.frame_id, config);

  for (size_t i = 0; i < selection.indices.size(); ++i) {
    const size_t index = static_cast<size_t>(selection.indices[i]);
    const uav_perception::IrGateCandidate & candidate = proposals[index];
    RoiAttempt attempt;
    attempt.candidate_index = selection.indices[i];
    attempt.roi = clamp_candidate_box(candidate, ir.cols, ir.rows, config.depth.pixel_stride);
    attempt.kind = map_kind(candidate.kind);
    attempt.candidate_quality = candidate.quality;
    attempt.exploration_slot = static_cast<int>(i) >= selection.primary_count;
    if (attempt.roi.empty()) continue;

    const std::pair<DepthMatrix, racing_perception_cpp::CameraIntrinsics>
        cropped = crop_depth_roi_pixels(depth, input.intrinsics, attempt.roi);
    // Preserve the original proposal tag; each obstacle records its fitted kind.
    if (config.allow_geometry_shape_arbitration)
      attempt.obstacles = racing_perception_cpp::detect_obstacles(
          cropped.first, cropped.second, config.depth);
    else
      attempt.obstacles = racing_perception_cpp::detect_obstacles(
          cropped.first, cropped.second, config.depth, {attempt.kind});
    result.rois.push_back(std::move(attempt));
  }
  return result;
}

}  // namespace ir_roi_adapter
