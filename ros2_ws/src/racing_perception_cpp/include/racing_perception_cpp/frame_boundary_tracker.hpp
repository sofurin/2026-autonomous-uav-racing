#pragma once

#include "racing_perception_cpp/frame_boundary_observation.hpp"
#include <cstdint>
#include <string>

namespace racing_perception_cpp {

// Caller-owned namespace. Any target, VIO-origin, or calibration change needs
// an explicit reset with a source-time boundary before new observations arrive.
struct BoundaryTrackContext {
  uint32_t target_epoch = 0;
  uint64_t world_epoch = 0;
  std::string camera_frame, world_frame, calibration_id;
  bool operator==(const BoundaryTrackContext &other) const {
    return target_epoch == other.target_epoch && world_epoch == other.world_epoch &&
        camera_frame == other.camera_frame && world_frame == other.world_frame &&
        calibration_id == other.calibration_id;
  }
};

struct BoundaryTrackCandidate {
  FrameBoundaryObservation optical;
  Eigen::Vector3d world_origin{Eigen::Vector3d::Zero()};
  Eigen::Vector3d world_normal{Eigen::Vector3d::Zero()};
  std::vector<Eigen::Vector3d> world_support;
  // Combined measurement/transform bounds; omission is invalid.
  double position_error_m = -1., normal_error_rad = -1.;
};

struct BoundaryTrackBatch {
  BoundaryTrackContext context;
  uint64_t source_ns = 0, pose_source_ns = 0, source_now_ns = 0, steady_now_ns = 0;
  std::vector<BoundaryTrackCandidate> candidates;
};

enum class BoundaryTrackStatus { Rejected, Missing, Tentative, Observed, Unmatched, Ambiguous, Expired };
struct BoundaryTrackResult {
  BoundaryTrackStatus status = BoundaryTrackStatus::Rejected;
  uint64_t hypothesis_id = 0;
  // Only indexes an observation in this accepted batch; no held geometry.
  std::optional<size_t> current_index;
};

struct BoundaryTrackConfig {
  uint64_t timeout_ns = 500000000;
  uint64_t minimum_confirmation_span_ns = 20000000;
  size_t confirmations = 3;
  double plane_distance_m = .12, normal_angle_rad = .20;
  double support_distance_m = .15, minimum_overlap_fraction = .25;
};

class FrameBoundaryTracker {
public:
  explicit FrameBoundaryTracker(BoundaryTrackConfig config = {}) : config_(config) {
    if (!config.timeout_ns || config.timeout_ns > 10000000000ULL ||
        !config.minimum_confirmation_span_ns || config.minimum_confirmation_span_ns > config.timeout_ns ||
        config.confirmations < 2 || config.confirmations > 32 ||
        !positive(config.plane_distance_m) || !positive(config.support_distance_m) ||
        !positive(config.normal_angle_rad) || config.normal_angle_rad > .5 ||
        !positive(config.minimum_overlap_fraction) || config.minimum_overlap_fraction > 1.)
      throw std::invalid_argument("invalid boundary association configuration");
  }
  void reset(const BoundaryTrackContext &context, uint64_t source_not_before_ns) {
    if (!context.world_epoch || context.camera_frame.empty() || context.world_frame.empty() ||
        context.camera_frame == context.world_frame || context.calibration_id.empty())
      throw std::invalid_argument("explicit boundary observation namespace required");
    context_ = context;
    source_not_before_ns_ = std::max(source_not_before_ns_, source_not_before_ns);
    clear();
  }
  BoundaryTrackResult update(const BoundaryTrackBatch &batch) {
    if (!context_ || !(batch.context == *context_) || !batch.source_ns ||
        batch.source_ns < source_not_before_ns_ || batch.source_ns <= last_source_ns_ ||
        batch.source_now_ns < batch.source_ns ||
        batch.source_now_ns - batch.source_ns > config_.timeout_ns ||
        batch.candidates.size() > 32) return {};
    if (batch.steady_now_ns < last_steady_ns_ || batch.source_now_ns < last_now_ns_) {
      clear(); return {};
    }
    if (batch.pose_source_ns != batch.source_ns) { consecutive_ = 0; return {}; }
    for (const auto &candidate : batch.candidates)
      if (!valid(candidate)) { consecutive_ = 0; return {}; }
    expire(batch.source_now_ns, batch.steady_now_ns);
    last_source_ns_ = batch.source_ns;
    last_steady_ns_ = batch.steady_now_ns;
    last_now_ns_ = batch.source_now_ns;
    if (batch.candidates.empty()) {
      consecutive_ = 0;
      return {BoundaryTrackStatus::Missing, active_id_, {}};
    }
    size_t index = 0;
    if (anchor_) {
      size_t matches = 0;
      for (size_t i = 0; i < batch.candidates.size(); ++i)
        if (associated(*anchor_, batch.candidates[i])) { ++matches; index = i; }
      if (matches == 0) {
        consecutive_ = 0;
        return {BoundaryTrackStatus::Unmatched, active_id_, {}};
      }
      if (matches > 1) {
        clear();
        return {BoundaryTrackStatus::Ambiguous, 0, {}};
      }
    } else {
      if (batch.candidates.size() != 1) return {BoundaryTrackStatus::Ambiguous, 0, {}};
      if (next_id_ == std::numeric_limits<uint64_t>::max())
        throw std::overflow_error("boundary hypothesis identities exhausted");
      anchor_ = batch.candidates.front();
      active_id_ = ++next_id_;
      consecutive_ = 0;
    }
    // Freeze the first world support instead of moving the anchor with each
    // partial patch. Optical side masks are never accumulated across frames.
    last_match_source_ns_ = batch.source_ns;
    last_match_steady_ns_ = batch.steady_now_ns;
    if (consecutive_ == 0) confirmation_start_ns_ = batch.source_ns;
    consecutive_ = std::min(config_.confirmations, consecutive_ + 1);
    if (consecutive_ < config_.confirmations ||
        batch.source_ns - confirmation_start_ns_ < config_.minimum_confirmation_span_ns)
      return {BoundaryTrackStatus::Tentative, active_id_, {}};
    return {BoundaryTrackStatus::Observed, active_id_, index};
  }
  BoundaryTrackResult poll(uint64_t source_now_ns, uint64_t steady_now_ns) {
    if (source_now_ns < last_now_ns_ || steady_now_ns < last_steady_ns_) {
      clear();
      return {};
    }
    last_now_ns_ = source_now_ns;
    last_steady_ns_ = steady_now_ns;
    if (expire(source_now_ns, steady_now_ns)) return {BoundaryTrackStatus::Expired, 0, {}};
    // A timer cannot republish old geometry as a new observation.
    return {BoundaryTrackStatus::Missing, active_id_, {}};
  }
private:
  static bool positive(double value) { return std::isfinite(value) && value > 0.; }
  static bool valid(const BoundaryTrackCandidate &c) {
    const unsigned sides = c.optical.supported_side_mask;
    if (!c.optical.plane_origin.allFinite() || !c.optical.plane_normal.allFinite() ||
        std::abs(c.optical.plane_normal.norm() - 1.) > 1e-6 ||
        !std::isfinite(c.optical.plane_rms_m) || c.optical.plane_rms_m < 0. ||
        c.optical.plane_rms_m > .03 || (sides & ~15u) ||
        !(sides & (FrameLeft | FrameRight)) || !(sides & (FrameTop | FrameBottom)) ||
        (c.optical.image_contact_mask & ~15u) ||
        !c.world_origin.allFinite() || !c.world_normal.allFinite() ||
        std::abs(c.world_normal.norm() - 1.) > 1e-6 ||
        !std::isfinite(c.position_error_m) || c.position_error_m < 0. ||
        !std::isfinite(c.normal_error_rad) || c.normal_error_rad < 0. ||
        c.world_support.size() < 16 || c.world_support.size() > 128) return false;
    for (const auto &point : c.world_support)
      if (!point.allFinite()) return false;
    return true;
  }
  bool associated(const BoundaryTrackCandidate &a, const BoundaryTrackCandidate &b) const {
    const double position_error = a.position_error_m + b.position_error_m;
    const double normal_angle = std::acos(std::clamp(std::abs(a.world_normal.dot(b.world_normal)),0.,1.));
    const Eigen::Vector3d delta = b.world_origin - a.world_origin;
    if (normal_angle + a.normal_error_rad + b.normal_error_rad > config_.normal_angle_rad ||
        std::max(std::abs(delta.dot(a.world_normal)), std::abs(delta.dot(b.world_normal))) +
            position_error > config_.plane_distance_m) return false;
    const double distance = config_.support_distance_m - position_error;
    if (distance <= 0.) return false;
    size_t count_a = 0, count_b = 0;
    std::array<bool,128> matched_b{};
    for (const auto &pa : a.world_support) {
      bool matched = false;
      for (size_t j = 0; j < b.world_support.size(); ++j)
        if ((pa - b.world_support[j]).squaredNorm() <= distance * distance) {
          matched = true; matched_b[j] = true;
        }
      count_a += matched;
    }
    for (size_t j = 0; j < b.world_support.size(); ++j) count_b += matched_b[j];
    return count_a >= config_.minimum_overlap_fraction * a.world_support.size() &&
           count_b >= config_.minimum_overlap_fraction * b.world_support.size();
  }
  bool expire(uint64_t source_now_ns, uint64_t steady_now_ns) {
    if (anchor_ && (source_now_ns < last_match_source_ns_ || steady_now_ns < last_match_steady_ns_ ||
        source_now_ns - last_match_source_ns_ > config_.timeout_ns ||
        steady_now_ns - last_match_steady_ns_ > config_.timeout_ns)) {
      clear(); return true;
    }
    return false;
  }
  void clear() { anchor_.reset(); active_id_ = 0; consecutive_ = 0; }
  BoundaryTrackConfig config_;
  std::optional<BoundaryTrackContext> context_;
  std::optional<BoundaryTrackCandidate> anchor_;
  uint64_t source_not_before_ns_ = 0, last_source_ns_ = 0;
  uint64_t last_now_ns_ = 0, last_steady_ns_ = 0;
  uint64_t last_match_source_ns_ = 0, last_match_steady_ns_ = 0;
  uint64_t active_id_ = 0, next_id_ = 0;
  uint64_t confirmation_start_ns_ = 0;
  size_t consecutive_ = 0;
};

// Numeric conversion core. The caller must obtain this exact-event pose from
// the existing sealed OpenVINS event parser, not a latest-TF lookup. Its event
// token is checked by BoundaryTrackBatch. Limits are diagnostic assumptions,
// not flight-clearance guarantees.
inline std::optional<BoundaryTrackCandidate> make_boundary_track_candidate(
    const FrameBoundaryObservation &observation, const std::vector<Eigen::Vector3d> &points,
    const Eigen::Quaterniond &world_from_camera, const Eigen::Vector3d &translation,
    double transform_position_error_m, double transform_angle_error_rad,
    double measurement_position_error_m, double measurement_angle_error_rad) {
  if (points.size() < 120 || points.size() > 50000 ||
      !world_from_camera.coeffs().allFinite() || std::abs(world_from_camera.norm()-1.) > 1e-6 ||
      !translation.allFinite() || !observation.plane_origin.allFinite() ||
      !observation.plane_normal.allFinite() || std::abs(observation.plane_normal.norm()-1.) > 1e-6 ||
      !std::isfinite(observation.plane_rms_m) || observation.plane_rms_m < 0.) return std::nullopt;
  for (double value : {transform_position_error_m, transform_angle_error_rad,
                       measurement_position_error_m, measurement_angle_error_rad})
    if (!std::isfinite(value) || value <= 0.) return std::nullopt;
  if (transform_angle_error_rad > .5 || measurement_angle_error_rad > .5) return std::nullopt;
  double range = 0.;
  for (const auto &p : points) {
    if (!p.allFinite() || p.z() <= 0.) return std::nullopt;
    range = std::max(range, p.norm());
  }
  BoundaryTrackCandidate result;
  result.optical = observation;
  result.world_origin = world_from_camera * observation.plane_origin + translation;
  result.world_normal = world_from_camera * observation.plane_normal;
  result.position_error_m = transform_position_error_m + measurement_position_error_m +
      2. * range * std::sin(.5 * transform_angle_error_rad) + observation.plane_rms_m;
  result.normal_error_rad = transform_angle_error_rad + measurement_angle_error_rad;
  const size_t count = std::min<size_t>(128, points.size());
  for (size_t i = 0; i < count; ++i)
    result.world_support.push_back(world_from_camera * points[i*(points.size()-1)/(count-1)] + translation);
  return result;
}
} // namespace racing_perception_cpp
