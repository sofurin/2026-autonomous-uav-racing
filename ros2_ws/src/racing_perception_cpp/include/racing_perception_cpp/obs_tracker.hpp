#pragma once

/// @file obs_tracker.hpp
/// @brief EMA center tracker with jump rejection, timeout, and target lock.

#include "racing_perception_cpp/obs_guidance.hpp"
#include "racing_perception_cpp/types.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>

namespace racing_perception_cpp {

inline bool mission_state_requires_target_reset(
    const std::string &previous_state, const std::string &current_state) {
  if (previous_state == current_state)
    return false;
  return current_state == "standby" || current_state == "takeoff";
}

// ================================================================
// ObsCenterTracker
// ================================================================
class ObsCenterTracker {
public:
  explicit ObsCenterTracker(const TrackerConfig &config = {}) : cfg_(config) {
    if (cfg_.smoothing_alpha <= 0.0 || cfg_.smoothing_alpha > 1.0)
      throw std::invalid_argument("smoothing_alpha must be in (0, 1]");
    if (cfg_.max_center_jump_m <= 0.0)
      throw std::invalid_argument("max_center_jump_m must be positive");
    if (cfg_.min_confirmations <= 0)
      throw std::invalid_argument("min_confirmations must be positive");
    if (cfg_.timeout_s <= 0.0)
      throw std::invalid_argument("timeout_s must be positive");
  }

  TrackState update(const Eigen::Vector3d &center, double stamp_s) {
    if (!center.allFinite())
      throw std::invalid_argument(
          "center must contain three finite coordinates");
    if (last_obs_s_ && stamp_s < *last_obs_s_)
      throw std::invalid_argument(
          "observation timestamps cannot move backwards");

    const bool expired =
        last_obs_s_ && (stamp_s - *last_obs_s_ > cfg_.timeout_s);
    const bool jumped =
        center_ && ((center - *center_).norm() > cfg_.max_center_jump_m);

    const bool was_confirmed = confirmations_ >= cfg_.min_confirmations;
    if (jumped && was_confirmed && !expired) {
      // A confirmed gate cannot teleport to another contour.  Keep the last
      // accepted estimate until its normal timeout permits reacquisition.
      return state(false);
    }

    if (!center_ || expired || jumped) {
      center_ = center;
      confirmations_ = 1;
    } else {
      *center_ = cfg_.smoothing_alpha * center +
                 (1.0 - cfg_.smoothing_alpha) * (*center_);
      confirmations_++;
    }
    last_obs_s_ = stamp_s;
    return state(true);
  }

  bool miss(double stamp_s) {
    if (!last_obs_s_)
      return false;
    if (stamp_s < *last_obs_s_)
      throw std::invalid_argument(
          "observation timestamps cannot move backwards");
    if (stamp_s - *last_obs_s_ > cfg_.timeout_s) {
      center_.reset();
      confirmations_ = 0;
      last_obs_s_.reset();
      return true;
    }
    return false;
  }

  void reset() {
    center_.reset();
    confirmations_ = 0;
    last_obs_s_.reset();
  }

  bool confirmed_at(double stamp_s) const {
    return std::isfinite(stamp_s) && last_obs_s_ &&
           confirmations_ >= cfg_.min_confirmations &&
           stamp_s >= *last_obs_s_ && stamp_s - *last_obs_s_ <= cfg_.timeout_s;
  }

private:
  TrackState state(bool observation_accepted) const {
    if (!center_)
      throw std::runtime_error("tracker has no active observation");
    return {*center_, confirmations_, confirmations_ >= cfg_.min_confirmations,
            observation_accepted};
  }

  TrackerConfig cfg_;
  std::optional<Eigen::Vector3d> center_;
  int confirmations_ = 0;
  std::optional<double> last_obs_s_;
};

// ================================================================
// ObsTargetLock
// ================================================================
class ObsTargetLock {
public:
  explicit ObsTargetLock(const TargetLockConfig &config = {}) : cfg_(config) {
    if (cfg_.max_horizontal_jump_m <= 0.0)
      throw std::invalid_argument("max_horizontal_jump_m must be positive");
    if (cfg_.max_vertical_jump_m <= 0.0)
      throw std::invalid_argument("max_vertical_jump_m must be positive");
    if (cfg_.max_depth_jump_m <= 0.0)
      throw std::invalid_argument("max_depth_jump_m must be positive");
    if (!std::isfinite(cfg_.min_initial_quality) ||
        cfg_.min_initial_quality < 0.0 || cfg_.min_initial_quality > 1.0)
      throw std::invalid_argument("min_initial_quality must be in [0, 1]");
  }

  bool locked() const { return locked_; }
  std::optional<ObstacleKind> locked_kind() const { return locked_kind_; }

  std::optional<Obstacle> confirmed_square_reference() const {
    if (!locked_ || locked_kind_ != ObstacleKind::SquareFrame ||
        !full_square_reference_ || !ref_center_)
      return std::nullopt;
    auto reference = *full_square_reference_;
    reference.center = *ref_center_;
    return reference;
  }

  std::optional<Obstacle> confirmed_ring_reference() const {
    if(!locked_ || locked_kind_!=ObstacleKind::CircularRing ||
        !full_ring_reference_ || !ref_center_)return std::nullopt;
    auto reference=*full_ring_reference_;reference.center=*ref_center_;return reference;
  }

  void reset() {
    ref_center_.reset();
    locked_kind_.reset();
    full_square_reference_.reset();
    full_ring_reference_.reset();
    locked_ = false;
    shape_reclassification_eligible_ = false;
  }

  void release_tracking_reference() {
    // A tracker timeout releases confirmation, not the last spatial identity.
    // This lets a previously-confirmed gate resume through a spatially
    // consistent partial observation while an unrelated full frame can still
    // start a new provisional lifecycle through the fallback below.
    locked_ = false;
    full_square_reference_.reset();
    full_ring_reference_.reset();
    shape_reclassification_eligible_ = true;
  }

  void begin_reclassification(const Obstacle &obstacle) {
    if (!obstacle.center.allFinite())
      throw std::invalid_argument(
          "obstacle center must contain three finite coordinates");
    // The caller has already applied the timeout, quality, completeness and
    // spatial gates in select_target().  Remember this provisional kind so
    // subsequent frames can accumulate confirmation instead of resetting the
    // tracker on every frame.  locked_ remains false until confirmation.
    ref_center_ = obstacle.center;
    locked_kind_ = obstacle.kind;
    full_square_reference_.reset();
    full_ring_reference_.reset();
    locked_ = false;
    shape_reclassification_eligible_ = false;
  }

  std::optional<int>
  select_index(const std::vector<Eigen::Vector3d> &centers) const {
    if (centers.empty())
      return std::nullopt;
    if (!ref_center_)
      return 0;

    const Eigen::Vector3d &ref = *ref_center_;
    struct Candidate {
      double dist;
      int index;
    };
    std::vector<Candidate> admissible;

    for (int i = 0; i < static_cast<int>(centers.size()); ++i) {
      const Eigen::Vector3d delta = (centers[i] - ref).cwiseAbs();
      if (delta.x() <= cfg_.max_horizontal_jump_m &&
          delta.y() <= cfg_.max_vertical_jump_m &&
          delta.z() <= cfg_.max_depth_jump_m) {
        const double n = std::pow(delta.x() / cfg_.max_horizontal_jump_m, 2) +
                         std::pow(delta.y() / cfg_.max_vertical_jump_m, 2) +
                         std::pow(delta.z() / cfg_.max_depth_jump_m, 2);
        admissible.push_back({n, i});
      }
    }

    if (!admissible.empty()) {
      return std::min_element(admissible.begin(), admissible.end(),
                              [](const Candidate &a, const Candidate &b) {
                                return a.dist < b.dist;
                              })
          ->index;
    }
    return locked_ ? std::optional<int>{} : 0;
  }

  std::optional<TargetSelection>
  select_target(const std::vector<Obstacle> &obstacles) const {
    if (obstacles.empty())
      return std::nullopt;
    if (!ref_center_) {
      const auto best_index = select_initial_candidate(obstacles);
      if (!best_index)
        return std::nullopt;
      return TargetSelection{*best_index, false};
    }

    const Eigen::Vector3d &ref = *ref_center_;
    struct Candidate {
      double dist;
      int index;
      bool matches_locked_kind;
    };
    std::vector<Candidate> admissible;

    for (int i = 0; i < static_cast<int>(obstacles.size()); ++i) {
      if(locked_ && full_ring_reference_ && obstacles[i].kind==ObstacleKind::CircularRing &&
          std::abs(obstacles[i].radius-full_ring_reference_->radius)>
            .15*full_ring_reference_->radius)continue;
      if (obstacles[i].partial &&
          !(obstacle_guidance_confidence(obstacles[i]) > 0.0))
        continue;
      if (!locked_ && has_unresolved_foreground(obstacles[i], obstacles))
        continue;
      // Partial geometry cannot acquire or provisionally replace a target,
      // but it may continue an already-confirmed identity when it passes the
      // same spatial and kind association gates as a full frame.
      const bool continues_confirmed_identity =
          locked_kind_.has_value() &&
          obstacles[i].kind == *locked_kind_ && ref_center_.has_value();
      if (!cfg_.allow_partial_targets && obstacles[i].partial &&
          !continues_confirmed_identity)
        continue;
      const bool matches_locked_kind =
          !locked_kind_ || obstacles[i].kind == *locked_kind_;
      // While the track is live its shape is part of the identity.  After the
      // track times out, however, a full observation at the retained position
      // may be the same physical gate classified by the other detector as its
      // visible support changes with range.
      if (locked_ && !matches_locked_kind)
        continue;
      if (!locked_ && !matches_locked_kind &&
          (!shape_reclassification_eligible_ || obstacles[i].partial ||
           !is_target_candidate_eligible(obstacles[i],
                                         cfg_.min_initial_quality)))
        continue;
      const Eigen::Vector3d delta = (obstacles[i].center - ref).cwiseAbs();
      if (delta.x() <= cfg_.max_horizontal_jump_m &&
          delta.y() <= cfg_.max_vertical_jump_m &&
          delta.z() <= cfg_.max_depth_jump_m) {
        const double n = std::pow(delta.x() / cfg_.max_horizontal_jump_m, 2) +
                         std::pow(delta.y() / cfg_.max_vertical_jump_m, 2) +
                         std::pow(delta.z() / cfg_.max_depth_jump_m, 2);
        admissible.push_back({n, i, matches_locked_kind});
      }
    }

    if (!admissible.empty()) {
      // Prefer the previously confirmed shape whenever it is still spatially
      // admissible.  Reclassification is a timeout-only fallback, never a
      // reason for an alternate detector output to steal a healthy track.
      const auto selected =
          std::min_element(admissible.begin(), admissible.end(),
                           [](const Candidate &a, const Candidate &b) {
                             if (a.matches_locked_kind != b.matches_locked_kind)
                               return a.matches_locked_kind;
                             return a.dist < b.dist;
                           });
      const int index = selected->index;
      const bool restart_confirmation =
          locked_kind_ && obstacles[index].kind != *locked_kind_;
      return TargetSelection{index, restart_confirmation};
    }
    if (locked_)
      return std::nullopt;

    const auto replacement = select_initial_candidate(obstacles);
    if (!replacement)
      return std::nullopt;
    return TargetSelection{*replacement, true};
  }

  std::optional<int> select_index(const std::vector<Obstacle> &obstacles) const {
    const auto selection = select_target(obstacles);
    if (!selection)
      return std::nullopt;
    return selection->index;
  }

  void observe(const Eigen::Vector3d &center, bool confirmed) {
    if (!center.allFinite())
      throw std::invalid_argument(
          "center must contain three finite coordinates");
    ref_center_ = center;
    locked_ = locked_ || confirmed;
  }

  void observe(const Obstacle &obstacle, bool confirmed) {
    const bool continues_current_kind =
        locked_kind_ && obstacle.kind == *locked_kind_;
    observe(obstacle.center, confirmed);
    if (continues_current_kind || confirmed)
      shape_reclassification_eligible_ = false;
    if (confirmed)
      locked_kind_ = obstacle.kind;
    if (confirmed && obstacle.kind == ObstacleKind::SquareFrame &&
        !obstacle.partial && is_guidance_eligible(
            obstacle, std::max(0.30, cfg_.min_initial_quality)) &&
        obstacle.normal.allFinite() &&
        obstacle.axis_x.allFinite() && std::isfinite(obstacle.width) &&
        std::isfinite(obstacle.height) && obstacle.width > 0.0 &&
        obstacle.height > 0.0 && obstacle.normal.norm() > 1e-6 &&
        obstacle.axis_x.norm() > 1e-6)
      full_square_reference_ = obstacle;
    else if (confirmed && obstacle.kind != ObstacleKind::SquareFrame)
      full_square_reference_.reset();
    if(confirmed && obstacle.kind==ObstacleKind::CircularRing && !obstacle.partial &&
        obstacle.has_consistent_angular_radius && std::isfinite(obstacle.radius) &&
        obstacle.radius>0. && obstacle.quality>=.5 && obstacle.normal.allFinite() &&
        obstacle.normal.norm()>.9)full_ring_reference_=obstacle;
    else if(confirmed && obstacle.kind!=ObstacleKind::CircularRing)full_ring_reference_.reset();
  }

private:
  bool has_unresolved_foreground(
      const Obstacle &target, const std::vector<Obstacle> &obstacles) const {
    if (!target.center.allFinite() || target.center.z() <= 0.0)
      return false;
    // A rear full frame is not automatically the next gate. Check the ray
    // against each unresolved frame's measured plane and local width/height.
    // This is an acquisition veto, not a collision-free-path certificate.
    return std::any_of(obstacles.begin(), obstacles.end(),
                       [&](const Obstacle &front) {
      if (!front.partial ||
          !is_target_candidate_eligible(front, cfg_.min_initial_quality) ||
          !std::isfinite(front.width) || front.width <= 0.0 ||
          !std::isfinite(front.height) || front.height <= 0.0 ||
          !front.normal.allFinite() || !front.axis_x.allFinite() ||
          target.center.z() - front.center.z() <= cfg_.max_depth_jump_m)
        return false;
      const double normal_norm = front.normal.norm();
      if (!std::isfinite(normal_norm) || normal_norm < 1e-9)
        return false;
      const Eigen::Vector3d normal = front.normal / normal_norm;
      const Eigen::Vector3d width_axis =
          front.axis_x - normal.dot(front.axis_x) * normal;
      const double width_norm = width_axis.norm();
      const double denominator = normal.dot(target.center);
      if (!std::isfinite(width_norm) || width_norm < 1e-9 ||
          !std::isfinite(denominator) || std::abs(denominator) < 1e-9)
        return false;
      const double scale = normal.dot(front.center) / denominator;
      if (!std::isfinite(scale) || scale <= 0.0 || scale >= 1.0)
        return false;
      const Eigen::Vector3d local = scale * target.center - front.center;
      const Eigen::Vector3d axis_x = width_axis / width_norm;
      return std::abs(local.dot(axis_x)) <= 0.5 * front.width &&
             std::abs(local.dot(normal.cross(axis_x))) <= 0.5 * front.height;
    });
  }

  std::optional<int>
  select_initial_candidate(const std::vector<Obstacle> &obstacles) const {
    const bool has_eligible_full_square =
        std::any_of(obstacles.begin(), obstacles.end(), [this](const auto &o) {
          return (!locked_kind_ || o.kind == *locked_kind_) &&
                 o.kind == ObstacleKind::SquareFrame && !o.partial &&
                 is_target_candidate_eligible(o, cfg_.min_initial_quality);
        });

    std::optional<int> best_index;
    double best_forward = std::numeric_limits<double>::infinity();
    double best_quality = -std::numeric_limits<double>::infinity();
    for (int i = 0; i < static_cast<int>(obstacles.size()); ++i) {
      const auto &obstacle = obstacles[i];
      if (!cfg_.allow_partial_targets && obstacle.partial)
        continue;
      if (obstacle.partial && !(obstacle_guidance_confidence(obstacle) > 0.0))
        continue;
      if (locked_kind_ && obstacle.kind != *locked_kind_)
        continue;
      if (has_eligible_full_square &&
          (obstacle.kind != ObstacleKind::SquareFrame || obstacle.partial))
        continue;
      if (!is_target_candidate_eligible(obstacle, cfg_.min_initial_quality))
        continue;
      if (has_unresolved_foreground(obstacle, obstacles))
        continue;
      const double forward = obstacle.center.z();
      if (!best_index || forward < best_forward ||
          (forward == best_forward && obstacle.quality > best_quality)) {
        best_index = i;
        best_forward = forward;
        best_quality = obstacle.quality;
      }
    }
    return best_index;
  }

  TargetLockConfig cfg_;
  std::optional<Eigen::Vector3d> ref_center_;
  std::optional<ObstacleKind> locked_kind_;
  std::optional<Obstacle> full_square_reference_;
  std::optional<Obstacle> full_ring_reference_;
  bool locked_ = false;
  bool shape_reclassification_eligible_ = false;
};

inline std::vector<Obstacle> target_tracking_obstacles(
    const std::vector<Obstacle> &detections,
    const std::vector<Obstacle> &ring_continuations,
    const ObsTargetLock &target_lock) {
  auto tracking = detections;
  if (target_lock.locked_kind() != ObstacleKind::CircularRing)
    return tracking;
  // Only current-frame, independently detected same-cluster ring hypotheses
  // may continue an already-confirmed circle identity. In particular, a
  // timeout's fallback to a new spatial target is NOT continuation. Do not
  // change target kind, thresholds, tracker confirmation, or mission epoch.
  for (const auto &ring : ring_continuations) {
    if (ring.kind != ObstacleKind::CircularRing || ring.partial)
      continue;
    const auto selection = target_lock.select_target({ring});
    if (selection && !selection->restart_confirmation)
      tracking.push_back(ring);
  }
  return tracking;
}

} // namespace racing_perception_cpp
