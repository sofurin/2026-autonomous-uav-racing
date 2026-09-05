#include "racing_planning_ros/partial_passage_continuity.hpp"
#include "racing_planning_ros/ros_event_time_token.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <tuple>

namespace racing_planning_ros {
namespace {
using Assessment = racing_interfaces::msg::PartialPassageAssessment;
using Status = PartialPassageContinuityStatus;
bool positive(double v) { return std::isfinite(v) && v > 0.0; }
Eigen::Vector2d maximum_half_extent(const Assessment & a) {
  const double erosion = a.assumed_pose_error_m + a.assumed_tracking_error_m + a.assumed_safety_margin_m;
  return {(a.assumed_opening_width_m-a.assumed_plane_body_width_m)*0.5-erosion,
          (a.assumed_opening_height_m-a.assumed_plane_body_height_m)*0.5-erosion};
}
Eigen::Vector3d point(const geometry_msgs::msg::Point & p) { return {p.x, p.y, p.z}; }
Eigen::Quaterniond quaternion(const geometry_msgs::msg::Quaternion & q) { return {q.w, q.x, q.y, q.z}; }
auto assumptions(const Assessment & a) {
  return std::tie(a.model_profile, a.assumed_outer_width_m, a.assumed_outer_heights_m,
    a.assumed_opening_width_m, a.assumed_opening_height_m, a.assumed_plane_body_width_m,
    a.assumed_plane_body_height_m, a.assumed_pose_error_m, a.assumed_tracking_error_m,
    a.assumed_safety_margin_m, a.max_source_age_s);
}
bool valid_profile(const Assessment & a) {
  if (a.model_profile.empty() || a.model_profile.size() > 256 ||
      a.assumed_outer_heights_m.empty() || a.assumed_outer_heights_m.size() > 8 ||
      !positive(a.assumed_outer_width_m) || !positive(a.assumed_opening_width_m) ||
      !positive(a.assumed_opening_height_m) || !positive(a.assumed_plane_body_width_m) ||
      !positive(a.assumed_plane_body_height_m) || !positive(a.assumed_safety_margin_m) ||
      !positive(a.max_source_age_s) || !std::isfinite(a.assumed_pose_error_m) ||
      !std::isfinite(a.assumed_tracking_error_m) || a.assumed_pose_error_m < 0.0 ||
      a.assumed_tracking_error_m < 0.0 || a.assumed_opening_width_m >= a.assumed_outer_width_m)
    return false;
  double previous = a.assumed_opening_height_m;
  for (double height : a.assumed_outer_heights_m) {
    if (!positive(height) || height <= previous) return false;
    previous = height;
  }
  const auto extent = maximum_half_extent(a);
  return extent.allFinite() && (extent.array() > 0.0).all();
}
// Boundary validation of a finite, strictly convex CCW polygon in its declared
// plane. This validates representation; it does not certify its physical truth.
bool valid_geometry(const Assessment & a) {
  if (a.feasible_polygon.size() < 3 || a.feasible_polygon.size() > 32) return false;
  const auto q = quaternion(a.plane_pose.orientation);
  const auto c = point(a.plane_pose.position);
  if (!q.coeffs().allFinite() || std::abs(q.norm()-1.0) > 1e-6 || !c.allFinite()) return false;
  std::vector<Eigen::Vector2d> polygon;
  auto project = [&](const geometry_msgs::msg::Point & p) -> std::optional<Eigen::Vector2d> {
    const Eigen::Vector3d local = q.conjugate() * (point(p) - c);
    if (!local.allFinite() || std::abs(local.z()) > 1e-7) return std::nullopt;
    return local.head<2>();
  };
  for (const auto & p : a.feasible_polygon) {
    const auto local = project(p);
    if (!local || (local->cwiseAbs().array() > maximum_half_extent(a).array()+1e-8).any()) return false;
    polygon.push_back(*local);
  }
  const auto target = project(a.target_point);
  if (!target || !project(a.preferred_point)) return false;
  double twice_area = 0.0;
  for (size_t i = 0; i < polygon.size(); ++i) {
    const auto & start = polygon[i];
    const auto & end = polygon[(i+1)%polygon.size()];
    const Eigen::Vector2d edge = end-start;
    if (edge.norm() < 1e-9) return false;
    auto side = [&](const Eigen::Vector2d & p) {
      const Eigen::Vector2d d = p-start;
      return edge.x()*d.y()-edge.y()*d.x();
    };
    if (side(*target) < -1e-10) return false;
    for (size_t j = 0; j < polygon.size(); ++j) {
      if (j == i || j == (i+1)%polygon.size()) continue;
      if (side(polygon[j]) <= 1e-12) return false;
    }
    twice_area += start.x()*end.y()-start.y()*end.x();
  }
  return std::isfinite(twice_area) && twice_area > 2e-12;
}
}

struct PartialPassageContinuity::Impl {
  explicit Impl(PartialPassageContinuityConfig c) : config(c) {}
  PartialPassageContinuityConfig config;
  std::optional<uint32_t> epoch;
  uint64_t last_token = 0;
  uint32_t last_index = 0;
  double last_source = 0.0, last_steady = 0.0, span_start = 0.0, source_timeout = 0.5;
  std::optional<WorldPartialPassage> anchor;
  std::optional<Assessment> anchor_assumptions;
  bool identity_changed = false;
  PartialPassageContinuityResult result;
  PartialPassageContinuityResult reject(Status status = Status::Rejected) {
    result = {}; result.status = status; return result;
  }
};
PartialPassageContinuity::PartialPassageContinuity(PartialPassageContinuityConfig c)
  : impl_(std::make_unique<Impl>(c)) {
  if (c.required_samples < 2 || c.required_samples > 64 || !positive(c.minimum_span_s) ||
      !positive(c.maximum_gap_s) || !positive(c.maximum_age_s) ||
      !positive(c.maximum_anchor_shift_m) || !positive(c.maximum_anchor_rotation_rad) ||
      c.maximum_anchor_rotation_rad > 3.141592653589793)
    throw std::invalid_argument("invalid partial-passage continuity thresholds");
}
PartialPassageContinuity::~PartialPassageContinuity() = default;
void PartialPassageContinuity::set_epoch(uint32_t epoch) {
  if (impl_->epoch && *impl_->epoch == epoch) return;
  impl_->epoch = epoch; restart();
}
void PartialPassageContinuity::restart() {
  impl_->anchor.reset(); impl_->anchor_assumptions.reset(); impl_->identity_changed = false;
  invalidate();
}
void PartialPassageContinuity::invalidate() { impl_->reject(); }

PartialPassageContinuityResult PartialPassageContinuity::update(
  const Assessment & a, const SealedOpenVinsEventState & state, double now, double steady) {
  auto & s = *impl_;
  const auto token = ros_event_time_token(a.header.stamp);
  const double source = a.header.stamp.sec + a.header.stamp.nanosec*1e-9;
  if (!s.epoch || a.target_epoch != *s.epoch || !state.valid() ||
      token == 0 || token != state.exact_camera_event_time_token() ||
      a.source_frame_index != state.source_frame_index() ||
      a.header.frame_id != state.global_from_camera().target_from_source.child_frame_id ||
      token <= s.last_token || a.source_frame_index <= s.last_index ||
      !std::isfinite(now) || !std::isfinite(steady) || steady < 0.0 ||
      (s.last_token && steady < s.last_steady) || now < source ||
      !valid_profile(a) || now-source > std::min(s.config.maximum_age_s, a.max_source_age_s))
    return s.reject();
  const double gap = source - s.last_source;
  const double receive_gap = steady - s.last_steady;
  s.last_token = token; s.last_index = a.source_frame_index;
  s.last_source = source; s.last_steady = steady;
  s.source_timeout = std::min(s.config.maximum_age_s, a.max_source_age_s);
  if (a.status != Assessment::STATUS_CONDITIONAL_REGION || !a.assessment_only ||
      a.region_candidate_count != 1 || !valid_geometry(a)) return s.reject();
  if (s.identity_changed) return s.reject(Status::IdentityChanged);
  const auto & transform = state.global_from_camera().target_from_source.transform;
  const auto rotation = quaternion(transform.rotation);
  const Eigen::Vector3d translation(transform.translation.x, transform.translation.y, transform.translation.z);
  WorldPartialPassage world;
  world.header = state.world_header();
  world.center = rotation*point(a.plane_pose.position)+translation;
  world.target = rotation*point(a.target_point)+translation;
  world.orientation = (rotation*quaternion(a.plane_pose.orientation)).normalized();
  for (const auto & p : a.feasible_polygon) world.polygon.push_back(rotation*point(p)+translation);
  if (!world.center.allFinite() || !world.target.allFinite() ||
      !world.orientation.coeffs().allFinite() ||
      std::any_of(world.polygon.begin(), world.polygon.end(), [](const auto & p) { return !p.allFinite(); }))
    return s.reject();
  if (s.anchor) {
    if (assumptions(a) != assumptions(*s.anchor_assumptions) ||
        (world.center-s.anchor->center).norm() > s.config.maximum_anchor_shift_m ||
        world.orientation.angularDistance(s.anchor->orientation) > s.config.maximum_anchor_rotation_rad) {
      s.identity_changed = true;
      return s.reject(Status::IdentityChanged);
    }
  } else {
    s.anchor = world; s.anchor_assumptions = a;
  }
  if (gap > s.config.maximum_gap_s || receive_gap > s.source_timeout) s.reject();
  if (!s.result.consecutive_samples) s.span_start = source;
  s.result.consecutive_samples = std::min(64U, s.result.consecutive_samples+1);
  s.result.status = s.result.consecutive_samples >= s.config.required_samples &&
      source-s.span_start >= s.config.minimum_span_s ? Status::Consistent : Status::Waiting;
  s.result.geometry.reset();
  if (s.result.status == Status::Consistent) s.result.geometry = std::move(world);
  return s.result;
}
PartialPassageContinuityResult PartialPassageContinuity::poll(double now, double steady) {
  auto & s = *impl_;
  if (!s.last_token || !std::isfinite(now) || !std::isfinite(steady) || now < s.last_source ||
      steady < s.last_steady || now-s.last_source > s.source_timeout ||
      steady-s.last_steady > s.source_timeout) return s.reject(Status::Stale);
  return s.result;
}
}
