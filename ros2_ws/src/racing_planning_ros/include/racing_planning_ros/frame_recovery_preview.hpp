#pragma once

#include "racing_perception_cpp/frame_view_requirement.hpp"
#include <racing_interfaces/msg/frame_boundary_diagnostic.hpp>

namespace racing_planning_ros {

struct FrameRecoveryScope {
  racing_perception_cpp::BoundaryTrackContext track;
  uint64_t source_instance = 0, generation = 0;
};

// One measured cluster paired with the diagnostic, never a completed aperture.
struct FrameRecoveryGeometry {
  FrameRecoveryScope scope;
  uint64_t source_ns = 0, pose_source_ns = 0, hypothesis_id = 0;
  uint32_t source_frame_index = 0;
  racing_perception_cpp::CameraIntrinsics camera;
  int width = 0, height = 0;
  std::vector<Eigen::Vector3d> optical_support;
  Eigen::Quaterniond world_from_camera{Eigen::Quaterniond::Identity()};
  double point_error_m = -1., rotation_error_rad = -1.;
};

// Fixed camera attitude and a hypothetical world translation. No trajectory.
struct FrameViewpointCandidate {
  std::string name;
  Eigen::Vector3d displacement_world{Eigen::Vector3d::Zero()};
  double translation_error_m = -1.;
};

struct FrameRecoveryLimits {
  double maximum_step_m = .25, image_margin_px = 8.;
  double minimum_gain_px = 3., winner_gap_px = 3.;
  uint64_t maximum_age_ns = 500000000;
};

struct FrameRecoveryClock {
  uint64_t source_now_ns = 0, steady_now_ns = 0, received_steady_ns = 0;
};

struct FrameProjectionMargins {
  // Conservative lower and upper bounds, in left/right/top/bottom order.
  std::array<double, 4> lower{}, upper{};
};

struct FrameViewpointEvaluation {
  bool projection_valid = false, retains_support = false;
  double gain_lower_px = 0., gain_upper_px = 0.;
  FrameProjectionMargins margins;
};

enum class FrameRecoveryStatus {
  InvalidInput, OutOfScope, Stale, Unavailable, NotNeeded,
  NoImprovement, Ambiguous, PreviewReady
};

struct FrameRecoveryPreview {
  FrameRecoveryStatus status = FrameRecoveryStatus::InvalidInput;
  FrameProjectionMargins current;
  std::vector<FrameViewpointEvaluation> candidates;
  // A projection ranking only. It does not authorize motion or claim that
  // unknown structure, occlusion, or the aircraft's swept volume is cleared.
  std::optional<size_t> preferred_index;
};

namespace frame_recovery_detail {
inline bool same_scope(const FrameRecoveryScope &a, const FrameRecoveryScope &b) {
  return a.track == b.track && a.source_instance == b.source_instance && a.generation == b.generation;
}
inline bool positive(double value) { return std::isfinite(value) && value > 0.; }
inline uint64_t stamp_ns(const builtin_interfaces::msg::Time &stamp) {
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) return 0;
  return uint64_t(stamp.sec)*1000000000+stamp.nanosec;
}

inline std::optional<FrameProjectionMargins> project(
    const FrameRecoveryGeometry &g, const Eigen::Vector3d &displacement_camera,
    double error, double margin) {
  FrameProjectionMargins result;
  result.lower.fill(std::numeric_limits<double>::infinity());
  result.upper = result.lower;
  for (const auto &point : g.optical_support) {
    const Eigen::Vector3d p = point-displacement_camera;
    if (p.z()-error <= 1e-6) return {};
    // A coordinate box contains the stated Euclidean error ball. With strictly
    // positive Z, ratio extrema lie on its corners, including negative X/Y.
    auto interval = [&](int axis, double focal, double centre) {
      double lo=std::numeric_limits<double>::infinity(), hi=-lo;
      for (int a:{-1,1}) for (int z:{-1,1}) {
        const double value=focal*(p[axis]+a*error)/(p.z()+z*error)+centre;
        lo=std::min(lo,value); hi=std::max(hi,value);
      }
      return std::array<double,2>{lo,hi};
    };
    const auto u=interval(0,g.camera.fx,g.camera.cx);
    const auto v=interval(1,g.camera.fy,g.camera.cy);
    const std::array<double,4> lower{u[0]-margin,g.width-1-u[1]-margin,
                                   v[0]-margin,g.height-1-v[1]-margin};
    const std::array<double,4> upper{u[1]-margin,g.width-1-u[0]-margin,
                                   v[1]-margin,g.height-1-v[0]-margin};
    for (size_t edge=0;edge<4;++edge) {
      if (!std::isfinite(lower[edge]) || !std::isfinite(upper[edge])) return {};
      result.lower[edge]=std::min(result.lower[edge],lower[edge]);
      result.upper[edge]=std::min(result.upper[edge],upper[edge]);
    }
  }
  return result;
}
inline double focus(const std::array<double,4> &m, uint8_t view) {
  using D=racing_interfaces::msg::FrameBoundaryDiagnostic;
  if (view==D::VIEW_HORIZONTAL) return std::min(m[0],m[1]);
  if (view==D::VIEW_VERTICAL) return std::min(m[2],m[3]);
  return *std::min_element(m.begin(),m.end());
}
} // namespace frame_recovery_detail

inline FrameRecoveryPreview preview_frame_recovery(
    const racing_interfaces::msg::FrameBoundaryDiagnostic &d,
    const FrameRecoveryGeometry &g, const FrameRecoveryScope &expected,
    const FrameRecoveryClock &clock, const std::vector<FrameViewpointCandidate> &candidates,
    const FrameRecoveryLimits &limits = {}) {
  using namespace frame_recovery_detail;
  using namespace racing_perception_cpp;
  using D=racing_interfaces::msg::FrameBoundaryDiagnostic;
  FrameRecoveryPreview result;
  if (d.status!=D::STATUS_OBSERVED) {
    result.status=FrameRecoveryStatus::Unavailable; return result;
  }
  const FrameRecoveryScope observed{{d.target_epoch,d.world_epoch,d.header.frame_id,
                                    d.world_frame,d.calibration_id},d.source_instance,d.scope_generation};
  if (!d.target_epoch_valid || !same_scope(observed,expected) || !same_scope(g.scope,expected)) {
    result.status=FrameRecoveryStatus::OutOfScope; return result;
  }
  const uint64_t source=stamp_ns(d.source_stamp), pose=stamp_ns(d.pose_stamp), published=stamp_ns(d.header.stamp);
  if (!d.diagnostic_only || !source || pose!=source || !published ||
      !d.source_frame_index || !d.hypothesis_id || !d.source_instance || !d.scope_generation ||
      !d.world_epoch || d.header.frame_id.empty() || d.world_frame.empty() ||
      d.header.frame_id==d.world_frame || d.calibration_id.empty() ||
      source!=g.source_ns || pose!=g.pose_source_ns || d.source_frame_index!=g.source_frame_index ||
      d.hypothesis_id!=g.hypothesis_id || !d.observation_count || d.observation_count>32 ||
      !positive(d.max_source_age_s) || d.max_source_age_s>.5 ||
      !limits.maximum_age_ns || limits.maximum_age_ns>500000000 ||
      !positive(limits.maximum_step_m) || limits.maximum_step_m>1. ||
      !positive(limits.minimum_gain_px) || !positive(limits.winner_gap_px) ||
      !std::isfinite(limits.image_margin_px) || limits.image_margin_px<0.) return result;
  const auto maximum_age=std::min(limits.maximum_age_ns,static_cast<uint64_t>(d.max_source_age_s*1e9));
  if (clock.source_now_ns<source || clock.source_now_ns-source>maximum_age ||
      published<source || published>clock.source_now_ns || !clock.received_steady_ns ||
      clock.steady_now_ns<clock.received_steady_ns ||
      clock.steady_now_ns-clock.received_steady_ns>maximum_age) {
    result.status=FrameRecoveryStatus::Stale; return result;
  }
  if (g.width<32 || g.width>1920 || g.height<32 || g.height>1080 ||
      2*limits.image_margin_px>=std::min(g.width,g.height)-1 ||
      g.optical_support.size()<120 || g.optical_support.size()>50000 ||
      !g.world_from_camera.coeffs().allFinite() || std::abs(g.world_from_camera.norm()-1.)>1e-6 ||
      !positive(g.point_error_m) || g.point_error_m>.5 ||
      !positive(g.rotation_error_rad) || g.rotation_error_rad>.5 ||
      candidates.empty() || candidates.size()>32) return result;
  for (size_t i=0;i<candidates.size();++i) {
    const auto &candidate=candidates[i];
    if (candidate.name.empty() || candidate.name.size()>128 || !candidate.displacement_world.allFinite() ||
        candidate.displacement_world.norm()>limits.maximum_step_m ||
        !positive(candidate.translation_error_m) || candidate.translation_error_m>1.) return result;
    for (size_t j=0;j<i;++j) if (candidate.name==candidates[j].name) return result;
  }
  const auto observation=observe_frame_boundaries(g.optical_support,g.camera,g.width,g.height);
  if (!observation || observation->supported_side_mask!=d.supported_side_mask ||
      observation->image_contact_mask!=d.image_contact_mask ||
      (15u^d.supported_side_mask)!=d.unknown_side_mask) return result;
  const bool horizontal=d.unknown_side_mask&3, vertical=d.unknown_side_mask&12;
  const uint8_t view=horizontal && vertical ? D::VIEW_BOTH :
      horizontal ? D::VIEW_HORIZONTAL : vertical ? D::VIEW_VERTICAL : D::VIEW_COMPLETE_BOUNDARY;
  if (view!=d.view_requirement) return result;
  if (view==D::VIEW_COMPLETE_BOUNDARY) {
    result.status=FrameRecoveryStatus::NotNeeded; return result;
  }
  const auto current=project(g,Eigen::Vector3d::Zero(),g.point_error_m,limits.image_margin_px);
  if (!current) return result;
  result.current=*current;
  result.candidates.resize(candidates.size());
  std::vector<size_t> improving;
  for (size_t i=0;i<candidates.size();++i) {
    const auto &candidate=candidates[i];
    const Eigen::Vector3d displacement=g.world_from_camera.conjugate()*candidate.displacement_world;
    // Rotation error acts on the translation expressed in camera coordinates.
    // Common current-pose translation cancels; it is not added twice.
    const double error=g.point_error_m+candidate.translation_error_m+
        2*candidate.displacement_world.norm()*std::sin(g.rotation_error_rad/2.);
    const auto future=project(g,displacement,error,limits.image_margin_px);
    if (!future) continue;
    auto &evaluation=result.candidates[i];
    evaluation.projection_valid=true; evaluation.margins=*future;
    evaluation.retains_support=true;
    for (size_t edge=0;edge<4;++edge)
      if (future->lower[edge]<std::min(0.,current->upper[edge])) evaluation.retains_support=false;
    evaluation.gain_lower_px=focus(future->lower,view)-focus(current->upper,view);
    evaluation.gain_upper_px=focus(future->upper,view)-focus(current->lower,view);
    if (evaluation.retains_support && evaluation.gain_lower_px>=limits.minimum_gain_px) improving.push_back(i);
  }
  result.status=FrameRecoveryStatus::NoImprovement;
  if (improving.empty()) return result;
  const size_t best=*std::max_element(improving.begin(),improving.end(),[&](size_t a,size_t b) {
    return result.candidates[a].gain_lower_px<result.candidates[b].gain_lower_px;
  });
  for (size_t other:improving) {
    if (other!=best && result.candidates[best].gain_lower_px<
        result.candidates[other].gain_upper_px+limits.winner_gap_px) {
      result.status=FrameRecoveryStatus::Ambiguous; return result;
    }
  }
  result.status=FrameRecoveryStatus::PreviewReady; result.preferred_index=best;
  return result;
}

} // namespace racing_planning_ros
