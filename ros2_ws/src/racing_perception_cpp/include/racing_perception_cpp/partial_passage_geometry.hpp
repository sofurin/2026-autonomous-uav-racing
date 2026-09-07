#pragma once

#include "racing_perception_cpp/obs_detector.hpp"
#include "racing_perception_cpp/passage_region.hpp"
#include "racing_perception_cpp/visible_aperture_geometry.hpp"

namespace racing_perception_cpp {

struct PartialPassageProfile {
  std::string name;
  double outer_width_m = 0.0;
  std::vector<double> outer_heights_m;
  double opening_width_m = 0.0, opening_height_m = 0.0;
  double pose_error_m = -1.0;
  PassageFootprint footprint;
};

inline void validate_partial_passage_profile(const PartialPassageProfile &profile) {
  const auto positive = [](double x) { return std::isfinite(x) && x > 0.0; };
  if (profile.name.empty() || !positive(profile.outer_width_m) ||
      !positive(profile.opening_width_m) || !positive(profile.opening_height_m) ||
      profile.opening_width_m >= profile.outer_width_m ||
      profile.outer_heights_m.empty() || profile.outer_heights_m.size() > 8 ||
      !std::isfinite(profile.pose_error_m) || profile.pose_error_m < 0.0 ||
      !positive(profile.footprint.width_m) || !positive(profile.footprint.height_m) ||
      !positive(profile.footprint.safety_margin_m) ||
      !profile.footprint.tracking_error_m.allFinite() ||
      (profile.footprint.tracking_error_m.array() < 0.0).any())
    throw std::invalid_argument("explicit finite physical model, envelope and error assumptions required");
  double previous = 0.0;
  for (double height : profile.outer_heights_m) {
    if (!positive(height) || height <= profile.opening_height_m || height <= previous)
      throw std::invalid_argument("outer heights must be increasing and exceed opening height");
    previous = height;
  }
}

struct ConditionalPassageGeometry {
  ModeledFrameEstimate reference;
  std::vector<Eigen::Vector3d> polygon;
  Eigen::Vector3d preferred{Eigen::Vector3d::Zero()};
  Eigen::Vector3d target{Eigen::Vector3d::Zero()};
};

inline std::optional<ConditionalPassageGeometry> assess_vertical_partial_cluster(
    const std::vector<Eigen::Vector3d> &points, const CameraIntrinsics &camera,
    int width, int height, const DetectorConfig &config,
    const PartialPassageProfile &profile) {
  validate_partial_passage_profile(profile);
  std::vector<ModeledFrameEvidence> evidence(profile.outer_heights_m.size());
  std::optional<bool> upper_missing;
  for (size_t i = 0; i < profile.outer_heights_m.size(); ++i) {
    const auto estimate = estimate_modeled_clipped_frame(points,
        {profile.outer_width_m, profile.outer_heights_m[i]}, camera, width, height,
        config, &evidence[i]);
    if (evidence[i].ambiguous_direction) return std::nullopt;
    if (!estimate) continue;
    if (upper_missing && *upper_missing != estimate->upper_missing) return std::nullopt;
    upper_missing = estimate->upper_missing;
  }
  // At least one size must establish actual sensor clipping from this current
  // cluster. A modeled U entirely in view cannot initialize a frame here.
  if (!upper_missing) return std::nullopt;
  const size_t direction = *upper_missing ? 0 : 1;
  std::vector<ModeledFrameEstimate> estimates;
  for (const auto &model : evidence) {
    const auto visibility = model.visibility[direction];
    if (!model.candidates[direction] ||
        (visibility != FrameClippingEvidence::Clipped &&
         visibility != FrameClippingEvidence::InViewUnresolved)) return std::nullopt;
    // Keep EVERY configured height, including unresolved in-view completion.
    // No size is discarded, and all still constrain the common passage region.
    estimates.push_back(*model.candidates[direction]);
  }
  const auto &reference = estimates[estimates.size() / 2];
  const Eigen::Vector3d axis_x = reference.axis_x.normalized();
  const Eigen::Vector3d axis_y = reference.normal.cross(axis_x).normalized();
  std::vector<PassageHypothesis> hypotheses;
  for (const auto &estimate : estimates) {
    const Eigen::Vector3d offset = estimate.center - reference.center;
    if (estimate.upper_missing != reference.upper_missing ||
        estimate.normal.dot(reference.normal) < 1.0 - 1e-8 ||
        estimate.axis_x.dot(axis_x) < 1.0 - 1e-8 ||
        std::abs(offset.dot(reference.normal)) > 1e-8)
      return std::nullopt;
    hypotheses.push_back({{offset.dot(axis_x), offset.dot(axis_y)},
        profile.opening_width_m, profile.opening_height_m, 0.0,
        {profile.pose_error_m, profile.pose_error_m}});
  }
  if (std::abs(reference.normal.z()) < 1e-8) return std::nullopt;
  const double distance = reference.normal.dot(reference.center) / reference.normal.z();
  if (!std::isfinite(distance) || distance <= 0.0) return std::nullopt;
  const Eigen::Vector3d preferred(0.0, 0.0, distance);
  const Eigen::Vector3d offset = preferred - reference.center;
  const auto region = common_passage_region(hypotheses, profile.footprint,
      {offset.dot(axis_x), offset.dot(axis_y)});
  if (!region) return std::nullopt;
  ConditionalPassageGeometry result;
  result.reference = reference;
  result.preferred = preferred;
  result.target = reference.center + region->target.x() * axis_x + region->target.y() * axis_y;
  for (const auto &vertex : region->vertices)
    result.polygon.push_back(reference.center + vertex.x() * axis_x + vertex.y() * axis_y);
  return result;
}

inline std::optional<ConditionalPassageGeometry> assess_partial_cluster(
    const std::vector<Eigen::Vector3d> &points, const CameraIntrinsics &camera,
    int width, int height, const DetectorConfig &config,
    const PartialPassageProfile &profile) {
  if (auto region=assess_vertical_partial_cluster(points,camera,width,height,config,profile))
    return region;
  if (height<=0 || !std::isfinite(camera.fy) || camera.fy<=0. ||
      !std::isfinite(camera.cy)) return std::nullopt;
  const double margin=profile.pose_error_m+profile.footprint.safety_margin_m;
  const auto visible=estimate_visible_side_aperture(points,camera,width,config,
      profile.outer_width_m,
      profile.footprint.width_m+2*(margin+profile.footprint.tracking_error_m.x()),
      profile.footprint.height_m+2*(margin+profile.footprint.tracking_error_m.y()));
  if (!visible) return std::nullopt;
  const auto &v=*visible;
  const double cx=v.post_outer_x-v.post_side*.5*profile.outer_width_m;
  const double cy=.5*(v.top+v.bottom);
  const Eigen::Vector3d center=v.origin+cx*v.axis_x+cy*v.axis_down;
  // Both horizontal bounds are observed here, so height hypotheses share
  // their current midpoint. Every configured size retains its opening bound;
  // the additional observed rectangle can only shrink their intersection.
  // The height models produce identical constraints with both beams visible;
  // represent their intersection once, without selecting a preferred size.
  std::vector<PassageHypothesis> hypotheses{{{0.,0.},profile.opening_width_m,
      profile.opening_height_m,0.,{profile.pose_error_m,profile.pose_error_m}}};
  hypotheses.push_back({{.5*(v.left+v.right)-cx,0.},v.right-v.left,v.bottom-v.top,
      0.,{profile.pose_error_m,profile.pose_error_m}});
  const double distance=v.normal.dot(center)/v.normal.z();
  if (!std::isfinite(distance) || distance<=0.) return std::nullopt;
  const Eigen::Vector3d preferred(0.,0.,distance);
  const Eigen::Vector3d delta=preferred-center;
  const auto common=common_passage_region(hypotheses,profile.footprint,
      {delta.dot(v.axis_x),delta.dot(v.axis_down)});
  if (!common) return std::nullopt;
  ConditionalPassageGeometry result;
  result.reference={center,v.normal,v.axis_x,0.,0.,v.plane_rms,0.,false};
  result.preferred=preferred;
  result.target=center+common->target.x()*v.axis_x+common->target.y()*v.axis_down;
  for (const auto &p : common->vertices)
    result.polygon.push_back(center+p.x()*v.axis_x+p.y()*v.axis_down);
  // Optical down is opposite the published plane's +Y (normal cross +X).
  std::reverse(result.polygon.begin(),result.polygon.end());
  return result;
}

} // namespace racing_perception_cpp
