#include "racing_px4_control/remembered_aperture.hpp"
#include "racing_px4_control/trial_gate_geometry.hpp"
#include <tuple>
namespace racing_px4_control {
static RememberedApertureResult prepare_aperture_update(
  const PlannerObservation& full,const PlannerObservation& partial,
  const RelativeApertureErrorBounds& error,double now,const PlannerCrossingPolicy& policy,bool same_image) {
  const auto reject=[](const char* why){return RememberedApertureResult{std::nullopt,why};};
  if(!policy.independent_aperture || !policy.geometry_verified || !valid_planner_policy(policy) ||
      policy.maximum_age_s>.5)return reject("invalid_remembered_policy");
  if(!std::isfinite(now) || !std::isfinite(full.source_time_s) ||
      !std::isfinite(partial.source_time_s) || full.source_time_s<0. ||
      (same_image ? partial.source_time_s!=full.source_time_s : partial.source_time_s<=full.source_time_s) ||
      now<partial.source_time_s ||
      now-full.source_time_s>policy.maximum_age_s)
    return reject("original_full_source_expired_or_unordered");
  if(!full.complete_frame || partial.complete_frame || !full.measured_center ||
      full.track_id==0 || full.track_id!=partial.track_id || full.epoch!=partial.epoch ||
      !full.selection_polygon.empty() || full.geometry_valid_until_s)
    return reject("complete_source_or_identity_invalid");
  const auto budget=[](const NominalApertureBudget& b){
    return std::make_tuple(b.version,b.body_width_m,b.body_height_m,b.tracking_error_m,b.safety_margin_m);
  };
  if(budget(full.nominal_budget)!=budget(partial.nominal_budget))
    return reject("aperture_budget_changed");
  for(double bound:{full.center_error_m,full.normal_error_rad,full.in_plane_error_rad,
      error.center_m,error.normal_rad,error.in_plane_rad})
    if(!std::isfinite(bound) || bound<0. || bound>.3)return reject("unknown_or_excessive_pose_error");
  if(!std::isfinite(error.valid_until_s) ||
      error.valid_until_s<full.source_time_s+policy.maximum_age_s)
    return reject("temporal_error_coverage_too_short");
  using V=Eigen::Vector3d;
  const V center(full.measured_center->data()),normal(full.normal.data()),current_normal(partial.normal.data());
  if(!center.allFinite() || !normal.allFinite() || !current_normal.allFinite() ||
      std::abs(normal.norm()-1.)>1e-6 || std::abs(current_normal.norm()-1.)>1e-6 ||
      normal.dot(current_normal)<std::cos(.2) || partial.polygon.size()<3 || partial.polygon.size()>32)
    return reject("incompatible_partial_plane");
  auto mask=partial;mask.measured_center=partial.polygon.front();
  if(!inside_nominal_gate_region(mask,partial.polygon.front()) ||
      std::abs((V(partial.polygon.front().data())-center).dot(normal))>.3)
    return reject("invalid_partial_selection");
  // The current partial carries a desired restriction only, not a new physical
  // opening or a calibrated direction. All clearance comes from the original
  // complete geometry with ADDED temporal error.
  auto combined=full;
  combined.center_error_m+=error.center_m;
  combined.normal_error_rad+=error.normal_rad;
  combined.in_plane_error_rad+=error.in_plane_rad;
  combined.geometry_valid_until_s=error.valid_until_s;
  for(const auto& vertex:partial.polygon) {
    V point(vertex.data());point-=normal*(point-center).dot(normal);
    combined.selection_polygon.push_back({point.x(),point.y(),point.z()});
  }
  if(!aperture_region_admitted(combined,policy))return reject("joint_aperture_region_empty_or_unproven");
  return {std::move(combined),"bounded_aperture_ready",full.source_time_s,partial.source_time_s};
}
RememberedApertureResult prepare_remembered_aperture(
    const PlannerObservation& full,const PlannerObservation& partial,
    const RelativeApertureErrorBounds& error,double now,const PlannerCrossingPolicy& policy) {
  return prepare_aperture_update(full,partial,error,now,policy,false);
}
RememberedApertureResult prepare_same_image_aperture(
    const PlannerObservation& full,const PlannerObservation& partial,
    const RelativeApertureErrorBounds& error,double now,const PlannerCrossingPolicy& policy) {
  return prepare_aperture_update(full,partial,error,now,policy,true);
}
}
