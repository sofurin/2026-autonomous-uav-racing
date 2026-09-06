#include "racing_planning_ros/partial_full_association_probe.hpp"
#include <algorithm>
#include <cmath>

namespace racing_planning_ros {
namespace {
bool finite(const std::array<double,3> & p) {
  return std::all_of(p.begin(),p.end(),[](double v){return std::isfinite(v);});
}
bool unit(const std::array<double,3> & p) {
  return finite(p) && std::abs(std::hypot(p[0],p[1],p[2])-1.)<=1e-6;
}
}
PartialFullProbeResult probe_partial_full_geometry(
    const std::array<double,3> & center, const std::array<double,3> & normal,
    const std::vector<racing_planning::GateObservation> & observations) {
  PartialFullProbeResult result;
  result.status=PartialFullProbeStatus::InvalidInput;
  if(!finite(center) || !unit(normal) || observations.size()>64) return result;
  for(const auto & o:observations) {
    if(!finite(o.center) || !unit(o.normal) || !std::isfinite(o.quality) ||
        o.quality<0. || o.quality>1. || !std::isfinite(o.center_uncertainty_m) ||
        o.center_uncertainty_m<0. || !std::isfinite(o.normal_angle_uncertainty_rad) ||
        o.normal_angle_uncertainty_rad<0. ||
        (o.shape!=racing_planning::GateShape::Rectangle && o.shape!=racing_planning::GateShape::Circle))
      return result;
  }
  result.status=PartialFullProbeStatus::NoCompatibleFull;
  for(size_t i=0;i<observations.size();++i) {
    const auto & o=observations[i];
    if(o.partial) continue;
    const double distance=std::hypot(o.center[0]-center[0],o.center[1]-center[1],o.center[2]-center[2]);
    const double dot=normal[0]*o.normal[0]+normal[1]*o.normal[1]+normal[2]*o.normal[2];
    const double angle=std::acos(std::clamp(dot,-1.,1.));
    // Same nominal limits as the partial continuity anchor. Neither this
    // distance nor the angle includes both streams' uncertainty envelopes.
    if(distance>.3) continue;
    if(o.shape!=racing_planning::GateShape::Rectangle) {
      ++result.nearby_shape_conflicts;continue;
    }
    if(angle>.2) continue;
    ++result.compatible_rectangles;
    result.observation_index=i;result.center_distance_m=distance;
    result.signed_normal_angle_rad=angle;
  }
  if(result.compatible_rectangles>1 ||
      (result.compatible_rectangles && result.nearby_shape_conflicts))
    result.status=PartialFullProbeStatus::Ambiguous;
  else if(result.nearby_shape_conflicts) result.status=PartialFullProbeStatus::ShapeConflict;
  else if(result.compatible_rectangles==1) result.status=PartialFullProbeStatus::UniqueNominalMatch;
  if(result.status!=PartialFullProbeStatus::UniqueNominalMatch) {
    result.observation_index=std::numeric_limits<size_t>::max();
    result.center_distance_m=result.signed_normal_angle_rad=0.;
  }
  return result;
}
} // namespace racing_planning_ros
