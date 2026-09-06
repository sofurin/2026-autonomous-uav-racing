#include "racing_planning_ros/world_passage_region.hpp"
#include <cmath>

namespace racing_planning_ros {
namespace {
bool valid(const WorldPassageRegion & r) {
  if(r.header.frame_id.empty() || !r.center.allFinite() || !r.target.allFinite() ||
      !r.orientation.coeffs().allFinite() || std::abs(r.orientation.norm()-1.)>1e-6 ||
      r.polygon.size()<3 || r.polygon.size()>32) return false;
  const Eigen::Vector3d normal=r.orientation.normalized()*Eigen::Vector3d::UnitZ();
  for(const auto & v:r.polygon)
    if(!v.allFinite() || std::abs(normal.dot(v-r.center))>1e-7) return false;
  return true;
}
}
ConditionalRegionOverlap common_nominal_passage_region(
    const WorldPassageRegion & reference,const WorldPassageRegion & other) {
  if(!valid(reference) || !valid(other) || reference.header.frame_id!=other.header.frame_id ||
      (reference.center-other.center).norm()>.3) return {};
  const auto inverse=reference.orientation.normalized().conjugate();
  const Eigen::Vector3d normal=reference.orientation.normalized()*Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d other_normal=other.orientation.normalized()*Eigen::Vector3d::UnitZ();
  if(normal.dot(other_normal)<std::cos(.2)) return {};
  std::vector<ConditionalPlaneRegion> regions;
  for(const auto * r:{&reference,&other}) {
    ConditionalPlaneRegion region;region.additional_error_m=0.;
    for(const auto & v:r->polygon) {
      // In reference coordinates dropping Z projects along crossing lines.
      // Each point remains tied to its actual other-plane intersection.
      const Eigen::Vector3d local=inverse*(v-reference.center);
      region.vertices.push_back({local.x(),local.y()});
    }
    regions.push_back(std::move(region));
  }
  return intersect_conditional_regions(regions);
}
} // namespace racing_planning_ros
