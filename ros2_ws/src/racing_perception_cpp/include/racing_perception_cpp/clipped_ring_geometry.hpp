#pragma once
#include "racing_perception_cpp/circular_ring_geometry.hpp"

namespace racing_perception_cpp {
struct RingContinuationContext {
  Obstacle reference;
  CameraIntrinsics camera;
  int width=0,height=0;
};

// Evidence for curvature on BOTH observed sides. A plausible circle radius
// alone cannot distinguish two straight posts from a clipped annulus.
inline bool opposed_ring_curvature(const std::vector<Eigen::Vector3d>& points,
                                   const CircularRingEstimate& ring) {
  const Eigen::Vector3d x=(Eigen::Vector3d::UnitX()-ring.normal.x()*ring.normal).normalized();
  const Eigen::Vector3d y=ring.normal.cross(x).normalized();
  for(double sign:{-1.,1.}) {
    std::array<std::vector<double>,12> strips;
    for(const auto& p:points) {
      const Eigen::Vector3d d=p-ring.center;
      const double u=sign*d.dot(x),v=d.dot(y)/ring.radius;
      if(u<.35*ring.radius || std::abs(v)>=.8)continue;
      const int bin=std::clamp(static_cast<int>((v+.8)/1.6*12),0,11);
      strips[bin].push_back(u);
    }
    std::vector<Eigen::Vector3d> rows;std::vector<double> values;
    for(int i=0;i<12;++i)if(strips[i].size()>=8) {
      auto& s=strips[i];std::sort(s.begin(),s.end());
      const double v=(-.8+(i+.5)*1.6/12)*ring.radius;
      rows.push_back({v*v,v,1.});values.push_back(s[s.size()/2]);
    }
    if(rows.size()<8)return false;
    Eigen::MatrixXd a(rows.size(),3);Eigen::VectorXd b(rows.size());
    for(size_t i=0;i<rows.size();++i){a.row(i)=rows[i];b[i]=values[i];}
    const Eigen::Vector3d fit=a.colPivHouseholderQr().solve(b);
    if(!fit.allFinite() || fit.x()*ring.radius>-.20 || fit.x()*ring.radius< -1.8 ||
        (a*fit-b).norm()/std::sqrt(rows.size())>.08*ring.radius)return false;
  }
  return true;
}

inline std::optional<Obstacle> continue_clipped_ring(
    const std::vector<Eigen::Vector3d>& points,const Obstacle& reference,
    const CameraIntrinsics& camera,int width,int height,const DetectorConfig& cfg) {
  if(reference.kind!=ObstacleKind::CircularRing || reference.partial ||
      !reference.has_consistent_angular_radius || !reference.center.allFinite() ||
      !reference.normal.allFinite() || reference.normal.norm()<.9 ||
      !std::isfinite(reference.radius) || reference.radius<cfg.min_ring_radius_m ||
      reference.radius>cfg.max_ring_radius_m || width<=0 || height<=0 ||
      !std::isfinite(camera.fx) || !std::isfinite(camera.fy) ||
      !std::isfinite(camera.cx) || !std::isfinite(camera.cy) ||
      !(camera.fx>0.) || !(camera.fy>0.) ||
      std::any_of(points.begin(),points.end(),[](const auto& p){return !p.allFinite();}))
    return std::nullopt;
  // Kasa measures a new pose from current points. Identity and opposed-side
  // curvature replace the full-annulus shape test ONLY on this continuation
  // path; acquisition retains the original estimator and thresholds.
  const auto fit=estimate_circular_ring(points,cfg.min_ring_points,
    cfg.min_ring_radius_m,cfg.max_ring_radius_m,cfg.min_ring_score,
    std::min(.05,cfg.max_plane_rms_m),std::min(.11,cfg.max_ring_radial_rms_m),.60,-3.);
  if(!fit || std::abs(fit->radius-reference.radius)>.10*reference.radius ||
      (fit->center-reference.center).norm()>.20 ||
      fit->normal.dot(reference.normal.normalized())<.97 ||
      !opposed_ring_curvature(points,*fit))return std::nullopt;
  // The observed annulus must actually reach a sensor edge. Missing depth in
  // the middle of an image is not evidence that an unseen arc lies outside it.
  int boundary=0;bool hollow=true;
  for(const auto& p:points) {
    if(!p.allFinite() || p.z()<=0.)return std::nullopt;
    const Eigen::Vector3d d=p-fit->center;
    if((d-d.dot(fit->normal)*fit->normal).norm()<.5*fit->radius)hollow=false;
    const double v=camera.fy*p.y()/p.z()+camera.cy;
    if(v<=12. || v>=height-13.)++boundary;
  }
  if(!hollow || boundary<4)return std::nullopt;
  Obstacle result{ObstacleKind::CircularRing,fit->center,fit->normal,
    fit->plane_rms,std::min(.65,fit->angular_coverage),static_cast<int>(points.size()),
    0.,0.,std::min(reference.radius,fit->radius),true};
  result.guidance_confidence=result.quality;
  return result;
}
} // namespace racing_perception_cpp
