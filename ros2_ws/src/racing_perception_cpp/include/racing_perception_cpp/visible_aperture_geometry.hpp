#pragma once

#include "racing_perception_cpp/circular_ring_geometry.hpp"

namespace racing_perception_cpp {

// Current-depth bounds between two observed beams and one straight side post.
// The bounds stop at their jointly observed span; they do not fill a missing
// beam or certify free space. Plane axes use optical right and optical down.
struct VisibleApertureEstimate {
  Eigen::Vector3d origin, normal, axis_x, axis_down;
  double left, right, top, bottom, post_outer_x;
  int post_side;
  double plane_rms;
};

inline std::optional<VisibleApertureEstimate> estimate_visible_side_aperture(
    const std::vector<Eigen::Vector3d> &points, const CameraIntrinsics &camera,
    int image_width, const DetectorConfig &config, double outer_width,
    double required_width, double required_height) {
  if (points.size() < 120 || image_width <= 0 ||
      !std::isfinite(camera.fx) || camera.fx <= 0. || !std::isfinite(camera.cx) ||
      !std::isfinite(outer_width) || outer_width <= 0. ||
      !std::isfinite(required_width) || required_width <= 0. ||
      !std::isfinite(required_height) || required_height <= 0. ||
      std::any_of(points.begin(),points.end(),[](const auto &p) {
        return !p.allFinite() || p.z() <= 0.;
      })) return std::nullopt;
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  for (const auto &p : points) origin += p;
  origin /= points.size();
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const auto &p : points) {
    const Eigen::Vector3d d = p-origin;
    covariance += d*d.transpose();
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance/points.size());
  if (solver.info()!=Eigen::Success) return std::nullopt;
  const double rms = std::sqrt(std::max(0.,solver.eigenvalues()[0]));
  if (rms>std::min(.03,config.max_plane_rms_m)) return std::nullopt;
  Eigen::Vector3d normal = solver.eigenvectors().col(0);
  if (normal.z()>0.) normal=-normal;
  if (-normal.z()<config.min_facing_normal_z) return std::nullopt;
  const Eigen::Vector3d axis_x =
      (Eigen::Vector3d::UnitX()-normal.x()*normal).normalized();
  const Eigen::Vector3d down = axis_x.cross(normal).normalized();
  if (!axis_x.allFinite() || !down.allFinite()) return std::nullopt;
  const auto ring = estimate_circular_ring(points,config.min_ring_points,
      config.min_ring_radius_m,config.max_ring_radius_m,config.min_ring_score,
      config.max_plane_rms_m,config.max_ring_radial_rms_m,
      config.min_ring_angular_coverage,config.max_ring_kurtosis);
  if (ring && ring->has_consistent_angular_radius) return std::nullopt;
  std::vector<Eigen::Vector2d> local;
  std::vector<double> xs;
  for (const auto &p : points) {
    const Eigen::Vector3d d=p-origin;
    local.push_back({d.dot(axis_x),d.dot(down)}); xs.push_back(local.back().x());
  }
  std::sort(xs.begin(),xs.end());
  const double low=xs[static_cast<size_t>(.01*(xs.size()-1))];
  const double high=xs[static_cast<size_t>(.99*(xs.size()-1))];
  if (high-low<required_width || high-low>1.15*outer_width) return std::nullopt;

  // Metric strips collect enough samples from a thin, distant beam. Every
  // strip must contain both bands; no unsupported strip is interpolated.
  constexpr double strip_width=.08;
  struct Strip { double left,right,top,bottom; };
  std::vector<std::optional<Strip>> strips;
  for (double left=low; left+strip_width<=high; left+=strip_width) {
    std::vector<Eigen::Vector2d> samples;
    for (const auto &p : local)
      if (p.x()>=left && p.x()<left+strip_width) samples.push_back(p);
    std::sort(samples.begin(),samples.end(),[](const auto &a,const auto &b) {
      return a.y()<b.y();
    });
    std::optional<Strip> strip;
    if (samples.size()>=8) {
      size_t split=0;
      for (size_t j=1;j+1<samples.size();++j)
        if (samples[j+1].y()-samples[j].y()>
            samples[split+1].y()-samples[split].y()) split=j;
      if (split>=2 && samples.size()-split-1>=3 &&
          samples[split+1].y()-samples[split].y()>required_height &&
          samples[split].y()-samples.front().y()<.22 &&
          samples.back().y()-samples[split+1].y()<.22) {
        double starts[2]={INFINITY,INFINITY},ends[2]={-INFINITY,-INFINITY};
        for (size_t j=0;j<samples.size();++j) {
          const int side=j>split;
          starts[side]=std::min(starts[side],samples[j].x());
          ends[side]=std::max(ends[side],samples[j].x());
        }
        strip=Strip{std::max(starts[0],starts[1]),std::min(ends[0],ends[1]),
                    samples[split].y(),samples[split+1].y()};
      }
    }
    strips.push_back(strip);
  }
  std::optional<VisibleApertureEstimate> best;
  double best_area=0.;
  for (size_t i=0;i<strips.size();++i) {
    if (!strips[i]) continue;
    double top=-INFINITY,bottom=INFINITY;
    for (size_t j=i;j<strips.size() && strips[j];++j) {
      top=std::max(top,strips[j]->top); bottom=std::min(bottom,strips[j]->bottom);
      const double left=strips[i]->left,right=strips[j]->right;
      if (right-left<=required_width || bottom-top<=required_height) continue;
      const double area=(right-left-required_width)*(bottom-top-required_height);
      if (area<=best_area) continue;
      int supported_side=0;
      for (int side : {-1,1}) {
        const double edge=side<0?low:high;
        std::array<std::vector<double>,10> post_bins;
        for (const auto &p : local) {
          if (std::abs(p.x()-edge)>.15 || p.y()<=top || p.y()>=bottom) continue;
          const int bin=std::clamp(static_cast<int>(10*(p.y()-top)/(bottom-top)),0,9);
          post_bins[bin].push_back(p.x());
        }
        Eigen::Matrix<double,10,2> a;
        Eigen::Matrix<double,10,1> b;
        bool supported=true;
        for (size_t k=0;k<post_bins.size();++k) {
          auto &values=post_bins[k];
          if (values.size()<3) { supported=false; break; }
          std::sort(values.begin(),values.end());
          a(k,0)=top+(k+.5)*(bottom-top)/10.; a(k,1)=1.;
          b[k]=values[values.size()/2];
        }
        if (!supported) continue;
        const Eigen::Vector2d fit=a.colPivHouseholderQr().solve(b);
        if (!fit.allFinite() || std::abs(fit.x())>.2 || (a*fit-b).norm()/std::sqrt(10.)>.02)
          continue;
        // The size assumption must place the opposite side outside the
        // physical image, even though this output stops inside observed spans.
        for (double y : {top,bottom}) {
          const Eigen::Vector3d p=origin+(edge-side*outer_width)*axis_x+y*down;
          const double u=camera.fx*p.x()/p.z()+camera.cx;
          if (!p.allFinite() || p.z()<=0. || !std::isfinite(u) ||
              !(side>0?u< -3.:u>image_width+2.)) supported=false;
        }
        if (supported) {
          if (supported_side!=0) return std::nullopt;
          supported_side=side;
        }
      }
      if (!supported_side) continue;
      best=VisibleApertureEstimate{origin,normal,axis_x,down,left,right,top,bottom,
          supported_side<0?low:high,supported_side,rms};
      best_area=area;
    }
  }
  return best;
}
} // namespace racing_perception_cpp
