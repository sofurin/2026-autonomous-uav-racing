#include "racing_perception_cpp/depth_frame_proposals.hpp"
#include "racing_perception_cpp/obs_detector.hpp"

#include <opencv2/imgproc.hpp>
#include <random>

namespace racing_perception_cpp {
namespace {
constexpr double kAssociationDistance = .3;
constexpr size_t kMaximumRegions = 128;
constexpr size_t kMaximumCandidates = 32;

bool same_location(const Obstacle &a, const Obstacle &b) {
  return (a.center-b.center).norm() <= kAssociationDistance;
}

std::optional<Obstacle> fit_region(const std::vector<Eigen::Vector3d> &points,
                                  const DetectorConfig &config) {
  if(points.size()<25) return std::nullopt;
  std::mt19937 random(20260913);
  std::uniform_int_distribution<size_t> pick(0,points.size()-1);
  const double band=std::min(.08,config.max_plane_rms_m);
  size_t best_count=0;
  Eigen::Vector3d best_normal=Eigen::Vector3d::Zero(),best_origin=best_normal;
  for(int iteration=0;iteration<500;++iteration) {
    const auto a=points[pick(random)],b=points[pick(random)],c=points[pick(random)];
    Eigen::Vector3d normal=(b-a).cross(c-a);
    if(normal.norm()<1e-8) continue;
    normal.normalize();
    if(std::abs(normal.z())<config.min_facing_normal_z) continue;
    size_t count=0;
    for(const auto &point:points)
      if(std::abs((point-a).dot(normal))<band) ++count;
    if(count>best_count) {
      best_count=count;best_normal=normal;best_origin=a;
    }
  }
  // A small planar subset cannot manufacture a frame out of a cluttered ROI.
  if(best_count<25 || best_count*2<points.size()) return std::nullopt;
  std::vector<Eigen::Vector3d> inliers;
  inliers.reserve(best_count);
  for(const auto &point:points)
    if(std::abs((point-best_origin).dot(best_normal))<band) inliers.push_back(point);
  auto frame=detect_square_frame(inliers,config);
  if(!frame || frame->partial) return std::nullopt;
  const auto ring=detect_circular_ring(inliers,config);
  if(ring && ring->has_consistent_angular_radius) return std::nullopt;
  return frame;
}
} // namespace

DepthFrameProposals detect_depth_frame_proposals(
    const Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic> &depth,
    const CameraIntrinsics &camera, const DetectorConfig &config) {
  if(depth.rows()<=0 || depth.cols()<=0 || depth.size()>1920*1080 ||
      !std::isfinite(camera.fx) || !std::isfinite(camera.fy) ||
      !std::isfinite(camera.cx) || !std::isfinite(camera.cy) ||
      camera.fx<=0. || camera.fy<=0. ||
      !std::isfinite(config.min_depth_m) || !std::isfinite(config.max_depth_m) ||
      config.min_depth_m<=0. || config.max_depth_m<=config.min_depth_m ||
      config.max_depth_m>20. || !std::isfinite(config.max_plane_rms_m) ||
      config.max_plane_rms_m<=0. ||
      !std::isfinite(config.expected_opening_width_m) ||
      !std::isfinite(config.expected_opening_height_m) ||
      config.expected_opening_width_m<=0. || config.expected_opening_height_m<=0.)
    throw std::invalid_argument("invalid depth proposal image, calibration or model");

  cv::Mat raw(depth.rows(),depth.cols(),CV_16UC1);
  for(int y=0;y<raw.rows;++y)for(int x=0;x<raw.cols;++x)
    raw.at<uint16_t>(y,x)=depth(y,x);
  const auto [points,pixels]=depth_to_point_cloud(depth,camera,
      config.min_depth_m,config.max_depth_m,3);
  DepthFrameProposals result;
  size_t regions=0;
  const cv::Mat kernel=cv::getStructuringElement(cv::MORPH_RECT,{7,7});
  // Overlapping depth layers find image-space holes even when their border is
  // split into small 3-D clusters. Morphology is used ONLY to propose regions.
  const int first_layer=static_cast<int>(std::ceil(config.min_depth_m/.25))+1;
  const int last_layer=static_cast<int>(std::floor(config.max_depth_m/.25));
  for(int layer=first_layer;layer<=last_layer;++layer) {
    const double distance=layer*.25;
    const double lo=std::max(config.min_depth_m,distance-.25);
    const double hi=std::min(config.max_depth_m,distance+.25);
    cv::Mat mask;
    cv::inRange(raw,cv::Scalar(std::floor(lo*1000.)+1),
        cv::Scalar(std::ceil(hi*1000.)-1),mask);
    cv::morphologyEx(mask,mask,cv::MORPH_CLOSE,kernel);
    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(mask,contours,hierarchy,cv::RETR_TREE,cv::CHAIN_APPROX_SIMPLE);
    for(size_t i=0;i<contours.size();++i) {
      int nesting=0;
      for(int parent=hierarchy[i][3];parent>=0;parent=hierarchy[parent][3]) ++nesting;
      if(nesting%2!=1) continue;
      const auto box=cv::boundingRect(contours[i]);
      const double area=cv::contourArea(contours[i]);
      const double width=box.width*distance/camera.fx;
      const double height=box.height*distance/camera.fy;
      if(area<500. || area<.65*box.area() ||
          width<=.5*config.expected_opening_width_m ||
          width>=1.5*config.expected_opening_width_m ||
          height<=.5*config.expected_opening_height_m ||
          height>=1.75*config.expected_opening_height_m) continue;
      if(++regions>kMaximumRegions) return {{},true};
      const int dx=std::max(8,static_cast<int>(box.width*.15));
      const int dy=std::max(8,static_cast<int>(box.height*.15));
      const int left=std::max(0,box.x-dx),right=std::min(raw.cols-1,box.x+box.width+dx);
      const int top=std::max(0,box.y-dy),bottom=std::min(raw.rows-1,box.y+box.height+dy);
      std::vector<Eigen::Vector3d> region;
      for(const auto &point:points) {
        const double u=camera.fx*point.x()/point.z()+camera.cx;
        const double v=camera.fy*point.y()/point.z()+camera.cy;
        if(u>=left && u<=right && v>=top && v<=bottom && point.z()>lo && point.z()<hi)
          region.push_back(point);
      }
      if(auto frame=fit_region(region,config)) result.candidates.push_back(*frame);
      if(result.candidates.size()>kMaximumCandidates) return {{},true};
    }
  }
  // Overlapping layers may propose the same aperture more than once. Keep one
  // measurement, not additional identity confirmations from the same image.
  std::stable_sort(result.candidates.begin(),result.candidates.end(),
      [](const auto&a,const auto&b){return a.quality>b.quality;});
  result.candidates=merge_depth_frame_proposals({},result);
  return result;
}

std::vector<Obstacle> merge_depth_frame_proposals(
    const std::vector<Obstacle> &existing, const DepthFrameProposals &supplement) {
  if(supplement.overflow) return existing;
  auto result=existing;
  for(const auto &candidate:supplement.candidates) {
    // The same-image layer proposals must agree before any is retained.
    // Rectangle width axes have arbitrary sign; gate normals do not.
    const bool ambiguous=std::any_of(supplement.candidates.begin(),
        supplement.candidates.end(),[&](const auto &other) {
      if(!same_location(candidate,other)) return false;
      return candidate.normal.normalized().dot(other.normal.normalized())<std::cos(.2) ||
          std::abs(candidate.axis_x.normalized().dot(other.axis_x.normalized()))<std::cos(.2);
    });
    if(ambiguous) continue;
    if(std::any_of(result.begin(),result.end(),[&](const auto&o){
      return !o.partial && same_location(o,candidate);})) continue;
    result.erase(std::remove_if(result.begin(),result.end(),[&](const auto&o){
      return o.partial && same_location(o,candidate);}),result.end());
    result.push_back(candidate);
  }
  std::stable_sort(result.begin(),result.end(),[](const auto&a,const auto&b){
    return a.center.z()<b.center.z();});
  return result;
}
} // namespace racing_perception_cpp
