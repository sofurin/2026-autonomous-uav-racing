#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <deque>
#include <cstdint>
#include <optional>

namespace racing_px4_control {
// Reconstruct the source optical observation, then apply the SAME optical
// right/down/forward convention as the legacy controller. This adapter is for
// controller-aligned trials, not a gravity-aligned free-space map transform.
// Explicit physical_* methods additionally require source-time PX4 body-FRD attitude.
// Histories use sensor sample times on the ROS/IMU clock, never receipts.
class PlannerFrameAdapter {
public:
  struct Pose { double t; Eigen::Vector3d p; Eigen::Quaterniond q; };
  struct Attitude { double t; Eigen::Quaterniond q; };
  struct LocalPose { double t; Eigen::Vector3d p; double yaw; };
  struct Transform {
    Eigen::Matrix3d rotation;
    Eigen::Vector3d translation;
    Eigen::Vector3d point(const Eigen::Vector3d & p) const { return rotation*p+translation; }
  };
  PlannerFrameAdapter(Eigen::Vector3d camera_translation, Eigen::Quaterniond camera_rotation)
    : camera_translation_(std::move(camera_translation)),camera_rotation_(std::move(camera_rotation)) {}
  void clear() { vio_.clear();local_.clear();attitude_.clear();++generation_; }
  std::uint64_t generation() const { return generation_; }
  void add_vio(Pose p) {
    if (!std::isfinite(p.t) || !p.p.allFinite() || !p.q.coeffs().allFinite() ||
        std::abs(p.q.norm()-1.)>1e-5) { clear(); return; }
    p.q.normalize(); append(vio_,std::move(p));
  }
  void add_local(LocalPose p) {
    if (!std::isfinite(p.t) || !p.p.allFinite() || !std::isfinite(p.yaw)) { clear(); return; }
    append(local_,std::move(p));
  }
  void add_attitude(Attitude p) {
    if (!std::isfinite(p.t) || !p.q.coeffs().allFinite() || std::abs(p.q.norm()-1.)>1e-5) {
      clear(); return;
    }
    p.q.normalize();append(attitude_,std::move(p));
  }
  // PX4 q maps body FRD into its local frame. Camera extrinsics use the VIO
  // IMU FLU convention, as in odom_bridge. The IMU origins must be aligned;
  // this algebra does not establish a physical calibration or uncertainty bound.
  std::optional<Transform> physical_optical_at(double t) const {
    if(!valid_extrinsic() || !std::isfinite(t))return {};
    const auto l=bracket(local_,t),a=bracket(attitude_,t);if(!l || !a)return {};
    const auto& l0=local_[*l];const auto& l1=local_[*l+1];
    const auto& a0=attitude_[*a];const auto& a1=attitude_[*a+1];
    const double u=(t-l0.t)/(l1.t-l0.t),v=(t-a0.t)/(a1.t-a0.t);
    const Eigen::Matrix3d body_flip=Eigen::Vector3d(1.,-1.,-1.).asDiagonal();
    const Eigen::Matrix3d local_from_imu=a0.q.slerp(v,a1.q).toRotationMatrix()*body_flip;
    Transform result;
    result.rotation=local_from_imu*camera_rotation_.normalized().toRotationMatrix();
    result.translation=(1.-u)*l0.p+u*l1.p+local_from_imu*camera_translation_;
    return result;
  }
  std::optional<Transform> physical_at(double t) const {
    const auto optical=physical_optical_at(t);if(!optical)return {};
    const auto v=bracket(vio_,t);if(!v)return {};
    const auto& a=vio_[*v];const auto& b=vio_[*v+1];const double u=(t-a.t)/(b.t-a.t);
    const auto q=a.q.slerp(u,b.q);
    const Eigen::Vector3d camera=(1.-u)*a.p+u*b.p+q*camera_translation_;
    Transform result;
    result.rotation=optical->rotation*(q*camera_rotation_.normalized()).toRotationMatrix().transpose();
    result.translation=optical->translation-result.rotation*camera;
    return result;
  }
  // Raw camera detections have not been transformed through VIO. Use the
  // source-time local history directly, with the controller's optical axes.
  std::optional<Transform> optical_at(double t) const {
    if(!std::isfinite(t)) return {};
    const auto index=bracket(local_,t);if(!index)return {};
    const auto& a=local_[*index];const auto& b=local_[*index+1];
    const double u=(t-a.t)/(b.t-a.t);
    const double yaw=a.yaw+u*std::remainder(b.yaw-a.yaw,2.*std::acos(-1.));
    Transform result;
    result.rotation << -std::sin(yaw),0.,std::cos(yaw),
      std::cos(yaw),0.,std::sin(yaw),0.,1.,0.;
    result.translation=(1.-u)*a.p+u*b.p;
    return result;
  }
  std::optional<Transform> at(double t) const {
    if (!std::isfinite(t) || !camera_translation_.allFinite() ||
        !camera_rotation_.coeffs().allFinite() || std::abs(camera_rotation_.norm()-1.)>1e-5)
      return std::nullopt;
    const auto a=bracket(vio_,t),b=bracket(local_,t);
    if (!a || !b) return std::nullopt;
    const auto & v0=vio_[*a], & v1=vio_[*a+1];
    const auto & l0=local_[*b], & l1=local_[*b+1];
    const double av=(t-v0.t)/(v1.t-v0.t),al=(t-l0.t)/(l1.t-l0.t);
    const Eigen::Quaterniond q=v0.q.slerp(av,v1.q);
    const Eigen::Vector3d camera=(1.-av)*v0.p+av*v1.p+q*camera_translation_;
    const Eigen::Matrix3d world_camera=(q*camera_rotation_.normalized()).toRotationMatrix();
    const double yaw=l0.yaw+al*std::remainder(l1.yaw-l0.yaw,2.*std::acos(-1.));
    Eigen::Matrix3d local_optical;
    local_optical << -std::sin(yaw),0.,std::cos(yaw),
      std::cos(yaw),0.,std::sin(yaw),0.,1.,0.;
    Transform result;
    result.rotation=local_optical*world_camera.transpose();
    result.translation=(1.-al)*l0.p+al*l1.p-result.rotation*camera;
    return result;
  }
private:
  bool valid_extrinsic() const {
    return camera_translation_.allFinite() && camera_rotation_.coeffs().allFinite() &&
      std::abs(camera_rotation_.norm()-1.)<=1e-5;
  }
  template<class T> void append(std::deque<T> & history,T p) {
    if (!history.empty() && p.t<=history.back().t) { clear(); }
    history.push_back(std::move(p));
    while(history.size()>300 || history.back().t-history.front().t>1.) history.pop_front();
  }
  template<class T> static std::optional<std::size_t> bracket(const std::deque<T>& h,double t) {
    if(h.size()<2 || t<h.front().t || t>h.back().t) return std::nullopt;
    auto upper=std::lower_bound(h.begin()+1,h.end(),t,[](const T& p,double x){return p.t<x;});
    if(upper==h.end() || upper->t-(upper-1)->t>.06) return std::nullopt;
    return static_cast<std::size_t>(upper-h.begin()-1);
  }
  Eigen::Vector3d camera_translation_;
  Eigen::Quaterniond camera_rotation_;
  std::deque<Pose> vio_;
  std::deque<LocalPose> local_;
  std::deque<Attitude> attitude_;
  std::uint64_t generation_{};
};
}
