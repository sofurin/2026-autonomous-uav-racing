#pragma once
#include "racing_px4_control/planner_crossing.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
namespace racing_px4_control {
inline bool inside_nominal_gate_region(const PlannerObservation& o,const std::array<double,3>& point) {
  using V=Eigen::Vector3d;
  if(!o.measured_center || o.polygon.size()<3 || o.polygon.size()>32)return false;
  const V center(o.measured_center->data()),n(o.normal.data()),p(point.data());
  if(!center.allFinite() || !p.allFinite() || !n.allFinite() || std::abs(n.norm()-1.)>1e-6 ||
     std::abs((p-center).dot(n))>1e-5)return false;
  double area=0.;
  for(std::size_t i=0;i<o.polygon.size();++i) {
    const V a(o.polygon[i].data()),b(o.polygon[(i+1)%o.polygon.size()].data());
    if(!a.allFinite() || !b.allFinite() || std::abs((a-center).dot(n))>1e-5 || (b-a).norm()<1e-8)return false;
    area+=(a-center).cross(b-center).dot(n);
  }
  if(!std::isfinite(area) || std::abs(area)<1e-8)return false;
  const double sign=area>0.?1.:-1.;
  for(std::size_t i=0;i<o.polygon.size();++i) {
    const V a(o.polygon[i].data()),edge=V(o.polygon[(i+1)%o.polygon.size()].data())-a;
    if(sign*edge.cross(p-a).dot(n)<-1e-9)return false;
    for(const auto& vertex:o.polygon)
      if(sign*edge.cross(V(vertex.data())-a).dot(n)<-1e-9)return false;
  }
  return true;
}
inline bool anchor_first_gate_geometry(PlannerObservation& o) {
  if(!o.complete_frame || !o.measured_center || o.polygon.empty() || !inside_nominal_gate_region(o,o.polygon.front()))return false;
  // Identity is the measured plane center, which need not lie in a clipped feasible region.
  // Crossing admission checks the selected point against that region separately.
  o.target=*o.measured_center;return true;
}
inline std::optional<std::array<double,3>> controller_trial_gate_target(
    const PlannerObservation& o,const ControllerCrossingEnvelope& reference) {
  using V=Eigen::Vector3d;
  if(!o.complete_frame || !o.measured_center)return {};
  const V c(o.measured_center->data()),r(reference.center.data()),n(o.normal.data());
  if(!c.allFinite() || !r.allFinite() || !n.allFinite() || std::abs(n.norm()-1.)>1e-6 || (c-r).norm()>.10)return {};
  const V p=r-n*(r-c).dot(n);const std::array<double,3> point{p.x(),p.y(),p.z()};
  if(!inside_nominal_gate_region(o,point))return {};
  return point;
}
struct GateViewIntrinsics { double width,height,fx,fy,cx,cy; };
struct GateViewApproach {
  Eigen::Vector3d normal_optical;
  Eigen::Vector3d measured_center_offset_optical;
};
inline std::optional<double> rectangle_view_standoff(const GateViewIntrinsics& k,
    double width,double height,const Eigen::Matrix3d& rotation,double tracking,
    std::optional<GateViewApproach> approach=std::nullopt) {
  for(double x:{k.width,k.height,k.fx,k.fy,width,height})if(!std::isfinite(x) || x<=0.)return {};
  if(!std::isfinite(k.cx) || !std::isfinite(k.cy) || !std::isfinite(tracking) || tracking<0. || tracking>.4 ||
     !rotation.allFinite() || (rotation.transpose()*rotation-Eigen::Matrix3d::Identity()).norm()>1e-6 ||
     std::abs(rotation.determinant()-1.)>1e-6)return {};
  const double left=(k.cx-24.)/k.fx,right=(k.width-1.-k.cx-24.)/k.fx;
  const double top=(k.cy-24.)/k.fy,bottom=(k.height-1.-k.cy-24.)/k.fy;
  if(std::min({left,right,top,bottom})<=0.)return {};
  // The approach ends on the horizontal projection of the gate normal,
  // at gate height, while keeping the aircraft yaw. Account for the resulting
  // off-axis gate center; optical depth alone understates side-frame clipping.
  Eigen::Vector3d normal=approach ? approach->normal_optical : rotation.col(2).eval();
  const Eigen::Vector3d offset=approach ? approach->measured_center_offset_optical : Eigen::Vector3d::Zero().eval();
  if(!normal.allFinite() || std::abs(normal.norm()-1.)>1e-6 || !offset.allFinite())return {};
  if(normal.z()>0.)normal=-normal;
  const double horizontal_squared=normal.x()*normal.x()+normal.z()*normal.z();
  if(horizontal_squared<1e-6)return {};
  const Eigen::Vector3d ray=-Eigen::Vector3d(normal.x(),0.,normal.z())/horizontal_squared;
  const double dr=right*ray.z()-ray.x(),dl=left*ray.z()+ray.x();
  const double dt=top*ray.z(),db=bottom*ray.z();
  if(std::min({dr,dl,dt,db})<=1e-6)return {};
  double distance=.9;
  for(double x:{-.5,.5})for(double y:{-.5,.5}) {
    const Eigen::Vector3d corner=offset+rotation*Eigen::Vector3d(x*width,y*height,0.);
    distance=std::max({distance,(corner.x()+tracking+right*(tracking-corner.z()))/dr,
      (-corner.x()+tracking+left*(tracking-corner.z()))/dl,
      (corner.y()+tracking+bottom*(tracking-corner.z()))/db,
      (-corner.y()+tracking+top*(tracking-corner.z()))/dt});
  }
  return std::isfinite(distance) ? std::optional<double>(distance) : std::nullopt;
}
}
