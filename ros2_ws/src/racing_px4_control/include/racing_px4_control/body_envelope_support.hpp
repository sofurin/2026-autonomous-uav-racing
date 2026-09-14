#pragma once
#include "racing_px4_control/planner_crossing.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
namespace racing_px4_control {
inline bool valid_body_envelope_policy(const PlannerCrossingPolicy& p) {
  if(!p.aperture_body_envelope)return true;
  if(!p.independent_aperture || !std::isfinite(p.body_attitude_error_rad) ||
     p.body_attitude_error_rad<0. || p.body_attitude_error_rad>.3 ||
     !std::isfinite(p.gate_half_thickness_m) || p.gate_half_thickness_m<0. || p.gate_half_thickness_m>.5)return false;
  for(double x:p.body_dimensions_m)if(!std::isfinite(x) || x<=0. || x>2.)return false;
  for(double x:p.body_center_offset_m)if(!std::isfinite(x) || std::abs(x)>1.)return false;
  return true;
}
// Exact support over eight box corners and an SO(3) ball about level FRD/NED
// heading. The configured residual is a conditional assumption, not calibration.
inline double body_box_support(const PlannerCrossingPolicy& p,const Eigen::Vector3d& axis,
    double yaw,double rotation_ball_rad) {
  if(!valid_body_envelope_policy(p) || !axis.allFinite() || std::abs(axis.norm()-1.)>1e-6 ||
     !std::isfinite(yaw) || !std::isfinite(rotation_ball_rad) || rotation_ball_rad<0. || rotation_ball_rad>std::acos(-1.))
    return std::numeric_limits<double>::infinity();
  const Eigen::Matrix3d rotation=Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  double best=-std::numeric_limits<double>::infinity();
  for(int mask=0;mask<8;++mask) {
    Eigen::Vector3d corner;
    for(int k=0;k<3;++k)corner[k]=p.body_center_offset_m[k]+((mask>>k)&1? .5:-.5)*p.body_dimensions_m[k];
    const Eigen::Vector3d point=rotation*corner;const double radius=point.norm();
    const double angle=radius>0.?std::acos(std::clamp(axis.dot(point)/radius,-1.,1.)):0.;
    best=std::max(best,radius*std::cos(std::max(0.,angle-rotation_ball_rad)));
  }
  return best;
}
}
