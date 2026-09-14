#pragma once
#include <racing_planning/global_quintic_bspline_trajectory.hpp>
#include <algorithm>
#include <array>
#include <optional>
#include <vector>

namespace racing_px4_control {
namespace planner_refinement_detail {
template<std::size_t N>
void insert(double u,std::vector<double>& knots,std::vector<std::array<double,N>>& p) {
  constexpr std::size_t degree=5;
  const std::size_t k=std::upper_bound(knots.begin(),knots.end(),u)-knots.begin()-1;
  const std::size_t s=std::count(knots.begin(),knots.end(),u);
  std::vector<std::array<double,N>> q(p.size()+1);
  for(std::size_t i=0;i<=k-degree;++i) q[i]=p[i];
  for(std::size_t i=k-s;i<p.size();++i) q[i+1]=p[i];
  for(std::size_t i=k-degree+1;i<=k-s;++i) {
    const double a=(u-knots[i])/(knots[i+degree]-knots[i]);
    for(std::size_t j=0;j<N;++j) q[i][j]=(1.-a)*p[i-1][j]+a*p[i][j];
  }
  knots.insert(knots.begin()+k+1,u);p=std::move(q);
}
}
// Knot insertion preserves the curve; shorter spans tighten control-hull
// bounds. The factory reconstructs its derivative fields, which are checked
// by the existing continuous certifier before use.
inline std::optional<racing_planning::GlobalQuinticBsplineTrajectory> refine_planner_spline(
  const racing_planning::GlobalQuinticBsplineTrajectory& original,int subdivisions=4)
{
  if(original.piece_count()>4 || subdivisions<2 || subdivisions>8) return std::nullopt;
  auto p=original.translation_control_points_m();
  std::vector<std::array<double,1>> yaw;
  for(double x:original.yaw_control_points_rad()) yaw.push_back({x});
  std::vector<double> tk(6,0.),yk(6,0.),breaks{0.};
  for(std::size_t i=1;i<original.piece_count();++i) {
    tk.push_back(original.break_time_s(i));
    yk.insert(yk.end(),3,original.break_time_s(i));
  }
  tk.insert(tk.end(),6,original.duration_s());yk.insert(yk.end(),6,original.duration_s());
  for(std::size_t i=0;i<original.piece_count();++i) {
    const double a=original.break_time_s(i),b=original.break_time_s(i+1);
    for(int j=1;j<subdivisions;++j) {
      const double u=a+(b-a)*(double(j)/subdivisions);breaks.push_back(u);
      planner_refinement_detail::insert(u,tk,p);
      for(int count=0;count<3;++count) planner_refinement_detail::insert(u,yk,yaw);
    }
    breaks.push_back(b);
  }
  std::vector<double> angles;for(const auto& x:yaw) angles.push_back(x[0]);
  auto result=racing_planning::GlobalQuinticBsplineTrajectory::create(breaks,p,angles);
  return std::move(result.trajectory);
}
}
