#include "racing_planning_ros/conditional_region_overlap.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace racing_planning_ros {
namespace {
using Point=std::array<double,2>;
Point subtract(Point a,Point b) {return {a[0]-b[0],a[1]-b[1]};}
double cross(Point a,Point b) {return a[0]*b[1]-a[1]*b[0];}
double dot(Point a,Point b) {return a[0]*b[0]+a[1]*b[1];}
bool finite(Point p) {return std::isfinite(p[0]) && std::isfinite(p[1]);}
double area(const std::vector<Point> & p) {
  double sum=0.;
  for(size_t i=1;i+1<p.size();++i)
    sum+=cross(subtract(p[i],p[0]),subtract(p[i+1],p[0]));
  return sum*.5;
}
struct Constraint {Point inward; double bound;};
}

ConditionalRegionOverlap intersect_conditional_regions(
    const std::vector<ConditionalPlaneRegion> & regions) {
  if(regions.empty() || regions.size()>2 || regions.front().vertices.empty()) return {};
  const Point origin=regions.front().vertices.front();
  if(!finite(origin)) return {};
  std::vector<std::vector<Point>> local;
  double scale=1.;
  for(const auto & region:regions) {
    if(region.vertices.size()<3 || region.vertices.size()>32 ||
        !std::isfinite(region.additional_error_m) || region.additional_error_m<0.) return {};
    scale=std::max(scale,region.additional_error_m);
    std::vector<Point> p;
    for(auto v:region.vertices) {
      if(!finite(v)) return {};
      // Include original magnitude in the roundoff guard for subtraction.
      scale=std::max({scale,std::abs(v[0]),std::abs(v[1])});
      v=subtract(v,origin);if(!finite(v)) return {};
      p.push_back(v);
    }
    const double a=area(p);
    if(!std::isfinite(a) || std::abs(a)<=1e-12) return {};
    if(a<0.) std::reverse(p.begin(),p.end());
    local.push_back(std::move(p));
  }
  const double guard=128.*std::numeric_limits<double>::epsilon()*scale;
  std::vector<Constraint> constraints;
  for(size_t k=0;k<local.size();++k) {
    const auto & p=local[k];
    for(size_t i=0;i<p.size();++i) {
      const Point e=subtract(p[(i+1)%p.size()],p[i]);
      const double length=std::hypot(e[0],e[1]);
      if(!std::isfinite(length) || length<=guard) return {};
      const Point n{-e[1]/length,e[0]/length};
      const double b=dot(n,p[i]);
      for(auto v:p) if(dot(n,v)-b < -guard) return {};
      const double bound=b+regions[k].additional_error_m+guard;
      if(!std::isfinite(bound)) return {};
      constraints.push_back({n,bound});
    }
  }
  auto polygon=local.front();
  for(const auto & c:constraints) {
    if(polygon.size()<3) return {ConditionalRegionStatus::Empty,{},0.};
    std::vector<Point> clipped;
    for(size_t i=0;i<polygon.size();++i) {
      const auto a=polygon[i],b=polygon[(i+1)%polygon.size()];
      const double da=dot(c.inward,a)-c.bound,db=dot(c.inward,b)-c.bound;
      if(da>=0.) clipped.push_back(a);
      if((da>=0.)!=(db>=0.)) {
        const double t=da/(da-db);
        const Point v{a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1])};
        if(!finite(v)) return {};
        clipped.push_back(v);
      }
    }
    polygon=std::move(clipped);
  }
  const double a=std::abs(area(polygon));
  if(!std::isfinite(a)) return {};
  if(polygon.size()<3 || a<=1e-12) return {ConditionalRegionStatus::Empty,{},0.};
  for(auto & v:polygon) {v[0]+=origin[0];v[1]+=origin[1];if(!finite(v)) return {};}
  return {ConditionalRegionStatus::Nonempty,std::move(polygon),a};
}
} // namespace racing_planning_ros
