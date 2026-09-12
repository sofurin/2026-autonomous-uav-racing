#pragma once
#include <racing_interfaces/msg/gate_detection_array.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <vector>

namespace ir_preview {
using Batch=racing_interfaces::msg::GateDetectionArray;
using Gate=racing_interfaces::msg::GateDetection;
inline int64_t stamp(const Batch& b) {
  return int64_t(b.header.stamp.sec)*1000000000+b.header.stamp.nanosec;
}
inline bool strong_circle(const Gate& g) {
  const auto& p=g.pose.position;const auto& q=g.pose.orientation;
  for(double v:{p.x,p.y,p.z,q.x,q.y,q.z,q.w,double(g.geometry_confidence),
      double(g.detection_quality),double(g.measured_ring_radius_m),
      double(g.nominal_opening_radius_m),double(g.plane_rms_m)}) if(!std::isfinite(v))return false;
  return g.shape==Gate::SHAPE_CIRCLE && !g.is_partial && p.z>0 &&
    g.geometry_confidence>=.6 && g.geometry_confidence<=1 &&
    g.detection_quality>=.6 && g.detection_quality<=1 &&
    g.measured_ring_radius_m>0 && g.nominal_opening_radius_m>0 && g.plane_rms_m>=0 &&
    g.measured_outer_width_m==0 && g.measured_outer_height_m==0 &&
    g.nominal_opening_width_m==0 && g.nominal_opening_height_m==0 &&
    std::abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)<1e-5 &&
    1.-2.*(q.x*q.x+q.y*q.y)<-1e-6;
}
inline bool augmentable(const Batch& b) {
  return b.header.frame_id=="camera_depth_optical_frame" && b.is_full_frame &&
    !b.is_truncated && !(b.status_flags&Batch::STATUS_FLAG_INSUFFICIENT_DEPTH) &&
    (b.evaluated_shape_mask&Batch::EVALUATED_CIRCLE) &&
    b.source_image_width==848 && b.source_image_height==480 &&
    b.roi.x_offset==0 && b.roi.y_offset==0 && b.roi.width==848 && b.roi.height==480;
}
inline Batch merge(const Batch& baseline,const Batch& supplement) {
  auto result=baseline;
  // Supplemental arrays deliberately describe an incomplete list, never negative evidence.
  if(!augmentable(baseline) || baseline.header!=supplement.header ||
     supplement.source_image_width!=baseline.source_image_width ||
     supplement.source_image_height!=baseline.source_image_height ||
     !supplement.is_truncated || !(supplement.evaluated_shape_mask&Batch::EVALUATED_CIRCLE))return result;
  for(const auto& d:baseline.detections) {
    const auto& p=d.pose.position;if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))return result;
  }
  for(const auto& d:supplement.detections) {
    if(!strong_circle(d))continue;
    bool duplicate=false;
    for(size_t i=0;i<result.detections.size();++i) {
      const auto& p=result.detections[i].pose.position;const auto& c=d.pose.position;
      // Preserve baseline geometry/shape whenever a new fit is close to it.
      if(std::hypot(p.x-c.x,p.y-c.y,p.z-c.z)<=(i<baseline.detections.size()?.35:.25))duplicate=true;
    }
    if(duplicate)continue;
    if(result.detections.size()>=32){result.is_truncated=true;break;}
    result.detections.push_back(d);
  }
  return result;
}

// One delivery per original image. Only the preview stream waits; the original
// current-target guidance and detection topics remain independent of this join.
class FrameJoin {
 public:
  void reset(int64_t now) {base_.clear();extra_.clear();not_before_=now;last_base_=last_out_=-1;}
  void baseline(const Batch& b,int64_t now) {
    if(!valid(b,now) || stamp(b)<=last_base_)return;
    last_base_=stamp(b);base_[stamp(b)]={b,now};trim(base_);
  }
  void supplement(const Batch& b,int64_t now) {
    if(!valid(b,now) || stamp(b)<=last_out_)return;
    extra_.emplace(stamp(b),Pending{b,now});trim(extra_);
  }
  std::vector<Batch> drain(int64_t now) {
    std::vector<Batch> out;
    while(!base_.empty()) {
      auto it=base_.begin();auto& p=it->second;const auto t=it->first;
      auto e=extra_.find(t);
      if(now<p.arrival || now<t || now-t>150000000) {base_.erase(it);continue;}
      if(augmentable(p.batch) && e==extra_.end() && now-p.arrival<20000000 && now-t<140000000)break;
      const bool on_time=e!=extra_.end() && e->second.arrival<=p.arrival+20000000;
      out.push_back(on_time?merge(p.batch,e->second.batch):p.batch);last_out_=t;
      base_.erase(it);extra_.erase(extra_.begin(),extra_.upper_bound(t));
    }
    while(!extra_.empty() && now-extra_.begin()->first>150000000)extra_.erase(extra_.begin());
    return out;
  }
 private:
  struct Pending {Batch batch;int64_t arrival;};
  std::map<int64_t,Pending> base_;std::map<int64_t,Pending> extra_;
  int64_t not_before_{-1},last_base_{-1},last_out_{-1};
  bool valid(const Batch& b,int64_t now)const {
    auto t=stamp(b);return b.header.stamp.sec>=0 && b.header.stamp.nanosec<1000000000 &&
      t>not_before_ && t>0 && t<=now && now-t<=150000000;
  }
  template<class T> static void trim(T& m){while(m.size()>8)m.erase(m.begin());}
};
}
