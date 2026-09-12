// Offline driver: link the actual production tracker and frame adapter.
#include "racing_px4_control/forward_gate_preview_tracker.hpp"
#include "racing_px4_control/planner_frame_adapter.hpp"
#include <iostream>
#include <iomanip>
#include <stdexcept>
using namespace racing_px4_control;
int main() {
  try {
    PlannerFrameAdapter frame(Eigen::Vector3d::Zero(),Eigen::Quaterniond::Identity());
    ForwardGatePreviewTracker baseline,combined;
    char type;
    std::cout<<std::setprecision(17);
    while(std::cin>>type) {
      if(type=='R') {double t;std::cin>>t;frame.clear();baseline.reset(t);combined.reset(t);}
      else if(type=='P') {PlannerFrameAdapter::LocalPose p;std::cin>>p.t>>p.p.x()>>p.p.y()>>p.p.z()>>p.yaw;frame.add_local(p);}
      else if(type=='F') {
        unsigned id,epoch,shape,count;double source,now,yaw;std::array<double,3> center;
        std::cin>>id>>source>>now>>epoch>>shape>>yaw>>center[0]>>center[1]>>center[2]>>count;
        if(count>64)throw std::runtime_error("oversized batch");
        const auto transform=frame.optical_at(source);
        std::vector<PreviewDetection> b,c;
        for(unsigned i=0;i<count;++i) {
          unsigned extra;PreviewDetection d;Eigen::Vector3d p,n;
          std::cin>>extra>>d.shape>>d.quality>>d.partial>>p.x()>>p.y()>>p.z()>>n.x()>>n.y()>>n.z();
          if(!transform)continue;
          p=transform->point(p);n=transform->rotation*n;
          d.gate.target={p.x(),p.y(),p.z()};d.gate.normal={n.x(),n.y(),n.z()};
          d.gate.complete_frame=!d.partial;d.gate.source_time_s=source;
          c.push_back(d);if(!extra)b.push_back(d);
        }
        if(transform) {baseline.observe(epoch,center,yaw,source,now,b,shape);combined.observe(epoch,center,yaw,source,now,c,shape);}
        auto emit=[&](const auto& o){std::cout<<' '<<bool(o);if(o)std::cout<<' '<<o->source_time_s<<' '<<o->target[0]<<' '<<o->target[1]<<' '<<o->target[2];else std::cout<<" -1 0 0 0";};
        std::cout<<id<<' '<<source<<' '<<now<<' '<<bool(transform);
        emit(baseline.approach_candidate(now));emit(baseline.confirmed(now));
        emit(combined.approach_candidate(now));emit(combined.confirmed(now));std::cout<<'\n';
      } else throw std::runtime_error("unknown input event");
      if(!std::cin)throw std::runtime_error("malformed input event");
    }
    if(!std::cin.eof())throw std::runtime_error("input failure");
  } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
