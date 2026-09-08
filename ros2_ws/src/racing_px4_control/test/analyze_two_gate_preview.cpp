#include "racing_px4_control/two_gate_preview.hpp"
#include "racing_px4_control/forward_gate_preview_tracker.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <cmath>
#include <algorithm>
#include <chrono>
using namespace racing_px4_control;
int main(int argc,char** argv) {
  if(argc!=3 && argc!=4) return 2;
  std::ifstream in(argv[1]);std::string prefix=argv[2];
  PlannerObservation first;first.epoch=0;first.track_id=1;first.complete_frame=true;
  racing_planning::TrajectoryState start;double yaw,clear_time;
  for(auto& x:first.target)in>>x;for(auto& x:first.normal)in>>x;
  in>>yaw;for(auto& x:start.position)in>>x;in>>clear_time;
  if(!in)return 3;
  ForwardGatePreviewTracker tracker;std::optional<PlannerObservation> found;
  double source,now,confirmed_at=0.;std::size_t count;
  std::array<double,3> at_confirmation{};
  while(in>>source>>now>>count) {
    if(count>32)return 4;
    std::array<double,3> position;for(auto& x:position)in>>x;
    std::vector<PreviewDetection> batch(count);
    for(auto& d:batch) {
      in>>d.shape>>d.quality>>d.partial;
      for(auto& x:d.gate.target)in>>x;for(auto& x:d.gate.normal)in>>x;
      d.gate.complete_frame=!d.partial;
    }
    if(!in)return 5;
    tracker.observe(0,first.target,yaw,source,now,batch);
    if(!found && tracker.confirmed(now)) {found=tracker.confirmed(now);confirmed_at=now;at_confirmation=position;}
  }
  std::cout<<std::setprecision(17);
  if(!found) {std::cout<<"{\"confirmed\":false}\n";return 0;}
  auto next=*found;
  // Counterfactual geometry benchmark: both static gates are known before
  // departure. Resetting the numeric clock here is NOT replaying evidence.
  first.source_time_s=next.source_time_s=10.;
  PlannerCrossingPolicy p;p.allow_controller_aligned_trial=true;p.cross_track_feedback=true;
  p.maximum_speed_m_s=1.;p.maximum_acceleration_m_s2=1.5;p.post_distance_m=.8;p.maximum_duration_s=20.;
  auto pair=build_two_gate_preview({first,next},start,yaw,10.05,p);
  double remaining=0.;for(int i=0;i<3;++i)remaining+=(first.target[i]-at_confirmation[i])*(-first.normal[i]);
  std::cout<<"{\"confirmed\":true,\"first_confirmed_at\":"<<confirmed_at
    <<",\"seconds_before_first_completion\":"<<clear_time-confirmed_at
    <<",\"remaining_to_first_plane_m\":"<<remaining<<",\"preview_ready\":"<<(pair.witness?"true":"false")
    <<",\"reason\":\""<<pair.reason<<"\"";
  auto single=[&](const PlannerObservation& gate,const racing_planning::TrajectoryState& state) {
    ControllerCrossingEnvelope ref;ref.center=gate.target;
    for(int i=0;i<3;++i) {ref.direction[i]=-gate.normal[i];ref.terminal[i]=gate.target[i]-.8*gate.normal[i];}
    return build_planner_crossing(gate,state,yaw,gate.epoch,10.05,p,&ref);
  };
  auto a=single(first,start);PlannerCrossingResult b;
  racing_planning::TrajectoryState align_start,align_end;double alignment_duration=0.;
  if(a.witness) {
    align_start=a.witness->trajectory().realized_terminal_knot().translation;align_end=align_start;
    const double right_x=-std::sin(yaw),right_y=std::cos(yaw);
    const double lateral=(next.target[0]-align_start.position[0])*right_x+
      (next.target[1]-align_start.position[1])*right_y;
    align_end.position[0]+=lateral*right_x;align_end.position[1]+=lateral*right_y;
    align_end.position[2]=next.target[2];
    double distance=0.;for(int i=0;i<3;++i)distance+=std::pow(align_end.position[i]-align_start.position[i],2);
    distance=std::sqrt(distance);
    alignment_duration=std::max({1.875*distance/.8,std::sqrt(5.773502691896258*distance),std::cbrt(60.*distance/3.)});
    b=single(next,align_end);
  }
  if(pair.witness) {
    std::cout<<",\"joint_duration_s\":"<<pair.witness->trajectory().duration_s()<<",\"gate_speeds_m_s\":[";
    for(int i=0;i<2;++i) {
      auto v=pair.witness->trajectory().sample_at(pair.gate_times_s[i])->translation.velocity;
      if(i)std::cout<<",";std::cout<<std::hypot(v[0],v[1],v[2]);
    }
    std::cout<<"]";
    std::ofstream out(prefix+"_joint.csv");out<<"t,x,y,z,speed\n";
    const auto& path=pair.witness->trajectory();
    for(double t=0.;t<=path.duration_s();t+=.02) {
      auto s=path.sample_at(t);auto& v=s->translation.velocity;auto& q=s->translation.position;
      out<<t<<","<<q[0]<<","<<q[1]<<","<<q[2]<<","<<std::hypot(v[0],v[1],v[2])<<"\n";
    }
  }
  if(a.witness && b.witness) {
    std::cout<<",\"sequential_stop_align_no_search_duration_s\":"<<a.witness->trajectory().duration_s()+alignment_duration+b.witness->trajectory().duration_s();
    std::ofstream out(prefix+"_sequential.csv");out<<"t,x,y,z,speed\n";double offset=0.;
    for(const auto* w:{&*a.witness,&*b.witness}) {
      const auto& path=w->trajectory();
      for(double t=0.;t<=path.duration_s();t+=.02) {auto s=path.sample_at(t);auto& v=s->translation.velocity;auto& q=s->translation.position;
        out<<t+offset<<","<<q[0]<<","<<q[1]<<","<<q[2]<<","<<std::hypot(v[0],v[1],v[2])<<"\n";}
      offset+=path.duration_s();
      if(w==&*a.witness && alignment_duration>0.) {
        double d2=0.;for(int i=0;i<3;++i)d2+=std::pow(align_end.position[i]-align_start.position[i],2);
        for(double t=0.;t<=alignment_duration;t+=.02) {
          const double u=t/alignment_duration,f=u*u*u*(10.+u*(-15.+6.*u));
          const double speed=std::sqrt(d2)*30.*u*u*(1.-u)*(1.-u)/alignment_duration;
          out<<t+offset;
          for(int i=0;i<3;++i)out<<","<<align_start.position[i]+f*(align_end.position[i]-align_start.position[i]);
          out<<","<<speed<<"\n";
        }
        offset+=alignment_duration;
      }
    }
  } else std::cout<<",\"sequential_failure\":\""<<a.reason<<" / "<<b.reason<<"\"";
  if(argc==4) {
    std::ifstream seam_file(argv[3]);double prepare_time,seam_time,seam_yaw;
    racing_planning::TrajectoryState seam;
    seam_file>>prepare_time>>seam_time;
    for(auto& x:seam.position)seam_file>>x;
    for(auto& x:seam.velocity)seam_file>>x;
    for(auto& x:seam.acceleration)seam_file>>x;
    seam_file>>seam_yaw;if(!seam_file)return 6;
    const auto begin=std::chrono::steady_clock::now();
    auto suffix=build_forward_gate_preview(*found,seam,seam_yaw,prepare_time,p);
    const double compute_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
    const double age=seam_time-found->source_time_s;
    std::cout<<",\"recorded_tail_ready\":"<<(suffix.witness?"true":"false")
      <<",\"recorded_tail_reason\":\""<<suffix.reason<<"\""
      <<",\"recorded_tail_compute_ms\":"<<compute_ms
      <<",\"recorded_tail_lead_s\":"<<seam_time-prepare_time
      <<",\"recorded_tail_observation_age_at_seam_s\":"<<age
      <<",\"recorded_tail_observation_fresh_at_seam\":"<<(age>=0. && age<=p.maximum_age_s?"true":"false");
    if(suffix.witness) {
      const auto& path=suffix.witness->trajectory();
      std::cout<<",\"recorded_tail_duration_s\":"<<path.duration_s();
      std::ofstream out(prefix+"_recorded_tail.csv");out<<"t,x,y,z,speed\n";
      for(double t=0.;t<=path.duration_s();t+=.02) {
        const auto sample=path.sample_at(t);const auto& q=sample->translation.position;
        const auto& v=sample->translation.velocity;
        out<<t<<","<<q[0]<<","<<q[1]<<","<<q[2]<<","<<std::hypot(v[0],v[1],v[2])<<"\n";
      }
    }
  }
  std::cout<<"}\n";
}
