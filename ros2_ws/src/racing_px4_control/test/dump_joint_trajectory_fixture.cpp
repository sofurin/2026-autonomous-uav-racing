#include <racing_planning/global_spline_minimum_jerk_candidate.hpp>
#include <racing_planning/canonical_content_id.hpp>
#include <iostream>
#include <iomanip>
int main() {
  std::cout<<std::setprecision(17)<<std::showpoint<<"[";
  for(int n=1;n<=3;++n) {
    racing_planning::MinimumJerkCandidateRequest r;
    r.start.translation.position={0.,-.2,1.};r.terminal.translation.position={2.*n+1.,-.2,1.};
    for(int i=0;i<n;++i)r.interior_positions_m.push_back({2.+2.*i,-.2,1.});
    r.interior_yaw_states.resize(n);r.piece_durations_s={5.,3.,3.};
    r.piece_durations_s.resize(n);r.piece_durations_s.push_back(4.);
    const auto result=racing_planning::build_uncertified_global_spline_minimum_jerk_candidate(r);
    if(!result.candidate)return 1;
    const auto& path=result.candidate->trajectory();auto id=racing_planning::compute_global_trajectory_content_id(path);
    if(!id)return 2;
    if(n>1)std::cout<<",";
    std::cout<<"{\"spline_version\":1,\"trajectory_content_id_sha256\":\""<<id->hex()
      <<"\",\"representation_profile_id\":\""<<path.representation_profile_id()<<"\",\"piece_durations_s\":[";
    for(int i=0;i<=n;++i){if(i)std::cout<<",";std::cout<<r.piece_durations_s[i];}
    std::cout<<"],\"spline_translation_controls\":[";
    bool first=true;
    for(const auto& p:path.translation_control_points_m()) {
      if(!first)std::cout<<",";first=false;
      std::cout<<"{\"x\":"<<p[0]<<",\"y\":"<<p[1]<<",\"z\":"<<p[2]<<"}";
    }
    std::cout<<"],\"spline_yaw_controls\":[";
    first=true;for(double y:path.yaw_control_points_rad()){if(!first)std::cout<<",";first=false;std::cout<<y;}
    std::cout<<"]}";
  }
  std::cout<<"]\n";
}
