// Replay recorded diagnostic messages against their exact depth/pose events.
// No ROS node or publishers. Input layout is documented in frame_recovery_preview.md.
#include "racing_planning_ros/frame_recovery_preview.hpp"
#include "racing_planning_ros/openvins_event_state_parser.hpp"
#include "racing_perception_cpp/obs_detector.hpp"
#include <fstream>
#include <iostream>
#include <iomanip>
#include <map>
#include <sstream>

using namespace racing_planning_ros;
using namespace racing_perception_cpp;
using D=racing_interfaces::msg::FrameBoundaryDiagnostic;

static builtin_interfaces::msg::Time stamp(uint64_t value) {
  builtin_interfaces::msg::Time result;
  result.sec=value/1000000000; result.nanosec=value%1000000000;
  return result;
}

int main(int argc,char **argv) {
  if (argc<4 || argc>7) return 2;
  std::ofstream pose_output;
  if (argc>=5) {
    pose_output.open(argv[4]);
    if (!pose_output) return 15;
    pose_output<<std::setprecision(17)
      <<"index,source_ns,pose_source_ns,available_ns,px,py,pz,qx,qy,qz,qw\n";
  }
  const std::string root=argv[1], label=argv[2];
  std::map<uint64_t,D> diagnostics;
  std::ifstream messages(argv[3]);
  std::string line;
  while (std::getline(messages,line)) {
    std::istringstream row(line); D d;
    uint64_t source,published,pose;
    unsigned status,valid,only,sides,unknown,contact,view;
    row>>source>>published>>pose>>d.source_frame_index>>d.source_instance>>d.scope_generation
       >>valid>>d.target_epoch>>d.world_epoch>>d.hypothesis_id>>only>>status>>d.observation_count
       >>sides>>unknown>>contact>>view>>d.max_source_age_s
       >>d.header.frame_id>>d.world_frame>>d.calibration_id;
    if (!row || status>255 || valid>1 || only>1 || sides>255 || unknown>255 || contact>255 || view>255) return 3;
    d.source_stamp=stamp(source); d.header.stamp=stamp(published); d.pose_stamp=stamp(pose);
    d.target_epoch_valid=valid; d.diagnostic_only=only; d.status=status;
    d.supported_side_mask=sides; d.unknown_side_mask=unknown;
    d.image_contact_mask=contact; d.view_requirement=view;
    if (source) diagnostics[source]=d;
  }
  if (diagnostics.empty()) return 3;
  OpenVinsEventStateParserConfig config;
  std::ifstream calibration(root+"/boundary_tracking_calibration.txt");
  auto &t=config.imu_from_camera_depth_optical.translation;
  auto &q=config.imu_from_camera_depth_optical.rotation;
  calibration>>config.camera_to_imu_offset_s>>config.maximum_bracket_gap_s
      >>config.transform_translation_uncertainty_m>>config.transform_rotation_uncertainty_rad
      >>t.x>>t.y>>t.z>>q.x>>q.y>>q.z>>q.w>>config.calibration_id;
  if (!calibration) return 4;
  config.maximum_buffered_odometry_samples=128;
  OpenVinsEventStateParser parser(config);
  OpenVinsEventStateParser history_parser(config);
  struct Odom { uint64_t source,received; nav_msgs::msg::Odometry message; };
  std::vector<Odom> odometry;
  std::ifstream poses(argc>=7 ? argv[6] : root+"/boundary_tracking_"+label+"_odom.txt");
  Odom o; auto &p=o.message.pose.pose.position; auto &r=o.message.pose.pose.orientation;
  while (poses>>o.source>>o.received>>p.x>>p.y>>p.z>>r.x>>r.y>>r.z>>r.w
             >>o.message.header.frame_id>>o.message.child_frame_id) {
    o.message.header.stamp=stamp(o.source); odometry.push_back(o);
  }
  if (odometry.empty()) return 5;
  std::ifstream frames(argc>=6 ? argv[5] : root+"/boundary_tracking_"+label+"_frames.txt");
  uint64_t source,received,boundary; uint32_t index,epoch;
  std::string camera_frame; size_t next_odom=0, count=0;
  uint64_t pose_available_ns=0, history_frame_index=0;
  std::cout<<std::setprecision(17)
           <<"index,source_ns,diagnostic_status,view,status,preferred,candidate,projection_valid,retains_support,gain_lower_px,gain_upper_px\n";
  while (frames>>index>>source>>received>>epoch>>boundary>>camera_frame) {
    const long double query=source+static_cast<long double>(config.camera_to_imu_offset_s)*1e9L;
    while (next_odom<odometry.size() && (next_odom==0 || odometry[next_odom-1].source<query)) {
      const auto &item=odometry[next_odom++];
      if (parser.ingest_openvins_odometry(item.message)!=OpenVinsOdometryIngestStatus::Accepted) return 6;
      if (pose_output.is_open() && history_parser.ingest_openvins_odometry(item.message)!=OpenVinsOdometryIngestStatus::Accepted) return 6;
      pose_available_ns=std::max(pose_available_ns,item.received);
    }
    if (pose_output.is_open()) {
      std_msgs::msg::Header header; header.stamp=stamp(source); header.frame_id=camera_frame;
      // Independent chronological counter: original fixture identifiers may
      // be nonmonotonic when an older prefix is added. Do not mix this counter
      // with the diagnostic's admitted-image counter below.
      const auto state=history_parser.try_make_event_state(header,++history_frame_index);
      if (!state.accepted()) return 8;
      const auto &pose=state.event_state->global_from_camera().target_from_source;
      if (pose.header.stamp!=header.stamp || pose.child_frame_id!=camera_frame || pose.header.frame_id!="global") return 9;
      const auto &position=pose.transform.translation; const auto &rotation=pose.transform.rotation;
      pose_output<<index<<','<<source<<','<<frame_recovery_detail::stamp_ns(pose.header.stamp)<<','
        <<std::max(received,pose_available_ns)<<','<<position.x<<','<<position.y<<','<<position.z<<','
        <<rotation.x<<','<<rotation.y<<','<<rotation.z<<','<<rotation.w<<'\n';
      if (!pose_output) return 15;
    }
    const auto found=diagnostics.find(source);
    if (found==diagnostics.end()) {
      if (pose_output.is_open()) continue;
      return 7;
    }
    const auto &d=found->second;
    FrameRecoveryGeometry g;
    g.scope={{epoch,1,camera_frame,"global",config.calibration_id},d.source_instance,d.scope_generation};
    g.source_ns=g.pose_source_ns=source; g.source_frame_index=d.source_frame_index;
    g.hypothesis_id=d.hypothesis_id;
    g.point_error_m=.02; g.rotation_error_rad=config.transform_rotation_uncertainty_rad;
    if (d.status==D::STATUS_OBSERVED) {
      std_msgs::msg::Header header; header.stamp=stamp(source); header.frame_id=camera_frame;
      const auto state=parser.try_make_event_state(header,d.source_frame_index);
      if (!state.accepted()) return 8;
      const auto &pose=state.event_state->global_from_camera().target_from_source;
      if (pose.header.stamp!=header.stamp || pose.child_frame_id!=camera_frame || pose.header.frame_id!="global") return 9;
      const auto &rotation=pose.transform.rotation;
      g.world_from_camera={rotation.w,rotation.x,rotation.y,rotation.z};
      std::ifstream depth_file(root+"/second_gate_audit/"+label+"/"+std::to_string(index)+".bin",std::ios::binary);
      uint32_t height,width;
      depth_file.read(reinterpret_cast<char*>(&height),4); depth_file.read(reinterpret_cast<char*>(&width),4);
      if (!depth_file || !height || height>1080 || !width || width>1920) return 10;
      g.width=width; g.height=height;
      for (double *value:{&g.camera.fx,&g.camera.fy,&g.camera.cx,&g.camera.cy})
        depth_file.read(reinterpret_cast<char*>(value),8);
      Eigen::Matrix<uint16_t,Eigen::Dynamic,Eigen::Dynamic> depth(height,width);
      for (unsigned y=0;y<height;++y) for (unsigned x=0;x<width;++x)
        depth_file.read(reinterpret_cast<char*>(&depth(y,x)),2);
      if (!depth_file) return 10;
      const auto [points,pixels]=depth_to_point_cloud(depth,g.camera,.5,3.,6);
      const auto groups=euclidean_cluster_indices(points,.08,25,50000);
      size_t matching=0;
      for (const auto &group:groups) {
        std::vector<Eigen::Vector3d> cloud;
        for (int i:group) cloud.push_back(points[i]);
        const auto observation=observe_frame_boundaries(cloud,g.camera,width,height);
        if (observation && observation->supported_side_mask==d.supported_side_mask &&
            observation->image_contact_mask==d.image_contact_mask) {
          ++matching; g.optical_support=std::move(cloud);
        }
      }
      // A mask is not target identity. This replay accepts only a unique
      // measured cluster; ambiguous joins abort rather than choosing order.
      if (matching!=1) return 11;
    }
    constexpr double step=.2, execution_error=.02;
    const auto &rotation=g.world_from_camera;
    const std::vector<FrameViewpointCandidate> candidates{
      {"hold",{0,0,0},execution_error},
      {"world_up",{0,0,step},execution_error}, {"world_down",{0,0,-step},execution_error},
      {"camera_left",rotation*Eigen::Vector3d(-step,0,0),execution_error},
      {"camera_right",rotation*Eigen::Vector3d(step,0,0),execution_error},
      {"camera_back",rotation*Eigen::Vector3d(0,0,-step),execution_error},
      {"camera_forward",rotation*Eigen::Vector3d(0,0,step),execution_error}};
    const auto now=frame_recovery_detail::stamp_ns(d.header.stamp);
    const FrameRecoveryClock clock{now,now,now};
    const auto preview=preview_frame_recovery(d,g,g.scope,clock,candidates);
    if (d.status!=D::STATUS_OBSERVED && (!preview.candidates.empty() || preview.preferred_index)) return 12;
    if (d.status==D::STATUS_OBSERVED && preview.candidates.size()!=candidates.size()) return 13;
    const std::string preferred=preview.preferred_index ? candidates[*preview.preferred_index].name : "none";
    auto prefix=[&] {
      std::cout<<index<<','<<source<<','<<unsigned(d.status)<<','<<unsigned(d.view_requirement)<<','
               <<int(preview.status)<<','<<preferred;
    };
    if (preview.candidates.empty()) { prefix(); std::cout<<",none,0,0,0,0\n"; }
    for (size_t i=0;i<preview.candidates.size();++i) {
      const auto &evaluation=preview.candidates[i];
      prefix(); std::cout<<','<<candidates[i].name<<','<<evaluation.projection_valid<<','<<evaluation.retains_support
                        <<','<<evaluation.gain_lower_px<<','<<evaluation.gain_upper_px<<'\n';
    }
    ++count;
  }
  if (!count) return 14;
  std::cerr<<"evaluated_source_images="<<count<<'\n';
}
