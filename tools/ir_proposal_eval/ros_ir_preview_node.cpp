#include "compressed_depth_encoding.hpp"
// Diagnostic evidence plus opt-in measured-circle supplements for the preview join.
// Never publishes the current-target guidance or flight-command topics.
#include "ir_roi_adapter.hpp"
#include "supplemental_geometry.hpp"
#include "racing_perception_cpp/gate_detection_batch.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/u_int32_multi_array.hpp>
#include <opencv2/imgcodecs.hpp>
#include <map>
#include <chrono>
namespace rp=racing_perception_cpp;
using Image=sensor_msgs::msg::CompressedImage;
using Steady=std::chrono::steady_clock;
class IrPreview : public rclcpp::Node {
 public:
  IrPreview():Node("ir_supplemental_preview") {
    cv::setNumThreads(1);
    evidence_=declare_parameter<std::string>("registration_evidence_sha256","");
    scope_=declare_parameter<std::string>("registration_scope","");
    k_=declare_parameter<std::vector<double>>("expected_intrinsics",std::vector<double>{});
    width_=declare_parameter<int>("expected_width",0);height_=declare_parameter<int>("expected_height",0);
    if(evidence_.size()!=64 || evidence_.find_first_not_of("0123456789abcdef")!=std::string::npos ||
       (scope_!="recorded_replay" && scope_!="current_device_at_startup") || k_.size()!=4 ||
       width_!=848 || height_!=480 || !std::all_of(k_.begin(),k_.end(),[](double v){return std::isfinite(v);}) || k_[0]<=0 || k_[1]<=0)
      throw std::runtime_error("start through launch_ir_preview.py with verified grid evidence");
    cfg_.allow_geometry_shape_arbitration=true;cfg_.max_sync_delta_s=0.;
    cfg_.depth.max_depth_m=4.5;cfg_.depth.pixel_stride=6;cfg_.depth.min_cluster_points=25;
    cfg_.depth.min_frame_score=.18;cfg_.depth.expected_opening_width_m=1.2;cfg_.depth.expected_opening_height_m=.7;
    cfg_.depth.max_aspect_ratio_log_error=.25;cfg_.depth.min_outer_opening_scale=1.1;
    if(declare_parameter<bool>("publish_planner_candidates",false)) {
      batch_cfg_={1.2,.7,declare_parameter<double>("nominal_circle_opening_radius_m",.5),32,.05};
      rp::validate_gate_detection_batch_config(batch_cfg_);
      candidates_pub_=create_publisher<racing_interfaces::msg::GateDetectionArray>("~/candidates",rclcpp::QoS(4));
    }
    pub_=create_publisher<std_msgs::msg::String>("~/evidence",rclcpp::QoS(4));
    const auto qos=rclcpp::SensorDataQoS().keep_last(2);
    ir_sub_=create_subscription<Image>("ir",qos,[this](Image::ConstSharedPtr m){receive(m,true);});
    depth_sub_=create_subscription<Image>("depth",qos,[this](Image::ConstSharedPtr m){receive(m,false);});
    info_sub_=create_subscription<sensor_msgs::msg::CameraInfo>("depth_info",qos,[this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m){
      const bool good=valid_info(*m);
      if(good!=info_valid_) { invalidate(); }
      info_valid_=good;
      if(!good) { last_rejection_="calibration"; }
    });
    epoch_sub_=create_subscription<std_msgs::msg::UInt32>("target_epoch",rclcpp::QoS(1).reliable().transient_local(),[this](std_msgs::msg::UInt32::ConstSharedPtr m){
      if(!epoch_seen_ || epoch_!=m->data) { invalidate(); }
      epoch_seen_=true;epoch_=m->data;
    });
    reset_sub_=create_subscription<std_msgs::msg::UInt32MultiArray>("reset_counters",rclcpp::QoS(2),[this](std_msgs::msg::UInt32MultiArray::ConstSharedPtr m){
      if(m->data.size()!=5 || m->data!=resets_) { invalidate(); }
      resets_=m->data;
    });
    status_pub_=create_publisher<std_msgs::msg::String>("~/status",4);
    status_timer_=create_wall_timer(std::chrono::milliseconds(200),[this]{
      cv::FileStorage out("",cv::FileStorage::WRITE|cv::FileStorage::MEMORY|cv::FileStorage::FORMAT_JSON);
      out<<"info_valid"<<int(info_valid_)<<"ir_pending"<<int(ir_.size())<<"depth_pending"<<int(depth_.size())
        <<"now_ns"<<std::to_string(clock_ns())<<"not_before_ns"<<std::to_string(not_before_)
        <<"dropped_input_count"<<std::to_string(dropped_)<<"last_rejection"<<last_rejection_;
      std_msgs::msg::String m;m.data=out.releaseAndGetString();status_pub_->publish(m);
    });
    timer_=create_wall_timer(std::chrono::milliseconds(5),[this]{process();});
  }
 private:
  struct Received {Image::ConstSharedPtr image;int64_t arrival_ns;};
  std::map<int64_t,Received> ir_,depth_;
  ir_roi_adapter::AdapterConfig cfg_;
  std::string evidence_,scope_,last_rejection_;
  std::vector<double> k_;int width_{},height_{};
  bool info_valid_{false},epoch_seen_{false};uint32_t epoch_{0};uint64_t generation_{0},ordinal_{0},dropped_{0};
  int64_t last_source_{-1},not_before_{-1},last_clock_{-1};std::vector<uint32_t> resets_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_,status_pub_;
  rp::GateDetectionBatchConfig batch_cfg_;
  rclcpp::Publisher<racing_interfaces::msg::GateDetectionArray>::SharedPtr candidates_pub_;
  rclcpp::Subscription<Image>::SharedPtr ir_sub_,depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr epoch_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt32MultiArray>::SharedPtr reset_sub_;
  rclcpp::TimerBase::SharedPtr timer_,status_timer_;
  void invalidate_at(int64_t t){dropped_+=ir_.size()+depth_.size();ir_.clear();depth_.clear();++generation_;not_before_=t;last_source_=-1;}
  int64_t clock_ns(){const auto t=now().nanoseconds();if(last_clock_>=0 && t<last_clock_){invalidate_at(t);epoch_seen_=false;last_rejection_="clock_reset";}last_clock_=t;return t;}
  void invalidate(){invalidate_at(clock_ns());}
  bool valid_info(const sensor_msgs::msg::CameraInfo& m)const {
    if(m.width!=static_cast<unsigned>(width_) || m.height!=static_cast<unsigned>(height_) ||
       m.header.frame_id!="camera_depth_optical_frame" || m.distortion_model!="plumb_bob" || m.d.size()!=5 ||
       m.binning_x>1 || m.binning_y>1 || m.roi.x_offset || m.roi.y_offset ||
       (m.roi.width && m.roi.width!=m.width) || (m.roi.height && m.roi.height!=m.height))return false;
    const std::array<double,9> expected_k{k_[0],0,k_[2],0,k_[1],k_[3],0,0,1};
    const std::array<double,9> identity{1,0,0,0,1,0,0,0,1};
    const std::array<double,12> expected_p{k_[0],0,k_[2],0,0,k_[1],k_[3],0,0,0,1,0};
    for(size_t i=0;i<9;++i)if(!std::isfinite(m.k[i]) || std::abs(m.k[i]-expected_k[i])>1e-6 || !std::isfinite(m.r[i]) || std::abs(m.r[i]-identity[i])>1e-9)return false;
    for(size_t i=0;i<12;++i)if(!std::isfinite(m.p[i]) || std::abs(m.p[i]-expected_p[i])>1e-6)return false;
    for(double d:m.d)if(!std::isfinite(d) || std::abs(d)>1e-12)return false;
    return true;
  }
  void receive(Image::ConstSharedPtr m,bool infrared) {
    if(m->header.stamp.sec<0 || m->header.stamp.nanosec>=1000000000) {++dropped_;last_rejection_="invalid_stamp";return;}
    const int64_t stamp=static_cast<int64_t>(m->header.stamp.sec)*1000000000+m->header.stamp.nanosec;
    const int64_t arrival=clock_ns();
    if(!info_valid_ || stamp<=last_source_ || stamp<=not_before_ || stamp<=0 || stamp>arrival || arrival-stamp>150000000 ||
       m->header.frame_id!=(infrared ? "camera_infra1_optical_frame" : "camera_depth_optical_frame") || m->data.size()>4*1024*1024) {++dropped_;last_rejection_=!info_valid_ ? "calibration" : stamp<=not_before_ ? "epoch_boundary" : stamp<=last_source_ ? "duplicate_or_reordered" : stamp>arrival ? "future_source" : arrival-stamp>150000000 ? "stale_source" : "frame_or_size";return;}
    auto& pending=infrared?ir_:depth_;if(pending.count(stamp)) {++dropped_;}
    pending[stamp]={m,arrival};
    while(pending.size()>4){pending.erase(pending.begin());++dropped_;}
  }
  static void write_geometry(cv::FileStorage& o,const rp::Obstacle& g) {
    o<<"{"<<"kind"<<(g.kind==rp::ObstacleKind::CircularRing?"circle":"square")
      <<"center"<<"["<<g.center.x()<<g.center.y()<<g.center.z()<<"]"
      <<"normal"<<"["<<g.normal.x()<<g.normal.y()<<g.normal.z()<<"]"
      <<"radius"<<g.radius<<"quality"<<g.quality<<"partial"<<int(g.partial)
      <<"has_consistent_angular_radius"<<int(g.has_consistent_angular_radius)<<"}";
  }
  void process() {
    clock_ns();
    auto found=ir_.end();
    for(auto it=ir_.begin();it!=ir_.end();++it)if(depth_.count(it->first))found=it;
    if(found==ir_.end())return;
    const int64_t source=found->first;const auto ir=found->second,depth=depth_.at(source);
    dropped_+=static_cast<uint64_t>(std::distance(ir_.begin(),ir_.upper_bound(source))+std::distance(depth_.begin(),depth_.upper_bound(source))-2);
    ir_.erase(ir_.begin(),ir_.upper_bound(source));depth_.erase(depth_.begin(),depth_.upper_bound(source));last_source_=source;
    const auto started=Steady::now();const auto started_ns=clock_ns();
    if(started_ns<source || started_ns-source>150000000){dropped_+=2;last_rejection_="stale_before_processing";return;}
    try {
      if(ir.image->format.find("jpeg")==std::string::npos || !ir_roi_adapter::is_supported_compressed_depth_format(depth.image->format) || depth.image->data.size()<20)
        throw std::runtime_error("unsupported compressed image encoding");
      static const uint8_t png[8]={137,80,78,71,13,10,26,10};
      if(!std::equal(png,png+8,depth.image->data.begin()+12))throw std::runtime_error("missing compressedDepth PNG header");
      ir_roi_adapter::AdapterInput in;
      in.ir=cv::imdecode(ir.image->data,cv::IMREAD_GRAYSCALE);
      in.depth=cv::imdecode(cv::Mat(1,static_cast<int>(depth.image->data.size()-12),CV_8UC1,const_cast<uint8_t*>(depth.image->data.data()+12)),cv::IMREAD_UNCHANGED);
      if(in.ir.size()!=cv::Size(width_,height_) || in.depth.size()!=cv::Size(width_,height_) || in.depth.type()!=CV_16UC1)
        throw std::runtime_error("decoded image grid mismatch");
      in.intrinsics={k_[0],k_[1],k_[2],k_[3]};in.ir_stamp_s=in.depth_stamp_s=source*1e-9;
      in.registration_verified=info_valid_;in.frame_id=ordinal_++;in.source_frame_id="camera_depth_optical_frame";
      auto adapted=ir_roi_adapter::adapt_ir_gate_to_rois(in,cfg_);
      if(!adapted.processed)throw std::runtime_error(ir_roi_adapter::to_string(adapted.reject));
      const auto baseline=rp::detect_obstacles(ir_roi_adapter::to_depth_matrix(in.depth),in.intrinsics,cfg_.depth);
      std::vector<rp::Obstacle> extra;
      for(const auto& roi:adapted.rois)for(const auto& g:roi.obstacles) {
        if(g.kind!=rp::ObstacleKind::CircularRing || g.partial || !g.has_consistent_angular_radius ||
           !g.center.allFinite() || !g.normal.allFinite() || std::abs(g.normal.norm()-1.)>1e-6 ||
           !std::isfinite(g.quality) || g.quality<.6 || g.quality>1. || !std::isfinite(g.radius) || g.radius<=0)continue;
        bool novel=true;for(double r:{.15,.25,.35})if(supplemental_geometry::classify(g,baseline,r).status!=supplemental_geometry::Status::NovelUnverified)novel=false;
        if(novel)extra.push_back(g);
      }
      std::stable_sort(extra.begin(),extra.end(),[](const auto& x,const auto& y){return x.quality>y.quality;});
      std::vector<rp::Obstacle> distinct;
      for(const auto& g:extra){bool duplicate=false;for(const auto& old:distinct)if((g.center-old.center).norm()<=.25)duplicate=true;if(!duplicate)distinct.push_back(g);}
      const auto finished_ns=clock_ns();
      if(finished_ns<source || finished_ns-source>150000000){dropped_+=2;last_rejection_="stale_after_processing";return;}
      cv::FileStorage out("",cv::FileStorage::WRITE|cv::FileStorage::MEMORY|cv::FileStorage::FORMAT_JSON);
      out<<"schema"<<"ir-preview-v1"<<"purpose"<<"next_gate_preview_evidence"<<"target_identity_assigned"<<0<<"control_authority"<<"none"<<"registration_scope"<<scope_
        <<"registration_evidence_sha256"<<evidence_<<"frame_id"<<"camera_depth_optical_frame"
        <<"source_camera_ns"<<std::to_string(source)<<"depth_source_ns"<<std::to_string(source)
        <<"ir_received_ns"<<std::to_string(ir.arrival_ns)<<"depth_received_ns"<<std::to_string(depth.arrival_ns)
        <<"processing_started_ns"<<std::to_string(started_ns)<<"processing_finished_ns"<<std::to_string(finished_ns)
        <<"processing_ms"<<std::chrono::duration<double,std::milli>(Steady::now()-started).count()
        <<"observed_mission_epoch"<<std::to_string(epoch_)<<"mission_epoch_seen"<<int(epoch_seen_)
        <<"generation"<<std::to_string(generation_)<<"processing_ordinal"<<std::to_string(in.frame_id)
        <<"dropped_input_count"<<std::to_string(dropped_)<<"baseline_obstacles"<<"[";
      for(const auto& g:baseline) { write_geometry(out,g); }
      out<<"]"<<"supplemental_candidates"<<"[";
      for(const auto& g:distinct) { write_geometry(out,g); }
      out<<"]"<<"ambiguous_supplemental"<<int(distinct.size()>1);
      std_msgs::msg::String message;message.data=out.releaseAndGetString();pub_->publish(message);
      if(candidates_pub_ && epoch_seen_ && resets_.size()==5) {
        racing_interfaces::msg::GateDetectionArray batch;
        batch.header=depth.image->header;batch.source_frame_index=static_cast<uint32_t>(in.frame_id);
        batch.source_image_width=width_;batch.source_image_height=height_;
        batch.roi.width=width_;batch.roi.height=height_;
        // This is only a positive subset: consumers must never use it as a
        // full-scene negative observation or feed it directly to a tracker.
        batch.is_full_frame=false;batch.is_truncated=true;
        batch.evaluated_shape_mask=batch.EVALUATED_CIRCLE;
        for(const auto& g:distinct) {
          const auto detection=rp::try_make_gate_detection(g,batch_cfg_);
          if(detection && detection->geometry_confidence>=.6 && batch.detections.size()<32)
            batch.detections.push_back(*detection);
        }
        candidates_pub_->publish(batch);
      }
    } catch(const std::exception& e) {dropped_+=2;last_rejection_="decode_or_fit";RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"preview input rejected: %s",e.what());}
  }
};
int main(int argc,char** argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<IrPreview>());}catch(const std::exception& e){std::cerr<<e.what()<<'\n';rclcpp::shutdown();return 1;}rclcpp::shutdown();}
