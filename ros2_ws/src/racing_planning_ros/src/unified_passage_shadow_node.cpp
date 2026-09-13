#include "racing_planning_ros/unified_passage_minco.hpp"
#include "racing_planning_ros/ros_event_time_token.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <algorithm>
#include <chrono>
#include <cctype>
#include <limits>
#include <iterator>
#include <map>

namespace racing_planning_ros {
class UnifiedPassageShadowNode : public rclcpp::Node {
  using A=racing_interfaces::msg::PartialPassageAssessment;
  using P=racing_interfaces::msg::PartialPassageAssessmentBatch;
  using B=racing_interfaces::msg::GateDetectionArray;
  using M=racing_interfaces::msg::UnifiedPassageShadow;
public:
  UnifiedPassageShadowNode():Node("unified_passage_shadow") {
    enabled_=declare_parameter("enabled",false);
    const bool use_partial_batch=declare_parameter("use_partial_batch",false);
    output_=create_publisher<M>("/planning/shadow/unified_passage_result",rclcpp::QoS(1).reliable().transient_local());
    if(enabled_)load_configuration();
    guard_=add_on_set_parameters_callback([](const auto &) {
      rcl_interfaces::msg::SetParametersResult r;r.successful=false;r.reason="restart the shadow session to change configuration";return r;
    });
    if(!enabled_) {publish_empty(M::STATUS_DISABLED);return;}
    if(use_partial_batch)
      partial_batch_=create_subscription<P>("/perception/gates/partial_passage_assessment_batch",
        rclcpp::QoS(64).reliable().transient_local(),[this](P::ConstSharedPtr p) {
          auto context=std::make_shared<A>(p->context);receive_partial(std::move(context),std::move(p));
        });
    else partial_=create_subscription<A>("/perception/gates/partial_passage_assessment",
      rclcpp::QoS(64).reliable().transient_local(),[this](A::ConstSharedPtr a){receive_partial(std::move(a));});
    full_=create_subscription<B>("/perception/gates/detections",rclcpp::QoS(64).reliable(),
      [this](B::ConstSharedPtr b){receive_full(std::move(b));});
    odometry_=create_subscription<nav_msgs::msg::Odometry>("/ov_msckf/odomimu",rclcpp::QoS(128).reliable(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr o) {
        if(fault_)return;
        const auto status=parser_->ingest_openvins_odometry(*o);
        if(status==OpenVinsOdometryIngestStatus::Accepted)consume();
        else if(status!=OpenVinsOdometryIngestStatus::TimestampReplay) {
          RCLCPP_ERROR(get_logger(),"OpenVINS input rejected: status=%u stamp=%d.%09u; restart the shadow after resolving the input fault",
            static_cast<unsigned>(status),o->header.stamp.sec,o->header.stamp.nanosec);
          fault_=true;clear(M::STATUS_INVALID_INPUT);
        }
      });
    epoch_input_=create_subscription<std_msgs::msg::UInt32>("/offboard_mission/target_epoch",10,
      [this](std_msgs::msg::UInt32::ConstSharedPtr e) {
        if(!epoch_ || *epoch_!=e->data) {
          const bool crossing=mission_=="gate_cross" || mission_=="post_gate_acquire" || mission_=="row_brake";
          epoch_=e->data;reset_scope(crossing);
        }
      });
    mission_input_=create_subscription<std_msgs::msg::String>("/offboard_mission/state",10,
      [this](std_msgs::msg::String::ConstSharedPtr s) {
        if(s->data=="takeoff" && mission_!="takeoff" && epoch_)reset_scope();
        mission_=s->data;
      });
    shape_input_=create_subscription<std_msgs::msg::String>("/offboard_mission/expected_gate_shape",10,
      [this](std_msgs::msg::String::ConstSharedPtr s) {
        std::string shape;
        for(unsigned char c:s->data)if(!std::isspace(c))shape+=static_cast<char>(std::tolower(c));
        uint8_t next=0;
        if(shape.empty() || shape=="unknown")next=0;
        else if(shape=="rectangle" || shape=="obs1")next=1;
        else if(shape=="circle" || shape=="obs2")next=2;
        else {shape_valid_=false;clear(M::STATUS_INVALID_INPUT);return;}
        if(!shape_valid_ || next!=expected_shape_) {
          const bool was_valid=shape_valid_;
          shape_valid_=true;expected_shape_=next;
          if(!was_valid)clear(M::STATUS_WAITING);
          else {pending_.clear();last_records_.prefix.clear();publish_empty(M::STATUS_WAITING);}
        }
      });
    timer_=create_wall_timer(std::chrono::milliseconds(25),[this] {
      const auto clock=now().nanoseconds();
      if(clock<last_clock_) {fault_=true;clear(M::STATUS_INVALID_INPUT);return;}
      last_clock_=clock;
      if(fault_)return;
      consume();
      if(last_status_==M::STATUS_CANDIDATE_BUILT && store_.poll(now().seconds(),steady()).status==PassageStoreStatus::Stale)
        clear(M::STATUS_STALE);
    });
    publish_empty(M::STATUS_WAITING);
  }
private:
  struct Entry {A::ConstSharedPtr partial;B::ConstSharedPtr full;double received=0.;uint64_t token=0;P::ConstSharedPtr batch;};
  // Image identity is its exact camera timestamp. Callback counters belong
  // to separate producers and can diverge after a dropped callback.
  std::map<uint64_t,Entry> pending_;
  UnifiedPassageStore store_;
  std::unique_ptr<OpenVinsEventStateParser> parser_;
  GateObservationAdapterConfig adapter_;
  racing_planning::GateTrackManagerProvenance provenance_;
  racing_planning::RollingMincoShadowPolicy policy_;
  PassageStoreResult last_records_;
  bool enabled_=false,fault_=false,shape_valid_=true;
  std::optional<uint32_t> epoch_;
  uint64_t partial_token_=0,full_token_=0;
  uint32_t partial_index_=0,full_index_=0,latest_index_=0;
  int64_t source_floor_=0,last_clock_=0;
  uint8_t expected_shape_=0,last_status_=M::STATUS_WAITING;
  std::string mission_;
  std::vector<uint8_t> course_shapes_;
  rclcpp::Publisher<M>::SharedPtr output_;
  rclcpp::Subscription<A>::SharedPtr partial_;
  rclcpp::Subscription<P>::SharedPtr partial_batch_;
  rclcpp::Subscription<B>::SharedPtr full_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr epoch_input_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mission_input_,shape_input_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr guard_;
  static double steady() {return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
  void publish_empty(uint8_t status) {
    M m;m.header.stamp=now();m.header.frame_id="global";m.source_frame_index=latest_index_;
    m.target_epoch=epoch_.value_or(0);m.target_id=last_records_.target_id;m.tracked_obstacles=last_records_.tracked_obstacles;
    m.shadow_only=m.candidate_only=true;m.path_clearance_checked=m.crossing_authorized=false;
    m.status=status;m.global_minco_status=255;last_status_=status;output_->publish(m);
  }
  void clear(uint8_t status) {pending_.clear();store_.invalidate();last_records_.prefix.clear();publish_empty(status);}
  void reset_scope(bool crossing=false) {
    source_floor_=std::max(source_floor_,now().nanoseconds());pending_.clear();
    if(crossing)store_.advance_epoch(*epoch_);else store_.reset(*epoch_);
    last_records_={};publish_empty(M::STATUS_WAITING);
  }
  bool admit(const std_msgs::msg::Header & h,uint32_t index,bool partial) {
    if(fault_ || !shape_valid_) {publish_empty(M::STATUS_INVALID_INPUT);return false;}
    const auto token=ros_event_time_token(h.stamp);
    auto & last_token=partial?partial_token_:full_token_;
    auto & last_index=partial?partial_index_:full_index_;
    if(!epoch_ || !token || token<=last_token || index<=last_index ||
        h.frame_id!="camera_depth_optical_frame") {clear(M::STATUS_INVALID_INPUT);return false;}
    const auto source=rclcpp::Time(h.stamp).nanoseconds();const auto current=now().nanoseconds();
    if(source<source_floor_) {publish_empty(M::STATUS_STALE);return false;}
    if(current<source || current-source>500000000LL) {
      clear(M::STATUS_STALE);return false;
    }
    last_token=token;last_index=index;
    if(partial)latest_index_=index;
    auto it=pending_.find(token);
    if(it==pending_.end()) {
      if(pending_.size()>=32) {clear(M::STATUS_INVALID_INPUT);return false;}
      it=pending_.emplace(token,Entry{nullptr,nullptr,steady(),token}).first;
    }
    if(it->second.token!=token) {clear(M::STATUS_INVALID_INPUT);return false;}
    publish_empty(M::STATUS_AWAITING_INPUTS);return true;
  }
  void receive_partial(A::ConstSharedPtr a,P::ConstSharedPtr batch=nullptr) {
    if(epoch_ && a->target_epoch<*epoch_)return;
    if(a->status!=A::STATUS_CONDITIONAL_REGION && a->status!=A::STATUS_NO_REGION && a->status!=A::STATUS_AMBIGUOUS) {
      clear(a->status==A::STATUS_STALE?M::STATUS_STALE:M::STATUS_INVALID_INPUT);return;
    }
    if(!epoch_ || a->target_epoch!=*epoch_) {clear(M::STATUS_INVALID_INPUT);return;}
    if(!admit(a->header,a->source_frame_index,true))return;
    const auto token=ros_event_time_token(a->header.stamp);
    pending_.at(token).partial=std::move(a);pending_.at(token).batch=std::move(batch);consume();
  }
  void receive_full(B::ConstSharedPtr b) {
    if(!admit(b->header,b->source_frame_index,false))return;
    const auto token=ros_event_time_token(b->header.stamp);
    pending_.at(token).full=std::move(b);consume();
  }
  void consume() {
    if(fault_ || !parser_)return;
    while(!pending_.empty()) {
      auto it=pending_.begin();auto & entry=it->second;const uint64_t token=it->first;
      // Stream watermarks prove a missing counterpart cannot arrive later in
      // that ordered stream. Skip it as unavailable, never as negative evidence.
      if((!entry.partial && partial_token_>token) || (!entry.full && full_token_>token)) {
        pending_.erase(it);continue;
      }
      if(steady()-entry.received>.5) {clear(M::STATUS_STALE);return;}
      if(!entry.partial || !entry.full) {publish_empty(M::STATUS_AWAITING_INPUTS);return;}
      const auto & a=*entry.partial;const auto & b=*entry.full;
      const uint32_t index=a.source_frame_index;
      const double source=rclcpp::Time(a.header.stamp).seconds();
      if(!epoch_ || a.target_epoch!=*epoch_ || a.header!=b.header || now().seconds()<source ||
          now().seconds()-source>.5 || rclcpp::Time(a.header.stamp).nanoseconds()<source_floor_) {
        clear(M::STATUS_INVALID_INPUT);return;
      }
      auto state=parser_->try_make_event_state(a.header,index);
      if(!state.accepted()) {
        if(state.rejection_reason==OpenVinsEventStateRejectionReason::NoOdometry ||
            state.rejection_reason==OpenVinsEventStateRejectionReason::ExtrapolationForbidden) {
          publish_empty(M::STATUS_AWAITING_ODOMETRY);return;
        }
        clear(M::STATUS_INVALID_INPUT);return;
      }
      auto transform=full_passage_event_transform(b,*state.event_state);
      if(!transform) {clear(M::STATUS_INVALID_INPUT);return;}
      auto full=try_make_gate_observation_batch(b,*transform,provenance_,adapter_);
      auto observations=entry.batch?merge_passage_observations(*entry.batch,full,*state.event_state):
        merge_passage_observations(a,full,*state.event_state);
      if(observations.status!=PassageObservationStatus::Accepted) {
        clear(observations.status==PassageObservationStatus::Ambiguous?M::STATUS_AMBIGUOUS:M::STATUS_INVALID_INPUT);return;
      }
      const auto & head=state.event_state->shadow_head().translation.position;
      std::vector<uint8_t> remaining;
      if(*epoch_<course_shapes_.size())remaining.assign(course_shapes_.begin()+*epoch_,course_shapes_.end());
      if(!course_shapes_.empty() && (remaining.empty() || (expected_shape_ && remaining.front()!=expected_shape_))) {
        pending_.erase(it);publish_empty(M::STATUS_WAITING);continue;
      }
      last_records_=store_.observe(state.event_state->world_header(),index,*epoch_,observations.observations,
        Eigen::Vector3d(head.data()),now().seconds(),entry.received,expected_shape_,remaining);
      // Without a configured course, preserve legacy single-gate behavior;
      // geometry alone cannot establish the identity of an unseen next gate.
      if(course_shapes_.empty() && last_records_.prefix.size()>1)last_records_.prefix.resize(1);
      // A newer message from only one producer cannot yet establish a newer
      // observation or absence. Publish the newest joined event after its
      // exact VIO transform is available, keeping its original source stamp.
      // A newer fully joined image still supersedes queued older geometry.
      const bool latest=std::none_of(std::next(it),pending_.end(),[](const auto &item) {
        return item.second.partial && item.second.full;
      });
      RCLCPP_INFO(get_logger(),"stage=unified_image epoch=%u source_frame=%u full_source_frame=%u sec=%d nsec=%u full_reason=%u "
        "observations=%zu target_id=%llu store_status=%u prefix=%zu latest=%u",
        *epoch_,index,b.source_frame_index,a.header.stamp.sec,a.header.stamp.nanosec,static_cast<unsigned>(full.rejection_reason()),
        observations.observations.size(),static_cast<unsigned long long>(last_records_.target_id),
        static_cast<unsigned>(last_records_.status),last_records_.prefix.size(),latest?1U:0U);
      if(latest) {
        auto message=build_unified_passage_minco(a,last_records_,*state.event_state,policy_);
        last_status_=message.status;output_->publish(message);
      }
      pending_.erase(it);
    }
  }
  void load_configuration() {
    const auto shapes=declare_parameter<std::vector<std::string>>("course_shapes",
      std::vector<std::string>{});
    if(shapes.size()>12)throw std::invalid_argument("course_shapes supports at most 12 gates");
    for(const auto& shape:shapes) {
      if(shape!="rectangle" && shape!="circle")throw std::invalid_argument("invalid course shape");
      course_shapes_.push_back(shape=="rectangle"?1:2);
    }
    auto number=[this](const std::string & key){return declare_parameter<double>(key,std::numeric_limits<double>::quiet_NaN());};
    auto integer=[this](const std::string & key,int64_t maximum=std::numeric_limits<int64_t>::max()) {
      const auto value=declare_parameter<int64_t>(key,0);
      if(value<=0 || value>maximum)throw std::invalid_argument("invalid positive integer: "+key);
      return value;
    };
    OpenVinsEventStateParserConfig c;c.calibration_id=declare_parameter<std::string>("openvins.calibration_id","");
    c.camera_to_imu_offset_s=number("openvins.camera_to_imu_offset_s");c.maximum_bracket_gap_s=number("openvins.maximum_bracket_gap_s");
    c.transform_translation_uncertainty_m=number("openvins.transform_translation_uncertainty_m");
    c.transform_rotation_uncertainty_rad=number("openvins.transform_rotation_uncertainty_rad");
    c.maximum_buffered_odometry_samples=integer("openvins.maximum_buffered_odometry_samples");
    auto & t=c.imu_from_camera_depth_optical;const std::string key="openvins.imu_from_camera_depth_optical.";
    t.translation.x=number(key+"translation.x");t.translation.y=number(key+"translation.y");t.translation.z=number(key+"translation.z");
    t.rotation.x=number(key+"rotation.x");t.rotation.y=number(key+"rotation.y");t.rotation.z=number(key+"rotation.z");t.rotation.w=number(key+"rotation.w");
    parser_=std::make_unique<OpenVinsEventStateParser>(c);
    std_msgs::msg::Header probe;probe.frame_id="camera_depth_optical_frame";probe.stamp.sec=1;
    if(parser_->try_make_event_state(probe,1).rejection_reason!=OpenVinsEventStateRejectionReason::NoOdometry)
      throw std::invalid_argument("invalid explicit OpenVINS configuration");
    adapter_.world_frame_id=declare_parameter<std::string>("adapter.world_frame_id","");
    adapter_.required_evaluated_shape_mask=integer("adapter.required_evaluated_shape_mask",3);
    adapter_.maximum_detections_per_batch=integer("adapter.maximum_detections_per_batch");
    adapter_.maximum_image_width_px=integer("adapter.maximum_image_width_px",std::numeric_limits<uint32_t>::max());
    adapter_.maximum_image_height_px=integer("adapter.maximum_image_height_px",std::numeric_limits<uint32_t>::max());
    adapter_.minimum_valid_depth_fraction=number("adapter.minimum_valid_depth_fraction");adapter_.quaternion_norm_tolerance=number("adapter.quaternion_norm_tolerance");
    adapter_.rectangle={number("adapter.rectangle.center_uncertainty_m"),number("adapter.rectangle.normal_uncertainty_rad")};
    adapter_.circle={number("adapter.circle.center_uncertainty_m"),number("adapter.circle.normal_uncertainty_rad")};
    provenance_={static_cast<uint64_t>(integer("provenance.tracker_source_instance")),
      static_cast<uint64_t>(integer("provenance.world_frame_epoch")),static_cast<uint64_t>(integer("provenance.monotonic_clock_epoch"))};
    B b;b.header=probe;b.source_frame_index=1;b.source_image_width=b.roi.width=640;b.source_image_height=b.roi.height=480;
    b.is_full_frame=true;b.valid_depth_fraction=1.;b.evaluated_shape_mask=3;
    VerifiedRigidTransformAtBatch transform;transform.source_frame_index=1;transform.target_from_source.header=probe;
    transform.target_from_source.header.frame_id=adapter_.world_frame_id;transform.target_from_source.child_frame_id=probe.frame_id;
    transform.target_from_source.transform.rotation.w=1.;transform.translation_uncertainty_m=c.transform_translation_uncertainty_m;
    transform.rotation_uncertainty_rad=c.transform_rotation_uncertainty_rad;
    if(adapter_.world_frame_id!="global" || !try_make_gate_observation_batch(b,transform,provenance_,adapter_).accepted())
      throw std::invalid_argument("invalid full observation adapter configuration");
    policy_.nominal_speed_m_s=number("minco.nominal_speed_m_s");policy_.minimum_piece_duration_s=number("minco.minimum_piece_duration_s");
    policy_.maximum_piece_duration_s=number("minco.maximum_piece_duration_s");policy_.maximum_total_duration_s=number("minco.maximum_total_duration_s");
    policy_.post_terminal_stop_distance_m=number("minco.post_terminal_stop_distance_m");
  }
};
} // namespace racing_planning_ros
int main(int argc,char ** argv) {
  rclcpp::init(argc,argv);
  try {rclcpp::spin(std::make_shared<racing_planning_ros::UnifiedPassageShadowNode>());}
  catch(const std::exception & e) {RCLCPP_FATAL(rclcpp::get_logger("unified_passage_shadow"),"%s",e.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
