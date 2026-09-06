#include "racing_planning_ros/partial_passage_minco_bridge.hpp"
#include "racing_planning_ros/ros_event_time_token.hpp"
#include "racing_planning_ros/partial_full_association_probe.hpp"
#include "racing_planning_ros/conditional_region_overlap.hpp"
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>

namespace racing_planning_ros {
struct PartialPassageMincoBridge::Impl {
  using A=racing_interfaces::msg::PartialPassageAssessment;
  using M=racing_interfaces::msg::PartialPassageMincoShadow;
  rclcpp::Node & node;
  OpenVinsEventStateParser parser;
  PartialPassageContinuity continuity;
  racing_planning::RollingMincoShadowPolicy policy;
  struct Pending { A::ConstSharedPtr assessment; double received; };
  // More than the 15 frames in the existing 0.5 s wait at recorded 30 Hz.
  // Overflow closes the attempt; it never silently drops confirmation history.
  static constexpr size_t maximum_pending=32;
  std::deque<Pending> pending;
  struct ProbeAnchor {
    WorldPartialPassage world;
    uint32_t epoch, index;
    double received, maximum_age;
    std::string calibration;
    ConditionalRegionStatus budget_status;
  };
  std::optional<ProbeAnchor> probe_anchor;
  bool current_partial_region=false;
  double source_floor=0.;
  uint64_t last_received_token=0;
  uint32_t last_received_index=0;
  uint32_t index=0;
  std::optional<uint32_t> epoch;
  uint8_t last_status=M::STATUS_WAITING;
  std::string mission;
  rclcpp::Publisher<M>::SharedPtr output;
  rclcpp::Subscription<A>::SharedPtr input;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr epoch_input;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_input;
  rclcpp::TimerBase::SharedPtr timer;
  static double steady() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  Impl(rclcpp::Node & n, OpenVinsEventStateParserConfig config,
      racing_planning::RollingMincoShadowPolicy p):node(n),parser(config),policy(p) {
    output=node.create_publisher<M>("/planning/shadow/partial_passage_minco_result",
        rclcpp::QoS(1).reliable().transient_local());
    input=node.create_subscription<A>("/perception/gates/partial_passage_assessment",
        rclcpp::QoS(1).reliable().transient_local(), [this](A::ConstSharedPtr a) {
          receive(std::move(a));
        });
    epoch_input=node.create_subscription<std_msgs::msg::UInt32>("/offboard_mission/target_epoch",10,
        [this](std_msgs::msg::UInt32::ConstSharedPtr e) {
          if(!epoch || *epoch!=e->data) {
            epoch=e->data; source_floor=std::max(source_floor,node.now().seconds());
            continuity.set_epoch(*epoch); clear(M::STATUS_WAITING);
          }
        });
    state_input=node.create_subscription<std_msgs::msg::String>("/offboard_mission/state",10,
        [this](std_msgs::msg::String::ConstSharedPtr s) {
          if(s->data=="takeoff" && mission!="takeoff") {
            source_floor=std::max(source_floor,node.now().seconds());
            continuity.restart(); clear(M::STATUS_WAITING);
          }
          mission=s->data;
        });
    timer=node.create_wall_timer(std::chrono::milliseconds(50),[this] {
      if(!pending.empty()) consume();
      if(last_status==M::STATUS_CANDIDATE_BUILT &&
          continuity.poll(node.now().seconds(),steady()).status==PartialPassageContinuityStatus::Stale)
        clear(M::STATUS_STALE);
    });
    publish_empty(M::STATUS_WAITING);
  }
  void publish_empty(uint8_t status) {
    M m; m.header.stamp=node.now(); m.header.frame_id="global";
    m.source_frame_index=index; m.target_epoch=epoch.value_or(0);
    m.shadow_only=m.candidate_only=true; m.path_clearance_checked=false;
    m.status=status; m.global_minco_status=255;
    last_status=status; output->publish(m);
  }
  void clear(uint8_t status) {
    pending.clear();probe_anchor.reset();current_partial_region=false;
    continuity.invalidate();publish_empty(status);
  }
  void receive(A::ConstSharedPtr a) {
    current_partial_region=false;
    index=a->source_frame_index;
    const auto token=ros_event_time_token(a->header.stamp);
    if(!token || token<=last_received_token || index<=last_received_index) {
      clear(M::STATUS_REJECTED);return;
    }
    const double source=rclcpp::Time(a->header.stamp).seconds(), now=node.now().seconds();
    if(!epoch || a->target_epoch!=*epoch || source<source_floor || now<source || now-source>.5) {
      clear(M::STATUS_REJECTED);return;
    }
    last_received_token=token;last_received_index=index;
    if(a->status!=A::STATUS_CONDITIONAL_REGION && a->status!=A::STATUS_NO_REGION) {
      clear(a->status==A::STATUS_STALE ? M::STATUS_STALE : M::STATUS_REJECTED);return;
    }
    if(pending.size()>=maximum_pending) {clear(M::STATUS_REJECTED);return;}
    pending.push_back({std::move(a),steady()});
    // consume() immediately publishes either the latest result or cleared
    // fields, including when an earlier event is blocking the queue.
    consume();
  }
  void consume() {
    while(!pending.empty()) {
      const auto entry=pending.front();
      const auto & a=*entry.assessment;
      const double source=rclcpp::Time(a.header.stamp).seconds(), now=node.now().seconds();
      if(steady()-entry.received>.5) {clear(M::STATUS_STALE);return;}
      if(!epoch || a.target_epoch!=*epoch || source<source_floor || now<source || now-source>.5) {
        clear(M::STATUS_REJECTED);return;
      }
      if(a.status==A::STATUS_NO_REGION) {
        auto r=continuity.observe_no_region(a,now,entry.received);pending.pop_front();
        if(r.status==PartialPassageContinuityStatus::IdentityChanged) probe_anchor.reset();
        if(pending.empty()) publish_empty(r.status==PartialPassageContinuityStatus::IdentityChanged ?
            M::STATUS_IDENTITY_CHANGED : M::STATUS_REJECTED);
        continue;
      }
      auto state=parser.try_make_event_state(a.header,a.source_frame_index);
      if(!state.accepted()) {
        if(state.rejection_reason==OpenVinsEventStateRejectionReason::NoOdometry ||
            state.rejection_reason==OpenVinsEventStateRejectionReason::ExtrapolationForbidden) {
          publish_empty(pending.back().assessment->status==A::STATUS_NO_REGION ?
              M::STATUS_REJECTED : M::STATUS_AWAITING_ODOMETRY);return;
        }
        clear(M::STATUS_REJECTED);return;
      }
      auto r=continuity.update(a,*state.event_state,now,entry.received);
      if(r.status==PartialPassageContinuityStatus::Consistent && r.geometry) {
        // Evaluate the already body/model-eroded region in its own plane.
        // Only the explicit extra transform envelope is added here. This does
        // not infer relative-error cancellation or full-route aperture bounds.
        const auto & pose=a.plane_pose;
        const Eigen::Vector3d center(pose.position.x,pose.position.y,pose.position.z);
        const Eigen::Quaterniond rotation(pose.orientation.w,pose.orientation.x,
            pose.orientation.y,pose.orientation.z);
        ConditionalPlaneRegion region;
        double range=0.;
        for(const auto & v:a.feasible_polygon) {
          const Eigen::Vector3d camera(v.x,v.y,v.z);
          const Eigen::Vector3d local=rotation.normalized().conjugate()*(camera-center);
          region.vertices.push_back({local.x(),local.y()});
          range=std::max(range,camera.norm());
        }
        const auto & transform=state.event_state->global_from_camera();
        region.additional_error_m=transform.translation_uncertainty_m+
            std::nextafter(range,std::numeric_limits<double>::infinity())*
            transform.rotation_uncertainty_rad;
        region.additional_error_m=std::nextafter(region.additional_error_m,
            std::numeric_limits<double>::infinity());
        const auto budget=intersect_conditional_regions({region});
        probe_anchor=ProbeAnchor{*r.geometry,a.target_epoch,a.source_frame_index,
          entry.received,std::min(.5,a.max_source_age_s),state.event_state->calibration_id(),budget.status};
        current_partial_region=pending.size()==1;
        RCLCPP_INFO(node.get_logger(),
            "stage=partial_region_budget status=%u epoch=%u source_frame=%u "
            "source_sec=%d source_nsec=%u extra_transform_m=%.9f area_m2=%.9f "
            "current_partial=%u full_region_checked=0 path_clearance_checked=0",
            static_cast<unsigned>(budget.status),a.target_epoch,a.source_frame_index,
            a.header.stamp.sec,a.header.stamp.nanosec,region.additional_error_m,budget.area_m2,
            current_partial_region ? 1U : 0U);
      } else probe_anchor.reset();
      pending.pop_front();
      // Older observations contribute evidence only. Never solve/publish a
      // superseded trajectory, including while the latest image awaits VIO.
      if(pending.empty()) {
        auto m=build_partial_passage_minco(a,r,*state.event_state,policy);
        last_status=m.status;output->publish(m);
      }
    }
  }
  void ingest(const nav_msgs::msg::Odometry & odometry) {
    const auto status=parser.ingest_openvins_odometry(odometry);
    if(status==OpenVinsOdometryIngestStatus::Accepted) consume();
    else if(status!=OpenVinsOdometryIngestStatus::TimestampReplay) clear(M::STATUS_REJECTED);
  }
  void inspect_full(const GateObservationBatchConversionResult & conversion,
      const SealedOpenVinsEventState & state) {
    if(!epoch || !conversion.accepted() || !state.valid() ||
        conversion.exact_event_time_token()!=state.exact_camera_event_time_token() ||
        conversion.source_frame_index()!=state.source_frame_index() ||
        conversion.converted_world_frame_id()!=state.world_header().frame_id) return;
    const double full_time=rclcpp::Time(state.world_header().stamp).seconds();
    const double now=node.now().seconds(), received=steady();
    if(full_time<source_floor || full_time>now || now-full_time>.5) return;
    PartialFullProbeResult result;
    uint32_t partial_index=0;
    builtin_interfaces::msg::Time partial_stamp;
    if(probe_anchor) {
      const auto & a=*probe_anchor;
      const double partial_time=rclcpp::Time(a.world.header.stamp).seconds();
      if(a.epoch==*epoch && a.world.header.frame_id==state.world_header().frame_id &&
          a.calibration==state.calibration_id() && partial_time>=source_floor &&
          full_time>=partial_time && state.source_frame_index()>=a.index &&
          now-partial_time<=a.maximum_age && received>=a.received &&
          received-a.received<=a.maximum_age) {
        const auto n=a.world.orientation*Eigen::Vector3d::UnitZ();
        result=probe_partial_full_geometry({a.world.center.x(),a.world.center.y(),a.world.center.z()},
            {n.x(),n.y(),n.z()},conversion.batch()->observations);
        partial_index=a.index;partial_stamp=a.world.header.stamp;
        RCLCPP_INFO(node.get_logger(),
            "stage=partial_full_region_precheck epoch=%u partial_frame=%u full_frame=%u "
            "current_partial=%u partial_budget_status=%u full_region_checked=0 "
            "identity_confirmed=0 path_clearance_checked=0",
            *epoch,a.index,state.source_frame_index(),current_partial_region ? 1U : 0U,
            static_cast<unsigned>(a.budget_status));
      }
    }
    RCLCPP_INFO(node.get_logger(),
        "stage=partial_full_association status=%u epoch=%u partial_frame=%u full_frame=%u "
        "partial_sec=%d partial_nsec=%u full_sec=%d full_nsec=%u "
        "rectangles=%zu shape_conflicts=%zu center_distance=%.6f normal_angle=%.6f "
        "uncertainty_checked=0 identity_confirmed=0",
        static_cast<unsigned>(result.status),*epoch,partial_index,state.source_frame_index(),
        partial_stamp.sec,partial_stamp.nanosec,state.world_header().stamp.sec,state.world_header().stamp.nanosec,
        result.compatible_rectangles,result.nearby_shape_conflicts,
        result.center_distance_m,result.signed_normal_angle_rad);
  }
};
PartialPassageMincoBridge::PartialPassageMincoBridge(rclcpp::Node & n,
    OpenVinsEventStateParserConfig c, racing_planning::RollingMincoShadowPolicy p)
    :impl_(std::make_unique<Impl>(n,std::move(c),p)) {}
PartialPassageMincoBridge::~PartialPassageMincoBridge()=default;
void PartialPassageMincoBridge::ingest(const nav_msgs::msg::Odometry & o) {impl_->ingest(o);}
void PartialPassageMincoBridge::inspect_full(const GateObservationBatchConversionResult & c,
    const SealedOpenVinsEventState & s) {impl_->inspect_full(c,s);}
}
