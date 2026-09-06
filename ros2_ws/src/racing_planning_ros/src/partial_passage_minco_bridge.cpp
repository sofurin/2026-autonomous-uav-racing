#include "racing_planning_ros/partial_passage_minco_bridge.hpp"
#include "racing_planning_ros/ros_event_time_token.hpp"
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <deque>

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
  void clear(uint8_t status) { pending.clear(); continuity.invalidate(); publish_empty(status); }
  void receive(A::ConstSharedPtr a) {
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
};
PartialPassageMincoBridge::PartialPassageMincoBridge(rclcpp::Node & n,
    OpenVinsEventStateParserConfig c, racing_planning::RollingMincoShadowPolicy p)
    :impl_(std::make_unique<Impl>(n,std::move(c),p)) {}
PartialPassageMincoBridge::~PartialPassageMincoBridge()=default;
void PartialPassageMincoBridge::ingest(const nav_msgs::msg::Odometry & o) {impl_->ingest(o);}
}
