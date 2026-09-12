#include "preview_frame_join.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/u_int32_multi_array.hpp>
#include <chrono>
class PreviewJoinNode:public rclcpp::Node {
 public:
  PreviewJoinNode():Node("ir_preview_join") {
    pub_=create_publisher<ir_preview::Batch>("preview_detections",rclcpp::SensorDataQoS().keep_last(2));
    base_=create_subscription<ir_preview::Batch>("baseline",rclcpp::SensorDataQoS().keep_last(4),[this](ir_preview::Batch::ConstSharedPtr m){
      const auto t=clock_ns();join_.baseline(*m,t);flush(t);
    });
    extra_=create_subscription<ir_preview::Batch>("supplemental",rclcpp::QoS(4),[this](ir_preview::Batch::ConstSharedPtr m){
      const auto t=clock_ns();if(epoch_seen_ && resets_.size()==5)join_.supplement(*m,t);flush(t);
    });
    epoch_sub_=create_subscription<std_msgs::msg::UInt32>("target_epoch",rclcpp::QoS(1).reliable().transient_local(),[this](std_msgs::msg::UInt32::ConstSharedPtr m){
      auto t=clock_ns();if(!epoch_seen_ || epoch_!=m->data)join_.reset(t);epoch_=m->data;epoch_seen_=true;
    });
    reset_sub_=create_subscription<std_msgs::msg::UInt32MultiArray>("reset_counters",rclcpp::QoS(2),[this](std_msgs::msg::UInt32MultiArray::ConstSharedPtr m){
      auto t=clock_ns();if(m->data.size()!=5 || resets_!=m->data)join_.reset(t);resets_=m->data;
    });
    timer_=create_wall_timer(std::chrono::milliseconds(2),[this]{flush(clock_ns());});
  }
 private:
  ir_preview::FrameJoin join_;int64_t last_clock_{-1};bool epoch_seen_{false};uint32_t epoch_{};
  std::vector<uint32_t> resets_;
  rclcpp::Publisher<ir_preview::Batch>::SharedPtr pub_;
  rclcpp::Subscription<ir_preview::Batch>::SharedPtr base_,extra_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr epoch_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt32MultiArray>::SharedPtr reset_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  int64_t clock_ns(){auto t=now().nanoseconds();if(last_clock_>=0 && t<last_clock_){join_.reset(t);epoch_seen_=false;resets_.clear();}last_clock_=t;return t;}
  void flush(int64_t t){for(auto& b:join_.drain(t))pub_->publish(b);}
};
int main(int argc,char** argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<PreviewJoinNode>());rclcpp::shutdown();}
