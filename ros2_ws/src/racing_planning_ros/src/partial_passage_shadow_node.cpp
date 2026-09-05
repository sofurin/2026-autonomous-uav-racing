#include "racing_planning_ros/partial_passage_continuity.hpp"
#include <racing_interfaces/msg/partial_passage_shadow.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <chrono>
#include <limits>

namespace racing_planning_ros {
using Assessment = racing_interfaces::msg::PartialPassageAssessment;
using Shadow = racing_interfaces::msg::PartialPassageShadow;

class PartialPassageShadowNode : public rclcpp::Node {
public:
  PartialPassageShadowNode() : Node("partial_passage_shadow") {
    enabled_ = declare_parameter("shadow_enabled", false);
    PartialPassageContinuityConfig continuity_config;
    timeout_ = continuity_config.maximum_age_s;
    // Fixed diagnostic thresholds are documented by PartialPassageContinuityConfig.
    continuity_ = std::make_unique<PartialPassageContinuity>(continuity_config);
    if (enabled_) {
      OpenVinsEventStateParserConfig config;
      config.calibration_id = declare_parameter<std::string>("openvins.calibration_id", "");
      if (config.calibration_id.empty() || config.calibration_id.find("INVALID") != std::string::npos)
        throw std::invalid_argument("explicit OpenVINS calibration is required");
      auto scalar = [this](const std::string & name) {
        return declare_parameter<double>("openvins." + name, std::numeric_limits<double>::quiet_NaN());
      };
      config.camera_to_imu_offset_s = scalar("camera_to_imu_offset_s");
      config.maximum_bracket_gap_s = scalar("maximum_bracket_gap_s");
      config.transform_translation_uncertainty_m = scalar("transform_translation_uncertainty_m");
      config.transform_rotation_uncertainty_rad = scalar("transform_rotation_uncertainty_rad");
      config.maximum_buffered_odometry_samples = 128;
      auto & t = config.imu_from_camera_depth_optical;
      t.translation.x = scalar("imu_from_camera_depth_optical.translation.x");
      t.translation.y = scalar("imu_from_camera_depth_optical.translation.y");
      t.translation.z = scalar("imu_from_camera_depth_optical.translation.z");
      t.rotation.x = scalar("imu_from_camera_depth_optical.rotation.x");
      t.rotation.y = scalar("imu_from_camera_depth_optical.rotation.y");
      t.rotation.z = scalar("imu_from_camera_depth_optical.rotation.z");
      t.rotation.w = scalar("imu_from_camera_depth_optical.rotation.w");
      parser_ = std::make_unique<OpenVinsEventStateParser>(config);
      std_msgs::msg::Header probe;
      probe.frame_id = "camera_depth_optical_frame";
      probe.stamp.sec = 1;
      if (parser_->try_make_event_state(probe, 1).rejection_reason !=
          OpenVinsEventStateRejectionReason::NoOdometry)
        throw std::invalid_argument("invalid OpenVINS configuration");
    }
    output_ = create_publisher<Shadow>(declare_parameter<std::string>(
        "shadow_topic", "/perception/gates/partial_passage_shadow"),
        rclcpp::QoS(1).reliable().transient_local());
    input_ = create_subscription<Assessment>(declare_parameter<std::string>(
        "assessment_topic", "/perception/gates/partial_passage_assessment"),
        rclcpp::QoS(1).reliable().transient_local(), [this](Assessment::ConstSharedPtr message) {
          pending_ = message;
          pending_receive_s_ = steady();
          source_index_ = message->source_frame_index;
          if (!enabled_) { clear(Shadow::STATUS_DISABLED); return; }
          if (message->status != Assessment::STATUS_CONDITIONAL_REGION &&
              message->status != Assessment::STATUS_NO_REGION) {
            clear(message->status == Assessment::STATUS_STALE ? Shadow::STATUS_STALE : Shadow::STATUS_REJECTED);
            return;
          }
          consume();
        });
    odometry_ = create_subscription<nav_msgs::msg::Odometry>(declare_parameter<std::string>(
        "odometry_topic", "/ov_msckf/odomimu"), rclcpp::QoS(128).reliable(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
          if (!parser_) return;
          const auto status = parser_->ingest_openvins_odometry(*message);
          if (status == OpenVinsOdometryIngestStatus::Accepted) consume();
          else if (status != OpenVinsOdometryIngestStatus::TimestampReplay)
            clear(Shadow::STATUS_REJECTED);
        });
    epoch_sub_ = create_subscription<std_msgs::msg::UInt32>(declare_parameter<std::string>(
        "target_epoch_topic", "/offboard_mission/target_epoch"), 10,
        [this](std_msgs::msg::UInt32::ConstSharedPtr message) {
          if (!epoch_ || *epoch_ != message->data) {
            epoch_ = message->data;
            source_floor_ = std::max(source_floor_, now().seconds());
            continuity_->set_epoch(*epoch_);
            clear(Shadow::STATUS_RESET);
          }
        });
    state_sub_ = create_subscription<std_msgs::msg::String>(declare_parameter<std::string>(
        "mission_state_topic", "/offboard_mission/state"), 10,
        [this](std_msgs::msg::String::ConstSharedPtr message) {
          if (message->data == "takeoff" && mission_state_ != "takeoff") {
            source_floor_ = std::max(source_floor_, now().seconds());
            continuity_->restart();
            clear(Shadow::STATUS_RESET);
          }
          mission_state_ = message->data;
        });
    watchdog_ = create_wall_timer(std::chrono::milliseconds(50), [this] {
      if (pending_) consume();
      if (last_status_ == Shadow::STATUS_CONSISTENT &&
          continuity_->poll(now().seconds(), steady()).status == PartialPassageContinuityStatus::Stale)
        clear(Shadow::STATUS_STALE);
    });
    parameter_guard_ = add_on_set_parameters_callback([](const auto &) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = false;
      result.reason = "restart this assessment session to change configuration";
      return result;
    });
    clear(enabled_ ? Shadow::STATUS_WAITING : Shadow::STATUS_DISABLED);
  }
private:
  static double steady() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  static geometry_msgs::msg::Point point(const Eigen::Vector3d & v) {
    geometry_msgs::msg::Point p; p.x = v.x(); p.y = v.y(); p.z = v.z(); return p;
  }
  void publish(uint8_t status, const PartialPassageContinuityResult * result = nullptr) {
    Shadow message;
    message.header.stamp = now(); message.header.frame_id = "global";
    message.status = enabled_ ? status : Shadow::STATUS_DISABLED;
    message.source_frame_index = source_index_; message.target_epoch = epoch_.value_or(0);
    message.assessment_only = true; message.path_clearance_checked = false;
    message.plane_pose.orientation.w = 0.0;
    if (result) message.consecutive_samples = result->consecutive_samples;
    if (result && result->geometry) {
      const auto & g = *result->geometry;
      message.header = g.header;
      message.plane_pose.position = point(g.center); message.target_point = point(g.target);
      auto & q = message.plane_pose.orientation;
      q.x = g.orientation.x(); q.y = g.orientation.y(); q.z = g.orientation.z(); q.w = g.orientation.w();
      for (const auto & v : g.polygon) message.feasible_polygon.push_back(point(v));
    }
    last_status_ = message.status; output_->publish(message);
  }
  void clear(uint8_t status) { pending_.reset(); continuity_->invalidate(); publish(status); }
  void consume() {
    if (!pending_ || !parser_) return;
    if (pending_->header.stamp.sec < 0 || pending_->header.stamp.nanosec >= 1000000000U) {
      clear(Shadow::STATUS_REJECTED); return;
    }
    if (steady() - pending_receive_s_ > timeout_) { clear(Shadow::STATUS_STALE); return; }
    const double stamp = rclcpp::Time(pending_->header.stamp).seconds();
    const double age = now().seconds() - stamp;
    if (!epoch_ || pending_->target_epoch != *epoch_ || stamp < source_floor_ ||
        age < 0.0 || age > timeout_) { clear(Shadow::STATUS_REJECTED); return; }
    if (pending_->status == Assessment::STATUS_NO_REGION) {
      const auto result = continuity_->observe_no_region(*pending_, now().seconds(), steady());
      pending_.reset();
      publish(static_cast<uint8_t>(result.status), &result);
      return;
    }
    auto state = parser_->try_make_event_state(pending_->header, pending_->source_frame_index);
    if (!state.accepted()) {
      if (state.rejection_reason == OpenVinsEventStateRejectionReason::NoOdometry ||
          state.rejection_reason == OpenVinsEventStateRejectionReason::ExtrapolationForbidden) {
        if (last_status_ != Shadow::STATUS_AWAITING_ODOMETRY) publish(Shadow::STATUS_AWAITING_ODOMETRY);
        return;
      }
      clear(Shadow::STATUS_REJECTED); return;
    }
    const auto result = continuity_->update(*pending_, *state.event_state, now().seconds(), steady());
    pending_.reset();
    publish(static_cast<uint8_t>(result.status), &result);
  }
  bool enabled_ = false;
  double timeout_ = 0.5, source_floor_ = 0.0, pending_receive_s_ = 0.0;
  uint8_t last_status_ = Shadow::STATUS_DISABLED;
  uint32_t source_index_ = 0;
  std::optional<uint32_t> epoch_;
  std::string mission_state_;
  std::unique_ptr<OpenVinsEventStateParser> parser_;
  std::unique_ptr<PartialPassageContinuity> continuity_;
  Assessment::ConstSharedPtr pending_;
  rclcpp::Publisher<Shadow>::SharedPtr output_;
  rclcpp::Subscription<Assessment>::SharedPtr input_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr epoch_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
};
}
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  try { rclcpp::spin(std::make_shared<racing_planning_ros::PartialPassageShadowNode>()); }
  catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("partial_passage_shadow"), "%s", e.what());
    rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown(); return 0;
}
