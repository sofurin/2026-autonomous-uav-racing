#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <px4_msgs/msg/estimator_status_flags.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>

#include "uav_controller/mission_controller.hpp"

namespace uav_controller
{

class MissionNode : public rclcpp::Node
{
public:
  MissionNode()
  : Node("obs_crossing_flight")
  {
    MissionConfig config{};
    config.allow_mission_start = declare_parameter("allow_mission_start", false);
    config.allow_arming_command = declare_parameter("allow_arming_command", false);
    config.takeoff_altitude_m = declare_parameter("takeoff_altitude_m", 1.0);
    config.forward_distance_m = declare_parameter("forward_distance_m", 1.0);
    config.hover_duration_s = declare_parameter("hover_duration_s", 5.0);
    config.warmup_duration_s = declare_parameter("warmup_duration_s", 1.0);
    config.preflight_stable_s = declare_parameter("preflight_stable_s", 2.0);
    config.preflight_max_speed_m_s = declare_parameter("preflight_max_speed_m_s", 0.15);
    config.preflight_max_drift_m = declare_parameter("preflight_max_drift_m", 0.15);
    config.position_timeout_s = declare_parameter("position_timeout_s", 1.0);
    config.phase_timeout_s = declare_parameter("phase_timeout_s", 20.0);
    config.target_tolerance_m = declare_parameter("target_tolerance_m", 0.25);
    config.target_max_speed_m_s = declare_parameter("target_max_speed_m_s", 0.20);
    config.max_altitude_m = declare_parameter("max_altitude_m", 2.0);
    config.max_horizontal_distance_m =
      declare_parameter("max_horizontal_distance_m", 3.0);
    config.enable_obs_alignment = declare_parameter("enable_obs_alignment", false);
    config.enable_obs_crossing = declare_parameter("enable_obs_crossing", false);
    config.obs_search_hold_mode = declare_parameter("obs_search_hold_mode", false);
    config.obs_search_min_altitude_m = declare_parameter(
      "obs_search_min_altitude_m", 0.30);
    config.obs_search_timeout_s = declare_parameter("obs_search_timeout_s", 8.0);
    config.obs_guidance_timeout_s = declare_parameter("obs_guidance_timeout_s", 0.5);
    config.alignment_gain = declare_parameter("alignment_gain", 0.7);
    config.obs_approach_standoff_m = declare_parameter(
      "obs_approach_standoff_m", 1.0);
    config.obs_approach_tolerance_m = declare_parameter(
      "obs_approach_tolerance_m", 0.10);
    config.max_alignment_horizontal_step_m = declare_parameter(
      "max_alignment_horizontal_step_m", 0.25);
    config.obs_cross_clearance_m = declare_parameter("obs_cross_clearance_m", 0.50);
    config.obs_cross_max_distance_m = declare_parameter("obs_cross_max_distance_m", 2.20);
    config.obs_cross_tolerance_m = declare_parameter("obs_cross_tolerance_m", 0.10);
    config.obs_cross_max_horizontal_error_m = declare_parameter(
      "obs_cross_max_horizontal_error_m", 0.20);
    config.obs_cross_max_vertical_error_m = declare_parameter(
      "obs_cross_max_vertical_error_m", 0.08);
    config.obs_cross_max_horizontal_speed_m_s = declare_parameter(
      "obs_cross_max_horizontal_speed_m_s", 0.15);
    config.obs_cross_max_vertical_speed_m_s = declare_parameter(
      "obs_cross_max_vertical_speed_m_s", 0.10);
    config.obs_cross_visual_servo_min_distance_m = declare_parameter(
      "obs_cross_visual_servo_min_distance_m", 0.65);
    config.max_alignment_vertical_step_m = declare_parameter(
      "max_alignment_vertical_step_m", 0.35);
    config.alignment_hold_s = declare_parameter("alignment_hold_s", 2.0);
    config.planned_descent_rate_m_s = declare_parameter("planned_descent_rate_m_s", 0.15);
    config.land_handoff_height_m = declare_parameter("land_handoff_height_m", 0.10);
    config.landed_timeout_s = declare_parameter("landed_timeout_s", 1.5);
    auto_start_ = declare_parameter("auto_start", false);
    command_retry_s_ = declare_parameter("command_retry_s", 1.0);
    command_retry_policy_.set_retry_s(command_retry_s_);
    health_timeout_s_ = declare_parameter("health_timeout_s", 1.5);
    const auto local_position_topic = declare_parameter(
      "local_position_topic", std::string{"/fmu/out/vehicle_local_position_v1"});
    const auto vehicle_status_topic = declare_parameter(
      "vehicle_status_topic", std::string{"/fmu/out/vehicle_status_v1"});
    const auto estimator_status_topic = declare_parameter(
      "estimator_status_topic", std::string{"/fmu/out/estimator_status_flags"});
    const auto vio_sanity_topic = declare_parameter(
      "vio_sanity_topic", std::string{"/uav/vio_sanity_ok"});
    const auto land_detected_topic = declare_parameter(
      "land_detected_topic", std::string{"/fmu/out/vehicle_land_detected"});
    const auto obs_guidance_topic = declare_parameter(
      "obs_guidance_topic", std::string{"/perception/obs/guidance_error"});
    const auto obs_guidance_valid_topic = declare_parameter(
      "obs_guidance_valid_topic", std::string{"/perception/obs/guidance_valid"});
    const auto obs_centered_topic = declare_parameter(
      "obs_centered_topic", std::string{"/perception/obs/centered"});
    mission_ = std::make_unique<MissionController>(config);

    const auto input_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
    local_position_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      local_position_topic, input_qos,
      [this](const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
        telemetry_.position_valid = msg->xy_valid && msg->z_valid &&
        std::isfinite(msg->x) && std::isfinite(msg->y) && std::isfinite(msg->z) &&
        std::isfinite(msg->heading);
        telemetry_.x = msg->x;
        telemetry_.y = msg->y;
        telemetry_.z = msg->z;
        telemetry_.heading = msg->heading;
        telemetry_.vx = msg->vx;
        telemetry_.vy = msg->vy;
        telemetry_.vz = msg->vz;
        telemetry_.velocity_valid = msg->v_xy_valid && msg->v_z_valid &&
        std::isfinite(msg->vx) && std::isfinite(msg->vy) && std::isfinite(msg->vz);
        telemetry_.heading_good_for_control = msg->heading_good_for_control;
        telemetry_.dead_reckoning = msg->dead_reckoning;
        last_position_rx_ = now();
        position_received_ = true;
      });
    vehicle_status_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
      vehicle_status_topic, input_qos,
      [this](const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
        telemetry_.armed = msg->arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
        telemetry_.offboard =
        msg->nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
        telemetry_.preflight_checks_pass = msg->pre_flight_checks_pass;
        telemetry_.failsafe = msg->failsafe;
        if (msg->system_id != 0) {
          target_system_ = msg->system_id;
        }
        if (msg->component_id != 0) {
          target_component_ = msg->component_id;
        }
        last_vehicle_status_rx_ = now();
        vehicle_status_received_ = true;
      });
    estimator_status_sub_ = create_subscription<px4_msgs::msg::EstimatorStatusFlags>(
      estimator_status_topic, input_qos,
      [this](const px4_msgs::msg::EstimatorStatusFlags::SharedPtr msg) {
        telemetry_.estimator_healthy = msg->cs_ev_pos && msg->cs_ev_hgt &&
        !msg->reject_hor_pos && !msg->reject_ver_pos &&
        !msg->cs_inertial_dead_reckoning;
        last_estimator_status_rx_ = now();
        estimator_status_received_ = true;
      });
    vio_sanity_sub_ = create_subscription<std_msgs::msg::Bool>(
      vio_sanity_topic, rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        telemetry_.vio_sanity_ok = msg->data;
        last_vio_sanity_rx_ = now();
        vio_sanity_received_ = true;
      });
    land_detected_sub_ = create_subscription<px4_msgs::msg::VehicleLandDetected>(
      land_detected_topic, input_qos,
      [this](const px4_msgs::msg::VehicleLandDetected::SharedPtr msg) {
        telemetry_.landed = msg->landed;
        last_land_detected_rx_ = now();
        land_detected_received_ = true;
      });
    obs_guidance_sub_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(
      obs_guidance_topic, 10,
      [this](const geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
        if (!std::isfinite(msg->vector.x) || !std::isfinite(msg->vector.y) ||
          !std::isfinite(msg->vector.z) || msg->vector.z < 0.0)
        {
          telemetry_.obs_guidance_valid = false;
          return;
        }
        telemetry_.obs_horizontal_error_m = msg->vector.x;
        telemetry_.obs_vertical_error_m = msg->vector.y;
        telemetry_.obs_forward_distance_m = msg->vector.z;
        last_obs_guidance_rx_ = now();
        obs_guidance_received_ = true;
      });
    obs_guidance_valid_sub_ = create_subscription<std_msgs::msg::Bool>(
      obs_guidance_valid_topic, 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        telemetry_.obs_guidance_valid = msg->data;
      });
    obs_centered_sub_ = create_subscription<std_msgs::msg::Bool>(
      obs_centered_topic, 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        telemetry_.obs_centered = msg->data;
      });

    offboard_mode_pub_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
      "/fmu/in/offboard_control_mode", 10);
    trajectory_pub_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
      "/fmu/in/trajectory_setpoint", 10);
    vehicle_command_pub_ = create_publisher<px4_msgs::msg::VehicleCommand>(
      "/fmu/in/vehicle_command", 10);
    state_pub_ = create_publisher<std_msgs::msg::String>(
      "~/state", rclcpp::QoS(1).transient_local());

    start_service_ = create_service<std_srvs::srv::Trigger>(
      "~/start",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success = mission_->start(seconds_now());
        response->message = response->success ?
        "Offboard mission started; waiting for valid PX4 local position" :
        "Mission start rejected (mission start disabled or mission already active)";
        publish_state(true);
      });
    abort_service_ = create_service<std_srvs::srv::Trigger>(
      "~/abort",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        const auto output = mission_->abort(seconds_now(), telemetry_);
        handle_output(output);
        response->success = true;
        response->message = "Mission abort processed";
        publish_state(true);
      });

    telemetry_.landed = false;
    timer_ = create_wall_timer(
      std::chrono::milliseconds(100), std::bind(&MissionNode::timer_callback, this));
    publish_state(true);

    RCLCPP_WARN(
      get_logger(),
      "PX4 Offboard can move a vehicle. allow_mission_start=%s "
      "allow_arming_command=%s auto_start=%s",
      config.allow_mission_start ? "true" : "false",
      config.allow_arming_command ? "true" : "false",
      auto_start_ ? "true" : "false");
  }

private:
  double seconds_now() const
  {
    return now().seconds();
  }

  uint64_t timestamp_us() const
  {
    return static_cast<uint64_t>(now().nanoseconds() / 1000);
  }

  void timer_callback()
  {
    if (auto_start_ && !auto_start_attempted_) {
      auto_start_attempted_ = true;
      if (!mission_->start(seconds_now())) {
        RCLCPP_ERROR(get_logger(), "auto_start was rejected; check allow_mission_start");
      }
    }

    telemetry_.position_age_s = position_received_ ?
      (now() - last_position_rx_).seconds() : std::numeric_limits<double>::infinity();
    telemetry_.obs_guidance_age_s = obs_guidance_received_ ?
      (now() - last_obs_guidance_rx_).seconds() :
      std::numeric_limits<double>::infinity();
    telemetry_.landed_age_s = land_detected_received_ ?
      (now() - last_land_detected_rx_).seconds() :
      std::numeric_limits<double>::infinity();
    if (!vehicle_status_received_ ||
      (now() - last_vehicle_status_rx_).seconds() > health_timeout_s_)
    {
      telemetry_.preflight_checks_pass = false;
      telemetry_.failsafe = true;
    }
    if (!estimator_status_received_ ||
      (now() - last_estimator_status_rx_).seconds() > health_timeout_s_)
    {
      telemetry_.estimator_healthy = false;
    }
    if (!vio_sanity_received_ ||
      (now() - last_vio_sanity_rx_).seconds() > health_timeout_s_)
    {
      telemetry_.vio_sanity_ok = false;
    }

    const auto previous_state = mission_->state();
    const auto output = mission_->update(seconds_now(), telemetry_);
    handle_output(output);
    if (mission_->state() != previous_state) {
      publish_state(true);
    }
  }

  void handle_output(const MissionOutput & output)
  {
    if (output.publish_setpoint) {
      publish_offboard_mode();
      publish_trajectory(output);
    }

    const double current_s = seconds_now();
    const auto request = command_retry_policy_.next_request(current_s, output);
    switch (request) {
      case VehicleCommandRequest::Land:
        publish_vehicle_command(
          px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND, 0.0F, 0.0F);
        break;
      case VehicleCommandRequest::Offboard:
        publish_vehicle_command(
          px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0F, 6.0F);
        break;
      case VehicleCommandRequest::Arm:
        publish_vehicle_command(
          px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM,
          static_cast<float>(px4_msgs::msg::VehicleCommand::ARMING_ACTION_ARM), 0.0F);
        break;
      case VehicleCommandRequest::None:
        return;
    }
    command_retry_policy_.mark_sent(request, current_s);
  }

  void publish_offboard_mode()
  {
    px4_msgs::msg::OffboardControlMode msg{};
    msg.timestamp = timestamp_us();
    msg.position = true;
    offboard_mode_pub_->publish(msg);
  }

  void publish_trajectory(const MissionOutput & output)
  {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    px4_msgs::msg::TrajectorySetpoint msg{};
    msg.timestamp = timestamp_us();
    msg.position = {
      static_cast<float>(output.target_x), static_cast<float>(output.target_y),
      static_cast<float>(output.target_z)};
    msg.velocity = {nan, nan, nan};
    msg.acceleration = {nan, nan, nan};
    msg.jerk = {nan, nan, nan};
    msg.yaw = static_cast<float>(output.target_yaw);
    msg.yawspeed = nan;
    trajectory_pub_->publish(msg);
  }

  void publish_vehicle_command(const uint32_t command, const float param1, const float param2)
  {
    px4_msgs::msg::VehicleCommand msg{};
    msg.timestamp = timestamp_us();
    msg.param1 = param1;
    msg.param2 = param2;
    msg.command = command;
    msg.target_system = target_system_;
    msg.target_component = target_component_;
    msg.source_system = 1;
    msg.source_component = 1;
    msg.from_external = true;
    vehicle_command_pub_->publish(msg);
  }

  void publish_state(const bool log)
  {
    std_msgs::msg::String msg{};
    msg.data = MissionController::state_name(mission_->state());
    if (!mission_->reason().empty()) {
      msg.data += ": " + mission_->reason();
    }
    state_pub_->publish(msg);
    if (log) {
      RCLCPP_INFO(get_logger(), "Mission state: %s", msg.data.c_str());
    }
  }

  std::unique_ptr<MissionController> mission_;
  Telemetry telemetry_{};
  bool auto_start_{false};
  bool auto_start_attempted_{false};
  bool position_received_{false};
  bool vehicle_status_received_{false};
  bool estimator_status_received_{false};
  bool vio_sanity_received_{false};
  bool obs_guidance_received_{false};
  bool land_detected_received_{false};
  uint8_t target_system_{1};
  uint8_t target_component_{1};
  double command_retry_s_{1.0};
  double health_timeout_s_{1.5};
  CommandRetryPolicy command_retry_policy_{1.0};
  rclcpp::Time last_position_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_vehicle_status_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_estimator_status_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_vio_sanity_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_obs_guidance_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_land_detected_rx_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_position_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;
  rclcpp::Subscription<px4_msgs::msg::EstimatorStatusFlags>::SharedPtr estimator_status_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr vio_sanity_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_detected_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr obs_guidance_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr obs_guidance_valid_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr obs_centered_sub_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_mode_pub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr abort_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace uav_controller

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<uav_controller::MissionNode>());
  rclcpp::shutdown();
  return 0;
}
