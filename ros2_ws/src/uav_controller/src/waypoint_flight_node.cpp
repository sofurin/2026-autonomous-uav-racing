/**
 * @file waypoint_flight_node.cpp
 * @brief RC-authorized autonomous takeoff, hover/square, and landing.
 *
 * Safety contract:
 *   1. The node must observe DISARMED before it accepts an ARM rising edge.
 *   2. The companion computer never arms the vehicle.
 *   3. PX4 must report fresh, valid local position and active EV position
 *      fusion continuously before OFFBOARD is requested.
 *   4. Leaving OFFBOARD cancels the authorization until disarm/re-arm, except
 *      for a contact-confirmed AUTO_LAND interruption that must retry LAND.
 *   5. LAND is retried until PX4 reports AUTO_LAND.
 */

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <px4_msgs/msg/estimator_status_flags.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include "landing_mode_policy.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <stdexcept>
#include <string>
#include <utility>

enum class FlightPhase : uint8_t
{
  WAIT_ARM = 0,
  PREFLIGHT_WARMUP,
  SWITCH_OFFBOARD,
  TAKEOFF,
  HOVER,
  SQUARE_FORWARD,
  SQUARE_RIGHT,
  SQUARE_BACKWARD,
  SQUARE_LEFT,
  PRELAND_SETTLE,
  SOFT_DESCENT,
  LANDING,
  COMPLETE,
};

class WaypointFlightNode : public rclcpp::Node
{
public:
  WaypointFlightNode()
  : Node("waypoint_flight")
  {
    using namespace std::chrono_literals;

    declare_parameter<bool>("use_topic_version_suffix", false);
    declare_parameter<bool>("auto_takeoff_enable", true);
    declare_parameter<std::string>("flight_mode", "hover");
    declare_parameter<double>("takeoff_altitude_m", 0.5);
    declare_parameter<double>("hover_duration_s", 10.0);
    declare_parameter<double>("square_side_m", 0.5);
    declare_parameter<double>("planned_descent_rate_m_s", 0.15);
    declare_parameter<double>("land_handoff_height_m", 0.10);
    declare_parameter<std::string>("vio_odom_topic", "/ov_msckf/odomimu");
    declare_parameter<double>("preflight_max_vio_speed_rms_m_s", 0.05);

    const bool use_version_suffix = get_parameter("use_topic_version_suffix").as_bool();
    const std::string suffix = use_version_suffix ? "_v1" : "";
    _auto_takeoff_enable = get_parameter("auto_takeoff_enable").as_bool();
    _flight_mode = get_parameter("flight_mode").as_string();
    _takeoff_alt = get_parameter("takeoff_altitude_m").as_double();
    _hover_duration = get_parameter("hover_duration_s").as_double();
    _square_side = get_parameter("square_side_m").as_double();
    _planned_descent_rate = get_parameter("planned_descent_rate_m_s").as_double();
    _land_handoff_height = get_parameter("land_handoff_height_m").as_double();
    _preflight_max_vio_speed_rms =
      get_parameter("preflight_max_vio_speed_rms_m_s").as_double();
    const std::string vio_odom_topic = get_parameter("vio_odom_topic").as_string();
    if (_preflight_max_vio_speed_rms <= 0.0) {
      throw std::invalid_argument("preflight_max_vio_speed_rms_m_s must be positive");
    }
    if (!std::isfinite(_takeoff_alt) || _takeoff_alt <= 0.0 ||
      !std::isfinite(_hover_duration) || _hover_duration < 0.0 ||
      !std::isfinite(_square_side) || _square_side <= 0.0 ||
      !std::isfinite(_planned_descent_rate) || _planned_descent_rate <= 0.0 ||
      _planned_descent_rate > 0.30 ||
      !std::isfinite(_land_handoff_height) || _land_handoff_height < 0.05 ||
      _land_handoff_height >= _takeoff_alt)
    {
      throw std::invalid_argument(
              "takeoff_altitude_m and square_side_m must be finite and positive; "
              "hover_duration_s must be finite and non-negative; "
              "planned_descent_rate_m_s must be in (0, 0.30]; "
              "land_handoff_height_m must be in [0.05, takeoff_altitude_m)");
    }

    if (_flight_mode != "hover" && _flight_mode != "square") {
      RCLCPP_WARN(get_logger(), "Unknown flight_mode '%s'; using hover", _flight_mode.c_str());
      _flight_mode = "hover";
    }

    sub_vehicle_status_ = create_subscription<px4_msgs::msg::VehicleStatus>(
      "fmu/out/vehicle_status" + suffix, rclcpp::SensorDataQoS(),
      [this](px4_msgs::msg::VehicleStatus::SharedPtr msg) { on_vehicle_status(*msg); });

    sub_local_position_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      "fmu/out/vehicle_local_position" + suffix, rclcpp::SensorDataQoS(),
      [this](px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) { on_local_position(*msg); });

    sub_estimator_flags_ = create_subscription<px4_msgs::msg::EstimatorStatusFlags>(
      "fmu/out/estimator_status_flags", rclcpp::SensorDataQoS(),
      [this](px4_msgs::msg::EstimatorStatusFlags::SharedPtr msg) { on_estimator_flags(*msg); });

    sub_land_detected_ = create_subscription<px4_msgs::msg::VehicleLandDetected>(
      "fmu/out/vehicle_land_detected", rclcpp::SensorDataQoS(),
      [this](px4_msgs::msg::VehicleLandDetected::SharedPtr msg) { on_land_detected(*msg); });

    sub_command_ack_ = create_subscription<px4_msgs::msg::VehicleCommandAck>(
      "fmu/out/vehicle_command_ack", rclcpp::SensorDataQoS(),
      [this](px4_msgs::msg::VehicleCommandAck::SharedPtr msg) { on_command_ack(*msg); });

    sub_vio_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      vio_odom_topic, rclcpp::SystemDefaultsQoS(),
      [this](nav_msgs::msg::Odometry::SharedPtr msg) { on_vio_odometry(*msg); });

    auto sanity_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    sub_vio_sanity_ = create_subscription<std_msgs::msg::Bool>(
      "/uav/vio_sanity_ok", sanity_qos,
      [this](std_msgs::msg::Bool::SharedPtr msg) {
        _have_vio_sanity = true;
        _vio_sanity_ok = msg->data;
        _last_vio_sanity = now();
      });

    pub_setpoint_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
      "fmu/in/trajectory_setpoint", rclcpp::SensorDataQoS());
    pub_control_mode_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
      "fmu/in/offboard_control_mode", rclcpp::SensorDataQoS());
    pub_command_ = create_publisher<px4_msgs::msg::VehicleCommand>(
      "fmu/in/vehicle_command", 10);

    timer_ = create_wall_timer(33ms, [this]() { control_loop(); });

    if (_auto_takeoff_enable) {
      RCLCPP_WARN(get_logger(),
        "AUTO TAKEOFF ENABLED: start disarmed, wait for VIO READY, then arm with RC");
    } else {
      RCLCPP_INFO(get_logger(), "Auto takeoff disabled; no flight command will be sent");
    }
  }

private:
  static constexpr int PREFLIGHT_STABLE_CYCLES = 60;  // 2 s at 30 Hz
  static constexpr int VIO_LOST_TIMEOUT_CYCLES = 30;  // 1 s at 30 Hz
  static constexpr int SQUARE_SETTLE_CYCLES = 15;  // 0.5 s at 30 Hz
  static constexpr int PRELAND_SETTLE_CYCLES = 15;  // 0.5 s at 30 Hz
  static constexpr int SOFT_DESCENT_HANDOFF_CYCLES = 5;  // 0.165 s at 30 Hz
  static constexpr int SOFT_DESCENT_OVERSPEED_CYCLES = 6;  // 0.2 s at 30 Hz
  // PX4 publishes these topics at different rates on the current DDS bridge:
  // local position ~50 Hz, vehicle status ~2 Hz, estimator flags ~1 Hz.
  // Keep the fast position watchdog strict. Slower health topics get normal
  // scheduling margin; the one-second flight-health debounce absorbs an
  // isolated missed estimator-status sample.
  static constexpr double LOCAL_POSITION_TIMEOUT_S = 0.25;
  static constexpr double VEHICLE_STATUS_TIMEOUT_S = 1.0;
  static constexpr double ESTIMATOR_FLAGS_TIMEOUT_S = 1.5;
  static constexpr double LAND_DETECTOR_TIMEOUT_S = 1.0;
  static constexpr double SOFT_DESCENT_LAND_DETECTOR_TIMEOUT_S = 1.5;
  static constexpr double GROUND_CONFIRM_TIMEOUT_S = 2.0;
  static constexpr double VIO_ODOM_TIMEOUT_S = 0.20;
  static constexpr double VIO_SANITY_TIMEOUT_S = 1.0;
  static constexpr double VIO_SPEED_RMS_WINDOW_S = 0.50;
  static constexpr double WARMUP_DURATION_S = 1.0;
  static constexpr double COMMAND_RETRY_S = 0.5;
  static constexpr double OFFBOARD_ACK_TIMEOUT_S = 3.0;
  static constexpr float PREFLIGHT_MAX_SPEED_M_S = 0.15f;
  static constexpr float PREFLIGHT_MAX_DRIFT_M = 0.10f;
  static constexpr float MAX_HORIZONTAL_ACCURACY_M = 0.30f;
  static constexpr float MAX_VERTICAL_ACCURACY_M = 0.30f;
  static constexpr float TAKEOFF_MAX_HORIZONTAL_ERROR_M = 0.15f;
  static constexpr float TAKEOFF_MAX_HEADING_ERROR_RAD = 0.35f;
  static constexpr float TAKEOFF_MAX_WRONG_WAY_Z_M = 0.15f;
  static constexpr float TAKEOFF_TARGET_HORIZONTAL_TOLERANCE_M = 0.12f;
  static constexpr float TAKEOFF_TARGET_VERTICAL_TOLERANCE_M = 0.08f;
  static constexpr float TAKEOFF_TARGET_MAX_SPEED_M_S = 0.20f;
  static constexpr float HOVER_MAX_HORIZONTAL_ERROR_M = 0.20f;
  static constexpr float PRELAND_MAX_POSITION_ERROR_M = 0.12f;
  static constexpr float PRELAND_MAX_VERTICAL_ERROR_M = 0.08f;
  static constexpr float PRELAND_MAX_SPEED_M_S = 0.15f;
  static constexpr float SOFT_DESCENT_HANDOFF_TOLERANCE_M = 0.03f;
  static constexpr float SOFT_DESCENT_MAX_DOWN_SPEED_M_S = 0.35f;
  static constexpr float SQUARE_TARGET_TOLERANCE_M = 0.08f;
  static constexpr float SQUARE_TARGET_MAX_SPEED_M_S = 0.15f;
  static constexpr float SQUARE_BOUNDARY_MARGIN_M = 0.25f;
  static constexpr float SQUARE_MAX_ALTITUDE_ERROR_M = 0.25f;
  static constexpr double TAKEOFF_TIMEOUT_S = 12.0;
  static constexpr double SQUARE_LEG_TIMEOUT_S = 10.0;
  static constexpr double PRELAND_SETTLE_TIMEOUT_S = 5.0;
  static constexpr double SOFT_DESCENT_TIMEOUT_MARGIN_S = 2.0;

  std::string _flight_mode{"hover"};
  FlightPhase _phase{FlightPhase::WAIT_ARM};
  bool _auto_takeoff_enable{true};
  bool _seen_disarmed{false};
  bool _arm_authorized{false};
  bool _armed{false};
  bool _offboard_engaged{false};
  bool _auto_land_engaged{false};
  bool _failsafe{false};
  bool _preflight_checks_pass{false};
  bool _pos_valid{false};
  bool _velocity_valid{false};
  bool _vio_fusing{false};
  bool _vio_height_fusing{false};
  bool _heading_good_for_control{false};
  bool _local_dead_reckoning{true};
  bool _reject_hor_pos{true};
  bool _reject_ver_pos{true};
  bool _inertial_dead_reckoning{true};
  bool _arm_offset_captured{false};
  bool _command_sent{false};
  bool _have_vehicle_status{false};
  bool _have_local_position{false};
  bool _have_estimator_flags{false};
  bool _have_land_detected{false};
  bool _have_ground_confirmation{false};
  bool _have_vio_sanity{false};
  bool _vio_sanity_ok{false};
  bool _ground_contact{true};
  bool _maybe_landed{true};
  bool _landed{true};
  int _preflight_ready_cycles{0};
  int _vio_lost_cycles{0};
  int _square_settle_cycles{0};
  int _preland_settle_cycles{0};
  int _soft_descent_handoff_cycles{0};
  int _soft_descent_overspeed_cycles{0};

  uint8_t _vehicle_system_id{1};
  uint8_t _vehicle_component_id{1};
  uint8_t _curr_xy_reset_counter{0};
  uint8_t _curr_z_reset_counter{0};
  uint8_t _curr_heading_reset_counter{0};
  uint8_t _arm_xy_reset_counter{0};
  uint8_t _arm_z_reset_counter{0};
  uint8_t _arm_heading_reset_counter{0};

  double _takeoff_alt{0.5};
  double _hover_duration{10.0};
  double _square_side{0.5};
  double _planned_descent_rate{0.15};
  double _land_handoff_height{0.10};
  double _soft_descent_timeout{5.0};

  float _arm_x{0.0f};
  float _arm_y{0.0f};
  float _arm_z{0.0f};
  float _arm_yaw{0.0f};
  float _curr_x{0.0f};
  float _curr_y{0.0f};
  float _curr_z{0.0f};
  float _curr_yaw{0.0f};
  float _curr_vx{0.0f};
  float _curr_vy{0.0f};
  float _curr_vz{0.0f};
  float _curr_eph{INFINITY};
  float _curr_epv{INFINITY};
  float _preflight_anchor_x{0.0f};
  float _preflight_anchor_y{0.0f};
  float _preflight_anchor_z{0.0f};
  float _target_x{0.0f};
  float _target_y{0.0f};
  float _target_z{0.0f};
  float _target_yaw{0.0f};
  float _soft_descent_start_z{0.0f};
  float _soft_descent_handoff_z{0.0f};
  double _preflight_max_vio_speed_rms{0.05};
  double _vio_speed_rms{INFINITY};
  double _vio_speed_sq_sum{0.0};

  rclcpp::Time _phase_start{now()};
  rclcpp::Time _last_command{now()};
  rclcpp::Time _last_vehicle_status{now()};
  rclcpp::Time _last_local_position{now()};
  rclcpp::Time _last_estimator_flags{now()};
  rclcpp::Time _last_land_detected{now()};
  rclcpp::Time _last_ground_confirmation{now()};
  rclcpp::Time _last_vio_odom{now()};
  rclcpp::Time _last_vio_sanity{now()};

  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr sub_vehicle_status_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr sub_local_position_;
  rclcpp::Subscription<px4_msgs::msg::EstimatorStatusFlags>::SharedPtr sub_estimator_flags_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr sub_land_detected_;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr sub_command_ack_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_vio_odom_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_vio_sanity_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr pub_setpoint_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr pub_control_mode_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr pub_command_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::deque<std::pair<rclcpp::Time, double>> _vio_speed_sq_window;

  uint64_t timestamp_us()
  {
    return static_cast<uint64_t>(get_clock()->now().nanoseconds() / 1000);
  }

  void reset_mission()
  {
    _phase = FlightPhase::WAIT_ARM;
    _arm_authorized = false;
    _offboard_engaged = false;
    _auto_land_engaged = false;
    _arm_offset_captured = false;
    _command_sent = false;
    _preflight_ready_cycles = 0;
    _vio_lost_cycles = 0;
    _square_settle_cycles = 0;
    _preland_settle_cycles = 0;
    _soft_descent_handoff_cycles = 0;
    _soft_descent_overspeed_cycles = 0;
    _phase_start = now();
  }

  void on_vehicle_status(const px4_msgs::msg::VehicleStatus & msg)
  {
    _have_vehicle_status = true;
    _last_vehicle_status = now();
    if (msg.system_id != 0) {
      _vehicle_system_id = msg.system_id;
    }
    if (msg.component_id != 0) {
      _vehicle_component_id = msg.component_id;
    }
    const bool was_armed = _armed;
    _armed = msg.arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    _failsafe = msg.failsafe;
    _preflight_checks_pass = msg.pre_flight_checks_pass;
    const bool in_offboard =
      msg.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
    const bool in_auto_land =
      msg.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LAND;
    _auto_land_engaged = in_auto_land;

    if (!_armed) {
      _seen_disarmed = true;
      if (was_armed) {
        _have_ground_confirmation = false;
        RCLCPP_INFO(get_logger(), "Disarmed; mission reset");
        reset_mission();
      }
      return;
    }

    if (!was_armed && _armed && _seen_disarmed && _auto_takeoff_enable) {
      if (ground_confirmed_recently()) {
        _arm_authorized = true;
        _preflight_ready_cycles = 0;
        RCLCPP_INFO(get_logger(),
          "RC arm edge accepted with pre-arm ground confirmation; waiting for stable VIO");
      } else {
        _arm_authorized = false;
        RCLCPP_ERROR(get_logger(),
          "RC arm edge rejected: no recent pre-arm landed confirmation; disarm and retry");
      }
    }

    if (_offboard_engaged && !in_offboard && !in_auto_land &&
        _phase != FlightPhase::COMPLETE) {
      const auto mode_loss_action = uav_controller::landing_mode_loss_action(
        _phase == FlightPhase::LANDING,
        _armed,
        land_detector_fresh(now()),
        _ground_contact,
        _maybe_landed,
        _landed);
      if (mode_loss_action == uav_controller::LandingModeLossAction::RetryLand) {
        RCLCPP_WARN(get_logger(),
          "AUTO_LAND exited after ground contact; retaining landing phase and retrying LAND");
        return;
      }
      _arm_authorized = false;
      RCLCPP_WARN(get_logger(),
        "OFFBOARD exited; companion released control. Disarm/re-arm to authorize again");
      reset_mission();
      return;
    }

    if (!_offboard_engaged && in_offboard) {
      _offboard_engaged = true;
      RCLCPP_INFO(get_logger(), "PX4 entered OFFBOARD");
    }
  }

  void on_local_position(const px4_msgs::msg::VehicleLocalPosition & msg)
  {
    _have_local_position = true;
    _last_local_position = now();
    _pos_valid = msg.xy_valid && msg.z_valid &&
      std::isfinite(msg.x) && std::isfinite(msg.y) &&
      std::isfinite(msg.z) && std::isfinite(msg.heading);
    _velocity_valid = msg.v_xy_valid && msg.v_z_valid &&
      std::isfinite(msg.vx) && std::isfinite(msg.vy) && std::isfinite(msg.vz);
    _curr_x = msg.x;
    _curr_y = msg.y;
    _curr_z = msg.z;
    _curr_yaw = msg.heading;
    _curr_vx = msg.vx;
    _curr_vy = msg.vy;
    _curr_vz = msg.vz;
    _curr_eph = msg.eph;
    _curr_epv = msg.epv;
    _heading_good_for_control = msg.heading_good_for_control;
    _local_dead_reckoning = msg.dead_reckoning;
    _curr_xy_reset_counter = msg.xy_reset_counter;
    _curr_z_reset_counter = msg.z_reset_counter;
    _curr_heading_reset_counter = msg.heading_reset_counter;
  }

  void on_estimator_flags(const px4_msgs::msg::EstimatorStatusFlags & msg)
  {
    _have_estimator_flags = true;
    _last_estimator_flags = now();
    _vio_fusing = msg.cs_ev_pos;
    _vio_height_fusing = msg.cs_ev_hgt;
    _reject_hor_pos = msg.reject_hor_pos;
    _reject_ver_pos = msg.reject_ver_pos;
    _inertial_dead_reckoning = msg.cs_inertial_dead_reckoning;
  }

  void on_land_detected(const px4_msgs::msg::VehicleLandDetected & msg)
  {
    _have_land_detected = true;
    _last_land_detected = now();
    _ground_contact = msg.ground_contact;
    _maybe_landed = msg.maybe_landed;
    _landed = msg.landed;
    if (!_armed && msg.landed) {
      _have_ground_confirmation = true;
      _last_ground_confirmation = _last_land_detected;
    }
  }

  void on_command_ack(const px4_msgs::msg::VehicleCommandAck & msg)
  {
    if (msg.command != px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE &&
        msg.command != px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND) {
      return;
    }
    if (msg.result == px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED ||
        msg.result == px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_IN_PROGRESS) {
      RCLCPP_INFO(get_logger(), "PX4 command ack: command=%u result=%u", msg.command, msg.result);
    } else {
      RCLCPP_WARN(get_logger(),
        "PX4 command rejected: command=%u result=%u reason=%u detail=%d",
        msg.command, msg.result, msg.result_param1, msg.result_param2);
    }
  }

  void on_vio_odometry(const nav_msgs::msg::Odometry & msg)
  {
    const auto & velocity = msg.twist.twist.linear;
    if (!std::isfinite(velocity.x) || !std::isfinite(velocity.y) ||
      !std::isfinite(velocity.z))
    {
      _vio_speed_rms = INFINITY;
      return;
    }

    const auto current = now();
    _last_vio_odom = current;
    const double speed_sq =
      velocity.x * velocity.x + velocity.y * velocity.y + velocity.z * velocity.z;
    _vio_speed_sq_window.emplace_back(current, speed_sq);
    _vio_speed_sq_sum += speed_sq;
    while (!_vio_speed_sq_window.empty() &&
      (current - _vio_speed_sq_window.front().first).seconds() > VIO_SPEED_RMS_WINDOW_S)
    {
      _vio_speed_sq_sum -= _vio_speed_sq_window.front().second;
      _vio_speed_sq_window.pop_front();
    }
    if (!_vio_speed_sq_window.empty()) {
      _vio_speed_rms = std::sqrt(
        std::max(0.0, _vio_speed_sq_sum) /
        static_cast<double>(_vio_speed_sq_window.size()));
    }
  }

  bool vehicle_status_fresh(const rclcpp::Time & current) const
  {
    return _have_vehicle_status &&
      (current - _last_vehicle_status).seconds() < VEHICLE_STATUS_TIMEOUT_S;
  }

  bool local_position_fresh(const rclcpp::Time & current) const
  {
    return _have_local_position &&
      (current - _last_local_position).seconds() < LOCAL_POSITION_TIMEOUT_S;
  }

  bool estimator_flags_fresh(const rclcpp::Time & current) const
  {
    return _have_estimator_flags &&
      (current - _last_estimator_flags).seconds() < ESTIMATOR_FLAGS_TIMEOUT_S;
  }

  bool land_detector_fresh(const rclcpp::Time & current) const
  {
    return _have_land_detected &&
      (current - _last_land_detected).seconds() < LAND_DETECTOR_TIMEOUT_S;
  }

  bool ground_confirmed_recently() const
  {
    return _have_ground_confirmation &&
      (now() - _last_ground_confirmation).seconds() < GROUND_CONFIRM_TIMEOUT_S;
  }

  bool inputs_fresh() const
  {
    const auto current = now();
    return vehicle_status_fresh(current) &&
           local_position_fresh(current) &&
           estimator_flags_fresh(current);
  }

  bool vio_sanity_healthy() const
  {
    return _have_vio_sanity && _vio_sanity_ok &&
      (now() - _last_vio_sanity).seconds() < VIO_SANITY_TIMEOUT_S;
  }

  bool raw_vio_available() const
  {
    return !_vio_speed_sq_window.empty() &&
      (now() - _last_vio_odom).seconds() < VIO_ODOM_TIMEOUT_S &&
      std::isfinite(_vio_speed_rms);
  }

  bool raw_vio_preflight_stable() const
  {
    return raw_vio_available() &&
      _vio_speed_rms <= _preflight_max_vio_speed_rms;
  }

  float preflight_speed_m_s() const
  {
    return std::sqrt(
      _curr_vx * _curr_vx + _curr_vy * _curr_vy + _curr_vz * _curr_vz);
  }

  float preflight_drift_m() const
  {
    const float dx = _curr_x - _preflight_anchor_x;
    const float dy = _curr_y - _preflight_anchor_y;
    const float dz = _curr_z - _preflight_anchor_z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
  }

  bool preflight_motion_stable() const
  {
    if (!_velocity_valid || preflight_speed_m_s() > PREFLIGHT_MAX_SPEED_M_S) {
      return false;
    }
    return _preflight_ready_cycles == 0 ||
      preflight_drift_m() <= PREFLIGHT_MAX_DRIFT_M;
  }

  bool position_accuracy_ok() const
  {
    return std::isfinite(_curr_eph) && std::isfinite(_curr_epv) &&
      _curr_eph <= MAX_HORIZONTAL_ACCURACY_M &&
      _curr_epv <= MAX_VERTICAL_ACCURACY_M;
  }

  float takeoff_horizontal_error_m() const
  {
    return std::hypot(_curr_x - _arm_x, _curr_y - _arm_y);
  }

  float takeoff_heading_error_rad() const
  {
    const float delta = _curr_yaw - _arm_yaw;
    return std::abs(std::atan2(std::sin(delta), std::cos(delta)));
  }

  bool preflight_ready() const
  {
    return _arm_authorized && _armed && _preflight_checks_pass &&
           !_failsafe && vio_sanity_healthy() &&
           _vio_fusing && _vio_height_fusing &&
           !_reject_hor_pos && !_reject_ver_pos && !_inertial_dead_reckoning &&
           !_local_dead_reckoning && _heading_good_for_control &&
           _pos_valid && _velocity_valid && position_accuracy_ok() &&
           preflight_motion_stable() && raw_vio_preflight_stable() && inputs_fresh();
  }

  bool flight_health_ok() const
  {
    return _armed && !_failsafe && _vio_fusing && _vio_height_fusing &&
           vio_sanity_healthy() &&
           !_reject_hor_pos && !_reject_ver_pos && !_inertial_dead_reckoning &&
           !_local_dead_reckoning && _heading_good_for_control &&
           _pos_valid && position_accuracy_ok() && inputs_fresh();
  }

  // Once an OFFBOARD request has been sent, the motors/control loops can
  // introduce a small VIO velocity transient before the ~2 Hz VehicleStatus
  // callback reports that PX4 entered OFFBOARD. Keep every critical health
  // and raw-stream availability check throughout that acknowledgement window,
  // but do not re-apply the stationary RMS threshold: it is specifically for
  // proving the vehicle was still before the OFFBOARD request.
  bool offboard_takeoff_health_ok() const
  {
    return _arm_authorized && _preflight_checks_pass && flight_health_ok() &&
           _velocity_valid && preflight_motion_stable() && raw_vio_available();
  }

  void start_phase(FlightPhase next)
  {
    _phase = next;
    _phase_start = now();
    _command_sent = false;
    _square_settle_cycles = 0;
    _preland_settle_cycles = 0;
    _soft_descent_handoff_cycles = 0;
    _soft_descent_overspeed_cycles = 0;
  }

  void capture_arm_offset()
  {
    _arm_x = _curr_x;
    _arm_y = _curr_y;
    _arm_z = _curr_z;
    _arm_yaw = _curr_yaw;
    _arm_xy_reset_counter = _curr_xy_reset_counter;
    _arm_z_reset_counter = _curr_z_reset_counter;
    _arm_heading_reset_counter = _curr_heading_reset_counter;
    _arm_offset_captured = true;
    RCLCPP_INFO(get_logger(), "VIO-stable origin NED(%.2f, %.2f, %.2f)",
      _arm_x, _arm_y, _arm_z);
  }

  bool local_position_reset_detected() const
  {
    return _arm_offset_captured &&
      (_curr_xy_reset_counter != _arm_xy_reset_counter ||
       _curr_z_reset_counter != _arm_z_reset_counter ||
       _curr_heading_reset_counter != _arm_heading_reset_counter);
  }

  void set_target(float rel_x, float rel_y, float rel_z, float rel_yaw)
  {
    _target_x = _arm_x + rel_x;
    _target_y = _arm_y + rel_y;
    _target_z = _arm_z - rel_z;
    _target_yaw = _arm_yaw + rel_yaw;
  }

  float target_error_m() const
  {
    if (!_pos_valid || !inputs_fresh()) {
      return INFINITY;
    }
    const float dx = _curr_x - _target_x;
    const float dy = _curr_y - _target_y;
    const float dz = _curr_z - _target_z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
  }

  bool target_reached(float tolerance_m) const
  {
    return target_error_m() <= tolerance_m;
  }

  bool takeoff_target_reached() const
  {
    if (!_pos_valid || !_velocity_valid || !inputs_fresh()) {
      return false;
    }
    const float horizontal_error =
      std::hypot(_curr_x - _target_x, _curr_y - _target_y);
    const float vertical_error = std::abs(_curr_z - _target_z);
    return horizontal_error <= TAKEOFF_TARGET_HORIZONTAL_TOLERANCE_M &&
           vertical_error <= TAKEOFF_TARGET_VERTICAL_TOLERANCE_M &&
           preflight_speed_m_s() <= TAKEOFF_TARGET_MAX_SPEED_M_S;
  }

  void fill_command_route(px4_msgs::msg::VehicleCommand & cmd)
  {
    cmd.timestamp = timestamp_us();
    cmd.target_system = _vehicle_system_id;
    cmd.target_component = _vehicle_component_id;
    cmd.source_system = 2;
    cmd.source_component = 1;
    cmd.from_external = true;
  }

  void send_offboard_mode_command()
  {
    auto cmd = px4_msgs::msg::VehicleCommand{};
    fill_command_route(cmd);
    cmd.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE;
    cmd.param1 = 1.0f;
    cmd.param2 = 6.0f;  // PX4_CUSTOM_MAIN_MODE_OFFBOARD
    cmd.param3 = 0.0f;
    pub_command_->publish(cmd);
    _last_command = now();
  }

  void send_land_command()
  {
    auto cmd = px4_msgs::msg::VehicleCommand{};
    fill_command_route(cmd);
    cmd.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND;
    cmd.param4 = NAN;
    cmd.param5 = NAN;
    cmd.param6 = NAN;
    cmd.param7 = NAN;
    pub_command_->publish(cmd);
    _last_command = now();
    RCLCPP_WARN(get_logger(), "LAND requested");
  }

  void begin_landing(const char * reason)
  {
    if (_phase == FlightPhase::LANDING || _phase == FlightPhase::COMPLETE) {
      return;
    }
    start_phase(FlightPhase::LANDING);
    send_land_command();
    RCLCPP_WARN(get_logger(), "Landing: %s", reason);
  }

  void start_soft_descent()
  {
    // Keep horizontal position and yaw anchored at the takeoff point. The
    // vertical target follows elapsed time, so timer jitter cannot accumulate
    // into an incorrect descent distance.
    _target_x = _arm_x;
    _target_y = _arm_y;
    _target_yaw = _arm_yaw;
    _soft_descent_start_z = _target_z;
    _soft_descent_handoff_z =
      _arm_z - static_cast<float>(_land_handoff_height);
    const double descent_distance = std::max(
      0.0, static_cast<double>(_soft_descent_handoff_z - _soft_descent_start_z));
    _soft_descent_timeout =
      descent_distance / _planned_descent_rate + SOFT_DESCENT_TIMEOUT_MARGIN_S;
    start_phase(FlightPhase::SOFT_DESCENT);
    RCLCPP_INFO(get_logger(),
      "Starting planned soft descent at %.2f m/s; LAND handoff at %.2f m above origin",
      _planned_descent_rate, _land_handoff_height);
  }

  void update_soft_descent()
  {
    const auto current = now();
    const double elapsed = (current - _phase_start).seconds();
    const float ramp_z = _soft_descent_start_z +
      static_cast<float>(_planned_descent_rate * std::max(0.0, elapsed));
    _target_z = std::min(ramp_z, _soft_descent_handoff_z);

    if (!_have_land_detected ||
      (current - _last_land_detected).seconds() >=
      SOFT_DESCENT_LAND_DETECTOR_TIMEOUT_S)
    {
      begin_landing("land-detector input stale during planned soft descent");
      return;
    }

    if (land_detector_fresh(current) &&
      (_ground_contact || _maybe_landed || _landed))
    {
      begin_landing("land detector triggered during planned soft descent");
      return;
    }

    if (!_velocity_valid) {
      begin_landing("local velocity invalid during planned soft descent");
      return;
    }

    if (_curr_vz > SOFT_DESCENT_MAX_DOWN_SPEED_M_S) {
      ++_soft_descent_overspeed_cycles;
    } else {
      _soft_descent_overspeed_cycles = 0;
    }
    if (_soft_descent_overspeed_cycles >= SOFT_DESCENT_OVERSPEED_CYCLES) {
      begin_landing("planned soft-descent speed exceeded safety limit");
      return;
    }

    const bool ramp_complete =
      _target_z >= _soft_descent_handoff_z - 1.0e-4f;
    const bool vehicle_near_handoff =
      _curr_z >= _soft_descent_handoff_z - SOFT_DESCENT_HANDOFF_TOLERANCE_M;
    if (ramp_complete && vehicle_near_handoff) {
      ++_soft_descent_handoff_cycles;
      if (_soft_descent_handoff_cycles >= SOFT_DESCENT_HANDOFF_CYCLES) {
        begin_landing("planned soft descent reached LAND handoff height");
        return;
      }
    } else {
      _soft_descent_handoff_cycles = 0;
    }

    if (elapsed > _soft_descent_timeout) {
      begin_landing("planned soft-descent timeout");
    }
  }

  void set_square_target(FlightPhase leg)
  {
    const float yaw = _arm_yaw;
    const float side = static_cast<float>(_square_side);
    switch (leg) {
      case FlightPhase::SQUARE_FORWARD:
        set_target(side * std::cos(yaw) + side * std::sin(yaw),
          side * std::sin(yaw) - side * std::cos(yaw), _takeoff_alt, 0.0f);
        break;
      case FlightPhase::SQUARE_RIGHT:
        set_target(side * std::cos(yaw), side * std::sin(yaw), _takeoff_alt, 0.0f);
        break;
      case FlightPhase::SQUARE_BACKWARD:
        set_target(0.0f, 0.0f, _takeoff_alt, 0.0f);
        break;
      case FlightPhase::SQUARE_LEFT:
        set_target(side * std::sin(yaw), -side * std::cos(yaw), _takeoff_alt, 0.0f);
        break;
      default:
        break;
    }
    RCLCPP_INFO(get_logger(),
      "Square target NED(%.2f, %.2f, %.2f), side %.2f m",
      _target_x, _target_y, _target_z, _square_side);
  }

  bool is_square_phase() const
  {
    return _phase == FlightPhase::SQUARE_FORWARD ||
           _phase == FlightPhase::SQUARE_RIGHT ||
           _phase == FlightPhase::SQUARE_BACKWARD ||
           _phase == FlightPhase::SQUARE_LEFT;
  }

  bool square_target_settled()
  {
    if (!target_reached(SQUARE_TARGET_TOLERANCE_M) || !_velocity_valid ||
      preflight_speed_m_s() > SQUARE_TARGET_MAX_SPEED_M_S)
    {
      _square_settle_cycles = 0;
      return false;
    }
    ++_square_settle_cycles;
    return _square_settle_cycles >= SQUARE_SETTLE_CYCLES;
  }

  bool square_envelope_exceeded() const
  {
    const float horizontal_radius =
      std::hypot(_curr_x - _arm_x, _curr_y - _arm_y);
    const float max_radius =
      std::sqrt(2.0f) * static_cast<float>(_square_side) +
      SQUARE_BOUNDARY_MARGIN_M;
    return horizontal_radius > max_radius ||
           std::abs(_curr_z - _target_z) > SQUARE_MAX_ALTITUDE_ERROR_M;
  }

  bool preland_target_settled()
  {
    if (!target_reached(PRELAND_MAX_POSITION_ERROR_M) ||
      std::abs(_curr_z - _target_z) > PRELAND_MAX_VERTICAL_ERROR_M ||
      !_velocity_valid ||
      preflight_speed_m_s() > PRELAND_MAX_SPEED_M_S)
    {
      _preland_settle_cycles = 0;
      return false;
    }
    ++_preland_settle_cycles;
    return _preland_settle_cycles >= PRELAND_SETTLE_CYCLES;
  }

  void control_loop()
  {
    if (!_auto_takeoff_enable) {
      return;
    }

    const bool in_flight = _phase == FlightPhase::TAKEOFF ||
      _phase == FlightPhase::HOVER ||
      _phase == FlightPhase::SQUARE_FORWARD ||
      _phase == FlightPhase::SQUARE_RIGHT ||
      _phase == FlightPhase::SQUARE_BACKWARD ||
      _phase == FlightPhase::SQUARE_LEFT ||
      _phase == FlightPhase::PRELAND_SETTLE ||
      _phase == FlightPhase::SOFT_DESCENT;

    if (local_position_reset_detected()) {
      if (in_flight) {
        begin_landing("PX4 local-position reset detected");
      } else if (_phase == FlightPhase::PREFLIGHT_WARMUP ||
                 _phase == FlightPhase::SWITCH_OFFBOARD) {
        // The vehicle is still on the ground. Re-anchor the hold target and
        // restart the warmup instead of treating this as an in-flight fault.
        capture_arm_offset();
        set_target(0.0f, 0.0f, 0.0f, 0.0f);
        start_phase(FlightPhase::PREFLIGHT_WARMUP);
        RCLCPP_WARN(get_logger(),
          "PX4 local position reset during preflight; origin recaptured");
      }
    }

    if (in_flight && _offboard_engaged && _have_vio_sanity && !_vio_sanity_ok) {
      begin_landing("VIO sanity gate fault");
    }

    // During the planned near-ground descent, do not continue moving the
    // position target while health data is invalid or stale. Other flight
    // phases retain the one-second debounce below for isolated status loss.
    if (_phase == FlightPhase::SOFT_DESCENT &&
      _offboard_engaged && !flight_health_ok())
    {
      begin_landing("health input lost during planned soft descent");
    }

    if ((_phase == FlightPhase::HOVER ||
      _phase == FlightPhase::PRELAND_SETTLE ||
      _phase == FlightPhase::SOFT_DESCENT) &&
      _offboard_engaged &&
      takeoff_horizontal_error_m() > HOVER_MAX_HORIZONTAL_ERROR_M)
    {
      begin_landing("hover horizontal escape envelope exceeded");
    }

    if (is_square_phase() && _offboard_engaged && square_envelope_exceeded()) {
      begin_landing("square mission envelope exceeded");
    }

    if (in_flight && _offboard_engaged && !flight_health_ok()) {
      ++_vio_lost_cycles;
      if (_vio_lost_cycles >= VIO_LOST_TIMEOUT_CYCLES) {
        begin_landing("VIO/position input unhealthy for 1 second");
      }
    } else {
      _vio_lost_cycles = 0;
    }

    update_phase_machine();
    publish_setpoint();
  }

  void update_phase_machine()
  {
    switch (_phase) {
      case FlightPhase::WAIT_ARM:
        if (_armed && _arm_authorized && !preflight_ready()) {
          const auto current = now();
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Waiting for safe takeoff: px4_checks=%d failsafe=%d "
            "ev_pos=%d reject_xy=%d inertial_dr=%d local_dr=%d "
            "heading_good=%d local_pos=%d inputs_fresh=%d vio_sanity=%d/%d "
            "velocity_valid=%d speed=%.3f drift=%.3f vio_speed_rms=%.3f "
            "status_fresh=%d position_fresh=%d estimator_fresh=%d",
            _preflight_checks_pass, _failsafe, _vio_fusing,
            _reject_hor_pos, _inertial_dead_reckoning,
            _local_dead_reckoning, _heading_good_for_control,
            _pos_valid, inputs_fresh(), _have_vio_sanity, _vio_sanity_ok,
            _velocity_valid,
            preflight_speed_m_s(), preflight_drift_m(), _vio_speed_rms,
            vehicle_status_fresh(current),
            local_position_fresh(current), estimator_flags_fresh(current));
        }
        if (preflight_ready()) {
          if (_preflight_ready_cycles == 0) {
            _preflight_anchor_x = _curr_x;
            _preflight_anchor_y = _curr_y;
            _preflight_anchor_z = _curr_z;
          }
          ++_preflight_ready_cycles;
        } else {
          _preflight_ready_cycles = 0;
        }
        if (_preflight_ready_cycles >= PREFLIGHT_STABLE_CYCLES) {
          capture_arm_offset();
          set_target(0.0f, 0.0f, 0.0f, 0.0f);
          start_phase(FlightPhase::PREFLIGHT_WARMUP);
          RCLCPP_INFO(get_logger(), "Preflight ready; streaming OFFBOARD setpoint");
        }
        break;

      case FlightPhase::PREFLIGHT_WARMUP:
        if (!preflight_ready()) {
          RCLCPP_ERROR(get_logger(), "Preflight health lost; disarm/re-arm required");
          reset_mission();
        } else if ((now() - _phase_start).seconds() >= WARMUP_DURATION_S) {
          start_phase(FlightPhase::SWITCH_OFFBOARD);
        }
        break;

      case FlightPhase::SWITCH_OFFBOARD:
        if (_offboard_engaged && offboard_takeoff_health_ok()) {
          set_target(0.0f, 0.0f, _takeoff_alt, 0.0f);
          start_phase(FlightPhase::TAKEOFF);
          RCLCPP_WARN(
            get_logger(), "OFFBOARD accepted; autonomous takeoff to %.2f m", _takeoff_alt);
        } else if (_offboard_engaged) {
          RCLCPP_ERROR(
            get_logger(),
            "Critical health lost after OFFBOARD acceptance; disarm/re-arm required "
            "(flight_health=%d velocity_valid=%d motion_stable=%d raw_vio_rms=%.3f)",
            flight_health_ok(), _velocity_valid, preflight_motion_stable(), _vio_speed_rms);
          reset_mission();
        } else if (_command_sent && !offboard_takeoff_health_ok()) {
          RCLCPP_ERROR(
            get_logger(),
            "Critical health lost while waiting for OFFBOARD acknowledgement; "
            "disarm/re-arm required (flight_health=%d velocity_valid=%d "
            "motion_stable=%d raw_vio_available=%d raw_vio_rms=%.3f)",
            flight_health_ok(), _velocity_valid, preflight_motion_stable(),
            raw_vio_available(), _vio_speed_rms);
          reset_mission();
        } else if (!_command_sent && !preflight_ready()) {
          RCLCPP_ERROR(get_logger(), "Health lost before OFFBOARD; disarm/re-arm required");
          reset_mission();
        } else {
          if ((now() - _phase_start).seconds() >= OFFBOARD_ACK_TIMEOUT_S) {
            RCLCPP_ERROR(
              get_logger(),
              "PX4 did not enter OFFBOARD within %.1f seconds; disarm/re-arm required",
              OFFBOARD_ACK_TIMEOUT_S);
            reset_mission();
            break;
          }
          if (!_command_sent || (now() - _last_command).seconds() > COMMAND_RETRY_S) {
            send_offboard_mode_command();
            _command_sent = true;
          }
        }
        break;

      case FlightPhase::TAKEOFF:
        if ((now() - _phase_start).seconds() > TAKEOFF_TIMEOUT_S) {
          begin_landing("takeoff timeout");
        } else if (takeoff_horizontal_error_m() > TAKEOFF_MAX_HORIZONTAL_ERROR_M) {
          begin_landing("takeoff horizontal escape envelope exceeded");
        } else if (takeoff_heading_error_rad() > TAKEOFF_MAX_HEADING_ERROR_RAD) {
          begin_landing("takeoff heading escape envelope exceeded");
        } else if (_curr_z > _arm_z + TAKEOFF_MAX_WRONG_WAY_Z_M) {
          begin_landing("takeoff altitude moved in the wrong direction");
        } else if (land_detector_fresh(now()) && !_landed && takeoff_target_reached()) {
          start_phase(FlightPhase::HOVER);
          RCLCPP_INFO(get_logger(), "Liftoff confirmed and takeoff altitude reached");
        }
        break;

      case FlightPhase::HOVER:
        if ((now() - _phase_start).seconds() >= _hover_duration) {
          if (_flight_mode == "square") {
            set_square_target(FlightPhase::SQUARE_LEFT);
            start_phase(FlightPhase::SQUARE_LEFT);
          } else {
            start_phase(FlightPhase::PRELAND_SETTLE);
            RCLCPP_INFO(get_logger(),
              "Hover complete; waiting for a stable state before LAND");
          }
        }
        break;

      case FlightPhase::SQUARE_FORWARD:
        if ((now() - _phase_start).seconds() > SQUARE_LEG_TIMEOUT_S) {
          begin_landing("square forward leg timeout");
        } else if (square_target_settled()) {
          set_square_target(FlightPhase::SQUARE_RIGHT);
          start_phase(FlightPhase::SQUARE_RIGHT);
        }
        break;
      case FlightPhase::SQUARE_RIGHT:
        if ((now() - _phase_start).seconds() > SQUARE_LEG_TIMEOUT_S) {
          begin_landing("square right leg timeout");
        } else if (square_target_settled()) {
          set_square_target(FlightPhase::SQUARE_BACKWARD);
          start_phase(FlightPhase::SQUARE_BACKWARD);
        }
        break;
      case FlightPhase::SQUARE_BACKWARD:
        if ((now() - _phase_start).seconds() > SQUARE_LEG_TIMEOUT_S) {
          begin_landing("square backward leg timeout");
        } else if (square_target_settled()) {
          start_phase(FlightPhase::PRELAND_SETTLE);
          RCLCPP_INFO(get_logger(),
            "Square complete; waiting for a stable state before soft descent");
        }
        break;
      case FlightPhase::SQUARE_LEFT:
        if ((now() - _phase_start).seconds() > SQUARE_LEG_TIMEOUT_S) {
          begin_landing("square left leg timeout");
        } else if (square_target_settled()) {
          set_square_target(FlightPhase::SQUARE_FORWARD);
          start_phase(FlightPhase::SQUARE_FORWARD);
        }
        break;

      case FlightPhase::PRELAND_SETTLE:
        if (preland_target_settled()) {
          start_soft_descent();
        } else if ((now() - _phase_start).seconds() > PRELAND_SETTLE_TIMEOUT_S) {
          begin_landing("pre-landing settle timeout");
        }
        break;

      case FlightPhase::SOFT_DESCENT:
        update_soft_descent();
        break;

      case FlightPhase::LANDING:
        if (!_auto_land_engaged &&
            (now() - _last_command).seconds() > COMMAND_RETRY_S) {
          send_land_command();
        }
        if (_auto_land_engaged && land_detector_fresh(now()) && _landed &&
            (now() - _phase_start).seconds() > 2.0) {
          _phase = FlightPhase::COMPLETE;
          RCLCPP_INFO(get_logger(), "Touchdown detected; waiting for PX4 disarm");
        }
        break;

      case FlightPhase::COMPLETE:
        break;
    }
  }

  void publish_setpoint()
  {
    const bool active = _phase == FlightPhase::PREFLIGHT_WARMUP ||
      _phase == FlightPhase::SWITCH_OFFBOARD ||
      _phase == FlightPhase::TAKEOFF ||
      _phase == FlightPhase::HOVER ||
      _phase == FlightPhase::SQUARE_FORWARD ||
      _phase == FlightPhase::SQUARE_RIGHT ||
      _phase == FlightPhase::SQUARE_BACKWARD ||
      _phase == FlightPhase::SQUARE_LEFT ||
      _phase == FlightPhase::PRELAND_SETTLE ||
      _phase == FlightPhase::SOFT_DESCENT ||
      (_phase == FlightPhase::LANDING && !_auto_land_engaged);
    if (!active || !_arm_offset_captured) {
      return;
    }

    auto setpoint = px4_msgs::msg::TrajectorySetpoint{};
    setpoint.timestamp = timestamp_us();
    setpoint.position[0] = _target_x;
    setpoint.position[1] = _target_y;
    setpoint.position[2] = _target_z;
    setpoint.velocity[0] = NAN;
    setpoint.velocity[1] = NAN;
    setpoint.velocity[2] = NAN;
    setpoint.acceleration[0] = NAN;
    setpoint.acceleration[1] = NAN;
    setpoint.acceleration[2] = NAN;
    setpoint.jerk[0] = NAN;
    setpoint.jerk[1] = NAN;
    setpoint.jerk[2] = NAN;
    setpoint.yaw = _target_yaw;
    setpoint.yawspeed = NAN;

    auto control_mode = px4_msgs::msg::OffboardControlMode{};
    control_mode.timestamp = timestamp_us();
    control_mode.position = true;
    control_mode.velocity = false;
    control_mode.acceleration = false;
    control_mode.attitude = false;
    control_mode.body_rate = false;
    control_mode.thrust_and_torque = false;
    control_mode.direct_actuator = false;

    pub_setpoint_->publish(setpoint);
    pub_control_mode_->publish(control_mode);
  }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WaypointFlightNode>());
  rclcpp::shutdown();
  return 0;
}
