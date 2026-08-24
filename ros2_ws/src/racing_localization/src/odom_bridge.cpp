/**
 * @file odom_bridge.cpp
 * @brief INFRASTRUCTURE: relays OpenVINS odometry → PX4 EKF2 visual odometry
 *
 * Subscribes to OpenVINS /odomimu (nav_msgs::Odometry, JPL quaternion,
 * gravity-aligned local frame) and forwards to PX4 via LocalPositionMeasurementInterface
 * (publishes to fmu/in/vehicle_visual_odometry via DDS).
 *
 * Frame conversion (Z-up/FLU convention → Z-down/FRD convention) belongs here because this node bridges two
 * subsystems with different coordinate conventions. This is NOT control
 * logic — it's a data relay with necessary protocol translation.
 *
 * PX4 EKF2 fuses this visual odometry with its internal IMU to produce
 * the final position estimate used by position controllers.
 *
 * Dependencies: rclcpp, nav_msgs, px4_msgs, px4_ros2_cpp, Eigen3
 */

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <px4_ros2/navigation/experimental/local_position_measurement_interface.hpp>
#include <px4_ros2/utils/frame_conversion.hpp>
#include <Eigen/Eigen>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>

#include "vio_covariance_gate.hpp"
#include "vio_prediction_gate.hpp"
#include "vio_sanity_latch.hpp"

using namespace px4_ros2;
using E = Eigen::Vector3f;

class OdomBridge : public LocalPositionMeasurementInterface
{
public:
  explicit OdomBridge(rclcpp::Node & node, bool forward_velocity)
  : LocalPositionMeasurementInterface(
      node,
      // OpenVINS fixes an arbitrary yaw during static initialization. Its
      // local frame is therefore not true-north-aligned NED.
      PoseFrame::LocalFRD,
      VelocityFrame::LocalFRD),
    clock_(node.get_clock()),
    forward_velocity_(forward_velocity)
  {
    (void)doRegister();
  }

  /**
   * @brief Forward OpenVINS odometry to PX4 with Z-up→FRD conversion
   *
   * OpenVINS publishes in a gravity-aligned local Z-up frame (JPL quaternion)
   * with arbitrary yaw. PX4 receives a local FRD frame (Z-down, Hamiltonian
   * quaternion) with a constant arbitrary heading offset from true north.
   *
   * JPL q_GtoI is numerically equal to Hamilton q_ItoG — no flip needed.
   */
  bool forward(const nav_msgs::msg::Odometry & odom)
  {
    LocalPositionMeasurement m{};
    // builtin_interfaces::msg::Time defaults to RCL_ROS_TIME when converted
    // implicitly. This node normally runs on RCL_SYSTEM_TIME, and the PX4
    // interface compares the sample against the node clock. Preserve the
    // node's clock type explicitly so that the comparison cannot throw.
    m.timestamp_sample = rclcpp::Time(odom.header.stamp, clock_->get_clock_type());

    // Position: local Z-up → local FRD (x,y,z)→(y,x,-z)
    E pos_enu(odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z);
    E pos_ned = positionEnuToNed(pos_enu);
    m.position_xy = {pos_ned.x(), pos_ned.y()};
    m.position_z = pos_ned.z();
    E pos_var_enu(odom.pose.covariance[0], odom.pose.covariance[7], odom.pose.covariance[14]);
    E pos_var_ned = varianceEnuToNed(pos_var_enu);
    m.position_xy_variance = {pos_var_ned.x(), pos_var_ned.y()};
    m.position_z_variance = pos_var_ned.z();

    // Attitude: Z-up/FLU convention → Z-down/FRD convention
    Eigen::Quaternionf q_enu(
      odom.pose.pose.orientation.w, odom.pose.pose.orientation.x,
      odom.pose.pose.orientation.y, odom.pose.pose.orientation.z);
    m.attitude_quaternion = attitudeEnuToNed(q_enu);
    // OpenVINS attitude-error covariance and the PX4 interface both express
    // roll/pitch/yaw errors in the body frame. FLU -> FRD only changes signs,
    // so the diagonal variances must keep their x/y/z order.
    E att_var_body(odom.pose.covariance[21], odom.pose.covariance[28], odom.pose.covariance[35]);
    m.attitude_variance = att_var_body;

    // Velocity: local Z-up → local FRD
    E vel_enu(odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z);
    E vel_ned = positionEnuToNed(vel_enu);
    E vel_var_enu(odom.twist.covariance[0], odom.twist.covariance[7], odom.twist.covariance[14]);
    E vel_var_ned = varianceEnuToNed(vel_var_enu);
    if (forward_velocity_) {
      m.velocity_xy = {vel_ned.x(), vel_ned.y()};
      m.velocity_z = vel_ned.z();
      m.velocity_xy_variance = {vel_var_ned.x(), vel_var_ned.y()};
      m.velocity_z_variance = vel_var_ned.z();
    }

    const auto valid_variance = [](const E & variance) {
      return variance.allFinite() && (variance.array() > 0.0F).all();
    };
    if (!valid_variance(pos_var_ned) || !valid_variance(att_var_body) ||
      (forward_velocity_ && !valid_variance(vel_var_ned)))
    {
      RCLCPP_WARN_THROTTLE(
        rclcpp::get_logger("odom_bridge"), *clock_, 5000,
        "[INFRA] Dropping VIO with invalid covariance");
      return false;
    }
    if (!pos_ned.allFinite() ||
      (forward_velocity_ && !vel_ned.allFinite()) || !q_enu.coeffs().allFinite())
    {
      RCLCPP_WARN_THROTTLE(
        rclcpp::get_logger("odom_bridge"), *clock_, 5000,
        "[INFRA] Dropping VIO with non-finite state");
      return false;
    }

    try {
      update(m);
      return true;
    } catch (const NavigationInterfaceInvalidArgument & e) {
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger("odom_bridge"),
        *clock_, 5000,
        "[INFRA] Odom forward failed: %s", e.what());
      return false;
    }
  }

  /**
   * @brief Forward the filter state published during a stationary ZUPT.
   *
   * Upstream OpenVINS keeps /poseimu advancing while a ZUPT is accepted, but
   * its fast /odomimu propagation can legitimately have no IMU interval to
   * propagate. Forward only position and attitude here; velocity is left
   * unset rather than invented from a pose difference or forced to zero.
   */
  bool forward_stationary_pose(
    const geometry_msgs::msg::PoseWithCovarianceStamped & pose)
  {
    LocalPositionMeasurement m{};
    m.timestamp_sample = rclcpp::Time(pose.header.stamp, clock_->get_clock_type());

    E pos_enu(
      pose.pose.pose.position.x,
      pose.pose.pose.position.y,
      pose.pose.pose.position.z);
    const E pos_ned = positionEnuToNed(pos_enu);
    m.position_xy = {pos_ned.x(), pos_ned.y()};
    m.position_z = pos_ned.z();

    E pos_var_enu(
      pose.pose.covariance[0],
      pose.pose.covariance[7],
      pose.pose.covariance[14]);
    const E pos_var_ned = varianceEnuToNed(pos_var_enu);
    m.position_xy_variance = {pos_var_ned.x(), pos_var_ned.y()};
    m.position_z_variance = pos_var_ned.z();

    Eigen::Quaternionf q_enu(
      pose.pose.pose.orientation.w,
      pose.pose.pose.orientation.x,
      pose.pose.pose.orientation.y,
      pose.pose.pose.orientation.z);
    m.attitude_quaternion = attitudeEnuToNed(q_enu);
    E att_var_body(
      pose.pose.covariance[21],
      pose.pose.covariance[28],
      pose.pose.covariance[35]);
    m.attitude_variance = att_var_body;

    const auto valid_variance = [](const E & variance) {
      return variance.allFinite() && (variance.array() > 0.0F).all();
    };
    if (!pos_ned.allFinite() || !q_enu.coeffs().allFinite() ||
      !valid_variance(pos_var_ned) || !valid_variance(att_var_body))
    {
      RCLCPP_WARN_THROTTLE(
        rclcpp::get_logger("odom_bridge"), *clock_, 5000,
        "[INFRA] Dropping invalid stationary VIO pose");
      return false;
    }

    try {
      update(m);
      return true;
    } catch (const NavigationInterfaceInvalidArgument & e) {
      RCLCPP_WARN_THROTTLE(
        rclcpp::get_logger("odom_bridge"), *clock_, 5000,
        "[INFRA] Stationary pose forward failed: %s", e.what());
      return false;
    }
  }

private:
  rclcpp::Clock::SharedPtr clock_;
  bool forward_velocity_{false};
};

// Standalone ROS2 node wrapping the bridge
class OdomBridgeNode : public rclcpp::Node
{
public:
  OdomBridgeNode() : Node("odom_bridge")
  {
    this->declare_parameter<std::string>("odom_topic_in", "/ov_msckf/odomimu");
    this->declare_parameter<std::string>("pose_topic_in", "/ov_msckf/poseimu");
    this->declare_parameter<double>("max_output_rate_hz", 30.0);
    this->declare_parameter<double>("max_sample_age_s", 0.5);
    this->declare_parameter<double>("pose_fallback_delay_s", 0.12);
    this->declare_parameter<double>("max_position_variance_m2", 0.25);
    this->declare_parameter<double>("max_attitude_variance_rad2", 0.25);
    this->declare_parameter<double>("max_velocity_variance_m2_s2", 1.0);
    this->declare_parameter<double>("max_position_step_m", 0.05);
    this->declare_parameter<double>("max_position_prediction_error_m", 0.025);
    this->declare_parameter<int>("prediction_error_consecutive_samples", 1);
    this->declare_parameter<double>("max_vio_speed_m_s", 2.0);
    this->declare_parameter<double>("vio_sanity_heartbeat_period_s", 0.25);
    this->declare_parameter<bool>("forward_velocity", false);
    std::string odom_topic = this->get_parameter("odom_topic_in").as_string();
    std::string pose_topic = this->get_parameter("pose_topic_in").as_string();
    const double max_output_rate = this->get_parameter("max_output_rate_hz").as_double();
    max_sample_age_s_ = this->get_parameter("max_sample_age_s").as_double();
    pose_fallback_delay_s_ = this->get_parameter("pose_fallback_delay_s").as_double();
    max_position_variance_m2_ =
      this->get_parameter("max_position_variance_m2").as_double();
    max_attitude_variance_rad2_ =
      this->get_parameter("max_attitude_variance_rad2").as_double();
    max_velocity_variance_m2_s2_ =
      this->get_parameter("max_velocity_variance_m2_s2").as_double();
    max_position_step_m_ = this->get_parameter("max_position_step_m").as_double();
    max_position_prediction_error_m_ =
      this->get_parameter("max_position_prediction_error_m").as_double();
    const auto prediction_error_consecutive_samples =
      this->get_parameter("prediction_error_consecutive_samples").as_int();
    max_vio_speed_m_s_ = this->get_parameter("max_vio_speed_m_s").as_double();
    const double vio_sanity_heartbeat_period_s =
      this->get_parameter("vio_sanity_heartbeat_period_s").as_double();
    forward_velocity_ = this->get_parameter("forward_velocity").as_bool();
    if (max_output_rate <= 0.0 || max_sample_age_s_ <= 0.0 ||
      pose_fallback_delay_s_ <= 0.0 || max_position_variance_m2_ <= 0.0 ||
      max_attitude_variance_rad2_ <= 0.0 || max_velocity_variance_m2_s2_ <= 0.0 ||
      max_position_step_m_ <= 0.0 || max_position_prediction_error_m_ <= 0.0 ||
      max_vio_speed_m_s_ <= 0.0 || vio_sanity_heartbeat_period_s <= 0.0 ||
      prediction_error_consecutive_samples <= 0)
    {
      throw std::invalid_argument(
              "all odometry bridge timing and VIO safety limits must be positive");
    }
    prediction_error_gate_ = VioPredictionGate(
      static_cast<std::size_t>(prediction_error_consecutive_samples));
    min_output_period_s_ = 1.0 / max_output_rate;
    last_forward_stamp_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    last_successful_odom_forward_time_ =
      rclcpp::Time(0, 0, get_clock()->get_clock_type());

    bridge_ = std::make_unique<OdomBridge>(*this, forward_velocity_);
    auto sanity_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    pub_vio_sanity_ = this->create_publisher<std_msgs::msg::Bool>(
      "/uav/vio_sanity_ok", sanity_qos);
    pub_vio_prediction_error_ratio_ = this->create_publisher<std_msgs::msg::Float64>(
      "/uav/vio_prediction_error_ratio", rclcpp::QoS(10).best_effort());
    publish_vio_sanity(vio_sanity_latch_.healthy());
    const auto heartbeat_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(vio_sanity_heartbeat_period_s));
    vio_sanity_heartbeat_timer_ = this->create_wall_timer(
      heartbeat_period,
      [this]() {publish_vio_sanity(vio_sanity_latch_.healthy());});
    sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::SystemDefaultsQoS(),
      [this](nav_msgs::msg::Odometry::SharedPtr msg) { on_odometry(*msg); });
    sub_pose_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      pose_topic, rclcpp::SystemDefaultsQoS(),
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        on_stationary_pose(*msg);
      });

    RCLCPP_INFO(this->get_logger(),
      "[INFRA] Odom Bridge: %s + stationary fallback %s "
      "→ fmu/in/vehicle_visual_odometry "
      "(local Z-up→FRD, velocity %s, max %.1f Hz, max age %.2f s, "
      "prediction debounce %ld sample(s), VIO sanity heartbeat %.2f s)",
      odom_topic.c_str(), pose_topic.c_str(), forward_velocity_ ? "enabled" : "disabled",
      max_output_rate, max_sample_age_s_, prediction_error_consecutive_samples,
      vio_sanity_heartbeat_period_s);
  }

private:
  enum class GateSource
  {
    FullOdometry,
    StationaryPose,
  };

  void publish_vio_sanity(bool healthy)
  {
    std_msgs::msg::Bool status{};
    status.data = healthy;
    pub_vio_sanity_->publish(status);
  }

  static E odometry_position(const nav_msgs::msg::Odometry & odom)
  {
    return E(
      odom.pose.pose.position.x,
      odom.pose.pose.position.y,
      odom.pose.pose.position.z);
  }

  static E odometry_velocity_global(const nav_msgs::msg::Odometry & odom)
  {
    // OpenVINS publishes v_IinI in the IMU/body frame (child_frame_id="imu"),
    // while its position is p_IinG in the gravity-aligned global frame.  The
    // published JPL q_GtoI is numerically the Hamilton q_ItoG, so it rotates
    // the body-frame velocity into the same global frame as position.
    const E velocity_body(
      odom.twist.twist.linear.x,
      odom.twist.twist.linear.y,
      odom.twist.twist.linear.z);
    Eigen::Quaternionf q_i_to_g(
      odom.pose.pose.orientation.w,
      odom.pose.pose.orientation.x,
      odom.pose.pose.orientation.y,
      odom.pose.pose.orientation.z);
    if (!q_i_to_g.coeffs().allFinite() || q_i_to_g.norm() < 1.0e-6F) {
      return E::Constant(NAN);
    }
    q_i_to_g.normalize();
    return q_i_to_g * velocity_body;
  }

  static E pose_position(const geometry_msgs::msg::PoseWithCovarianceStamped & pose)
  {
    return E(
      pose.pose.pose.position.x,
      pose.pose.pose.position.y,
      pose.pose.pose.position.z);
  }

  void latch_gate_fault(const char * reason, double value, double limit)
  {
    if (vio_sanity_latch_.latch_fault()) {
      RCLCPP_ERROR(
        get_logger(),
        "[SAFETY] VIO sanity gate latched: %s %.6f exceeds limit %.6f; "
        "stopping PX4 visual-odometry forwarding until stack restart",
        reason, value, limit);
    }
    // Publish synchronously on the fault path.  The periodic heartbeat then
    // continues publishing false, and the latch prevents any later true.
    publish_vio_sanity(false);
  }

  bool covariance_value_gate(
    const char * reason, double value, double limit,
    bool have_accepted_covariance_sample)
  {
    const auto decision =
      vio_covariance_decision(
        value, limit, have_accepted_covariance_sample);
    if (decision == VioCovarianceDecision::Accept) {
      return true;
    }
    if (decision == VioCovarianceDecision::DropInvalidSample) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "[INFRA] Dropping invalid/uninitialized VIO covariance: "
        "%s %.6f, limit %.6f",
        reason, value, limit);
      return false;
    }
    latch_gate_fault(reason, value, limit);
    return false;
  }

  bool covariance_gate(
    const std::array<double, 36> & pose_covariance,
    const std::optional<std::array<double, 36>> & twist_covariance,
    bool have_accepted_covariance_sample)
  {
    const double max_position_variance = std::max(
      {pose_covariance[0], pose_covariance[7], pose_covariance[14]});
    const double max_attitude_variance = std::max(
      {pose_covariance[21], pose_covariance[28], pose_covariance[35]});
    if (!covariance_value_gate(
        "position variance", max_position_variance,
        max_position_variance_m2_, have_accepted_covariance_sample))
    {
      return false;
    }
    if (!covariance_value_gate(
        "attitude variance", max_attitude_variance,
        max_attitude_variance_rad2_, have_accepted_covariance_sample))
    {
      return false;
    }
    if (twist_covariance.has_value()) {
      const auto & covariance = *twist_covariance;
      const double max_velocity_variance = std::max(
        {covariance[0], covariance[7], covariance[14]});
      if (!covariance_value_gate(
          "velocity variance", max_velocity_variance,
          max_velocity_variance_m2_s2_, have_accepted_covariance_sample))
      {
        return false;
      }
    }
    return true;
  }

  bool kinematic_gate(
    const rclcpp::Time & sample_time,
    const E & position,
    const std::optional<E> & velocity,
    GateSource source)
  {
    if (!vio_sanity_latch_.healthy()) {
      return false;
    }
    if (!position.allFinite() || (velocity.has_value() && !velocity->allFinite())) {
      latch_gate_fault("non-finite state", 1.0, 0.0);
      return false;
    }

    bool valid = true;
    if (have_gate_sample_) {
      const double dt = (sample_time - last_gate_sample_time_).seconds();
      if (dt <= 0.0) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "[INFRA] Dropping non-monotonic raw VIO gate sample (dt %.6f s)", dt);
        return false;
      }
      const E delta_position = position - last_gate_position_;
      const double position_step = static_cast<double>(delta_position.norm());
      if (dt <= max_sample_age_s_) {
        const bool continuous_full_odometry =
          source == GateSource::FullOdometry &&
          last_gate_source_ == GateSource::FullOdometry &&
          velocity.has_value() && last_gate_velocity_.has_value();
        if (continuous_full_odometry) {
          const double speed = std::max(
            static_cast<double>(velocity->norm()),
            static_cast<double>(last_gate_velocity_->norm()));
          const E predicted_delta =
            0.5F * (*velocity + *last_gate_velocity_) * static_cast<float>(dt);
          const double prediction_error =
            static_cast<double>((delta_position - predicted_delta).norm());
          std_msgs::msg::Float64 prediction_error_ratio{};
          prediction_error_ratio.data =
            prediction_error / max_position_prediction_error_m_;
          pub_vio_prediction_error_ratio_->publish(prediction_error_ratio);
          if (speed > max_vio_speed_m_s_) {
            latch_gate_fault("VIO speed", speed, max_vio_speed_m_s_);
            valid = false;
          }
          // Preserve the original strict 5 cm raw-sample jump test.  Only a
          // larger step needs a velocity-based continuity exemption; normal
          // small visual corrections must not be rejected merely because the
          // instantaneous propagated velocity does not predict them exactly.
          if (valid && position_step > max_position_step_m_) {
            if (prediction_error > max_position_prediction_error_m_) {
              valid = false;
              if (prediction_error_gate_.observe_violation()) {
                latch_gate_fault(
                  "position/velocity prediction error", prediction_error,
                  max_position_prediction_error_m_);
              } else {
                RCLCPP_WARN(
                  get_logger(),
                  "[SAFETY] Dropping isolated VIO prediction-error sample "
                  "%.6f > %.6f (strike %zu)",
                  prediction_error, max_position_prediction_error_m_,
                  prediction_error_gate_.consecutive_violations());
              }
            } else {
              prediction_error_gate_.observe_healthy();
            }
          } else if (valid) {
            prediction_error_gate_.observe_healthy();
          }
        } else if (position_step > max_position_step_m_) {
          prediction_error_gate_.observe_healthy();
          // The pose-only fallback is emitted during a stationary ZUPT.  It
          // has no measured velocity, and source transitions cannot safely
          // borrow velocity from the other stream, so retain the strict
          // absolute jump check for both cases.
          latch_gate_fault("stationary/cross-source position step",
            position_step, max_position_step_m_);
          valid = false;
        } else {
          prediction_error_gate_.observe_healthy();
        }
      } else if (position_step > max_position_step_m_) {
        prediction_error_gate_.observe_healthy();
        // A long source outage already makes velocity integration unreliable.
        // Do not silently establish a shifted baseline when the stream resumes.
        latch_gate_fault(
          "position step after VIO source gap", position_step, max_position_step_m_);
        valid = false;
      } else {
        prediction_error_gate_.observe_healthy();
      }
    }

    // Advance the comparison baseline only with an accepted raw sample.  If a
    // discontinuity persists for several frames, comparing each frame against
    // the last accepted state lets the consecutive-violation gate latch the
    // fault instead of silently adopting the shifted VIO state.  A one-frame
    // spike that returns to the original trajectory still clears naturally on
    // the next accepted sample.
    if (valid) {
      last_gate_sample_time_ = sample_time;
      last_gate_position_ = position;
      last_gate_velocity_ = velocity;
      last_gate_source_ = source;
      have_gate_sample_ = true;
    }
    return valid && vio_sanity_latch_.healthy();
  }

  bool full_odometry_gate(
    const nav_msgs::msg::Odometry & odom,
    const rclcpp::Time & sample_time)
  {
    if (!vio_sanity_latch_.healthy()) {
      return false;
    }
    const std::array<double, 36> pose_covariance = odom.pose.covariance;
    const std::array<double, 36> twist_covariance = odom.twist.covariance;
    // Velocity remains disabled in the PX4 output, but it is still valuable
    // as an independent kinematic check.  Always validate and use it here.
    const std::optional<std::array<double, 36>> velocity_covariance =
      std::make_optional(twist_covariance);
    const std::optional<E> velocity =
      std::make_optional(odometry_velocity_global(odom));
    if (!covariance_gate(
        pose_covariance, velocity_covariance,
        have_full_odometry_covariance_sample_))
    {
      return false;
    }
    have_full_odometry_covariance_sample_ = true;
    return kinematic_gate(
      sample_time, odometry_position(odom), velocity,
      GateSource::FullOdometry);
  }

  bool stationary_pose_gate(
    const geometry_msgs::msg::PoseWithCovarianceStamped & pose,
    const rclcpp::Time & sample_time)
  {
    if (!vio_sanity_latch_.healthy()) {
      return false;
    }
    const std::array<double, 36> pose_covariance = pose.pose.covariance;
    if (!covariance_gate(
        pose_covariance, std::nullopt,
        have_stationary_pose_covariance_sample_))
    {
      return false;
    }
    have_stationary_pose_covariance_sample_ = true;
    return kinematic_gate(
      sample_time, pose_position(pose), std::nullopt,
      GateSource::StationaryPose);
  }

  void on_odometry(const nav_msgs::msg::Odometry & odom)
  {
    const rclcpp::Time sample_time(odom.header.stamp, get_clock()->get_clock_type());
    const double sample_age = (now() - sample_time).seconds();
    if (!std::isfinite(sample_age) || std::abs(sample_age) > max_sample_age_s_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "[INFRA] Dropping VIO with stale/unsynchronised timestamp (age %.3f s)",
        sample_age);
      return;
    }

    // Gate every raw OpenVINS sample before output rate limiting.  Otherwise
    // skipped source samples can turn several small, continuous movements
    // into one apparent >5 cm jump at the 20-30 Hz PX4 output rate.
    if (!full_odometry_gate(odom, sample_time)) {
      return;
    }

    if (last_forward_stamp_.nanoseconds() != 0) {
      const double dt = (sample_time - last_forward_stamp_).seconds();
      if (dt <= 0.0) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "[INFRA] Dropping non-monotonic VIO timestamp (dt %.6f s)", dt);
        return;
      }
      if (dt < min_output_period_s_) {
        return;
      }
    }

    if (bridge_->forward(odom)) {
      last_forward_stamp_ = sample_time;
      // Suppress the pose-only fallback only after a full odometry sample was
      // actually accepted and sent to PX4. Merely receiving unusable odometry
      // must not starve the healthy stationary-pose path.
      last_successful_odom_forward_time_ = now();
      if (pose_fallback_active_) {
        RCLCPP_INFO(get_logger(), "[INFRA] Full VIO odometry resumed");
        pose_fallback_active_ = false;
      }
    }
  }

  void on_stationary_pose(
    const geometry_msgs::msg::PoseWithCovarianceStamped & pose)
  {
    const auto current = now();
    if (last_successful_odom_forward_time_.nanoseconds() != 0 &&
      (current - last_successful_odom_forward_time_).seconds() <= pose_fallback_delay_s_)
    {
      return;
    }

    const rclcpp::Time sample_time(pose.header.stamp, get_clock()->get_clock_type());
    const double sample_age = (current - sample_time).seconds();
    if (!std::isfinite(sample_age) || std::abs(sample_age) > max_sample_age_s_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "[INFRA] Dropping stationary VIO pose with stale/unsynchronised timestamp (age %.3f s)",
        sample_age);
      return;
    }

    // As with full odometry, validate every source sample before applying the
    // independent PX4 output-rate limiter.
    if (!stationary_pose_gate(pose, sample_time)) {
      return;
    }

    if (last_forward_stamp_.nanoseconds() != 0) {
      const double dt = (sample_time - last_forward_stamp_).seconds();
      if (dt <= 0.0 || dt < min_output_period_s_) {
        return;
      }
    }

    if (bridge_->forward_stationary_pose(pose)) {
      last_forward_stamp_ = sample_time;
      if (!pose_fallback_active_) {
        RCLCPP_INFO(
          get_logger(),
          "[INFRA] OpenVINS ZUPT active; forwarding pose without fabricated velocity");
        pose_fallback_active_ = true;
      }
    }
  }

  std::unique_ptr<OdomBridge> bridge_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_vio_sanity_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_vio_prediction_error_ratio_;
  rclcpp::TimerBase::SharedPtr vio_sanity_heartbeat_timer_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_pose_;
  rclcpp::Time last_forward_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_successful_odom_forward_time_{0, 0, RCL_ROS_TIME};
  double min_output_period_s_{1.0 / 30.0};
  double max_sample_age_s_{0.5};
  double pose_fallback_delay_s_{0.12};
  double max_position_variance_m2_{0.25};
  double max_attitude_variance_rad2_{0.25};
  double max_velocity_variance_m2_s2_{1.0};
  double max_position_step_m_{0.05};
  double max_position_prediction_error_m_{0.025};
  VioPredictionGate prediction_error_gate_{1};
  double max_vio_speed_m_s_{2.0};
  bool forward_velocity_{false};
  bool pose_fallback_active_{false};
  VioSanityLatch vio_sanity_latch_;
  bool have_gate_sample_{false};
  bool have_full_odometry_covariance_sample_{false};
  bool have_stationary_pose_covariance_sample_{false};
  rclcpp::Time last_gate_sample_time_{0, 0, RCL_ROS_TIME};
  E last_gate_position_{E::Zero()};
  std::optional<E> last_gate_velocity_;
  GateSource last_gate_source_{GateSource::StationaryPose};
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
