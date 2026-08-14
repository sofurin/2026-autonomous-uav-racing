/**
 * @file imu_bridge.cpp
 * @brief INFRASTRUCTURE: relays PX4 IMU (FRD) to standard ROS IMU (FLU)
 *
 * Converts PX4's SensorCombined (FRD body frame) into the standard
 * sensor_msgs/Imu (FLU body frame) for OpenVINS consumption.
 *
 * FRD → FLU conversion is INLINE (avoids px4_ros2_cpp dependency):
 *   FRD: X=Forward, Y=Right, Z=Down
 *   FLU: X=Forward, Y=Left,  Z=Up
 *   => gyro/acccel: (x_frd, y_frd, z_frd) → (x_frd, -y_frd, -z_frd)
 *
 * Dependencies: rclcpp, sensor_msgs, px4_msgs, Eigen3
 * NOT dependent on px4_ros2_cpp (keeps infrastructure minimal)
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <Eigen/Eigen>

#include <cstdint>
#include <deque>
#include <stdexcept>

class ImuBridge : public rclcpp::Node
{
public:
  ImuBridge()
  : Node("imu_bridge")
  {
    this->declare_parameter<std::string>("imu_topic_out", "/px4/imu");
    this->declare_parameter<std::string>("sensor_combined_topic",
      "fmu/out/sensor_combined");
    this->declare_parameter<int>("moving_average_samples", 3);

    std::string imu_topic_out = this->get_parameter("imu_topic_out").as_string();
    std::string sc_topic = this->get_parameter("sensor_combined_topic").as_string();
    moving_average_samples_ = this->get_parameter("moving_average_samples").as_int();
    if (moving_average_samples_ < 1 || moving_average_samples_ > 9 ||
      moving_average_samples_ % 2 == 0)
    {
      throw std::invalid_argument(
              "moving_average_samples must be an odd integer from 1 to 9");
    }

    sub_sc_ = this->create_subscription<px4_msgs::msg::SensorCombined>(
      sc_topic, rclcpp::SensorDataQoS(),
      [this](px4_msgs::msg::SensorCombined::SharedPtr msg) {
        this->callback(msg);
      });

    pub_imu_ = this->create_publisher<sensor_msgs::msg::Imu>(
      imu_topic_out, rclcpp::SensorDataQoS());

    RCLCPP_INFO(this->get_logger(),
      "[INFRA] IMU Bridge: %s → %s (FRD→FLU, %d-sample centered FIR)",
      sc_topic.c_str(), imu_topic_out.c_str(), moving_average_samples_);
  }

private:
  struct ImuSample
  {
    uint64_t timestamp_us;
    Eigen::Vector3d angular_velocity;
    Eigen::Vector3d linear_acceleration;
  };

  void callback(const px4_msgs::msg::SensorCombined::SharedPtr & msg)
  {
    ImuSample sample{};
    sample.timestamp_us = msg->timestamp;
    sample.angular_velocity = Eigen::Vector3d(
      msg->gyro_rad[0], -msg->gyro_rad[1], -msg->gyro_rad[2]);
    sample.linear_acceleration = Eigen::Vector3d(
      msg->accelerometer_m_s2[0],
      -msg->accelerometer_m_s2[1],
      -msg->accelerometer_m_s2[2]);
    filter_buffer_.push_back(sample);
    while (static_cast<int>(filter_buffer_.size()) > moving_average_samples_) {
      filter_buffer_.pop_front();
    }
    if (static_cast<int>(filter_buffer_.size()) < moving_average_samples_) {
      return;
    }

    Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();
    Eigen::Vector3d linear_acceleration = Eigen::Vector3d::Zero();
    for (const auto & buffered : filter_buffer_) {
      angular_velocity += buffered.angular_velocity;
      linear_acceleration += buffered.linear_acceleration;
    }
    angular_velocity /= static_cast<double>(moving_average_samples_);
    linear_acceleration /= static_cast<double>(moving_average_samples_);

    auto imu = sensor_msgs::msg::Imu();

    // A centered odd-length FIR has an exact integer-sample delay. Timestamp
    // the filtered value at the centre sample so the calibrated camera/IMU
    // time offset remains valid; callback arrival latency is irrelevant.
    const auto & centre = filter_buffer_[moving_average_samples_ / 2];
    imu.header.stamp = rclcpp::Time(centre.timestamp_us * 1000);
    imu.header.frame_id = "imu_link";

    imu.angular_velocity.x = angular_velocity.x();
    imu.angular_velocity.y = angular_velocity.y();
    imu.angular_velocity.z = angular_velocity.z();
    imu.linear_acceleration.x = linear_acceleration.x();
    imu.linear_acceleration.y = linear_acceleration.y();
    imu.linear_acceleration.z = linear_acceleration.z();

    // Covariance from kalibr_imu_chain.yaml noise densities
    for (int i = 0; i < 9; i++) {
      imu.orientation_covariance[i] = -1.0;     // not provided
      imu.angular_velocity_covariance[i] = 0.0;
      imu.linear_acceleration_covariance[i] = 0.0;
    }
    constexpr float gyro_var = 1.6e-7f;   // (0.0004 rad/s)²
    constexpr float accel_var = 4.0e-6f;  // (0.002 m/s²)²
    imu.angular_velocity_covariance[0] = gyro_var;
    imu.angular_velocity_covariance[4] = gyro_var;
    imu.angular_velocity_covariance[8] = gyro_var;
    imu.linear_acceleration_covariance[0] = accel_var;
    imu.linear_acceleration_covariance[4] = accel_var;
    imu.linear_acceleration_covariance[8] = accel_var;

    pub_imu_->publish(imu);
  }

  rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr sub_sc_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
  int moving_average_samples_{3};
  std::deque<ImuSample> filter_buffer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImuBridge>());
  rclcpp::shutdown();
  return 0;
}
