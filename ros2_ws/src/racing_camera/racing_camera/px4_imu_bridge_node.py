import rclpy
from px4_msgs.msg import SensorCombined
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from racing_camera.px4_imu import (
    CenteredImuMovingAverage,
    SensorCombinedSample,
)


class Px4ImuBridge(Node):
    def __init__(self) -> None:
        super().__init__("px4_imu_bridge")
        self.declare_parameter("input_topic", "/fmu/out/sensor_combined")
        self.declare_parameter("output_topic", "/px4/imu")
        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("moving_average_samples", 3)
        self.declare_parameter("max_sensor_skew_us", 2_000)
        self.declare_parameter("max_clock_offset_s", 0.1)

        self._frame_id = str(self.get_parameter("frame_id").value)
        self._max_sensor_skew_us = int(
            self.get_parameter("max_sensor_skew_us").value
        )
        self._moving_average = CenteredImuMovingAverage(
            sample_count=int(
                self.get_parameter("moving_average_samples").value
            ),
            max_sensor_skew_us=self._max_sensor_skew_us,
        )
        self._max_clock_offset_ns = int(
            float(self.get_parameter("max_clock_offset_s").value)
            * 1_000_000_000
        )
        if not self._frame_id:
            raise ValueError("frame_id must not be empty")
        if self._max_clock_offset_ns <= 0:
            raise ValueError("max_clock_offset_s must be positive")

        input_topic = str(self.get_parameter("input_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        self._publisher = self.create_publisher(
            Imu, output_topic, qos_profile_sensor_data
        )
        self.create_subscription(
            SensorCombined,
            input_topic,
            self._sensor_callback,
            qos_profile_sensor_data,
        )
        self._rejected_samples = 0
        self.get_logger().info(
            f"Converting {input_topic} (PX4 FRD) to {output_topic} "
            f"(ROS FLU, frame {self._frame_id})"
        )

    def _sensor_callback(self, message: SensorCombined) -> None:
        try:
            converted = self._moving_average.add(
                SensorCombinedSample(
                    timestamp_us=message.timestamp,
                    gyro_rad=message.gyro_rad,
                    accelerometer_m_s2=message.accelerometer_m_s2,
                    accelerometer_timestamp_relative_us=(
                        message.accelerometer_timestamp_relative
                    ),
                    accelerometer_clipping=message.accelerometer_clipping,
                    gyro_clipping=message.gyro_clipping,
                ),
            )
        except ValueError as error:
            self._reject(str(error))
            return

        if converted is None:
            return

        seconds, nanoseconds = converted.stamp
        sample_time_ns = seconds * 1_000_000_000 + nanoseconds
        clock_offset_ns = self.get_clock().now().nanoseconds - sample_time_ns
        if abs(clock_offset_ns) > self._max_clock_offset_ns:
            self._reject(
                "PX4/ROS clock offset exceeds configured limit: "
                f"{clock_offset_ns / 1_000_000:.1f} ms"
            )
            return

        output = Imu()
        output.header.stamp.sec = seconds
        output.header.stamp.nanosec = nanoseconds
        output.header.frame_id = self._frame_id
        output.orientation.w = 1.0
        output.orientation_covariance[0] = -1.0
        output.angular_velocity.x, output.angular_velocity.y, (
            output.angular_velocity.z
        ) = converted.angular_velocity
        for index in (0, 4, 8):
            output.angular_velocity_covariance[index] = 1.6e-7
        output.linear_acceleration.x, output.linear_acceleration.y, (
            output.linear_acceleration.z
        ) = converted.linear_acceleration
        for index in (0, 4, 8):
            output.linear_acceleration_covariance[index] = 4.0e-6
        self._publisher.publish(output)

    def _reject(self, reason: str) -> None:
        self._rejected_samples += 1
        if self._rejected_samples == 1 or self._rejected_samples % 100 == 0:
            self.get_logger().warning(
                f"Rejected IMU sample #{self._rejected_samples}: {reason}"
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Px4ImuBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
