"""ROS 2 wrapper for the D435 depth-first square-gate detector."""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Float32

from .depth_geometry import CameraIntrinsics
from .ros_helpers import depth_buffer_to_array, normal_to_quaternion
from .square_gate_detector import DetectorConfig, detect_square_gates


class SquareGateDetectorNode(Node):
    def __init__(self) -> None:
        super().__init__("square_gate_detector")
        self.declare_parameter("depth_topic", "/camera/camera/depth/image_rect_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera/depth/camera_info")
        self.declare_parameter("pose_topic", "/perception/square_gate/pose")
        self.declare_parameter("size_topic", "/perception/square_gate/size")
        self.declare_parameter(
            "opening_size_topic", "/perception/square_gate/nominal_opening_size"
        )
        self.declare_parameter("confidence_topic", "/perception/square_gate/confidence")
        self.declare_parameter("valid_topic", "/perception/square_gate/valid")
        self.declare_parameter("processing_rate_hz", 5.0)
        self.declare_parameter("min_depth_m", 0.5)
        self.declare_parameter("max_depth_m", 3.0)
        self.declare_parameter("pixel_stride", 4)
        self.declare_parameter("cluster_tolerance_m", 0.06)
        self.declare_parameter("min_cluster_points", 25)
        self.declare_parameter("max_cluster_points", 50_000)
        self.declare_parameter("min_gate_size_m", 0.4)
        self.declare_parameter("max_gate_size_m", 2.5)
        self.declare_parameter("min_frame_score", 0.32)
        self.declare_parameter("max_plane_rms_m", 0.08)
        self.declare_parameter("expected_opening_width_m", 1.2)
        self.declare_parameter("expected_opening_height_m", 0.7)
        self.declare_parameter("expected_center_height_m", 1.5)
        self.declare_parameter("max_aspect_ratio_log_error", 0.35)
        self.declare_parameter("min_outer_opening_scale", 0.0)
        self.declare_parameter("min_facing_normal_z", 0.50)

        rate_hz = float(self.get_parameter("processing_rate_hz").value)
        if rate_hz <= 0.0:
            raise ValueError("processing_rate_hz must be positive")
        self._period_ns = int(1_000_000_000 / rate_hz)
        self._last_processed_ns: int | None = None
        self._intrinsics: CameraIntrinsics | None = None
        self._frame_id = ""
        self._errors = 0
        self._expected_opening_width_m = float(
            self.get_parameter("expected_opening_width_m").value
        )
        self._expected_opening_height_m = float(
            self.get_parameter("expected_opening_height_m").value
        )
        self._expected_center_height_m = float(
            self.get_parameter("expected_center_height_m").value
        )
        if self._expected_center_height_m <= 0.0:
            raise ValueError("expected_center_height_m must be positive")
        self._config = DetectorConfig(
            min_depth_m=float(self.get_parameter("min_depth_m").value),
            max_depth_m=float(self.get_parameter("max_depth_m").value),
            pixel_stride=int(self.get_parameter("pixel_stride").value),
            cluster_tolerance_m=float(self.get_parameter("cluster_tolerance_m").value),
            min_cluster_points=int(self.get_parameter("min_cluster_points").value),
            max_cluster_points=int(self.get_parameter("max_cluster_points").value),
            min_gate_size_m=float(self.get_parameter("min_gate_size_m").value),
            max_gate_size_m=float(self.get_parameter("max_gate_size_m").value),
            min_frame_score=float(self.get_parameter("min_frame_score").value),
            max_plane_rms_m=float(self.get_parameter("max_plane_rms_m").value),
            expected_opening_width_m=self._expected_opening_width_m,
            expected_opening_height_m=self._expected_opening_height_m,
            max_aspect_ratio_log_error=float(
                self.get_parameter("max_aspect_ratio_log_error").value
            ),
            min_outer_opening_scale=float(
                self.get_parameter("min_outer_opening_scale").value
            ),
            min_facing_normal_z=float(
                self.get_parameter("min_facing_normal_z").value
            ),
        )

        pose_topic = str(self.get_parameter("pose_topic").value)
        self._pose_publisher = self.create_publisher(PoseStamped, pose_topic, 10)
        self._size_publisher = self.create_publisher(
            Vector3Stamped,
            str(self.get_parameter("size_topic").value),
            10,
        )
        self._opening_size_publisher = self.create_publisher(
            Vector3Stamped,
            str(self.get_parameter("opening_size_topic").value),
            10,
        )
        self._confidence_publisher = self.create_publisher(
            Float32,
            str(self.get_parameter("confidence_topic").value),
            10,
        )
        self._valid_publisher = self.create_publisher(
            Bool,
            str(self.get_parameter("valid_topic").value),
            10,
        )
        self.create_subscription(
            CameraInfo,
            str(self.get_parameter("camera_info_topic").value),
            self._camera_info_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            str(self.get_parameter("depth_topic").value),
            self._depth_callback,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f"Square-gate depth detector ready; nominal opening "
            f"{self._expected_opening_width_m:.2f} x "
            f"{self._expected_opening_height_m:.2f} m; nominal world height "
            f"{self._expected_center_height_m:.2f} m; publishing poses on "
            f"{pose_topic}"
        )

    def _camera_info_callback(self, message: CameraInfo) -> None:
        self._intrinsics = CameraIntrinsics(
            fx=float(message.k[0]),
            fy=float(message.k[4]),
            cx=float(message.k[2]),
            cy=float(message.k[5]),
        )
        self._frame_id = message.header.frame_id

    def _depth_callback(self, message: Image) -> None:
        if self._intrinsics is None:
            return
        stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if self._last_processed_ns is not None and stamp_ns - self._last_processed_ns < self._period_ns:
            return
        self._last_processed_ns = stamp_ns

        try:
            if message.encoding not in {"16UC1", "mono16"}:
                raise ValueError(f"unsupported depth encoding: {message.encoding}")
            depth = depth_buffer_to_array(
                message.data,
                width=message.width,
                height=message.height,
                step=message.step,
                is_bigendian=bool(message.is_bigendian),
            )
            detections = detect_square_gates(depth, self._intrinsics, self._config)
        except ValueError as error:
            self._errors += 1
            if self._errors == 1 or self._errors % 100 == 0:
                self.get_logger().warning(f"Rejected depth frame: {error}")
            return

        valid = Bool()
        valid.data = bool(detections)
        self._valid_publisher.publish(valid)
        if not detections:
            return

        estimate = detections[0].estimate
        frame_id = message.header.frame_id or self._frame_id
        pose = PoseStamped()
        pose.header = message.header
        pose.header.frame_id = frame_id
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = estimate.center.tolist()
        quaternion = normal_to_quaternion(estimate.normal)
        pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = quaternion
        self._pose_publisher.publish(pose)

        size = Vector3Stamped()
        size.header = pose.header
        size.vector.x = estimate.width
        size.vector.y = estimate.height
        self._size_publisher.publish(size)

        opening_size = Vector3Stamped()
        opening_size.header = pose.header
        opening_size.vector.x = self._expected_opening_width_m
        opening_size.vector.y = self._expected_opening_height_m
        self._opening_size_publisher.publish(opening_size)

        confidence = Float32()
        confidence.data = max(0.0, min(1.0, estimate.frame_score))
        self._confidence_publisher.publish(confidence)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SquareGateDetectorNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
