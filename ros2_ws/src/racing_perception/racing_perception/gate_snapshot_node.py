"""Capture one point cloud on the first confirmed square-gate transition."""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool


class GateSnapshotNode(Node):
    """Publish one cloud after the first False-to-True guidance transition.

    The source point-cloud subscription is created only after a confirmed gate
    transition.  It is destroyed after the first cloud (or after a short
    timeout), so the RealSense point-cloud filter remains lazy during search.
    Each node process makes at most one capture attempt.
    """

    def __init__(self) -> None:
        super().__init__("gate_snapshot")
        self.declare_parameter(
            "guidance_valid_topic", "/perception/square_gate/guidance_valid"
        )
        self.declare_parameter(
            "pointcloud_topic",
            "/camera/realsense2_camera/depth/color/points",
        )
        self.declare_parameter(
            "snapshot_topic", "/perception/square_gate/snapshot_cloud"
        )
        self.declare_parameter("capture_timeout_s", 2.0)

        self._capture_timeout_s = float(
            self.get_parameter("capture_timeout_s").value
        )
        if self._capture_timeout_s <= 0.0:
            raise ValueError("capture_timeout_s must be positive")

        guidance_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._pointcloud_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        snapshot_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._snapshot_publisher = self.create_publisher(
            PointCloud2,
            str(self.get_parameter("snapshot_topic").value),
            snapshot_qos,
        )
        self._guidance_subscription = self.create_subscription(
            Bool,
            str(self.get_parameter("guidance_valid_topic").value),
            self._guidance_callback,
            guidance_qos,
        )

        self._previous_guidance_valid = False
        self._capture_attempted = False
        self._captured = False
        self._pointcloud_subscription = None
        self._capture_timeout_timer = None

    def _guidance_callback(self, message: Bool) -> None:
        valid = bool(message.data)
        rising_edge = valid and not self._previous_guidance_valid
        self._previous_guidance_valid = valid
        if not rising_edge or self._capture_attempted:
            return

        self._capture_attempted = True
        self._pointcloud_subscription = self.create_subscription(
            PointCloud2,
            str(self.get_parameter("pointcloud_topic").value),
            self._pointcloud_callback,
            self._pointcloud_qos,
        )
        self._capture_timeout_timer = self.create_timer(
            self._capture_timeout_s,
            self._capture_timeout_callback,
        )
        self.get_logger().info(
            "Confirmed gate transition; waiting for one colored point cloud"
        )

    def _pointcloud_callback(self, message: PointCloud2) -> None:
        if self._captured:
            return

        field_names = {field.name.lower() for field in message.fields}
        if not field_names.intersection({"rgb", "rgba"}):
            self.get_logger().warning(
                "Captured point cloud has no rgb/rgba field; publishing the "
                "single frame for depth-colored offline visualization"
            )

        self._snapshot_publisher.publish(message)
        self._captured = True
        self._drop_pointcloud_subscription()
        self._cancel_capture_timeout()
        self.get_logger().info(
            "Published the first confirmed-gate point-cloud snapshot"
        )

    def _capture_timeout_callback(self) -> None:
        if self._captured or self._pointcloud_subscription is None:
            self._cancel_capture_timeout()
            return

        self._drop_pointcloud_subscription()
        self._cancel_capture_timeout()
        self.get_logger().error(
            "Timed out waiting for the confirmed-gate point cloud; this "
            "process will not retry"
        )

    def _drop_pointcloud_subscription(self) -> None:
        subscription = self._pointcloud_subscription
        self._pointcloud_subscription = None
        if subscription is not None:
            self.destroy_subscription(subscription)

    def _cancel_capture_timeout(self) -> None:
        timer = self._capture_timeout_timer
        self._capture_timeout_timer = None
        if timer is not None:
            timer.cancel()
            self.destroy_timer(timer)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GateSnapshotNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
