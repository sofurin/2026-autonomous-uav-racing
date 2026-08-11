import rclpy
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool

from racing_perception.gate_snapshot_node import GateSnapshotNode


class _PublisherProbe:
    def __init__(self) -> None:
        self.messages = []

    def publish(self, message) -> None:
        self.messages.append(message)


def _guidance(valid: bool) -> Bool:
    message = Bool()
    message.data = valid
    return message


def _cloud(*field_names: str) -> PointCloud2:
    message = PointCloud2()
    message.fields = [
        PointField(name=name, offset=index * 4, datatype=PointField.FLOAT32)
        for index, name in enumerate(field_names)
    ]
    return message


def test_first_rising_edge_captures_exactly_one_cloud() -> None:
    rclpy.init()
    node = GateSnapshotNode()
    try:
        publisher = _PublisherProbe()
        node._snapshot_publisher = publisher

        node._guidance_callback(_guidance(False))
        assert node._pointcloud_subscription is None

        node._guidance_callback(_guidance(True))
        first_subscription = node._pointcloud_subscription
        assert first_subscription is not None
        assert (
            first_subscription.qos_profile.reliability
            == ReliabilityPolicy.BEST_EFFORT
        )
        assert first_subscription.qos_profile.depth == 1

        cloud = _cloud("x", "y", "z", "rgb")
        node._pointcloud_callback(cloud)

        assert publisher.messages == [cloud]
        assert node._pointcloud_subscription is None
        assert node._captured is True

        node._guidance_callback(_guidance(False))
        node._guidance_callback(_guidance(True))
        node._pointcloud_callback(_cloud("x", "y", "z", "rgb"))
        assert publisher.messages == [cloud]
        assert node._pointcloud_subscription is None
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_snapshot_publisher_is_reliable_and_transient_local() -> None:
    rclpy.init()
    node = GateSnapshotNode()
    try:
        qos = node._snapshot_publisher.qos_profile
        assert qos.reliability == ReliabilityPolicy.RELIABLE
        assert qos.durability == DurabilityPolicy.TRANSIENT_LOCAL
        assert qos.depth == 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_timeout_drops_source_subscription_without_retrying() -> None:
    rclpy.init()
    node = GateSnapshotNode()
    try:
        node._guidance_callback(_guidance(True))
        assert node._pointcloud_subscription is not None

        node._capture_timeout_callback()
        assert node._pointcloud_subscription is None
        assert node._capture_attempted is True
        assert node._captured is False

        node._guidance_callback(_guidance(False))
        node._guidance_callback(_guidance(True))
        assert node._pointcloud_subscription is None
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_cloud_without_rgb_is_still_published_once() -> None:
    rclpy.init()
    node = GateSnapshotNode()
    try:
        publisher = _PublisherProbe()
        node._snapshot_publisher = publisher
        node._guidance_callback(_guidance(True))

        cloud = _cloud("x", "y", "z")
        node._pointcloud_callback(cloud)

        assert publisher.messages == [cloud]
        assert node._pointcloud_subscription is None
    finally:
        node.destroy_node()
        rclpy.shutdown()
