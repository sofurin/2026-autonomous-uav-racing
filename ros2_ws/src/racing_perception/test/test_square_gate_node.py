import rclpy
from sensor_msgs.msg import Image

from racing_perception.depth_geometry import CameraIntrinsics
import racing_perception.square_gate_node as square_gate_node


class _PublisherProbe:
    def __init__(self) -> None:
        self.messages = []

    def publish(self, message) -> None:
        self.messages.append(message)


def test_empty_detection_publishes_complete_negative_status(monkeypatch) -> None:
    rclpy.init()
    node = square_gate_node.SquareGateDetectorNode()
    try:
        node._intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=1.0, cy=1.0)
        monkeypatch.setattr(square_gate_node, "detect_square_gates", lambda *_: [])

        node._valid_publisher = _PublisherProbe()
        node._confidence_publisher = _PublisherProbe()
        node._geometry_passable_publisher = _PublisherProbe()
        node._safe_half_clearance_publisher = _PublisherProbe()
        node._centered_publisher = _PublisherProbe()
        node._guidance_valid_publisher = _PublisherProbe()

        message = Image()
        message.header.stamp.sec = 1
        message.height = 2
        message.width = 2
        message.encoding = "16UC1"
        message.step = 4
        message.data = (2000).to_bytes(2, "little") * 4

        node._depth_callback(message)

        assert node._valid_publisher.messages[-1].data is False
        assert node._confidence_publisher.messages[-1].data == 0.0
        assert node._centered_publisher.messages[-1].data is False
        assert node._guidance_valid_publisher.messages[-1].data is False
    finally:
        node.destroy_node()
        rclpy.shutdown()
