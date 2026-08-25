import numpy as np
import rclpy
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String, UInt32

from racing_perception.depth_geometry import CameraIntrinsics
from racing_perception.circle_gate_detector import CircleGateDetection
from racing_perception.circle_gate_geometry import CircleGateEstimate
import racing_perception.square_gate_node as square_gate_node


class _PublisherProbe:
    def __init__(self) -> None:
        self.messages = []

    def publish(self, message) -> None:
        self.messages.append(message)


def _replace_status_publishers(node) -> None:
    node._valid_publisher = _PublisherProbe()
    node._confidence_publisher = _PublisherProbe()
    node._geometry_passable_publisher = _PublisherProbe()
    node._safe_half_clearance_publisher = _PublisherProbe()
    node._centered_publisher = _PublisherProbe()
    node._guidance_valid_publisher = _PublisherProbe()
    node._shape_publisher = _PublisherProbe()


def _replace_all_publishers(node) -> None:
    _replace_status_publishers(node)
    node._pose_publisher = _PublisherProbe()
    node._size_publisher = _PublisherProbe()
    node._opening_size_publisher = _PublisherProbe()
    node._guidance_error_publisher = _PublisherProbe()


def _depth_message(stamp_sec: int) -> Image:
    message = Image()
    message.header.stamp.sec = stamp_sec
    message.height = 2
    message.width = 2
    message.encoding = "16UC1"
    message.step = 4
    message.data = (2000).to_bytes(2, "little") * 4
    return message


def test_empty_detection_publishes_complete_negative_status(monkeypatch) -> None:
    rclpy.init()
    node = square_gate_node.SquareGateDetectorNode()
    try:
        node._intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=1.0, cy=1.0)
        monkeypatch.setattr(square_gate_node, "detect_square_gates", lambda *_: [])
        monkeypatch.setattr(
            square_gate_node,
            "detect_circle_gates",
            lambda *_: (_ for _ in ()).throw(
                AssertionError("circle detector must remain opt-in")
            ),
        )

        _replace_status_publishers(node)

        node._depth_callback(_depth_message(1))

        assert node._valid_publisher.messages[-1].data is False
        assert node._confidence_publisher.messages[-1].data == 0.0
        assert node._centered_publisher.messages[-1].data is False
        assert node._guidance_valid_publisher.messages[-1].data is False
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_sensor_timestamp_rollback_does_not_stall_processing(monkeypatch) -> None:
    rclpy.init()
    node = square_gate_node.SquareGateDetectorNode()
    try:
        node._intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=1.0, cy=1.0)
        monkeypatch.setattr(square_gate_node, "detect_square_gates", lambda *_: [])
        monotonic_times = iter((1_000_000_000, 1_300_000_000))
        monkeypatch.setattr(
            square_gate_node.time,
            "monotonic_ns",
            lambda: next(monotonic_times),
        )
        _replace_status_publishers(node)

        node._depth_callback(_depth_message(10))
        node._depth_callback(_depth_message(9))

        assert len(node._valid_publisher.messages) == 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_opt_in_circle_detection_publishes_legacy_guidance_contract(
    monkeypatch,
) -> None:
    rclpy.init(
        args=[
            "--ros-args",
            "-p",
            "enable_circle_detection:=true",
        ]
    )
    node = square_gate_node.SquareGateDetectorNode()
    try:
        node._intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=1.0, cy=1.0)
        circle = CircleGateDetection(
            estimate=CircleGateEstimate(
                center=np.array([0.0, 0.0, 1.2]),
                normal=np.array([0.0, 0.0, -1.0]),
                diameter=1.1,
                plane_rms=0.01,
                radial_rms=0.01,
                frame_score=0.8,
                angular_coverage=0.9,
            ),
            cluster_size=240,
            score=3.0,
        )
        monkeypatch.setattr(square_gate_node, "detect_square_gates", lambda *_: [])
        monkeypatch.setattr(
            square_gate_node, "detect_circle_gates", lambda *_: [circle]
        )
        _replace_all_publishers(node)

        node._depth_callback(_depth_message(1))

        assert node._valid_publisher.messages[-1].data is True
        assert node._confidence_publisher.messages[-1].data == 0.8
        assert node._shape_publisher.messages[-1].data == "circle"
        assert node._size_publisher.messages[-1].vector.x == 1.1
        assert node._size_publisher.messages[-1].vector.y == 1.1
        assert node._opening_size_publisher.messages[-1].vector.x == 1.0
        assert node._opening_size_publisher.messages[-1].vector.y == 1.0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_confirmed_target_keeps_both_shape_channels_available(monkeypatch) -> None:
    rclpy.init(
        args=["--ros-args", "-p", "enable_circle_detection:=true"]
    )
    node = square_gate_node.SquareGateDetectorNode()
    try:
        node._intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=1.0, cy=1.0)
        circle = CircleGateDetection(
            estimate=CircleGateEstimate(
                center=np.array([0.0, 0.0, 1.2]),
                normal=np.array([0.0, 0.0, -1.0]),
                diameter=1.1,
                plane_rms=0.01,
                radial_rms=0.10,
                frame_score=0.4,
                angular_coverage=0.9,
            ),
            cluster_size=240,
            score=3.0,
        )
        calls = {"square": 0, "circle": 0}
        circle_configs = []
        circle_depth_shapes = []
        square_depth_shapes = []
        circle_enabled = {"value": True}

        def detect_squares(depth, *_):
            calls["square"] += 1
            square_depth_shapes.append(depth.shape)
            return []

        def detect_circles(depth, _intrinsics, config):
            calls["circle"] += 1
            circle_configs.append(config)
            circle_depth_shapes.append(depth.shape)
            return [circle] if circle_enabled["value"] else []

        monkeypatch.setattr(square_gate_node, "detect_square_gates", detect_squares)
        monkeypatch.setattr(square_gate_node, "detect_circle_gates", detect_circles)
        monkeypatch.setattr(
            square_gate_node,
            "crop_depth_roi",
            lambda _depth, intrinsics, **_kwargs: (
                np.zeros((1, 1), dtype=np.uint16),
                intrinsics,
            ),
        )
        monotonic_times = iter(
            (
                1_000_000_000,
                1_250_000_000,
                1_500_000_000,
                1_750_000_000,
                2_000_000_000,
                2_250_000_000,
            )
        )
        monkeypatch.setattr(
            square_gate_node.time,
            "monotonic_ns",
            lambda: next(monotonic_times),
        )
        _replace_all_publishers(node)

        for _ in range(4):
            node._depth_callback(_depth_message(1))

        assert calls == {"square": 4, "circle": 4}
        assert all(config is node._circle_config for config in circle_configs)
        assert square_depth_shapes[-1] == (1, 1)
        assert all(shape == (2, 2) for shape in circle_depth_shapes)
        assert all(
            message.data == "circle"
            for message in node._shape_publisher.messages
        )

        circle_enabled["value"] = False
        node._depth_callback(_depth_message(2))

        circle_enabled["value"] = True
        node._depth_callback(_depth_message(3))
        assert calls == {"square": 6, "circle": 6}
        assert all(config is node._circle_config for config in circle_configs)
        assert all(shape == (2, 2) for shape in circle_depth_shapes)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_main_uses_two_thread_executor(monkeypatch) -> None:
    events = []

    class _NodeProbe:
        def destroy_node(self) -> None:
            events.append("destroy_node")

    class _ExecutorProbe:
        def __init__(self, *, num_threads: int) -> None:
            events.append(("executor", num_threads))

        def add_node(self, node) -> None:
            events.append("add_node")

        def spin(self) -> None:
            events.append("executor_spin")

        def remove_node(self, node) -> None:
            events.append("remove_node")

    monkeypatch.setattr(square_gate_node.rclpy, "init", lambda args=None: None)
    monkeypatch.setattr(square_gate_node.rclpy, "ok", lambda: True)
    monkeypatch.setattr(square_gate_node.rclpy, "shutdown", lambda: events.append("shutdown"))
    monkeypatch.setattr(square_gate_node.rclpy, "spin", lambda node: events.append("single_spin"))
    monkeypatch.setattr(square_gate_node, "SquareGateDetectorNode", _NodeProbe)
    monkeypatch.setattr(
        square_gate_node,
        "MultiThreadedExecutor",
        _ExecutorProbe,
        raising=False,
    )

    square_gate_node.main()

    assert ("executor", 2) in events
    assert "executor_spin" in events
    assert "single_spin" not in events


def test_depth_subscription_matches_realsense_reliable_qos() -> None:
    rclpy.init()
    node = square_gate_node.SquareGateDetectorNode()
    try:
        assert (
            node._depth_subscription.qos_profile.reliability
            == ReliabilityPolicy.RELIABLE
        )
        assert node._depth_subscription.qos_profile.depth == 10
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_locked_detector_tolerates_confirmed_fabric_frame_distortion() -> None:
    rclpy.init()
    node = square_gate_node.SquareGateDetectorNode()
    try:
        assert node._locked_config.cluster_tolerance_m == 0.10
        assert node._locked_config.max_plane_rms_m == 0.14
        assert node._locked_config.max_aspect_ratio_log_error == 0.42
        assert node._locked_config.min_outer_opening_scale == (
            node._config.min_outer_opening_scale
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_task_epoch_releases_completed_target_and_tracker_immediately(
) -> None:
    rclpy.init()
    node = square_gate_node.SquareGateDetectorNode()
    try:
        center = np.array([0.0, 0.0, 0.5])
        node._target_lock.observe(center, confirmed=True)
        node._tracker.update(center, stamp_s=0.0)
        node._tracker.update(center, stamp_s=0.2)

        epoch = UInt32()
        epoch.data = 1
        node._target_epoch_callback(epoch)

        assert not node._target_lock.locked
        next_track = node._tracker.update(
            np.array([0.0, 0.0, 1.5]), stamp_s=0.3
        )
        assert next_track.confirmations == 1
        assert not next_track.confirmed
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_expected_gate_shape_callback_accepts_obs_aliases() -> None:
    rclpy.init()
    node = square_gate_node.SquareGateDetectorNode()
    try:
        message = String()
        message.data = "obs2"
        node._expected_gate_shape_callback(message)

        assert node._expected_gate_shape.value == "circle"
    finally:
        node.destroy_node()
        rclpy.shutdown()
