"""ROS 2 wrapper for the D435 depth-first square-gate detector."""

from __future__ import annotations

import time
from dataclasses import dataclass, replace

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Float32, String, UInt32

from .circle_gate_detector import (
    CircleDetectorConfig,
    detect_circle_gates,
    observation_from_circle_detection,
)
from .depth_geometry import CameraIntrinsics, crop_depth_roi
from .gate_guidance import PassageBoundary, PassageEnvelope, evaluate_guidance
from .gate_observation import CircularOpening, GateObservation, GateShape
from .gate_selector import GateSelectionConfig, GateSelector
from .gate_tracker import (
    GateCenterTracker,
    GateTargetLock,
    TargetLockConfig,
    TrackerConfig,
)
from .ros_helpers import depth_buffer_to_array, normal_to_quaternion
from .square_gate_detector import (
    DetectorConfig,
    detect_square_gates,
    observation_from_square_detection,
)


@dataclass(frozen=True)
class _RuntimeGateCandidate:
    observation: GateObservation
    measured_width_m: float
    measured_height_m: float


class SquareGateDetectorNode(Node):
    def __init__(self) -> None:
        super().__init__("square_gate_detector")
        self.declare_parameter(
            "depth_topic",
            "/camera/realsense2_camera/depth/image_rect_raw",
        )
        self.declare_parameter("enable_circle_detection", False)
        self.declare_parameter("expected_circle_opening_diameter_m", 1.0)
        self.declare_parameter("circle_min_gate_diameter_m", 0.7)
        self.declare_parameter("circle_max_gate_diameter_m", 2.0)
        self.declare_parameter("circle_max_radial_rms_m", 0.15)
        self.declare_parameter("circle_min_frame_score", 0.25)
        self.declare_parameter("circle_min_angular_coverage", 0.50)
        self.declare_parameter(
            "camera_info_topic",
            "/camera/realsense2_camera/depth/camera_info",
        )
        self.declare_parameter("pose_topic", "/perception/square_gate/pose")
        self.declare_parameter("normal_topic", "/perception/square_gate/normal")
        self.declare_parameter("size_topic", "/perception/square_gate/size")
        self.declare_parameter(
            "opening_size_topic", "/perception/square_gate/nominal_opening_size"
        )
        self.declare_parameter("confidence_topic", "/perception/square_gate/confidence")
        self.declare_parameter("shape_topic", "/perception/square_gate/shape")
        self.declare_parameter(
            "expected_shape_topic", "/offboard_mission/expected_gate_shape"
        )
        self.declare_parameter(
            "target_epoch_topic", "/offboard_mission/target_epoch"
        )
        self.declare_parameter("valid_topic", "/perception/square_gate/valid")
        self.declare_parameter(
            "guidance_error_topic", "/perception/square_gate/guidance_error"
        )
        self.declare_parameter(
            "safe_half_clearance_topic",
            "/perception/square_gate/safe_half_clearance",
        )
        self.declare_parameter(
            "geometry_passable_topic", "/perception/square_gate/geometry_passable"
        )
        self.declare_parameter("centered_topic", "/perception/square_gate/centered")
        self.declare_parameter(
            "guidance_valid_topic", "/perception/square_gate/guidance_valid"
        )
        self.declare_parameter("processing_rate_hz", 5.0)
        self.declare_parameter("min_depth_m", 0.5)
        self.declare_parameter("max_depth_m", 3.0)
        self.declare_parameter("pixel_stride", 4)
        self.declare_parameter("locked_pixel_stride", 4)
        self.declare_parameter("locked_cluster_tolerance_m", 0.10)
        self.declare_parameter("locked_max_plane_rms_m", 0.14)
        self.declare_parameter("locked_max_aspect_ratio_log_error", 0.42)
        self.declare_parameter("locked_roi_x_min_fraction", 0.15)
        self.declare_parameter("locked_roi_x_max_fraction", 0.85)
        self.declare_parameter("locked_roi_y_min_fraction", 0.0)
        self.declare_parameter("locked_roi_y_max_fraction", 0.90)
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
        self.declare_parameter("airframe_width_m", 0.4)
        self.declare_parameter("airframe_height_m", 0.4)
        self.declare_parameter("passage_safety_margin_m", 0.05)
        self.declare_parameter("body_center_x_in_camera_m", 0.0)
        self.declare_parameter("body_center_y_in_camera_m", 0.0)
        self.declare_parameter("tracker_smoothing_alpha", 0.35)
        self.declare_parameter("tracker_max_center_jump_m", 0.45)
        self.declare_parameter("tracker_min_confirmations", 3)
        self.declare_parameter("tracker_timeout_s", 0.7)
        self.declare_parameter("target_lock_max_horizontal_jump_m", 0.35)
        self.declare_parameter("target_lock_max_vertical_jump_m", 0.75)
        self.declare_parameter("target_lock_max_depth_jump_m", 0.35)
        self.declare_parameter("max_aspect_ratio_log_error", 0.35)
        self.declare_parameter("min_outer_opening_scale", 0.0)
        self.declare_parameter("min_facing_normal_z", 0.50)

        rate_hz = float(self.get_parameter("processing_rate_hz").value)
        if rate_hz <= 0.0:
            raise ValueError("processing_rate_hz must be positive")
        self._period_ns = int(1_000_000_000 / rate_hz)
        self._last_processed_monotonic_ns: int | None = None
        self._intrinsics: CameraIntrinsics | None = None
        self._frame_id = ""
        self._errors = 0
        self._processed_frames = 0
        self._detected_frames = 0
        self._processing_total_s = 0.0
        self._enable_circle_detection = bool(
            self.get_parameter("enable_circle_detection").value
        )
        self._expected_circle_opening_diameter_m = float(
            self.get_parameter("expected_circle_opening_diameter_m").value
        )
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
        self._passage_envelope = PassageEnvelope(
            opening_width_m=self._expected_opening_width_m,
            opening_height_m=self._expected_opening_height_m,
            airframe_width_m=float(self.get_parameter("airframe_width_m").value),
            airframe_height_m=float(self.get_parameter("airframe_height_m").value),
            safety_margin_m=float(
                self.get_parameter("passage_safety_margin_m").value
            ),
        )
        self._body_center_xy = (
            float(self.get_parameter("body_center_x_in_camera_m").value),
            float(self.get_parameter("body_center_y_in_camera_m").value),
        )
        self._tracker_timeout_s = float(
            self.get_parameter("tracker_timeout_s").value
        )
        self._tracker = GateCenterTracker(
            TrackerConfig(
                smoothing_alpha=float(
                    self.get_parameter("tracker_smoothing_alpha").value
                ),
                max_center_jump_m=float(
                    self.get_parameter("tracker_max_center_jump_m").value
                ),
                min_confirmations=int(
                    self.get_parameter("tracker_min_confirmations").value
                ),
                timeout_s=self._tracker_timeout_s,
            )
        )
        self._target_lock = GateTargetLock(
            TargetLockConfig(
                max_horizontal_jump_m=float(
                    self.get_parameter("target_lock_max_horizontal_jump_m").value
                ),
                max_vertical_jump_m=float(
                    self.get_parameter("target_lock_max_vertical_jump_m").value
                ),
                max_depth_jump_m=float(
                    self.get_parameter("target_lock_max_depth_jump_m").value
                ),
            )
        )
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
        self._circle_config = CircleDetectorConfig(
            min_depth_m=self._config.min_depth_m,
            max_depth_m=self._config.max_depth_m,
            pixel_stride=self._config.pixel_stride,
            cluster_tolerance_m=self._config.cluster_tolerance_m,
            min_cluster_points=self._config.min_cluster_points,
            max_cluster_points=self._config.max_cluster_points,
            min_gate_diameter_m=float(
                self.get_parameter("circle_min_gate_diameter_m").value
            ),
            max_gate_diameter_m=float(
                self.get_parameter("circle_max_gate_diameter_m").value
            ),
            max_plane_rms_m=self._config.max_plane_rms_m,
            max_radial_rms_m=float(
                self.get_parameter("circle_max_radial_rms_m").value
            ),
            min_frame_score=float(
                self.get_parameter("circle_min_frame_score").value
            ),
            min_angular_coverage=float(
                self.get_parameter("circle_min_angular_coverage").value
            ),
            min_facing_normal_z=self._config.min_facing_normal_z,
        )
        self._gate_selector = GateSelector(
            GateSelectionConfig(
                min_confidence=0.0,
                min_forward_distance_m=self._config.min_depth_m,
                max_forward_distance_m=self._config.max_depth_m,
                airframe_width_m=float(
                    self.get_parameter("airframe_width_m").value
                ),
                airframe_height_m=float(
                    self.get_parameter("airframe_height_m").value
                ),
                safety_margin_m=float(
                    self.get_parameter("passage_safety_margin_m").value
                ),
            )
        )
        locked_pixel_stride = int(self.get_parameter("locked_pixel_stride").value)
        if locked_pixel_stride < 1:
            raise ValueError("locked_pixel_stride must be at least one")
        self._locked_config = replace(
            self._config,
            pixel_stride=locked_pixel_stride,
            cluster_tolerance_m=float(
                self.get_parameter("locked_cluster_tolerance_m").value
            ),
            max_plane_rms_m=float(
                self.get_parameter("locked_max_plane_rms_m").value
            ),
            max_aspect_ratio_log_error=float(
                self.get_parameter("locked_max_aspect_ratio_log_error").value
            ),
        )
        self._locked_circle_config = replace(
            self._circle_config,
            pixel_stride=locked_pixel_stride,
            cluster_tolerance_m=float(
                self.get_parameter("locked_cluster_tolerance_m").value
            ),
            max_plane_rms_m=float(
                self.get_parameter("locked_max_plane_rms_m").value
            ),
        )
        self._last_selected_stamp_s: float | None = None
        self._locked_gate_shape: GateShape | None = None
        self._expected_gate_shape: GateShape | None = None
        self._target_epoch = 0
        self._locked_roi = (
            float(self.get_parameter("locked_roi_x_min_fraction").value),
            float(self.get_parameter("locked_roi_x_max_fraction").value),
            float(self.get_parameter("locked_roi_y_min_fraction").value),
            float(self.get_parameter("locked_roi_y_max_fraction").value),
        )

        pose_topic = str(self.get_parameter("pose_topic").value)
        self._pose_publisher = self.create_publisher(PoseStamped, pose_topic, 10)
        normal_topic = str(self.get_parameter("normal_topic").value)
        self._normal_publisher = self.create_publisher(Vector3Stamped, normal_topic, 10)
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
        self._shape_publisher = self.create_publisher(
            String,
            str(self.get_parameter("shape_topic").value),
            10,
        )
        self._valid_publisher = self.create_publisher(
            Bool,
            str(self.get_parameter("valid_topic").value),
            10,
        )
        self._guidance_error_publisher = self.create_publisher(
            Vector3Stamped,
            str(self.get_parameter("guidance_error_topic").value),
            10,
        )
        self._safe_half_clearance_publisher = self.create_publisher(
            Vector3Stamped,
            str(self.get_parameter("safe_half_clearance_topic").value),
            10,
        )
        self._geometry_passable_publisher = self.create_publisher(
            Bool,
            str(self.get_parameter("geometry_passable_topic").value),
            10,
        )
        self._centered_publisher = self.create_publisher(
            Bool,
            str(self.get_parameter("centered_topic").value),
            10,
        )
        self._guidance_valid_publisher = self.create_publisher(
            Bool,
            str(self.get_parameter("guidance_valid_topic").value),
            10,
        )
        self._camera_info_callback_group = MutuallyExclusiveCallbackGroup()
        self._depth_callback_group = MutuallyExclusiveCallbackGroup()
        realsense_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._camera_info_subscription = self.create_subscription(
            CameraInfo,
            str(self.get_parameter("camera_info_topic").value),
            self._camera_info_callback,
            realsense_qos,
            callback_group=self._camera_info_callback_group,
        )
        self._depth_subscription = self.create_subscription(
            Image,
            str(self.get_parameter("depth_topic").value),
            self._depth_callback,
            realsense_qos,
            callback_group=self._depth_callback_group,
        )
        task_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._expected_gate_shape_subscription = self.create_subscription(
            String,
            str(self.get_parameter("expected_shape_topic").value),
            self._expected_gate_shape_callback,
            task_qos,
            callback_group=self._depth_callback_group,
        )
        self._target_epoch_subscription = self.create_subscription(
            UInt32,
            str(self.get_parameter("target_epoch_topic").value),
            self._target_epoch_callback,
            task_qos,
            callback_group=self._depth_callback_group,
        )
        self.get_logger().info(
            f"Square-gate depth detector ready; nominal opening "
            f"{self._expected_opening_width_m:.2f} x "
            f"{self._expected_opening_height_m:.2f} m; nominal world height "
            f"{self._expected_center_height_m:.2f} m; publishing poses on "
            f"{pose_topic}; safe center window +/-"
            f"{self._passage_envelope.safe_half_width_m:.2f} x +/-"
            f"{self._passage_envelope.safe_half_height_m:.2f} m"
        )

    def _camera_info_callback(self, message: CameraInfo) -> None:
        self._intrinsics = CameraIntrinsics(
            fx=float(message.k[0]),
            fy=float(message.k[4]),
            cx=float(message.k[2]),
            cy=float(message.k[5]),
        )
        self._frame_id = message.header.frame_id

    def _release_target(self) -> None:
        self._target_lock.reset()
        self._tracker.reset()
        self._locked_gate_shape = None
        self._last_selected_stamp_s = None

    def _expected_gate_shape_callback(self, message: String) -> None:
        aliases = {
            "": None,
            "unknown": None,
            "obs1": GateShape.RECTANGLE,
            "rectangle": GateShape.RECTANGLE,
            "obs2": GateShape.CIRCLE,
            "circle": GateShape.CIRCLE,
        }
        requested = aliases.get(message.data.strip().lower())
        if message.data.strip().lower() not in aliases:
            self.get_logger().warning(
                f"Ignoring unsupported expected gate shape: {message.data}"
            )
            return
        if requested is not self._expected_gate_shape:
            self._expected_gate_shape = requested
            self._release_target()

    def _target_epoch_callback(self, message: UInt32) -> None:
        epoch = int(message.data)
        if epoch != self._target_epoch:
            self._target_epoch = epoch
            self._release_target()

    def _depth_callback(self, message: Image) -> None:
        if self._intrinsics is None:
            return
        stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        stamp_s = stamp_ns / 1_000_000_000.0
        monotonic_ns = time.monotonic_ns()
        if (
            self._last_processed_monotonic_ns is not None
            and monotonic_ns - self._last_processed_monotonic_ns < self._period_ns
        ):
            return
        self._last_processed_monotonic_ns = monotonic_ns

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
            processing_started = time.perf_counter()
            detection_depth = depth
            detection_intrinsics = self._intrinsics
            detection_config = self._config
            if self._target_lock.locked:
                x_min, x_max, y_min, y_max = self._locked_roi
                detection_depth, detection_intrinsics = crop_depth_roi(
                    depth,
                    self._intrinsics,
                    x_min_fraction=x_min,
                    x_max_fraction=x_max,
                    y_min_fraction=y_min,
                    y_max_fraction=y_max,
                )
                detection_config = self._locked_config
            detections = []
            if self._locked_gate_shape in (None, GateShape.RECTANGLE):
                detections = detect_square_gates(
                    detection_depth,
                    detection_intrinsics,
                    detection_config,
                )
            circle_detections = []
            if self._enable_circle_detection and self._locked_gate_shape in (
                None,
                GateShape.CIRCLE,
            ):
                circle_config = (
                    self._locked_circle_config
                    if self._target_lock.locked
                    else self._circle_config
                )
                circle_detections = detect_circle_gates(
                    detection_depth,
                    detection_intrinsics,
                    circle_config,
                )
            processing_s = time.perf_counter() - processing_started
        except ValueError as error:
            self._errors += 1
            if self._errors == 1 or self._errors % 100 == 0:
                self.get_logger().warning(f"Rejected depth frame: {error}")
            return

        runtime_candidates: list[_RuntimeGateCandidate] = []
        for detection in detections:
            runtime_candidates.append(
                _RuntimeGateCandidate(
                    observation=observation_from_square_detection(
                        detection,
                        opening_width_m=self._expected_opening_width_m,
                        opening_height_m=self._expected_opening_height_m,
                    ),
                    measured_width_m=detection.estimate.width,
                    measured_height_m=detection.estimate.height,
                )
            )
        for detection in circle_detections:
            runtime_candidates.append(
                _RuntimeGateCandidate(
                    observation=observation_from_circle_detection(
                        detection,
                        opening_diameter_m=(
                            self._expected_circle_opening_diameter_m
                        ),
                    ),
                    measured_width_m=detection.estimate.diameter,
                    measured_height_m=detection.estimate.diameter,
                )
            )

        passage_boundary: PassageBoundary = self._passage_envelope
        if self._enable_circle_detection:
            ranked = self._gate_selector.rank(
                [candidate.observation for candidate in runtime_candidates],
                expected_shape=self._expected_gate_shape,
            )
            runtime_by_observation = {
                id(candidate.observation): candidate
                for candidate in runtime_candidates
            }
            runtime_candidates = [
                runtime_by_observation[id(selected.observation)]
                for selected in ranked
            ]
            selected_boundaries = [
                selected.passage_boundary for selected in ranked
            ]
        else:
            selected_boundaries = [
                self._passage_envelope for _ in runtime_candidates
            ]

        selected_index = self._target_lock.select_index(
            [
                np.asarray(candidate.observation.center_xyz, dtype=np.float64)
                for candidate in runtime_candidates
            ]
        )
        selected_candidate = (
            runtime_candidates[selected_index]
            if selected_index is not None
            else None
        )
        if selected_index is not None:
            passage_boundary = selected_boundaries[selected_index]
        valid = Bool()
        valid.data = selected_candidate is not None
        self._valid_publisher.publish(valid)

        self._processed_frames += 1
        self._detected_frames += int(selected_candidate is not None)
        self._processing_total_s += processing_s
        if self._processed_frames == 1 or self._processed_frames % 25 == 0:
            mean_ms = 1000.0 * self._processing_total_s / self._processed_frames
            self.get_logger().info(
                f"Gate detector processed {self._processed_frames} frames; "
                f"detections={self._detected_frames}; mean={mean_ms:.1f} ms"
            )

        geometry_passable = Bool()
        geometry_passable.data = passage_boundary.is_passable
        self._geometry_passable_publisher.publish(geometry_passable)

        safe_half_clearance = Vector3Stamped()
        safe_half_clearance.header = message.header
        safe_half_clearance.vector.x = passage_boundary.safe_half_width_m
        safe_half_clearance.vector.y = passage_boundary.safe_half_height_m
        self._safe_half_clearance_publisher.publish(safe_half_clearance)

        centered = Bool()
        centered.data = False
        guidance_valid = Bool()
        guidance_valid.data = False
        if selected_candidate is None:
            confidence = Float32()
            confidence.data = 0.0
            self._confidence_publisher.publish(confidence)
            shape = String()
            shape.data = ""
            self._shape_publisher.publish(shape)
            self._tracker.miss(stamp_s)
            if (
                self._enable_circle_detection
                and self._last_selected_stamp_s is not None
                and stamp_s - self._last_selected_stamp_s
                > self._tracker_timeout_s
            ):
                self._target_lock.reset()
                self._locked_gate_shape = None
                self._last_selected_stamp_s = None
            self._centered_publisher.publish(centered)
            self._guidance_valid_publisher.publish(guidance_valid)
            return

        observation = selected_candidate.observation
        self._last_selected_stamp_s = stamp_s
        frame_id = message.header.frame_id or self._frame_id
        pose = PoseStamped()
        pose.header = message.header
        pose.header.frame_id = frame_id
        (
            pose.pose.position.x,
            pose.pose.position.y,
            pose.pose.position.z,
        ) = observation.center_xyz
        quaternion = normal_to_quaternion(observation.normal_xyz)
        pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = quaternion
        self._pose_publisher.publish(pose)

        normal = Vector3Stamped()
        normal.header = pose.header
        normal.vector.x, normal.vector.y, normal.vector.z = observation.normal_xyz
        self._normal_publisher.publish(normal)

        size = Vector3Stamped()
        size.header = pose.header
        size.vector.x = selected_candidate.measured_width_m
        size.vector.y = selected_candidate.measured_height_m
        self._size_publisher.publish(size)

        opening_size = Vector3Stamped()
        opening_size.header = pose.header
        if isinstance(observation.opening, CircularOpening):
            opening_size.vector.x = observation.opening.diameter_m
            opening_size.vector.y = observation.opening.diameter_m
        else:
            opening_size.vector.x = observation.opening.width_m
            opening_size.vector.y = observation.opening.height_m
        self._opening_size_publisher.publish(opening_size)

        confidence = Float32()
        confidence.data = observation.confidence
        self._confidence_publisher.publish(confidence)
        shape = String()
        shape.data = observation.shape.value
        self._shape_publisher.publish(shape)

        track = self._tracker.update(
            np.asarray(observation.center_xyz, dtype=np.float64), stamp_s
        )
        self._target_lock.observe(track.center, confirmed=track.confirmed)
        if track.confirmed and self._locked_gate_shape is None:
            self._locked_gate_shape = observation.shape
        if not track.confirmed:
            self._centered_publisher.publish(centered)
            self._guidance_valid_publisher.publish(guidance_valid)
            return

        guidance = evaluate_guidance(
            tuple(track.center.tolist()),
            self._body_center_xy,
            passage_boundary,
        )
        guidance_error = Vector3Stamped()
        guidance_error.header = pose.header
        guidance_error.vector.x = guidance.horizontal_error_m
        guidance_error.vector.y = guidance.vertical_error_m
        guidance_error.vector.z = guidance.forward_distance_m
        self._guidance_error_publisher.publish(guidance_error)

        guidance_valid.data = True
        self._guidance_valid_publisher.publish(guidance_valid)
        centered.data = guidance.centered
        self._centered_publisher.publish(centered)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SquareGateDetectorNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
