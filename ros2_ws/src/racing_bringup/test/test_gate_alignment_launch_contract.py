from pathlib import Path
import unittest


LAUNCH_DIR = Path(__file__).resolve().parents[1] / "launch"
SRC_DIR = Path(__file__).resolve().parents[2]


class GateAlignmentLaunchContractTest(unittest.TestCase):
    def test_hardware_launch_forwards_gate_alignment_opt_in(self) -> None:
        source = (LAUNCH_DIR / "hardware.launch.py").read_text(encoding="utf-8")

        self.assertIn(
            'DeclareLaunchArgument("enable_gate_alignment", default_value="false")',
            source,
        )
        self.assertIn('"enable_gate_alignment": enable_gate_alignment', source)
        self.assertIn(
            'DeclareLaunchArgument("enable_gate_crossing", default_value="false")',
            source,
        )
        self.assertIn('"enable_gate_crossing": enable_gate_crossing', source)

    def test_gate_alignment_launch_is_manual_and_enables_measured_gate_crossing(
        self,
    ) -> None:
        source = (LAUNCH_DIR / "gate_alignment.launch.py").read_text(encoding="utf-8")

        self.assertIn('"enable_gate_alignment": "true"', source)
        self.assertIn(
            'DeclareLaunchArgument("enable_gate_crossing", default_value="true")',
            source,
        )
        self.assertIn('"enable_gate_crossing": enable_gate_crossing', source)
        self.assertIn('"auto_start": "false"', source)
        self.assertIn('"allow_arming_command": "false"', source)
        self.assertIn('"forward_distance_m": "0.0"', source)
        self.assertIn('"max_horizontal_distance_m": "2.5"', source)
        self.assertIn("aligns to the detected gate, crosses it, then lands", source)

    def test_hardware_uses_proven_visual_odometry_output_rate(self) -> None:
        source = (LAUNCH_DIR / "hardware.launch.py").read_text(encoding="utf-8")

        self.assertIn('"pose_topic_in": "/ov_msckf/poseimu"', source)
        self.assertIn('"pose_fallback_delay_s": 0.12', source)
        self.assertIn('"max_output_rate_hz": 35.0', source)
        self.assertIn('"forward_velocity": False', source)

    def test_gate_alignment_debounces_only_prediction_error_spikes(self) -> None:
        hardware = (LAUNCH_DIR / "hardware.launch.py").read_text(encoding="utf-8")
        gate = (LAUNCH_DIR / "gate_alignment.launch.py").read_text(encoding="utf-8")

        self.assertIn(
            '"prediction_error_consecutive_samples", default_value="1"',
            hardware,
        )
        self.assertIn(
            '"prediction_error_consecutive_samples": "3"',
            gate,
        )

    def test_gate_alignment_reuses_flight_proven_camera_and_imu_stack(self) -> None:
        camera = (
            SRC_DIR / "racing_camera" / "launch" / "d435_vio.launch.py"
        ).read_text(encoding="utf-8")

        self.assertIn('namespace="camera"', camera)
        self.assertIn('name="realsense2_camera"', camera)
        self.assertIn('"depth_module.emitter_enabled": 0', camera)
        self.assertIn('"depth_module.enable_auto_exposure": False', camera)
        self.assertIn('"depth_module.exposure": 8500', camera)
        self.assertIn('"depth_module.gain": 16', camera)
        self.assertIn('package="uav_controller"', camera)
        self.assertIn('executable="imu_bridge"', camera)
        self.assertIn('"moving_average_samples": 3', camera)
        self.assertIn('"imu_topic_out": "/px4/imu"', camera)
        self.assertIn('TimerAction(period=2.0, actions=[realsense])', camera)
        self.assertIn('TimerAction(period=4.0, actions=[start_openvins])', camera)

        validator = (
            SRC_DIR / "racing_camera" / "racing_camera" / "vio_config.py"
        ).read_text(encoding="utf-8")
        self.assertIn('"/px4/imu"', validator)
        self.assertIn(
            '"/camera/realsense2_camera/infra1/image_rect_raw"', validator
        )
        self.assertIn(
            '"/camera/realsense2_camera/infra2/image_rect_raw"', validator
        )

    def test_gate_alignment_uses_flight_proven_vio_config_and_start_order(self) -> None:
        gate = (LAUNCH_DIR / "gate_alignment.launch.py").read_text(encoding="utf-8")
        hardware = (LAUNCH_DIR / "hardware.launch.py").read_text(encoding="utf-8")

        self.assertIn('"config" / "d435" / "estimator_config.yaml"', gate)
        self.assertIn(
            'TimerAction(period=5.0, actions=[visual_odometry_bridge])',
            hardware,
        )
        self.assertIn(
            'TimerAction(period=6.0, actions=[offboard_controller])',
            hardware,
        )

    def test_gate_detector_subscribes_to_flight_proven_camera_topics(self) -> None:
        detector = (
            SRC_DIR / "racing_perception" / "config" / "square_gate.yaml"
        ).read_text(encoding="utf-8")

        self.assertIn(
            "depth_topic: /camera/realsense2_camera/depth/image_rect_raw",
            detector,
        )
        self.assertIn(
            "camera_info_topic: /camera/realsense2_camera/depth/camera_info",
            detector,
        )

    def test_gate_detector_starts_after_camera_and_uses_real_time_stride(self) -> None:
        launch = (LAUNCH_DIR / "gate_alignment.launch.py").read_text(
            encoding="utf-8"
        )
        detector = (
            SRC_DIR / "racing_perception" / "config" / "square_gate.yaml"
        ).read_text(encoding="utf-8")

        self.assertIn(
            "TimerAction(period=3.0, actions=[square_gate_perception])",
            launch,
        )
        self.assertIn('executable="square_gate_detector"', launch)
        self.assertNotIn('"launch" / "square_gate.launch.py"', launch)
        self.assertIn("pixel_stride: 8", detector)
        self.assertIn(
            '"/camera/realsense2_camera/depth/image_rect_raw/compressedDepth"',
            launch,
        )

    def test_gate_alignment_records_a_long_diagnostic_bag_by_default(self) -> None:
        source = (LAUNCH_DIR / "gate_alignment.launch.py").read_text(encoding="utf-8")

        self.assertIn('DeclareLaunchArgument("record_bag", default_value="true")', source)
        self.assertIn('default_value="/root/docker_ws/uav/bags"', source)
        self.assertIn('"/ov_msckf/odomimu"', source)
        self.assertIn('"/fmu/out/vehicle_local_position_v1"', source)
        self.assertIn('"/perception/square_gate/guidance_error"', source)
        self.assertIn('"/offboard_mission/state"', source)
        self.assertIn('strftime("gate_alignment_%Y%m%d_%H%M%S")', source)

    def test_gate_alignment_vertical_correction_reaches_measured_gate_center(self) -> None:
        controller = (
            SRC_DIR / "racing_px4_control" / "config" / "px4_interface.yaml"
        ).read_text(encoding="utf-8")

        self.assertIn("max_alignment_vertical_step_m: 0.60", controller)
        self.assertIn("alignment_hold_s: 1.5", controller)

    def test_gate_guidance_callback_stores_forward_distance_on_valid_messages(self) -> None:
        node = (
            SRC_DIR
            / "racing_px4_control"
            / "src"
            / "offboard_mission_node.cpp"
        ).read_text(encoding="utf-8")

        invalid_check = node.index("!std::isfinite(msg->vector.z)")
        invalid_return = node.index("return;", invalid_check)
        horizontal_store = node.index(
            "telemetry_.gate_horizontal_error_m = msg->vector.x", invalid_return
        )
        vertical_store = node.index(
            "telemetry_.gate_vertical_error_m = msg->vector.y", horizontal_store
        )
        forward_store = node.index(
            "telemetry_.gate_forward_distance_m = msg->vector.z", vertical_store
        )

        self.assertLess(invalid_return, horizontal_store)
        self.assertLess(horizontal_store, vertical_store)
        self.assertLess(vertical_store, forward_store)
