from pathlib import Path
import unittest


LAUNCH_DIR = Path(__file__).resolve().parents[1] / "launch"
SRC_DIR = Path(__file__).resolve().parents[2]


class GateAlignmentLaunchContractTest(unittest.TestCase):
    def test_offboard_launch_forwards_continuous_trajectory_opt_in(self) -> None:
        source = (
            SRC_DIR
            / "racing_px4_control"
            / "launch"
            / "offboard_mission.launch.py"
        ).read_text(encoding="utf-8")

        self.assertIn(
            'DeclareLaunchArgument(\n'
            '                "enable_continuous_gate_trajectory", default_value="false"',
            source,
        )
        self.assertIn(
            '"enable_continuous_gate_trajectory": LaunchConfiguration(\n'
            '                            "enable_continuous_gate_trajectory"',
            source,
        )
        for parameter, default in (
            ("vio_trajectory_slowdown_ratio", "0.5"),
            ("vio_trajectory_hold_ratio", "0.8"),
            ("vio_trajectory_min_speed_scale", "0.25"),
        ):
            self.assertRegex(
                source,
                rf'DeclareLaunchArgument\(\s*"{parameter}",\s*'
                rf'default_value="{default}"',
            )
            self.assertRegex(
                source,
                rf'"{parameter}": LaunchConfiguration\(\s*"{parameter}"',
            )

    def test_bringup_declares_canonical_visual_odometry_bridge_dependency(
        self,
    ) -> None:
        launch = (LAUNCH_DIR / "hardware.launch.py").read_text(
            encoding="utf-8"
        )
        package = (LAUNCH_DIR.parent / "package.xml").read_text(
            encoding="utf-8"
        )

        self.assertIn('package="racing_localization"', launch)
        self.assertIn('executable="odom_bridge"', launch)
        self.assertIn("<exec_depend>racing_localization</exec_depend>", package)
        self.assertNotIn("<exec_depend>uav_controller</exec_depend>", package)

    def test_hardware_launch_forwards_gate_alignment_opt_in(self) -> None:
        source = (LAUNCH_DIR / "hardware.launch.py").read_text(encoding="utf-8")

        self.assertIn(
            'DeclareLaunchArgument("enable_gate_alignment", default_value="false")',
            source,
        )
        self.assertIn('"enable_gate_alignment": enable_gate_alignment', source)

    def test_gate_crossing_launch_is_manual_and_never_commands_generic_forward_phase(
        self,
    ) -> None:
        source = (LAUNCH_DIR / "gate_alignment.launch.py").read_text(encoding="utf-8")

        self.assertIn('"enable_gate_alignment": "true"', source)
        self.assertIn(
            'DeclareLaunchArgument("enable_gate_crossing", default_value="true")',
            source,
        )
        self.assertIn('"enable_gate_crossing": enable_gate_crossing', source)
        self.assertIn(
            'DeclareLaunchArgument(\n'
            '                "enable_continuous_gate_trajectory", default_value="false"',
            source,
        )
        self.assertIn(
            '"enable_continuous_gate_trajectory": enable_continuous_gate_trajectory',
            source,
        )
        self.assertIn('"auto_start": "false"', source)
        self.assertIn('"allow_arming_command": "false"', source)
        self.assertIn('"forward_distance_m": "0.0"', source)
        self.assertIn('"gate_search_hold_mode": "true"', source)
        self.assertIn('"gate_search_min_altitude_m": "0.30"', source)
        self.assertIn(
            '"gate_search_align_vertical_band_m": gate_search_align_vertical_band_m',
            source,
        )
        self.assertIn(
            '"gate_search_vertical_step_m": gate_search_vertical_step_m', source
        )
        self.assertIn(
            'DeclareLaunchArgument("gate_search_timeout_s", default_value="24.0")',
            source,
        )
        self.assertIn('"gate_search_timeout_s": gate_search_timeout_s', source)
        self.assertRegex(
            source,
            r'DeclareLaunchArgument\(\s*"gate_search_full_rotation",\s*'
            r'default_value="true"',
        )
        self.assertIn(
            '"gate_search_full_rotation": gate_search_full_rotation', source
        )
        self.assertIn(
            'DeclareLaunchArgument("completed_gate_exclusion_radius_m", default_value="0.8")',
            source,
        )
        self.assertIn(
            '"completed_gate_exclusion_radius_m": completed_gate_exclusion_radius_m',
            source,
        )
        self.assertIn('"active_gate_lock_radius_m": "0.8"', source)
        self.assertIn(
            'DeclareLaunchArgument("enable_per_gate_heading", default_value="true")',
            source,
        )
        self.assertIn('"enable_per_gate_heading": enable_per_gate_heading', source)
        self.assertIn('"enable_gate_normal_path": enable_gate_normal_path', source)
        self.assertIn('"gate_normal_timeout_s": gate_normal_timeout_s', source)
        self.assertIn(
            '"gate_search_yaw_amplitude_rad": gate_search_yaw_amplitude_rad',
            source,
        )
        self.assertIn(
            '"gate_search_yaw_rate_rad_s": gate_search_yaw_rate_rad_s', source
        )
        self.assertIn(
            'DeclareLaunchArgument(\n'
            '                "post_gate_forward_acquire_s", default_value="1.5"',
            source,
        )
        self.assertIn(
            '"post_gate_forward_acquire_s": post_gate_forward_acquire_s', source
        )
        self.assertIn(
            'DeclareLaunchArgument(\n'
            '                "post_gate_forward_continue_m", default_value="0.30"',
            source,
        )
        self.assertIn(
            '"post_gate_forward_continue_m": post_gate_forward_continue_m', source
        )
        self.assertIn(
            'DeclareLaunchArgument(\n'
            '                "post_gate_local_search_amplitude_rad", default_value="0.25"',
            source,
        )
        self.assertRegex(
            source,
            r'"post_gate_local_search_amplitude_rad":\s+'
            r'\(?\s*post_gate_local_search_amplitude_rad',
        )
        self.assertIn(
            '"max_gate_heading_step_rad": max_gate_heading_step_rad', source
        )
        self.assertIn('"vio_search_slowdown_ratio": vio_search_slowdown_ratio', source)
        self.assertIn('"vio_search_hold_ratio": vio_search_hold_ratio', source)
        self.assertIn(
            '"vio_prediction_error_timeout_s": vio_prediction_error_timeout_s', source
        )
        self.assertIn('"takeoff_altitude_m": "1.5"', source)
        self.assertIn(
            'DeclareLaunchArgument("max_altitude_m", default_value="3.0")', source
        )
        self.assertIn('"gate_approach_standoff_m": "1.3"', source)
        self.assertIn(
            '"max_alignment_horizontal_target_speed_m_s": "0.15"', source
        )
        self.assertIn(
            '"max_alignment_vertical_target_speed_m_s": "0.10"', source
        )
        self.assertIn(
            '"initial_alignment_guidance_dropout_grace_s": "1.5"', source
        )
        self.assertIn(
            '"post_approach_guidance_dropout_grace_s": "1.0"', source
        )
        self.assertIn(
            '"alignment_centered_dropout_grace_s": "0.2"', source
        )
        self.assertIn('"alignment_evidence_window_s": "1.0"', source)
        self.assertIn(
            '"alignment_evidence_min_observations": "5"', source
        )
        self.assertIn(
            'DeclareLaunchArgument("gate_count", default_value="1")', source
        )
        self.assertIn('"gate_count": gate_count', source)
        self.assertIn(
            'DeclareLaunchArgument("task_sequence", default_value="")', source
        )
        self.assertIn('"task_sequence": task_sequence', source)
        self.assertIn('"/offboard_mission/expected_gate_shape"', source)
        self.assertIn('"/offboard_mission/target_epoch"', source)
        self.assertIn('"/offboard_mission/completed_gate_count"', source)
        self.assertIn('"/offboard_mission/target_memory"', source)
        self.assertIn('"/perception/square_gate/normal"', source)
        self.assertIn('"/uav/vio_prediction_error_ratio"', source)
        self.assertIn('"/offboard_mission/relocalization_count"', source)
        self.assertIn('"/offboard_mission/reset_counters"', source)
        self.assertIn('"/offboard_mission/boundary_ok"', source)
        self.assertIn('"/offboard_mission/mission_elapsed_s"', source)
        self.assertIn('"/offboard_mission/continuous_trajectory_active"', source)
        self.assertIn(
            '"/offboard_mission/continuous_trajectory_speed_scale"', source
        )
        self.assertIn('"inter_gate_settle_s": "0.5"', source)
        self.assertRegex(
            source,
            r'DeclareLaunchArgument\(\s*"enable_circle_detection",\s*'
            r'default_value="false"',
        )
        self.assertIn(
            '"enable_circle_detection": circle_enabled', source
        )
        self.assertRegex(
            source,
            r'"expected_circle_opening_diameter_m":\s+float\(\s*'
            r'LaunchConfiguration\(\s*"expected_circle_opening_diameter_m"',
        )
        self.assertIn('"phase_timeout_s": "30.0"', source)
        self.assertIn('"max_alignment_horizontal_step_m": "0.60"', source)
        self.assertIn('"max_alignment_vertical_step_m": "0.60"', source)
        self.assertIn('"max_altitude_m": max_altitude_m', source)
        self.assertRegex(
            source,
            r'DeclareLaunchArgument\(\s*"max_horizontal_distance_m",\s*'
            r'default_value="0\.0"',
        )
        self.assertIn(
            '"max_horizontal_distance_m": max_horizontal_distance_m', source
        )
        self.assertIn(
            '"arena_polygon_forward_right_m": arena_polygon_forward_right_m',
            source,
        )
        self.assertIn('"use_landing_target": use_landing_target', source)
        self.assertIn(
            '"landing_forward_offset_m": landing_forward_offset_m', source
        )
        self.assertIn(
            '"landing_right_offset_m": landing_right_offset_m', source
        )
        self.assertIn("crosses the configured", source)
        self.assertIn("gate count, then lands", source)

    def test_hardware_forwards_gate_search_parameters(self) -> None:
        source = (LAUNCH_DIR / "hardware.launch.py").read_text(encoding="utf-8")

        self.assertIn(
            'DeclareLaunchArgument(\n'
            '                "enable_continuous_gate_trajectory", default_value="false"',
            source,
        )
        self.assertIn(
            '"enable_continuous_gate_trajectory": enable_continuous_gate_trajectory',
            source,
        )

        self.assertIn(
            'DeclareLaunchArgument("gate_search_hold_mode", default_value="false")',
            source,
        )
        self.assertIn('"gate_search_hold_mode": gate_search_hold_mode', source)
        self.assertIn(
            '"gate_search_min_altitude_m": gate_search_min_altitude_m', source
        )
        self.assertIn(
            'DeclareLaunchArgument(\n'
            '                "gate_search_align_vertical_band_m", default_value="0.35"',
            source,
        )
        self.assertIn(
            '"gate_search_align_vertical_band_m": gate_search_align_vertical_band_m',
            source,
        )
        self.assertIn(
            '"gate_search_vertical_step_m": gate_search_vertical_step_m', source
        )
        self.assertIn(
            '"gate_search_timeout_s": gate_search_timeout_s', source
        )
        self.assertIn(
            '"gate_search_full_rotation": gate_search_full_rotation', source
        )
        self.assertIn(
            '"completed_gate_exclusion_radius_m": completed_gate_exclusion_radius_m',
            source,
        )
        self.assertIn(
            'DeclareLaunchArgument(\n'
            '                "active_gate_lock_radius_m", default_value="0.8"',
            source,
        )
        self.assertIn(
            '"active_gate_lock_radius_m": active_gate_lock_radius_m', source
        )
        self.assertIn(
            'DeclareLaunchArgument(\n'
            '                "post_gate_forward_continue_m", default_value="0.0"',
            source,
        )
        self.assertIn(
            '"post_gate_forward_continue_m": post_gate_forward_continue_m', source
        )
        self.assertIn(
            '"enable_per_gate_heading": enable_per_gate_heading', source
        )
        self.assertIn('"enable_gate_normal_path": enable_gate_normal_path', source)
        self.assertIn('"gate_normal_timeout_s": gate_normal_timeout_s', source)
        self.assertIn(
            '"gate_search_yaw_amplitude_rad": gate_search_yaw_amplitude_rad',
            source,
        )
        self.assertIn(
            '"gate_search_yaw_rate_rad_s": gate_search_yaw_rate_rad_s', source
        )
        self.assertIn(
            'DeclareLaunchArgument(\n'
            '                "post_gate_forward_acquire_s", default_value="1.5"',
            source,
        )
        self.assertIn(
            '"post_gate_forward_acquire_s": post_gate_forward_acquire_s', source
        )
        self.assertIn(
            'DeclareLaunchArgument(\n'
            '                "post_gate_local_search_amplitude_rad", default_value="0.25"',
            source,
        )
        self.assertRegex(
            source,
            r'"post_gate_local_search_amplitude_rad":\s+'
            r'\(?\s*post_gate_local_search_amplitude_rad',
        )
        self.assertIn(
            '"max_gate_heading_step_rad": max_gate_heading_step_rad', source
        )
        self.assertIn('"vio_search_slowdown_ratio": vio_search_slowdown_ratio', source)
        self.assertIn('"vio_search_hold_ratio": vio_search_hold_ratio', source)
        self.assertIn(
            '"vio_prediction_error_timeout_s": vio_prediction_error_timeout_s', source
        )
        self.assertIn(
            '"gate_approach_standoff_m": gate_approach_standoff_m', source
        )
        self.assertRegex(
            source,
            r'"initial_alignment_guidance_dropout_grace_s":\s+'
            r'\(?\s*initial_alignment_guidance_dropout_grace_s',
        )
        self.assertRegex(
            source,
            r'"post_approach_guidance_dropout_grace_s":\s+'
            r'\(?\s*post_approach_guidance_dropout_grace_s',
        )
        self.assertIn(
            'DeclareLaunchArgument(\n'
            '                "alignment_centered_dropout_grace_s", default_value="0.2"',
            source,
        )
        self.assertIn(
            'DeclareLaunchArgument(\n'
            '                "alignment_evidence_window_s", default_value="0.0"',
            source,
        )
        self.assertIn(
            'DeclareLaunchArgument(\n'
            '                "alignment_evidence_min_observations", default_value="0"',
            source,
        )
        self.assertRegex(
            source,
            r'"alignment_centered_dropout_grace_s":\s+'
            r'\(?\s*alignment_centered_dropout_grace_s',
        )
        self.assertIn('"gate_count": gate_count', source)
        self.assertIn(
            'DeclareLaunchArgument("task_sequence", default_value="")', source
        )
        self.assertIn('"task_sequence": task_sequence', source)
        self.assertIn('"inter_gate_settle_s": inter_gate_settle_s', source)
        self.assertIn('"phase_timeout_s": phase_timeout_s', source)
        self.assertRegex(
            source,
            r'"max_alignment_horizontal_step_m":\s+'
            r'\(?\s*max_alignment_horizontal_step_m',
        )
        self.assertRegex(
            source,
            r'"max_alignment_horizontal_target_speed_m_s":\s+'
            r'\(?\s*max_alignment_horizontal_target_speed_m_s',
        )
        self.assertRegex(
            source,
            r'"max_alignment_vertical_target_speed_m_s":\s+'
            r'\(?\s*max_alignment_vertical_target_speed_m_s',
        )
        self.assertIn(
            '"max_alignment_vertical_step_m": '
            "max_alignment_vertical_step_m",
            source,
        )
        self.assertIn(
            '"arena_polygon_forward_right_m": arena_polygon_forward_right_m',
            source,
        )
        self.assertIn('"use_landing_target": use_landing_target', source)
        self.assertIn(
            '"landing_forward_offset_m": landing_forward_offset_m', source
        )
        self.assertIn(
            '"landing_right_offset_m": landing_right_offset_m', source
        )

        controller_launch = (
            SRC_DIR
            / "racing_px4_control"
            / "launch"
            / "offboard_mission.launch.py"
        ).read_text(encoding="utf-8")
        self.assertIn(
            '"alignment_centered_dropout_grace_s": LaunchConfiguration(',
            controller_launch,
        )
        self.assertIn(
            '"alignment_evidence_window_s": LaunchConfiguration(',
            controller_launch,
        )
        self.assertIn(
            '"alignment_evidence_min_observations": LaunchConfiguration(',
            controller_launch,
        )
        self.assertIn(
            '"active_gate_lock_radius_m": LaunchConfiguration(',
            controller_launch,
        )
        self.assertIn(
            '"max_alignment_horizontal_target_speed_m_s": (',
            controller_launch,
        )
        self.assertIn(
            '"max_alignment_vertical_target_speed_m_s": (',
            controller_launch,
        )
        self.assertRegex(
            controller_launch,
            r'"arena_polygon_forward_right_m": ParameterValue\(\s*'
            r'LaunchConfiguration\("arena_polygon_forward_right_m"\),\s*'
            r'value_type=str',
        )

    def test_gate_crossing_uses_stable_centered_entry_and_bounded_visual_servo(
        self,
    ) -> None:
        config = (
            SRC_DIR / "racing_px4_control" / "config" / "px4_interface.yaml"
        ).read_text(encoding="utf-8")

        self.assertIn("gate_cross_max_horizontal_error_m: 0.20", config)
        self.assertIn("gate_cross_max_vertical_error_m: 0.08", config)
        self.assertIn("gate_cross_max_horizontal_speed_m_s: 0.15", config)
        self.assertIn("gate_cross_max_vertical_speed_m_s: 0.10", config)
        self.assertIn("gate_cross_visual_servo_min_distance_m: 0.65", config)

    def test_gate_search_reacquires_across_the_rule_height_envelope(self) -> None:
        config = (
            SRC_DIR / "racing_px4_control" / "config" / "px4_interface.yaml"
        ).read_text(encoding="utf-8")

        self.assertIn("gate_search_vertical_min_altitude_m: 1.0", config)
        self.assertIn("gate_search_vertical_rate_m_s: 0.15", config)
        self.assertIn("gate_search_align_vertical_band_m: 0.35", config)
        self.assertIn("gate_search_vertical_step_m: 0.10", config)
        self.assertIn("gate_acquire_hold_s: 0.4", config)
        self.assertIn("gate_acquire_dropout_grace_s: 0.15", config)
        self.assertIn("gate_acquire_evidence_window_s: 0.6", config)
        self.assertIn("gate_acquire_min_observations: 4", config)
        self.assertIn("gate_acquire_max_center_drift_m: 0.25", config)
        self.assertIn("gate_alignment_reacquire_timeout_s: 1.0", config)
        self.assertIn("gate_reacquire_vertical_half_span_m: 0.25", config)

    def test_valid_guidance_events_survive_a_later_invalid_bool_frame(self) -> None:
        source = (
            SRC_DIR
            / "racing_px4_control"
            / "src"
            / "offboard_mission_node.cpp"
        ).read_text(encoding="utf-8")

        self.assertIn(
            "++telemetry_.gate_guidance_observation_sequence;",
            source,
        )
        self.assertIn(
            "expected_shape == GateShape::Unknown ?\n"
            "          telemetry_.gate_shape : expected_shape",
            source,
        )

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
            '"max_position_prediction_error_m", default_value="0.025"',
            hardware,
        )
        self.assertIn(
            '"max_position_prediction_error_m": "0.08"',
            gate,
        )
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
        self.assertIn('package="racing_camera"', camera)
        self.assertIn('executable="px4_imu_bridge"', camera)
        self.assertIn('"moving_average_samples": 3', camera)
        self.assertIn('"output_topic": "/px4/imu"', camera)
        self.assertIn('"frame_id": "imu_link"', camera)
        self.assertIn('"verbosity": "WARNING"', camera)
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

    def test_gate_detector_starts_after_camera_and_uses_two_stage_stride(self) -> None:
        launch = (LAUNCH_DIR / "gate_alignment.launch.py").read_text(
            encoding="utf-8"
        )
        detector = (
            SRC_DIR / "racing_perception" / "config" / "square_gate.yaml"
        ).read_text(encoding="utf-8")

        self.assertIn(
            "TimerAction(period=3.0, actions=[perception_start])",
            launch,
        )
        self.assertIn("pixel_stride: 6", detector)
        self.assertIn("locked_pixel_stride: 4", detector)
        self.assertIn(
            '"/camera/realsense2_camera/depth/image_rect_raw/compressedDepth"',
            launch,
        )

    def test_cpp_target_lock_quality_is_independent_from_guidance_confidence(self) -> None:
        detector = (
            SRC_DIR
            / "racing_perception_cpp"
            / "src"
            / "square_gate_detector_node.cpp"
        ).read_text(encoding="utf-8")
        config = (
            SRC_DIR / "racing_perception" / "config" / "square_gate.yaml"
        ).read_text(encoding="utf-8")

        self.assertIn(
            '"target_lock_min_initial_quality", 0.18',
            detector,
        )
        self.assertIn(
            '"target_lock_allow_partial_targets", false',
            detector,
        )
        self.assertIn(
            "target_lock_min_initial_quality_, target_lock_allow_partial_targets_});",
            detector,
        )
        self.assertIn(
            "observation_validity(sel != nullptr, false, false)",
            detector,
        )
        self.assertIn(
            "if (!publication_validity.guidance_valid)",
            detector,
        )
        self.assertNotIn(
            'declare_parameter<double>("target_lock_max_depth_jump_m", 0.35),\n'
            "        min_guidance_confidence_});",
            detector,
        )
        self.assertIn("target_lock_min_initial_quality: 0.18", config)
        self.assertIn("target_lock_allow_partial_targets: false", config)
        self.assertIn("min_guidance_confidence: 0.30", config)

    def test_gate_detector_backend_is_explicit_and_mutually_exclusive(self) -> None:
        launch = (LAUNCH_DIR / "gate_alignment.launch.py").read_text(
            encoding="utf-8"
        )
        package = (SRC_DIR / "racing_bringup" / "package.xml").read_text(
            encoding="utf-8"
        )

        self.assertIn(
            'DeclareLaunchArgument("perception_backend", default_value="cpp")',
            launch,
        )
        self.assertIn('"python": "racing_perception"', launch)
        self.assertIn('"cpp": "racing_perception_cpp"', launch)
        self.assertIn("Unsupported perception_backend", launch)
        self.assertIn(
            'DeclareLaunchArgument("cpp_processing_rate_hz", default_value="30.0")',
            launch,
        )
        self.assertIn(
            'detector_parameters["processing_rate_hz"] = float(', launch
        )
        self.assertIn("<exec_depend>racing_perception_cpp</exec_depend>", package)

    def test_gate_alignment_records_a_long_diagnostic_bag_by_default(self) -> None:
        source = (LAUNCH_DIR / "gate_alignment.launch.py").read_text(encoding="utf-8")

        self.assertIn('DeclareLaunchArgument("record_bag", default_value="true")', source)
        self.assertIn(
            'default_value="/root/docker_ws/flight_data/rosbags"', source
        )
        self.assertIn('"/ov_msckf/odomimu"', source)
        self.assertIn('"/fmu/out/vehicle_local_position_v1"', source)
        self.assertIn('"/perception/square_gate/guidance_error"', source)
        self.assertIn('"/offboard_mission/state"', source)
        self.assertIn(
            'strftime("gate_alignment_%Y%m%d_%H%M%S_%f")', source
        )
        self.assertIn('strftime("%Y-%m-%d")', source)
        self.assertIn("output_dir / date_directory / bag_name", source)

    def test_gate_alignment_records_all_gate_candidates(self) -> None:
        source = (LAUNCH_DIR / "gate_alignment.launch.py").read_text(encoding="utf-8")
        self.assertIn('"/perception/gates/detections"', source)

    def test_gate_alignment_records_manual_and_control_mode_evidence(self) -> None:
        source = (LAUNCH_DIR / "gate_alignment.launch.py").read_text(encoding="utf-8")

        self.assertIn('"/fmu/out/manual_control_setpoint"', source)
        self.assertIn('"/fmu/out/vehicle_control_mode"', source)

    def test_gate_alignment_records_dynamic_and_static_frame_evidence(self) -> None:
        source = (LAUNCH_DIR / "gate_alignment.launch.py").read_text(encoding="utf-8")

        self.assertIn('"/tf"', source)
        self.assertIn('"/tf_static"', source)

    def test_gate_alignment_records_typed_shadow_selection_evidence(self) -> None:
        source = (LAUNCH_DIR / "gate_alignment.launch.py").read_text(encoding="utf-8")

        self.assertIn('"/planning/shadow/selection"', source)

    def test_gate_alignment_opt_in_starts_rolling_minco_shadow_and_records_it(
        self,
    ) -> None:
        source = (LAUNCH_DIR / "gate_alignment.launch.py").read_text(
            encoding="utf-8"
        )
        package = (LAUNCH_DIR.parent / "package.xml").read_text(
            encoding="utf-8"
        )

        self.assertRegex(
            source,
            r'DeclareLaunchArgument\(\s*"start_rolling_minco_shadow",\s*'
            r'default_value="false"',
        )
        self.assertIn('"rolling_minco_shadow_config_path"', source)
        self.assertIn('"rolling_minco_shadow.launch.py"', source)
        self.assertIn(
            'condition=IfCondition(start_rolling_minco_shadow)', source
        )
        self.assertIn(
            '"config_path": rolling_minco_shadow_config_path', source
        )
        self.assertIn('"/planning/shadow/selection"', source)
        self.assertIn('"/planning/shadow/rolling_minco_result"', source)
        self.assertIn('"/parameter_events"', source)
        self.assertIn(
            '<exec_depend>racing_planning_ros</exec_depend>', package
        )

    def test_shadow_probe_is_observation_only_and_records_all_planner_evidence(
        self,
    ) -> None:
        source = (
            LAUNCH_DIR / "rolling_minco_shadow_probe.launch.py"
        ).read_text(encoding="utf-8")

        self.assertIn('"hardware.launch.py"', source)
        for argument in (
            '"start_xrce_agent": "true"',
            '"start_vio_inputs": "true"',
            '"start_camera": "true"',
            '"start_imu_bridge": "true"',
            '"start_openvins": "true"',
            '"start_visual_odometry_bridge": "false"',
            '"start_offboard_controller": "false"',
            '"allow_mission_start": "false"',
            '"allow_arming_command": "false"',
            '"auto_start": "false"',
            '"enable_gate_crossing": "false"',
            '"enable_continuous_gate_trajectory": "false"',
        ):
            self.assertIn(argument, source)

        self.assertIn('package="racing_perception_cpp"', source)
        self.assertIn('executable="square_gate_detector"', source)
        self.assertIn('package="racing_planning_ros"', source)
        self.assertIn('executable="rolling_minco_shadow_node"', source)
        self.assertIn('parameters=[rolling_minco_shadow_config_path]', source)
        self.assertIn('target_action=shadow', source)
        self.assertIn("refusing ", source)
        self.assertIn('"a hardware probe without planner evidence"', source)
        self.assertIn('executable="mission_bag_recorder"', source)
        self.assertIn('"stop_on_mission_state": False', source)
        self.assertIn('"maximum_duration_s": ParameterValue(', source)
        self.assertIn(
            'DeclareLaunchArgument("probe_duration_s", default_value="120.0")',
            source,
        )
        for topic in (
            '"/ov_msckf/odomimu"',
            '"/perception/gates/detections"',
            '"/planning/shadow/selection"',
            '"/planning/shadow/rolling_minco_result"',
            '"/parameter_events"',
            '"/rosout"',
        ):
            self.assertIn(topic, source)

        self.assertNotIn('package="racing_px4_control"', source)
        self.assertNotIn('"start_offboard_controller": "true"', source)
        self.assertNotIn('"allow_mission_start": "true"', source)
        self.assertNotIn('"allow_arming_command": "true"', source)
        self.assertNotIn('"/fmu/in/', source)

    def test_gate_alignment_stops_bag_after_terminal_mission_state(self) -> None:
        source = (LAUNCH_DIR / "gate_alignment.launch.py").read_text(encoding="utf-8")

        self.assertIn('executable="mission_bag_recorder"', source)
        self.assertIn('"stop_delay_s":', source)
        self.assertIn(
            'DeclareLaunchArgument("bag_stop_delay_s", default_value="5.0")',
            source,
        )
        self.assertIn("RegisterEventHandler", source)
        self.assertIn("OnProcessExit", source)
        self.assertIn("target_action=recorder", source)
        self.assertIn("Shutdown(", source)
