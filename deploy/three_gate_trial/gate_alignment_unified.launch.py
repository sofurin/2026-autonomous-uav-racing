"""Bring up the manual-start square-gate alignment and crossing flight test."""

from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _start_bag(context):
    enabled = LaunchConfiguration("record_bag").perform(context).lower()
    if enabled in {"false", "0", "off", "no"}:
        return []
    if enabled not in {"true", "1", "on", "yes"}:
        raise RuntimeError("record_bag must be true or false")

    output_dir = Path(LaunchConfiguration("bag_output_dir").perform(context))
    output_dir.mkdir(parents=True, exist_ok=True)
    now = datetime.now()
    date_directory = now.strftime("%Y-%m-%d")
    bag_name = now.strftime("gate_alignment_%Y%m%d_%H%M%S_%f")
    topics = [
        "/px4/imu",
        "/ov_msckf/odomimu",
        "/ov_msckf/poseimu",
        "/uav/vio_sanity_ok",
        "/uav/vio_prediction_error_ratio",
        "/fmu/out/vehicle_status_v1",
        "/fmu/out/vehicle_local_position_v1",
        "/fmu/out/vehicle_attitude",
        "/fmu/out/vehicle_angular_velocity",
        "/fmu/out/vehicle_attitude_setpoint_v1",
        "/fmu/out/vehicle_rates_setpoint",
        "/fmu/out/vehicle_thrust_setpoint",
        "/fmu/out/vehicle_torque_setpoint",
        "/fmu/out/actuator_outputs",
        "/fmu/out/vehicle_land_detected",
        "/fmu/out/estimator_status_flags",
        "/fmu/out/failsafe_flags",
        "/fmu/out/manual_control_setpoint",
        "/fmu/out/vehicle_control_mode",
        "/fmu/out/vehicle_command_ack",
        "/fmu/in/vehicle_visual_odometry",
        "/fmu/in/trajectory_setpoint",
        "/fmu/in/offboard_control_mode",
        "/fmu/in/vehicle_command",
        "/perception/square_gate/pose",
        "/perception/square_gate/normal",
        "/perception/square_gate/valid",
        "/perception/square_gate/confidence",
        "/perception/square_gate/shape",
        "/perception/square_gate/guidance_error",
        "/perception/square_gate/guidance_valid",
        "/perception/square_gate/centered",
        "/perception/gates/detections",
        "/perception/gates/partial_passage_assessment",
        "/planning/shadow/unified_passage_result",
        "/offboard_mission/state",
        "/offboard_mission/planner_active",
        "/offboard_mission/planner_status",
        "/offboard_mission/planner_tracking",
        "/offboard_mission/forward_frame_queue",
        "/offboard_mission/next_gate_hint",
        "/offboard_mission/expected_gate_shape",
        "/offboard_mission/target_epoch",
        "/offboard_mission/completed_gate_count",
        "/offboard_mission/target_memory",
        "/offboard_mission/relocalization_count",
        "/offboard_mission/reset_counters",
        "/offboard_mission/boundary_ok",
        "/offboard_mission/mission_elapsed_s",
        "/offboard_mission/continuous_trajectory_active",
        "/offboard_mission/continuous_trajectory_speed_scale",
        "/camera/realsense2_camera/depth/camera_info",
        "/camera/realsense2_camera/depth/image_rect_raw/compressedDepth",
        "/camera/realsense2_camera/infra1/image_rect_raw",
        "/camera/realsense2_camera/infra2/image_rect_raw",
        "/camera/realsense2_camera/infra1/image_rect_raw/compressed",
        "/camera/realsense2_camera/infra2/image_rect_raw/compressed",
        "/planning/shadow/selection",
        "/planning/shadow/rolling_minco_result",
        "/parameter_events",
        "/tf",
        "/tf_static",
        "/rosout",
    ]
    recorder = Node(
        package="racing_bringup",
        executable="mission_bag_recorder",
        name="mission_bag_recorder",
        output="screen",
        parameters=[
            {
                "output_path": str(output_dir / date_directory / bag_name),
                "stop_delay_s": ParameterValue(
                    LaunchConfiguration("bag_stop_delay_s"),
                    value_type=float,
                ),
                "topics": topics,
            }
        ],
    )
    return [
        recorder,
        RegisterEventHandler(
            OnProcessExit(
                target_action=recorder,
                on_exit=[
                    Shutdown(
                        reason=(
                            "Mission reached a terminal state and the flight "
                            "bag was closed"
                        )
                    )
                ],
            )
        ),
    ]


def _start_perception(context, config_path):
    backend = LaunchConfiguration("perception_backend").perform(context).lower()
    packages = {
        "python": "racing_perception",
        "cpp": "racing_perception_cpp",
    }
    if backend not in packages:
        raise RuntimeError(
            f"Unsupported perception_backend {backend!r}; expected python or cpp"
        )

    circle_value = LaunchConfiguration("enable_circle_detection").perform(context)
    circle_enabled = circle_value.lower() in {"true", "1", "on", "yes"}
    if circle_value.lower() not in {
        "true",
        "1",
        "on",
        "yes",
        "false",
        "0",
        "off",
        "no",
    }:
        raise RuntimeError("enable_circle_detection must be true or false")

    detector_parameters = {
        "enable_circle_detection": circle_enabled,
        "expected_circle_opening_diameter_m": float(
            LaunchConfiguration("expected_circle_opening_diameter_m").perform(
                context
            )
        ),
    }
    if backend == "cpp":
        detector_parameters["processing_rate_hz"] = float(
            LaunchConfiguration("cpp_processing_rate_hz").perform(context)
        )

    return [
        Node(
            package=packages[backend],
            executable="square_gate_detector",
            name="square_gate_detector",
            output="screen",
            parameters=[
                config_path,
                detector_parameters,
            ],
        )
    ]


def generate_launch_description():
    bringup_share = Path(get_package_share_directory("racing_bringup"))
    perception_share = Path(get_package_share_directory("racing_perception"))
    planning_ros_share = Path(
        get_package_share_directory("racing_planning_ros")
    )
    openvins_share = Path(get_package_share_directory("ov_msckf"))
    openvins_config_path = LaunchConfiguration("openvins_config_path")
    start_rviz = LaunchConfiguration("start_rviz")
    enable_gate_crossing = LaunchConfiguration("enable_gate_crossing")
    enable_continuous_gate_trajectory = LaunchConfiguration(
        "enable_continuous_gate_trajectory"
    )
    vio_trajectory_slowdown_ratio = LaunchConfiguration(
        "vio_trajectory_slowdown_ratio"
    )
    vio_trajectory_hold_ratio = LaunchConfiguration("vio_trajectory_hold_ratio")
    vio_trajectory_min_speed_scale = LaunchConfiguration(
        "vio_trajectory_min_speed_scale"
    )
    gate_count = LaunchConfiguration("gate_count")
    task_sequence = LaunchConfiguration("task_sequence")
    gate_search_timeout_s = LaunchConfiguration("gate_search_timeout_s")
    gate_search_full_rotation = LaunchConfiguration("gate_search_full_rotation")
    gate_search_align_vertical_band_m = LaunchConfiguration(
        "gate_search_align_vertical_band_m"
    )
    gate_search_vertical_step_m = LaunchConfiguration("gate_search_vertical_step_m")
    completed_gate_exclusion_radius_m = LaunchConfiguration(
        "completed_gate_exclusion_radius_m"
    )
    enable_per_gate_heading = LaunchConfiguration("enable_per_gate_heading")
    enable_gate_normal_path = LaunchConfiguration("enable_gate_normal_path")
    gate_normal_timeout_s = LaunchConfiguration("gate_normal_timeout_s")
    gate_search_yaw_amplitude_rad = LaunchConfiguration(
        "gate_search_yaw_amplitude_rad"
    )
    gate_search_yaw_rate_rad_s = LaunchConfiguration(
        "gate_search_yaw_rate_rad_s"
    )
    post_gate_forward_acquire_s = LaunchConfiguration(
        "post_gate_forward_acquire_s"
    )
    post_gate_forward_continue_m = LaunchConfiguration(
        "post_gate_forward_continue_m"
    )
    post_gate_local_search_amplitude_rad = LaunchConfiguration(
        "post_gate_local_search_amplitude_rad"
    )
    vio_search_slowdown_ratio = LaunchConfiguration("vio_search_slowdown_ratio")
    vio_search_hold_ratio = LaunchConfiguration("vio_search_hold_ratio")
    vio_prediction_error_timeout_s = LaunchConfiguration(
        "vio_prediction_error_timeout_s"
    )
    max_gate_heading_step_rad = LaunchConfiguration("max_gate_heading_step_rad")
    max_altitude_m = LaunchConfiguration("max_altitude_m")
    max_horizontal_distance_m = LaunchConfiguration("max_horizontal_distance_m")
    arena_polygon_forward_right_m = LaunchConfiguration(
        "arena_polygon_forward_right_m"
    )
    use_landing_target = LaunchConfiguration("use_landing_target")
    landing_forward_offset_m = LaunchConfiguration("landing_forward_offset_m")
    landing_right_offset_m = LaunchConfiguration("landing_right_offset_m")
    xrce_agent_port = LaunchConfiguration("xrce_agent_port")
    start_rolling_minco_shadow = LaunchConfiguration(
        "start_rolling_minco_shadow"
    )
    rolling_minco_shadow_config_path = LaunchConfiguration(
        "rolling_minco_shadow_config_path"
    )
    perception_start = OpaqueFunction(
        function=_start_perception,
        args=[str(perception_share / "config" / "square_gate.yaml")],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "openvins_config_path",
                default_value=EnvironmentVariable(
                    "OPENVINS_CONFIG_PATH",
                    default_value=str(
                        openvins_share
                        / "config" / "d435" / "estimator_config.yaml"
                    ),
                ),
            ),
            DeclareLaunchArgument("start_rviz", default_value="false"),
            DeclareLaunchArgument("enable_gate_crossing", default_value="true"),
            DeclareLaunchArgument(
                "enable_continuous_gate_trajectory", default_value="false"
            ),
            DeclareLaunchArgument(
                "vio_trajectory_slowdown_ratio", default_value="0.5"
            ),
            DeclareLaunchArgument(
                "vio_trajectory_hold_ratio", default_value="0.8"
            ),
            DeclareLaunchArgument(
                "vio_trajectory_min_speed_scale", default_value="0.25"
            ),
            DeclareLaunchArgument("gate_count", default_value="1"),
            DeclareLaunchArgument("enable_planner_three_gate", default_value="false"),
            DeclareLaunchArgument("enable_planner_gate_sequence", default_value="false"),
            DeclareLaunchArgument("planner_controller_aligned_trial", default_value="false"),
            DeclareLaunchArgument("planner_first_gate_handoff", default_value="false"),
            DeclareLaunchArgument("smooth_first_gate_capture", default_value="true"),
            DeclareLaunchArgument("planner_continuous_handoff", default_value="false"),
            DeclareLaunchArgument("planner_remembered_handoff", default_value="false"),
            DeclareLaunchArgument("planner_candidate_approach", default_value="false"),
            DeclareLaunchArgument("planner_cross_track_feedback", default_value="false"),
            DeclareLaunchArgument("next_gate_search_hint", default_value="false"),
            DeclareLaunchArgument("next_gate_hint_vertical_rate_m_s", default_value="0.30"),
            DeclareLaunchArgument("planner_handoff_clearance_m", default_value="0.30"),
            DeclareLaunchArgument("planner_stopping_clearance_m", default_value="0.50"),
            DeclareLaunchArgument("planner_max_speed_m_s", default_value="0.65"),
            DeclareLaunchArgument("planner_max_acceleration_m_s2", default_value="0.60"),
            DeclareLaunchArgument("planner_tracking_allowance_m", default_value="0.08"),
            DeclareLaunchArgument("planner_tracking_full_speed_fraction", default_value="0.375"),
            DeclareLaunchArgument("planner_tracking_hold_fraction", default_value="0.75"),
            DeclareLaunchArgument("task_sequence", default_value=""),
            DeclareLaunchArgument("gate_search_timeout_s", default_value="24.0"),
            DeclareLaunchArgument(
                "gate_search_full_rotation", default_value="true"
            ),
            DeclareLaunchArgument(
                "gate_search_align_vertical_band_m", default_value="0.35"
            ),
            DeclareLaunchArgument(
                "gate_search_vertical_step_m", default_value="0.10"
            ),
            DeclareLaunchArgument("completed_gate_exclusion_radius_m", default_value="0.8"),
            DeclareLaunchArgument("enable_per_gate_heading", default_value="true"),
            DeclareLaunchArgument(
                "gate_search_yaw_amplitude_rad", default_value="1.57"
            ),
            DeclareLaunchArgument(
                "gate_search_yaw_rate_rad_s", default_value="0.35"
            ),
            DeclareLaunchArgument(
                "post_gate_forward_acquire_s", default_value="1.5"
            ),
            DeclareLaunchArgument(
                "post_gate_forward_continue_m", default_value="0.30"
            ),
            DeclareLaunchArgument(
                "post_gate_local_search_amplitude_rad", default_value="0.25"
            ),
            DeclareLaunchArgument("second_gate_lateral_search_half_span_m", default_value="0.0"),
            DeclareLaunchArgument("second_gate_lateral_search_speed_m_s", default_value="0.1"),
            DeclareLaunchArgument("second_gate_lateral_search_delay_s", default_value="3.0"),
            DeclareLaunchArgument("vio_search_slowdown_ratio", default_value="0.5"),
            DeclareLaunchArgument("vio_search_hold_ratio", default_value="0.8"),
            DeclareLaunchArgument(
                "vio_prediction_error_timeout_s", default_value="0.5"
            ),
            DeclareLaunchArgument("enable_gate_normal_path", default_value="true"),
            DeclareLaunchArgument("gate_normal_timeout_s", default_value="0.5"),
            DeclareLaunchArgument(
                "max_gate_heading_step_rad", default_value="0.35"
            ),
            # Qualification obstacles may place their centers anywhere from
            # 1 m to 3 m; keep this rule boundary configurable at launch time.
            DeclareLaunchArgument("max_altitude_m", default_value="3.0"),
            DeclareLaunchArgument(
                "max_horizontal_distance_m", default_value="0.0"
            ),
            DeclareLaunchArgument(
                "arena_polygon_forward_right_m", default_value="[]"
            ),
            DeclareLaunchArgument("use_landing_target", default_value="true"),
            DeclareLaunchArgument(
                "landing_forward_offset_m", default_value="0.0"
            ),
            DeclareLaunchArgument(
                "landing_right_offset_m", default_value="0.0"
            ),
            DeclareLaunchArgument(
                "enable_circle_detection", default_value="false"
            ),
            DeclareLaunchArgument("perception_backend", default_value="cpp"),
            DeclareLaunchArgument("cpp_processing_rate_hz", default_value="30.0"),
            DeclareLaunchArgument(
                "expected_circle_opening_diameter_m", default_value="1.0"
            ),
            DeclareLaunchArgument("xrce_agent_port", default_value="8888"),
            DeclareLaunchArgument("record_bag", default_value="true"),
            DeclareLaunchArgument("bag_stop_delay_s", default_value="5.0"),
            DeclareLaunchArgument(
                "start_rolling_minco_shadow", default_value="false"
            ),
            DeclareLaunchArgument(
                "rolling_minco_shadow_config_path",
                default_value=EnvironmentVariable(
                    "ROLLING_MINCO_SHADOW_CONFIG_PATH",
                    default_value=str(
                        planning_ros_share
                        / "config" / "rolling_minco_shadow.yaml"
                    ),
                ),
            ),
            DeclareLaunchArgument(
                "bag_output_dir",
                default_value="/root/docker_ws/flight_data/rosbags",
            ),
            OpaqueFunction(function=_start_bag),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(Path(__file__).resolve().parent / 'hardware.launch.py')
                ),
                launch_arguments={
                    "start_xrce_agent": "true",
                    "xrce_transport": "udp4",
                    "xrce_agent_port": xrce_agent_port,
                    "start_vio_inputs": "true",
                    "start_camera": "true",
                    "start_imu_bridge": "true",
                    "start_openvins": "true",
                    "start_rviz": start_rviz,
                    "calibration_approved": "true",
                    "openvins_config_path": openvins_config_path,
                    "start_visual_odometry_bridge": "true",
                    "start_offboard_controller": "true",
                    "allow_mission_start": "true",
                    "allow_arming_command": "false",
                    "auto_start": "false",
                    "takeoff_altitude_m": "1.5",
                    "forward_distance_m": "0.0",
                    "hover_duration_s": "3.0",
                    # The second gate may require a lateral reposition before
                    # the 1.5 s centered hold can begin.
                    "phase_timeout_s": "30.0",
                    "planned_descent_rate_m_s": "0.15",
                    "land_handoff_height_m": "0.10",
                    "enable_gate_alignment": "true",
                    "enable_gate_crossing": enable_gate_crossing,
                    "enable_continuous_gate_trajectory": enable_continuous_gate_trajectory,
                    "vio_trajectory_slowdown_ratio": vio_trajectory_slowdown_ratio,
                    "vio_trajectory_hold_ratio": vio_trajectory_hold_ratio,
                    "vio_trajectory_min_speed_scale": vio_trajectory_min_speed_scale,
                    "gate_count": gate_count,
                    "enable_planner_three_gate": LaunchConfiguration("enable_planner_three_gate"),
                    "enable_planner_gate_sequence": LaunchConfiguration("enable_planner_gate_sequence"),
                    "planner_controller_aligned_trial": LaunchConfiguration("planner_controller_aligned_trial"),
                    "planner_continuous_handoff": LaunchConfiguration("planner_continuous_handoff"),
                    "planner_remembered_handoff": LaunchConfiguration("planner_remembered_handoff"),
                    "planner_candidate_approach": LaunchConfiguration("planner_candidate_approach"),
                    "next_gate_search_hint": LaunchConfiguration("next_gate_search_hint"),
                    "next_gate_hint_vertical_rate_m_s": LaunchConfiguration("next_gate_hint_vertical_rate_m_s"),
                    "planner_cross_track_feedback": LaunchConfiguration("planner_cross_track_feedback"),
                    "planner_handoff_clearance_m": LaunchConfiguration("planner_handoff_clearance_m"),
                    "planner_stopping_clearance_m": LaunchConfiguration("planner_stopping_clearance_m"),
                    "planner_max_speed_m_s": LaunchConfiguration("planner_max_speed_m_s"),
                    "planner_max_acceleration_m_s2": LaunchConfiguration("planner_max_acceleration_m_s2"),
                    "planner_tracking_allowance_m": LaunchConfiguration("planner_tracking_allowance_m"),
                    "planner_tracking_full_speed_fraction": LaunchConfiguration("planner_tracking_full_speed_fraction"),
                    "planner_tracking_hold_fraction": LaunchConfiguration("planner_tracking_hold_fraction"),
                    "task_sequence": task_sequence,
                    "inter_gate_settle_s": "0.5",
                    "gate_search_hold_mode": "true",
                    "smooth_first_gate_capture": LaunchConfiguration("smooth_first_gate_capture"),
                    "planner_first_gate_handoff": LaunchConfiguration("planner_first_gate_handoff"),
                    "gate_search_min_altitude_m": "0.30",
                    "gate_search_align_vertical_band_m": gate_search_align_vertical_band_m,
                    "gate_search_vertical_step_m": gate_search_vertical_step_m,
                    "gate_search_timeout_s": gate_search_timeout_s,
                    "gate_search_full_rotation": gate_search_full_rotation,
                    "completed_gate_exclusion_radius_m": completed_gate_exclusion_radius_m,
                    "active_gate_lock_radius_m": "0.8",
                    "gate_search_yaw_amplitude_rad": gate_search_yaw_amplitude_rad,
                    "gate_search_yaw_rate_rad_s": gate_search_yaw_rate_rad_s,
                    "post_gate_forward_acquire_s": post_gate_forward_acquire_s,
                    "post_gate_forward_continue_m": post_gate_forward_continue_m,
                    "post_gate_local_search_amplitude_rad": (
                        post_gate_local_search_amplitude_rad
                    ),
                    "second_gate_lateral_search_half_span_m": LaunchConfiguration("second_gate_lateral_search_half_span_m"),
                    "second_gate_lateral_search_speed_m_s": LaunchConfiguration("second_gate_lateral_search_speed_m_s"),
                    "second_gate_lateral_search_delay_s": LaunchConfiguration("second_gate_lateral_search_delay_s"),
                    "vio_search_slowdown_ratio": vio_search_slowdown_ratio,
                    "vio_search_hold_ratio": vio_search_hold_ratio,
                    "vio_prediction_error_timeout_s": vio_prediction_error_timeout_s,
                    "enable_per_gate_heading": enable_per_gate_heading,
                    "enable_gate_normal_path": enable_gate_normal_path,
                    "gate_normal_timeout_s": gate_normal_timeout_s,
                    "max_gate_heading_step_rad": max_gate_heading_step_rad,
                    "gate_approach_standoff_m": "1.3",
                    "max_alignment_horizontal_target_speed_m_s": "0.15",
                    "max_alignment_vertical_target_speed_m_s": "0.10",
                    "initial_alignment_guidance_dropout_grace_s": "1.5",
                    "post_approach_guidance_dropout_grace_s": "1.0",
                    "alignment_centered_dropout_grace_s": "0.2",
                    "alignment_evidence_window_s": "1.0",
                    "alignment_evidence_min_observations": "5",
                    "alignment_evidence_max_horizontal_error_m": "0.30",
                    "alignment_evidence_max_vertical_error_m": "0.12",
                    # Flight 010808 saw the second circle continuously but its
                    # center required about 0.21 m climb from a 1.55 m hold.
                    # Keep the course below 1.9 m while allowing that correction.
                    "max_altitude_m": max_altitude_m,
                    # A non-positive value disables the legacy radial boundary.
                    # A measured arena polygon, when supplied, still takes
                    # precedence and altitude limits always remain active.
                    "max_horizontal_distance_m": max_horizontal_distance_m,
                    "arena_polygon_forward_right_m": arena_polygon_forward_right_m,
                    "use_landing_target": use_landing_target,
                    "landing_forward_offset_m": landing_forward_offset_m,
                    "landing_right_offset_m": landing_right_offset_m,
                    # Re-anchor after every crossing and follow the next gate's
                    # measured offset instead of assuming collinear gates.
                    "max_alignment_horizontal_step_m": "0.60",
                    "max_alignment_vertical_step_m": "0.60",
                    "prediction_error_consecutive_samples": "3",
                    # Flights 175106 and 184709 both produced repeatable
                    # 0.06-0.069 m motor-on prediction transients.  Keep the
                    # three-sample debounce and all other VIO safety gates.
                    "max_position_prediction_error_m": "0.08",
                }.items(),
            ),
            # This is observation-only: it publishes typed shadow evidence and
            # never receives controller or PX4 command authority.
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(
                        planning_ros_share
                        / "launch" / "rolling_minco_shadow.launch.py"
                    )
                ),
                condition=IfCondition(start_rolling_minco_shadow),
                launch_arguments={
                    "config_path": rolling_minco_shadow_config_path,
                }.items(),
            ),
            perception_start,
            LogInfo(
                msg=(
                    "Gate-alignment test ready: manual start and RC arming only; "
                    "aligns to each selected gate, crosses the configured "
                    "gate count, then lands."
                )
            ),
        ]
    )


# Isolated ground/flight-observation deployment. Controller uses the second-gate search candidate.
_legacy_start_perception = _start_perception
def _start_perception(context, config_path):
    nodes = _legacy_start_perception(context, '/root/docker_ws/deployments/second-gate-lateral-f164e49/runtime/square_gate_live.yaml')
    nodes.extend([
        Node(package="racing_perception_cpp", executable="partial_passage_assessment",
             name="partial_passage_assessment", output="screen", parameters=['/root/docker_ws/deployments/second-gate-lateral-f164e49/runtime/partial_passage_live.yaml']),
        Node(package="racing_planning_ros", executable="unified_passage_shadow_node",
             name="unified_passage_shadow", output="screen", parameters=['/root/docker_ws/deployments/second-gate-lateral-f164e49/runtime/unified_passage_live.yaml']),
    ])
    return nodes
