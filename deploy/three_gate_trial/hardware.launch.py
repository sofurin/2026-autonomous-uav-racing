from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from racing_bringup.hardware_transport import (
    serial_agent_command,
    udp_agent_command,
)


def _start_xrce_agent(context):
    enabled = LaunchConfiguration("start_xrce_agent").perform(context).lower()
    if enabled in {"false", "0", "off", "no"}:
        return []
    if enabled not in {"true", "1", "on", "yes"}:
        raise RuntimeError("start_xrce_agent must be true or false")

    transport = LaunchConfiguration("xrce_transport").perform(context).lower()
    if transport == "serial":
        command = serial_agent_command(
            LaunchConfiguration("px4_serial_device").perform(context),
            LaunchConfiguration("px4_serial_baud").perform(context),
        )
        device = Path(command[3])
        if not device.exists():
            raise RuntimeError(f"PX4 serial device does not exist: {device}")
    elif transport == "udp4":
        command = udp_agent_command(
            LaunchConfiguration("xrce_agent_port").perform(context)
        )
    else:
        raise RuntimeError("xrce_transport must be serial or udp4")

    return [
        ExecuteProcess(
            cmd=command,
            output="screen",
            emulate_tty=True,
            respawn=True,
            respawn_delay=2.0,
        )
    ]


def generate_launch_description():
    description_share = Path(get_package_share_directory("racing_description"))
    control_share = Path(get_package_share_directory("racing_px4_control"))
    camera_share = Path(get_package_share_directory("racing_camera"))
    start_offboard_controller = LaunchConfiguration("start_offboard_controller")
    allow_mission_start = LaunchConfiguration("allow_mission_start")
    allow_arming_command = LaunchConfiguration("allow_arming_command")
    auto_start = LaunchConfiguration("auto_start")
    takeoff_altitude_m = LaunchConfiguration("takeoff_altitude_m")
    forward_distance_m = LaunchConfiguration("forward_distance_m")
    hover_duration_s = LaunchConfiguration("hover_duration_s")
    phase_timeout_s = LaunchConfiguration("phase_timeout_s")
    planned_descent_rate_m_s = LaunchConfiguration("planned_descent_rate_m_s")
    land_handoff_height_m = LaunchConfiguration("land_handoff_height_m")
    enable_gate_alignment = LaunchConfiguration("enable_gate_alignment")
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
    inter_gate_settle_s = LaunchConfiguration("inter_gate_settle_s")
    gate_search_hold_mode = LaunchConfiguration("gate_search_hold_mode")
    gate_search_min_altitude_m = LaunchConfiguration(
        "gate_search_min_altitude_m"
    )
    gate_search_align_vertical_band_m = LaunchConfiguration(
        "gate_search_align_vertical_band_m"
    )
    gate_search_vertical_step_m = LaunchConfiguration("gate_search_vertical_step_m")
    gate_search_timeout_s = LaunchConfiguration("gate_search_timeout_s")
    gate_search_full_rotation = LaunchConfiguration("gate_search_full_rotation")
    completed_gate_exclusion_radius_m = LaunchConfiguration(
        "completed_gate_exclusion_radius_m"
    )
    active_gate_lock_radius_m = LaunchConfiguration("active_gate_lock_radius_m")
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
    enable_per_gate_heading = LaunchConfiguration("enable_per_gate_heading")
    enable_gate_normal_path = LaunchConfiguration("enable_gate_normal_path")
    gate_normal_timeout_s = LaunchConfiguration("gate_normal_timeout_s")
    max_gate_heading_step_rad = LaunchConfiguration("max_gate_heading_step_rad")
    gate_approach_standoff_m = LaunchConfiguration("gate_approach_standoff_m")
    initial_alignment_guidance_dropout_grace_s = LaunchConfiguration(
        "initial_alignment_guidance_dropout_grace_s"
    )
    post_approach_guidance_dropout_grace_s = LaunchConfiguration(
        "post_approach_guidance_dropout_grace_s"
    )
    alignment_centered_dropout_grace_s = LaunchConfiguration(
        "alignment_centered_dropout_grace_s"
    )
    alignment_evidence_window_s = LaunchConfiguration(
        "alignment_evidence_window_s"
    )
    alignment_evidence_min_observations = LaunchConfiguration(
        "alignment_evidence_min_observations"
    )
    alignment_evidence_max_horizontal_error_m = LaunchConfiguration(
        "alignment_evidence_max_horizontal_error_m"
    )
    alignment_evidence_max_vertical_error_m = LaunchConfiguration(
        "alignment_evidence_max_vertical_error_m"
    )
    max_altitude_m = LaunchConfiguration("max_altitude_m")
    max_horizontal_distance_m = LaunchConfiguration(
        "max_horizontal_distance_m"
    )
    arena_polygon_forward_right_m = LaunchConfiguration(
        "arena_polygon_forward_right_m"
    )
    use_landing_target = LaunchConfiguration("use_landing_target")
    landing_forward_offset_m = LaunchConfiguration("landing_forward_offset_m")
    landing_right_offset_m = LaunchConfiguration("landing_right_offset_m")
    max_alignment_horizontal_step_m = LaunchConfiguration(
        "max_alignment_horizontal_step_m"
    )
    max_alignment_horizontal_target_speed_m_s = LaunchConfiguration(
        "max_alignment_horizontal_target_speed_m_s"
    )
    max_alignment_vertical_target_speed_m_s = LaunchConfiguration(
        "max_alignment_vertical_target_speed_m_s"
    )
    max_alignment_vertical_step_m = LaunchConfiguration(
        "max_alignment_vertical_step_m"
    )
    prediction_error_consecutive_samples = LaunchConfiguration(
        "prediction_error_consecutive_samples"
    )
    max_position_prediction_error_m = LaunchConfiguration(
        "max_position_prediction_error_m"
    )
    start_vio_inputs = LaunchConfiguration("start_vio_inputs")
    start_camera = LaunchConfiguration("start_camera")
    enable_color = LaunchConfiguration("enable_color")
    color_profile = LaunchConfiguration("color_profile")
    pointcloud_enable = LaunchConfiguration("pointcloud_enable")
    pointcloud_stream_filter = LaunchConfiguration("pointcloud_stream_filter")
    pointcloud_stream_index_filter = LaunchConfiguration(
        "pointcloud_stream_index_filter"
    )
    pointcloud_allow_no_texture_points = LaunchConfiguration(
        "pointcloud_allow_no_texture_points"
    )
    pointcloud_ordered = LaunchConfiguration("pointcloud_ordered")
    start_imu_bridge = LaunchConfiguration("start_imu_bridge")
    start_openvins = LaunchConfiguration("start_openvins")
    start_rviz = LaunchConfiguration("start_rviz")
    start_visual_odometry_bridge = LaunchConfiguration(
        "start_visual_odometry_bridge"
    )
    calibration_approved = LaunchConfiguration("calibration_approved")
    openvins_config_path = LaunchConfiguration("openvins_config_path")

    visual_odometry_bridge = Node(
        package="racing_localization",
        executable="odom_bridge",
        name="odom_bridge",
        output="screen",
        condition=IfCondition(start_visual_odometry_bridge),
        parameters=[
            {
                "odom_topic_in": "/ov_msckf/odomimu",
                "pose_topic_in": "/ov_msckf/poseimu",
                "pose_fallback_delay_s": 0.12,
                "max_output_rate_hz": 35.0,
                "forward_velocity": False,
                "max_position_variance_m2": 0.25,
                "max_attitude_variance_rad2": 0.25,
                "max_velocity_variance_m2_s2": 1.0,
                "max_position_step_m": 0.05,
                "max_position_prediction_error_m": ParameterValue(
                    max_position_prediction_error_m,
                    value_type=float,
                ),
                "prediction_error_consecutive_samples": ParameterValue(
                    prediction_error_consecutive_samples,
                    value_type=int,
                ),
                "max_vio_speed_m_s": 2.0,
            }
        ],
    )
    offboard_controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(control_share / "launch" / "offboard_mission.launch.py")
        ),
        condition=IfCondition(start_offboard_controller),
        launch_arguments={
            "allow_mission_start": allow_mission_start,
            "allow_arming_command": allow_arming_command,
            "auto_start": auto_start,
            "takeoff_altitude_m": takeoff_altitude_m,
            "forward_distance_m": forward_distance_m,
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
            "inter_gate_settle_s": inter_gate_settle_s,
            "hover_duration_s": hover_duration_s,
            "phase_timeout_s": phase_timeout_s,
            "planned_descent_rate_m_s": planned_descent_rate_m_s,
            "land_handoff_height_m": land_handoff_height_m,
            "enable_gate_alignment": enable_gate_alignment,
            "gate_search_hold_mode": gate_search_hold_mode,
            "smooth_first_gate_capture": LaunchConfiguration("smooth_first_gate_capture"),
            "planner_first_gate_handoff": LaunchConfiguration("planner_first_gate_handoff"),
            "gate_search_min_altitude_m": gate_search_min_altitude_m,
            "gate_search_align_vertical_band_m": gate_search_align_vertical_band_m,
            "gate_search_vertical_step_m": gate_search_vertical_step_m,
            "gate_search_timeout_s": gate_search_timeout_s,
            "gate_search_full_rotation": gate_search_full_rotation,
            "completed_gate_exclusion_radius_m": completed_gate_exclusion_radius_m,
            "active_gate_lock_radius_m": active_gate_lock_radius_m,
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
            "gate_approach_standoff_m": gate_approach_standoff_m,
            "initial_alignment_guidance_dropout_grace_s": (
                initial_alignment_guidance_dropout_grace_s
            ),
            "post_approach_guidance_dropout_grace_s": (
                post_approach_guidance_dropout_grace_s
            ),
            "alignment_centered_dropout_grace_s": (
                alignment_centered_dropout_grace_s
            ),
            "alignment_evidence_window_s": alignment_evidence_window_s,
            "alignment_evidence_min_observations": (
                alignment_evidence_min_observations
            ),
            "alignment_evidence_max_horizontal_error_m": (
                alignment_evidence_max_horizontal_error_m
            ),
            "alignment_evidence_max_vertical_error_m": (
                alignment_evidence_max_vertical_error_m
            ),
            "max_altitude_m": max_altitude_m,
            "max_horizontal_distance_m": max_horizontal_distance_m,
            "arena_polygon_forward_right_m": arena_polygon_forward_right_m,
            "use_landing_target": use_landing_target,
            "landing_forward_offset_m": landing_forward_offset_m,
            "landing_right_offset_m": landing_right_offset_m,
            "max_alignment_horizontal_step_m": (
                max_alignment_horizontal_step_m
            ),
            "max_alignment_horizontal_target_speed_m_s": (
                max_alignment_horizontal_target_speed_m_s
            ),
            "max_alignment_vertical_target_speed_m_s": (
                max_alignment_vertical_target_speed_m_s
            ),
            "max_alignment_vertical_step_m": max_alignment_vertical_step_m,
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("start_xrce_agent", default_value="false"),
            DeclareLaunchArgument(
                "xrce_transport",
                default_value=EnvironmentVariable(
                    "PX4_XRCE_TRANSPORT", default_value="serial"
                ),
            ),
            DeclareLaunchArgument(
                "xrce_agent_port",
                default_value=EnvironmentVariable(
                    "PX4_XRCE_UDP_PORT", default_value="8888"
                ),
            ),
            DeclareLaunchArgument(
                "px4_serial_device",
                default_value=EnvironmentVariable(
                    "PX4_SERIAL_DEVICE", default_value=""
                ),
            ),
            DeclareLaunchArgument(
                "px4_serial_baud",
                default_value=EnvironmentVariable(
                    "PX4_SERIAL_BAUD", default_value="921600"
                ),
            ),
            DeclareLaunchArgument(
                "start_offboard_controller", default_value="false"
            ),
            DeclareLaunchArgument("allow_mission_start", default_value="false"),
            DeclareLaunchArgument("allow_arming_command", default_value="false"),
            DeclareLaunchArgument("auto_start", default_value="false"),
            DeclareLaunchArgument("enable_gate_crossing", default_value="false"),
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
            DeclareLaunchArgument("inter_gate_settle_s", default_value="0.5"),
            DeclareLaunchArgument("takeoff_altitude_m", default_value="1.0"),
            DeclareLaunchArgument("forward_distance_m", default_value="1.0"),
            DeclareLaunchArgument("hover_duration_s", default_value="5.0"),
            DeclareLaunchArgument("phase_timeout_s", default_value="20.0"),
            DeclareLaunchArgument("planned_descent_rate_m_s", default_value="0.15"),
            DeclareLaunchArgument("land_handoff_height_m", default_value="0.10"),
            DeclareLaunchArgument("enable_gate_alignment", default_value="false"),
            DeclareLaunchArgument("gate_search_hold_mode", default_value="false"),
            DeclareLaunchArgument("smooth_first_gate_capture", default_value="false"),
            DeclareLaunchArgument("planner_first_gate_handoff", default_value="false"),
            DeclareLaunchArgument(
                "gate_search_min_altitude_m", default_value="0.30"
            ),
            DeclareLaunchArgument(
                "gate_search_align_vertical_band_m", default_value="0.35"
            ),
            DeclareLaunchArgument(
                "gate_search_vertical_step_m", default_value="0.10"
            ),
            DeclareLaunchArgument("gate_search_timeout_s", default_value="8.0"),
            DeclareLaunchArgument(
                "gate_search_full_rotation", default_value="false"
            ),
            DeclareLaunchArgument(
                "completed_gate_exclusion_radius_m", default_value="0.0"
            ),
            DeclareLaunchArgument(
                "active_gate_lock_radius_m", default_value="0.8"
            ),
            DeclareLaunchArgument(
                "gate_search_yaw_amplitude_rad",
                default_value="1.5707963267948966",
            ),
            DeclareLaunchArgument(
                "gate_search_yaw_rate_rad_s", default_value="0.35"
            ),
            DeclareLaunchArgument(
                "post_gate_forward_acquire_s", default_value="1.5"
            ),
            DeclareLaunchArgument(
                "post_gate_forward_continue_m", default_value="0.0"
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
            DeclareLaunchArgument("enable_per_gate_heading", default_value="false"),
            DeclareLaunchArgument("enable_gate_normal_path", default_value="true"),
            DeclareLaunchArgument("gate_normal_timeout_s", default_value="0.5"),
            DeclareLaunchArgument(
                "max_gate_heading_step_rad", default_value="0.35"
            ),
            DeclareLaunchArgument(
                "gate_approach_standoff_m", default_value="1.0"
            ),
            DeclareLaunchArgument(
                "initial_alignment_guidance_dropout_grace_s",
                default_value="0.0",
            ),
            DeclareLaunchArgument(
                "post_approach_guidance_dropout_grace_s",
                default_value="0.5",
            ),
            DeclareLaunchArgument(
                "alignment_centered_dropout_grace_s", default_value="0.2"
            ),
            DeclareLaunchArgument(
                "alignment_evidence_window_s", default_value="0.0"
            ),
            DeclareLaunchArgument(
                "alignment_evidence_min_observations", default_value="0"
            ),
            DeclareLaunchArgument(
                "alignment_evidence_max_horizontal_error_m", default_value="0.30"
            ),
            DeclareLaunchArgument(
                "alignment_evidence_max_vertical_error_m", default_value="0.12"
            ),
            DeclareLaunchArgument("max_altitude_m", default_value="2.0"),
            DeclareLaunchArgument(
                "max_horizontal_distance_m", default_value="3.0"
            ),
            DeclareLaunchArgument(
                "arena_polygon_forward_right_m", default_value="[]"
            ),
            DeclareLaunchArgument("use_landing_target", default_value="false"),
            DeclareLaunchArgument(
                "landing_forward_offset_m", default_value="0.0"
            ),
            DeclareLaunchArgument(
                "landing_right_offset_m", default_value="0.0"
            ),
            DeclareLaunchArgument(
                "max_alignment_horizontal_step_m", default_value="0.25"
            ),
            DeclareLaunchArgument(
                "max_alignment_horizontal_target_speed_m_s",
                default_value="0.15",
            ),
            DeclareLaunchArgument(
                "max_alignment_vertical_target_speed_m_s",
                default_value="0.10",
            ),
            DeclareLaunchArgument(
                "max_alignment_vertical_step_m", default_value="0.60"
            ),
            DeclareLaunchArgument(
                "prediction_error_consecutive_samples", default_value="1"
            ),
            DeclareLaunchArgument(
                "max_position_prediction_error_m", default_value="0.025"
            ),
            DeclareLaunchArgument("start_vio_inputs", default_value="false"),
            DeclareLaunchArgument("start_camera", default_value="true"),
            DeclareLaunchArgument("enable_color", default_value="false"),
            DeclareLaunchArgument("color_profile", default_value="640x480x15"),
            DeclareLaunchArgument("pointcloud_enable", default_value="true"),
            DeclareLaunchArgument("pointcloud_stream_filter", default_value="0"),
            DeclareLaunchArgument(
                "pointcloud_stream_index_filter", default_value="-1"
            ),
            DeclareLaunchArgument(
                "pointcloud_allow_no_texture_points", default_value="false"
            ),
            DeclareLaunchArgument("pointcloud_ordered", default_value="false"),
            DeclareLaunchArgument("start_imu_bridge", default_value="true"),
            DeclareLaunchArgument("start_openvins", default_value="false"),
            DeclareLaunchArgument("start_rviz", default_value="false"),
            DeclareLaunchArgument(
                "start_visual_odometry_bridge", default_value="false"
            ),
            DeclareLaunchArgument(
                "calibration_approved", default_value="false"
            ),
            DeclareLaunchArgument("openvins_config_path", default_value=""),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(description_share / "launch" / "description.launch.py")
                ),
                launch_arguments={"use_sim_time": "false"}.items(),
            ),
            OpaqueFunction(function=_start_xrce_agent),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(camera_share / "launch" / "d435_vio.launch.py")
                ),
                condition=IfCondition(start_vio_inputs),
                launch_arguments={
                    "start_camera": start_camera,
                    "enable_color": enable_color,
                    "color_profile": color_profile,
                    "pointcloud_enable": pointcloud_enable,
                    "pointcloud_stream_filter": pointcloud_stream_filter,
                    "pointcloud_stream_index_filter": pointcloud_stream_index_filter,
                    "pointcloud_allow_no_texture_points": (
                        pointcloud_allow_no_texture_points
                    ),
                    "pointcloud_ordered": pointcloud_ordered,
                    "start_imu_bridge": start_imu_bridge,
                    "start_openvins": start_openvins,
                    "start_rviz": start_rviz,
                    "calibration_approved": calibration_approved,
                    "openvins_config_path": openvins_config_path,
                }.items(),
            ),
            TimerAction(period=5.0, actions=[visual_odometry_bridge]),
            TimerAction(period=6.0, actions=[offboard_controller]),
            LogInfo(
                msg=(
                    "Hardware mode selected. XRCE transport and Offboard control "
                    "remain opt-in; automatic arming is disabled."
                )
            ),
        ]
    )
