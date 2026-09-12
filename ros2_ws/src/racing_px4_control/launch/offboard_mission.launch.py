from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = Path(get_package_share_directory("racing_px4_control"))
    task_sequence = LaunchConfiguration("task_sequence")
    return LaunchDescription(
        [
            DeclareLaunchArgument("allow_mission_start", default_value="false"),
            DeclareLaunchArgument("allow_arming_command", default_value="false"),
            DeclareLaunchArgument("auto_start", default_value="false"),
            DeclareLaunchArgument("takeoff_altitude_m", default_value="1.0"),
            DeclareLaunchArgument("forward_distance_m", default_value="1.0"),
            DeclareLaunchArgument("hover_duration_s", default_value="5.0"),
            DeclareLaunchArgument("phase_timeout_s", default_value="20.0"),
            DeclareLaunchArgument("enable_gate_alignment", default_value="false"),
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
            DeclareLaunchArgument("planner_supplemental_detections_topic", default_value=""),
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
            DeclareLaunchArgument("gate_cross_tolerance_m", default_value="0.10"),
            DeclareLaunchArgument("gate_search_hold_mode", default_value="false"),
            DeclareLaunchArgument("smooth_first_gate_capture", default_value="false"),
            DeclareLaunchArgument("planner_first_gate_handoff", default_value="false"),
            DeclareLaunchArgument("planner_first_gate_approach", default_value="false"),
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
                "gate_search_yaw_amplitude_rad", default_value="1.5707963267948966"
            ),
            DeclareLaunchArgument(
                "gate_search_yaw_rate_rad_s", default_value="0.35"
            ),
            DeclareLaunchArgument(
                "post_gate_local_search_amplitude_rad", default_value="0.25"
            ),
            DeclareLaunchArgument("second_gate_lateral_search_half_span_m", default_value="0.0"),
            DeclareLaunchArgument("second_gate_lateral_search_speed_m_s", default_value="0.1"),
            DeclareLaunchArgument("second_gate_lateral_search_delay_s", default_value="3.0"),
            DeclareLaunchArgument(
                "post_gate_forward_continue_m", default_value="0.0"
            ),
            DeclareLaunchArgument("enable_per_gate_heading", default_value="false"),
            DeclareLaunchArgument("hold_takeoff_yaw", default_value="false"),
            DeclareLaunchArgument("enable_three_plus_three", default_value="false"),
            DeclareLaunchArgument("row_shift_right_m", default_value="2.1"),
            DeclareLaunchArgument("row_shift_speed_m_s", default_value="0.40"),
            DeclareLaunchArgument("row_turn_yaw_rate_rad_s", default_value="0.50"),
            DeclareLaunchArgument("enable_compact_u_turn", default_value="false"),
            DeclareLaunchArgument("row_u_turn_standoff_m", default_value="1.2"),
            DeclareLaunchArgument("row_u_turn_bulge_m", default_value="0.45"),
            DeclareLaunchArgument("row_u_turn_max_forward_m", default_value="1.6"),
            DeclareLaunchArgument("row_u_turn_speed_m_s", default_value="0.65"),
            DeclareLaunchArgument("row_u_turn_acceleration_m_s2", default_value="0.60"),
            DeclareLaunchArgument("row_gate_extra_clearance_m", default_value="0.30"),
            DeclareLaunchArgument("row_max_position_variance_m2", default_value="0.04"),
            DeclareLaunchArgument("row_max_tracking_error_m", default_value="0.35"),
            DeclareLaunchArgument("row_cross_max_speed_m_s", default_value="0.90"),
            DeclareLaunchArgument("row_cross_max_acceleration_m_s2", default_value="0.60"),
            DeclareLaunchArgument("row_vio_odometry_topic", default_value="/ov_msckf/odomimu"),
            DeclareLaunchArgument(
                "max_gate_heading_step_rad", default_value="0.35"
            ),
            DeclareLaunchArgument("gate_approach_standoff_m", default_value="1.0"),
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
            DeclareLaunchArgument("planned_descent_rate_m_s", default_value="0.15"),
            DeclareLaunchArgument("land_handoff_height_m", default_value="0.10"),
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
            Node(
                package="racing_px4_control",
                executable="offboard_mission",
                name="offboard_mission",
                output="screen",
                parameters=[
                    str(package_share / "config" / "px4_interface.yaml"),
                    {
                        "allow_mission_start": LaunchConfiguration(
                            "allow_mission_start"
                        ),
                        "allow_arming_command": LaunchConfiguration(
                            "allow_arming_command"
                        ),
                        "auto_start": LaunchConfiguration("auto_start"),
                        "takeoff_altitude_m": LaunchConfiguration(
                            "takeoff_altitude_m"
                        ),
                        "forward_distance_m": LaunchConfiguration(
                            "forward_distance_m"
                        ),
                        "enable_gate_crossing": LaunchConfiguration(
                            "enable_gate_crossing"
                        ),
                        "enable_planner_three_gate": LaunchConfiguration("enable_planner_three_gate"),
                        "enable_planner_gate_sequence": LaunchConfiguration("enable_planner_gate_sequence"),
                        "planner_controller_aligned_trial": LaunchConfiguration("planner_controller_aligned_trial"),
                        "planner_continuous_handoff": LaunchConfiguration("planner_continuous_handoff"),
                        "planner_remembered_handoff": LaunchConfiguration("planner_remembered_handoff"),
                        "planner_supplemental_detections_topic": ParameterValue(
                            LaunchConfiguration("planner_supplemental_detections_topic"), value_type=str),
                        "planner_candidate_approach": LaunchConfiguration("planner_candidate_approach"),
                        "next_gate_search_hint": LaunchConfiguration("next_gate_search_hint"),
                        "next_gate_hint_vertical_rate_m_s": LaunchConfiguration("next_gate_hint_vertical_rate_m_s"),
                        "planner_cross_track_feedback": ParameterValue(
                            LaunchConfiguration("planner_cross_track_feedback"), value_type=bool),
                        "planner_handoff_clearance_m": LaunchConfiguration("planner_handoff_clearance_m"),
                        "planner_stopping_clearance_m": LaunchConfiguration("planner_stopping_clearance_m"),
                        "planner_max_speed_m_s": LaunchConfiguration("planner_max_speed_m_s"),
                        "planner_max_acceleration_m_s2": LaunchConfiguration("planner_max_acceleration_m_s2"),
                        "planner_tracking_allowance_m": LaunchConfiguration("planner_tracking_allowance_m"),
                        "planner_tracking_full_speed_fraction": LaunchConfiguration("planner_tracking_full_speed_fraction"),
                        "planner_tracking_hold_fraction": LaunchConfiguration("planner_tracking_hold_fraction"),
                        "enable_continuous_gate_trajectory": LaunchConfiguration(
                            "enable_continuous_gate_trajectory"
                        ),
                        "vio_trajectory_slowdown_ratio": LaunchConfiguration(
                            "vio_trajectory_slowdown_ratio"
                        ),
                        "vio_trajectory_hold_ratio": LaunchConfiguration(
                            "vio_trajectory_hold_ratio"
                        ),
                        "vio_trajectory_min_speed_scale": LaunchConfiguration(
                            "vio_trajectory_min_speed_scale"
                        ),
                        "gate_count": LaunchConfiguration("gate_count"),
                        "task_sequence": task_sequence,
                        "inter_gate_settle_s": LaunchConfiguration(
                            "inter_gate_settle_s"
                        ),
                        "gate_cross_tolerance_m": LaunchConfiguration(
                            "gate_cross_tolerance_m"
                        ),
                        "hover_duration_s": LaunchConfiguration(
                            "hover_duration_s"
                        ),
                        "phase_timeout_s": LaunchConfiguration(
                            "phase_timeout_s"
                        ),
                        "enable_gate_alignment": LaunchConfiguration(
                            "enable_gate_alignment"
                        ),
                        "gate_search_hold_mode": LaunchConfiguration(
                            "gate_search_hold_mode"
                        ),
                        "smooth_first_gate_capture": LaunchConfiguration(
                            "smooth_first_gate_capture"
                        ),
                        "planner_first_gate_handoff": LaunchConfiguration("planner_first_gate_handoff"),
                        "planner_first_gate_approach": LaunchConfiguration("planner_first_gate_approach"),
                        "gate_search_min_altitude_m": LaunchConfiguration(
                            "gate_search_min_altitude_m"
                        ),
                        "gate_search_align_vertical_band_m": LaunchConfiguration(
                            "gate_search_align_vertical_band_m"
                        ),
                        "gate_search_vertical_step_m": LaunchConfiguration(
                            "gate_search_vertical_step_m"
                        ),
                        "gate_search_timeout_s": LaunchConfiguration(
                            "gate_search_timeout_s"
                        ),
                        "gate_search_full_rotation": LaunchConfiguration(
                            "gate_search_full_rotation"
                        ),
                        "completed_gate_exclusion_radius_m": LaunchConfiguration(
                            "completed_gate_exclusion_radius_m"
                        ),
                        "active_gate_lock_radius_m": LaunchConfiguration(
                            "active_gate_lock_radius_m"
                        ),
                        "gate_search_yaw_amplitude_rad": LaunchConfiguration(
                            "gate_search_yaw_amplitude_rad"
                        ),
                        "gate_search_yaw_rate_rad_s": LaunchConfiguration(
                            "gate_search_yaw_rate_rad_s"
                        ),
                        "post_gate_local_search_amplitude_rad": LaunchConfiguration(
                            "post_gate_local_search_amplitude_rad"
                        ),
                        "second_gate_lateral_search_half_span_m": LaunchConfiguration(
                            "second_gate_lateral_search_half_span_m"
                        ),
                        "second_gate_lateral_search_speed_m_s": LaunchConfiguration(
                            "second_gate_lateral_search_speed_m_s"
                        ),
                        "second_gate_lateral_search_delay_s": LaunchConfiguration(
                            "second_gate_lateral_search_delay_s"
                        ),
                        "post_gate_forward_continue_m": LaunchConfiguration(
                            "post_gate_forward_continue_m"
                        ),
                        "enable_per_gate_heading": LaunchConfiguration(
                            "enable_per_gate_heading"
                        ),
                        "hold_takeoff_yaw": LaunchConfiguration("hold_takeoff_yaw"),
                        "enable_three_plus_three": LaunchConfiguration(
                            "enable_three_plus_three"
                        ),
                        "row_shift_right_m": LaunchConfiguration("row_shift_right_m"),
                        "enable_compact_u_turn": LaunchConfiguration("enable_compact_u_turn"),
                        "row_u_turn_standoff_m": LaunchConfiguration("row_u_turn_standoff_m"),
                        "row_u_turn_bulge_m": LaunchConfiguration("row_u_turn_bulge_m"),
                        "row_u_turn_max_forward_m": LaunchConfiguration("row_u_turn_max_forward_m"),
                        "row_u_turn_speed_m_s": LaunchConfiguration("row_u_turn_speed_m_s"),
                        "row_u_turn_acceleration_m_s2": LaunchConfiguration("row_u_turn_acceleration_m_s2"),
                        "row_gate_extra_clearance_m": LaunchConfiguration("row_gate_extra_clearance_m"),
                        "row_shift_speed_m_s": LaunchConfiguration("row_shift_speed_m_s"),
                        "row_turn_yaw_rate_rad_s": LaunchConfiguration(
                            "row_turn_yaw_rate_rad_s"
                        ),
                        "row_max_position_variance_m2": LaunchConfiguration(
                            "row_max_position_variance_m2"
                        ),
                        "row_max_tracking_error_m": LaunchConfiguration("row_max_tracking_error_m"),
                        "row_cross_max_speed_m_s": LaunchConfiguration("row_cross_max_speed_m_s"),
                        "row_cross_max_acceleration_m_s2": LaunchConfiguration(
                            "row_cross_max_acceleration_m_s2"
                        ),
                        "row_vio_odometry_topic": LaunchConfiguration("row_vio_odometry_topic"),
                        "max_gate_heading_step_rad": LaunchConfiguration(
                            "max_gate_heading_step_rad"
                        ),
                        "gate_approach_standoff_m": LaunchConfiguration(
                            "gate_approach_standoff_m"
                        ),
                        "initial_alignment_guidance_dropout_grace_s": (
                            LaunchConfiguration(
                                "initial_alignment_guidance_dropout_grace_s"
                            )
                        ),
                        "post_approach_guidance_dropout_grace_s": (
                            LaunchConfiguration(
                                "post_approach_guidance_dropout_grace_s"
                            )
                        ),
                        "alignment_centered_dropout_grace_s": LaunchConfiguration(
                            "alignment_centered_dropout_grace_s"
                        ),
                        "alignment_evidence_window_s": LaunchConfiguration(
                            "alignment_evidence_window_s"
                        ),
                        "alignment_evidence_min_observations": LaunchConfiguration(
                            "alignment_evidence_min_observations"
                        ),
                        "alignment_evidence_max_horizontal_error_m": LaunchConfiguration(
                            "alignment_evidence_max_horizontal_error_m"
                        ),
                        "alignment_evidence_max_vertical_error_m": LaunchConfiguration(
                            "alignment_evidence_max_vertical_error_m"
                        ),
                        "planned_descent_rate_m_s": LaunchConfiguration(
                            "planned_descent_rate_m_s"
                        ),
                        "land_handoff_height_m": LaunchConfiguration(
                            "land_handoff_height_m"
                        ),
                        "max_altitude_m": LaunchConfiguration(
                            "max_altitude_m"
                        ),
                        "max_horizontal_distance_m": LaunchConfiguration(
                            "max_horizontal_distance_m"
                        ),
                        "arena_polygon_forward_right_m": ParameterValue(
                            LaunchConfiguration("arena_polygon_forward_right_m"),
                            value_type=str,
                        ),
                        "use_landing_target": LaunchConfiguration(
                            "use_landing_target"
                        ),
                        "landing_forward_offset_m": LaunchConfiguration(
                            "landing_forward_offset_m"
                        ),
                        "landing_right_offset_m": LaunchConfiguration(
                            "landing_right_offset_m"
                        ),
                        "max_alignment_horizontal_step_m": LaunchConfiguration(
                            "max_alignment_horizontal_step_m"
                        ),
                        "max_alignment_horizontal_target_speed_m_s": (
                            LaunchConfiguration(
                                "max_alignment_horizontal_target_speed_m_s"
                            )
                        ),
                        "max_alignment_vertical_target_speed_m_s": (
                            LaunchConfiguration(
                                "max_alignment_vertical_target_speed_m_s"
                            )
                        ),
                        "max_alignment_vertical_step_m": LaunchConfiguration(
                            "max_alignment_vertical_step_m"
                        ),
                    },
                ],
            ),
        ]
    )
