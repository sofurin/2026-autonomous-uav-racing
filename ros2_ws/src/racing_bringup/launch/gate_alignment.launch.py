"""Bring up the manual-start, align-only square-gate flight test."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration


def generate_launch_description():
    bringup_share = Path(get_package_share_directory("racing_bringup"))
    perception_share = Path(get_package_share_directory("racing_perception"))
    openvins_share = Path(get_package_share_directory("ov_msckf"))
    openvins_config_path = LaunchConfiguration("openvins_config_path")
    start_rviz = LaunchConfiguration("start_rviz")
    xrce_agent_port = LaunchConfiguration("xrce_agent_port")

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
            DeclareLaunchArgument("xrce_agent_port", default_value="8888"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(bringup_share / "launch" / "hardware.launch.py")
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
                    "takeoff_altitude_m": "1.0",
                    "forward_distance_m": "0.0",
                    "hover_duration_s": "3.0",
                    "planned_descent_rate_m_s": "0.15",
                    "land_handoff_height_m": "0.10",
                    "enable_gate_alignment": "true",
                    "max_altitude_m": "1.5",
                    "max_horizontal_distance_m": "1.5",
                    "prediction_error_consecutive_samples": "3",
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(perception_share / "launch" / "square_gate.launch.py")
                )
            ),
            LogInfo(
                msg=(
                    "Gate-alignment test ready: manual start and RC arming only; "
                    "aligns to the detected gate, then lands without crossing."
                )
            ),
        ]
    )
