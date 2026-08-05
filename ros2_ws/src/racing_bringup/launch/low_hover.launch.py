from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration


def generate_launch_description():
    bringup_share = Path(get_package_share_directory("racing_bringup"))
    openvins_config_path = LaunchConfiguration("openvins_config_path")
    start_xrce_agent = LaunchConfiguration("start_xrce_agent")
    xrce_agent_port = LaunchConfiguration("xrce_agent_port")
    start_camera = LaunchConfiguration("start_camera")
    start_imu_bridge = LaunchConfiguration("start_imu_bridge")
    start_rviz = LaunchConfiguration("start_rviz")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "openvins_config_path",
                default_value=EnvironmentVariable(
                    "OPENVINS_CONFIG_PATH",
                    default_value=(
                        "/root/docker_ws/calibration-work/"
                        "openvins-reviewed-20260804/estimator_config.yaml"
                    ),
                ),
            ),
            DeclareLaunchArgument("start_camera", default_value="true"),
            DeclareLaunchArgument("start_imu_bridge", default_value="true"),
            DeclareLaunchArgument("start_rviz", default_value="false"),
            DeclareLaunchArgument("start_xrce_agent", default_value="true"),
            DeclareLaunchArgument("xrce_agent_port", default_value="8888"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(bringup_share / "launch" / "hardware.launch.py")
                ),
                launch_arguments={
                    "start_xrce_agent": start_xrce_agent,
                    "xrce_transport": "udp4",
                    "xrce_agent_port": xrce_agent_port,
                    "start_vio_inputs": "true",
                    "start_camera": start_camera,
                    "start_imu_bridge": start_imu_bridge,
                    "start_openvins": "true",
                    "start_rviz": start_rviz,
                    "calibration_approved": "true",
                    "openvins_config_path": openvins_config_path,
                    "start_visual_odometry_bridge": "true",
                    "start_offboard_controller": "true",
                    "allow_mission_start": "true",
                    "allow_arming_command": "false",
                    "auto_start": "false",
                    "takeoff_altitude_m": "0.5",
                    "forward_distance_m": "0.0",
                    "hover_duration_s": "8.0",
                    "max_altitude_m": "1.0",
                    "max_horizontal_distance_m": "1.0",
                }.items(),
            ),
            LogInfo(
                msg=(
                    "Low-hover stack ready. Mission execution remains idle "
                    "until an operator calls the start service; automatic "
                    "arming is disabled and requires the RC."
                )
            ),
        ]
    )
