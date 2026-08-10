from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = Path(get_package_share_directory("racing_px4_control"))
    return LaunchDescription(
        [
            DeclareLaunchArgument("allow_mission_start", default_value="false"),
            DeclareLaunchArgument("allow_arming_command", default_value="false"),
            DeclareLaunchArgument("auto_start", default_value="false"),
            DeclareLaunchArgument("takeoff_altitude_m", default_value="1.0"),
            DeclareLaunchArgument("forward_distance_m", default_value="1.0"),
            DeclareLaunchArgument("hover_duration_s", default_value="5.0"),
            DeclareLaunchArgument("enable_gate_alignment", default_value="false"),
            DeclareLaunchArgument("enable_gate_crossing", default_value="false"),
            DeclareLaunchArgument("max_altitude_m", default_value="2.0"),
            DeclareLaunchArgument(
                "max_horizontal_distance_m", default_value="3.0"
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
                        "hover_duration_s": LaunchConfiguration(
                            "hover_duration_s"
                        ),
                        "enable_gate_alignment": LaunchConfiguration(
                            "enable_gate_alignment"
                        ),
                        "enable_gate_crossing": LaunchConfiguration(
                            "enable_gate_crossing"
                        ),
                        "max_altitude_m": LaunchConfiguration(
                            "max_altitude_m"
                        ),
                        "max_horizontal_distance_m": LaunchConfiguration(
                            "max_horizontal_distance_m"
                        ),
                    },
                ],
            ),
        ]
    )
