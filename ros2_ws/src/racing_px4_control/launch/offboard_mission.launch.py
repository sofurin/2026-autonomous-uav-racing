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
            DeclareLaunchArgument("takeoff_climb_rate_m_s", default_value="0.0"),
            DeclareLaunchArgument("forward_distance_m", default_value="1.0"),
            DeclareLaunchArgument("hover_duration_s", default_value="5.0"),
            DeclareLaunchArgument("enable_gate_alignment", default_value="false"),
            DeclareLaunchArgument("enable_gate_crossing", default_value="false"),
            DeclareLaunchArgument("gate_cross_tolerance_m", default_value="0.10"),
            DeclareLaunchArgument("gate_search_hold_mode", default_value="false"),
            DeclareLaunchArgument(
                "gate_search_min_altitude_m", default_value="0.30"
            ),
            DeclareLaunchArgument("gate_search_timeout_s", default_value="8.0"),
            DeclareLaunchArgument("planned_descent_rate_m_s", default_value="0.15"),
            DeclareLaunchArgument("land_handoff_height_m", default_value="0.10"),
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
                        "takeoff_climb_rate_m_s": LaunchConfiguration(
                            "takeoff_climb_rate_m_s"
                        ),
                        "forward_distance_m": LaunchConfiguration(
                            "forward_distance_m"
                        ),
                        "enable_gate_crossing": LaunchConfiguration(
                            "enable_gate_crossing"
                        ),
                        "gate_cross_tolerance_m": LaunchConfiguration(
                            "gate_cross_tolerance_m"
                        ),
                        "hover_duration_s": LaunchConfiguration(
                            "hover_duration_s"
                        ),
                        "enable_gate_alignment": LaunchConfiguration(
                            "enable_gate_alignment"
                        ),
                        "gate_search_hold_mode": LaunchConfiguration(
                            "gate_search_hold_mode"
                        ),
                        "gate_search_min_altitude_m": LaunchConfiguration(
                            "gate_search_min_altitude_m"
                        ),
                        "gate_search_timeout_s": LaunchConfiguration(
                            "gate_search_timeout_s"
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
                    },
                ],
            ),
        ]
    )
