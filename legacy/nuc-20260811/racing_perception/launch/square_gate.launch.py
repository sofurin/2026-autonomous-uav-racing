from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = Path(get_package_share_directory("racing_perception"))
    return LaunchDescription(
        [
            DeclareLaunchArgument("enable_snapshot", default_value="true"),
            Node(
                package="racing_perception",
                executable="square_gate_detector",
                name="square_gate_detector",
                output="screen",
                parameters=[str(package_share / "config" / "square_gate.yaml")],
            ),
            Node(
                package="racing_perception",
                executable="gate_snapshot",
                name="gate_snapshot",
                output="screen",
                condition=IfCondition(LaunchConfiguration("enable_snapshot")),
            ),
        ]
    )
