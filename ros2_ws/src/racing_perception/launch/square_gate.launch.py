from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = Path(get_package_share_directory("racing_perception"))
    return LaunchDescription(
        [
            Node(
                package="racing_perception",
                executable="square_gate_detector",
                name="square_gate_detector",
                output="screen",
                parameters=[str(package_share / "config" / "square_gate.yaml")],
            )
        ]
    )
