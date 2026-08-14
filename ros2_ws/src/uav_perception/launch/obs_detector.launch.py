"""Start the C++ depth-image obstacle detector."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    cfg = PathJoinSubstitution([
        FindPackageShare("uav_perception"),
        "config", "obs_detector.yaml",
    ])
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=cfg),
        Node(
            package="uav_perception",
            executable="obs_detector",
            name="obs_detector",
            output="screen",
            parameters=[LaunchConfiguration("config")],
        ),
    ])
