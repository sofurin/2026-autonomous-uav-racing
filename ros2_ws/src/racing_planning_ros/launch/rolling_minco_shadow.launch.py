from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    default_config = PathJoinSubstitution(
        [FindPackageShare("racing_planning_ros"), "config", "rolling_minco_shadow.yaml"]
    )
    config_path = LaunchConfiguration("config_path")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_path",
                default_value=default_config,
                description=(
                    "Reviewed shadow-node parameter file; the packaged default "
                    "contains invalid calibration placeholders and must fail startup"
                ),
            ),
            Node(
                package="racing_planning_ros",
                executable="rolling_minco_shadow_node",
                name="rolling_minco_shadow",
                output="screen",
                parameters=[config_path],
                respawn=False,
            ),
        ]
    )
