from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from racing_camera.vio_config import validate_openvins_config


def _as_boolean(value: str, name: str) -> bool:
    normalized = value.strip().lower()
    if normalized in {"true", "1", "on", "yes"}:
        return True
    if normalized in {"false", "0", "off", "no"}:
        return False
    raise RuntimeError(f"{name} must be true or false")


def _start_openvins(context):
    enabled = _as_boolean(
        LaunchConfiguration("start_openvins").perform(context),
        "start_openvins",
    )
    if not enabled:
        return [
            LogInfo(
                msg=(
                    "D435 and PX4 IMU inputs enabled; OpenVINS remains "
                    "disabled until calibration is reviewed."
                )
            )
        ]

    approved = _as_boolean(
        LaunchConfiguration("calibration_approved").perform(context),
        "calibration_approved",
    )
    config_path = validate_openvins_config(
        LaunchConfiguration("openvins_config_path").perform(context),
        approved=approved,
    )
    openvins_share = Path(get_package_share_directory("ov_msckf"))
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(openvins_share / "launch" / "subscribe.launch.py")
            ),
            launch_arguments={
                "ov_enable": "true",
                "rviz_enable": LaunchConfiguration("start_rviz"),
                "config_path": str(config_path),
                # The estimator YAML already uses WARNING.  Pass it through
                # explicitly because the upstream launch otherwise overrides
                # the YAML with its noisy INFO default, producing hundreds of
                # ZUPT/TIME log lines per second during a flight recording.
                "verbosity": "WARNING",
                "use_stereo": "true",
                "max_cameras": "2",
            }.items(),
        )
    ]


def generate_launch_description():
    enable_color = ParameterValue(
        LaunchConfiguration("enable_color"), value_type=bool
    )
    pointcloud_enable = ParameterValue(
        LaunchConfiguration("pointcloud_enable"), value_type=bool
    )
    pointcloud_stream_filter = ParameterValue(
        LaunchConfiguration("pointcloud_stream_filter"), value_type=int
    )
    pointcloud_stream_index_filter = ParameterValue(
        LaunchConfiguration("pointcloud_stream_index_filter"), value_type=int
    )
    pointcloud_allow_no_texture_points = ParameterValue(
        LaunchConfiguration("pointcloud_allow_no_texture_points"),
        value_type=bool,
    )
    pointcloud_ordered = ParameterValue(
        LaunchConfiguration("pointcloud_ordered"), value_type=bool
    )
    realsense = Node(
        package="realsense2_camera",
        executable="realsense2_camera_node",
        namespace="camera",
        name="realsense2_camera",
        output="screen",
        condition=IfCondition(LaunchConfiguration("start_camera")),
        parameters=[
            {
                "camera_name": "camera",
                "enable_color": enable_color,
                "enable_depth": True,
                "enable_infra1": True,
                "enable_infra2": True,
                "rgb_camera.color_profile": LaunchConfiguration(
                    "color_profile"
                ),
                "depth_module.depth_profile": "848x480x30",
                "depth_module.infra_profile": "848x480x30",
                "pointcloud.enable": pointcloud_enable,
                "pointcloud.stream_filter": pointcloud_stream_filter,
                "pointcloud.stream_index_filter": (
                    pointcloud_stream_index_filter
                ),
                "pointcloud.allow_no_texture_points": (
                    pointcloud_allow_no_texture_points
                ),
                "pointcloud.ordered_pc": pointcloud_ordered,
                "depth_module.emitter_enabled": 0,
                "depth_module.enable_auto_exposure": False,
                "depth_module.exposure": 8500,
                "depth_module.gain": 16,
                "enable_gyro": False,
                "enable_accel": False,
            }
        ],
    )
    imu_bridge = Node(
        package="racing_camera",
        executable="px4_imu_bridge",
        name="imu_bridge",
        output="screen",
        condition=IfCondition(LaunchConfiguration("start_imu_bridge")),
        parameters=[
            {
                "input_topic": "fmu/out/sensor_combined",
                "output_topic": "/px4/imu",
                "frame_id": "imu_link",
                "moving_average_samples": 3,
            }
        ],
    )
    start_openvins = OpaqueFunction(function=_start_openvins)

    return LaunchDescription(
        [
            DeclareLaunchArgument("start_camera", default_value="true"),
            DeclareLaunchArgument("enable_color", default_value="false"),
            DeclareLaunchArgument(
                "color_profile", default_value="640x480x15"
            ),
            DeclareLaunchArgument(
                "pointcloud_enable", default_value="true"
            ),
            DeclareLaunchArgument(
                "pointcloud_stream_filter", default_value="0"
            ),
            DeclareLaunchArgument(
                "pointcloud_stream_index_filter", default_value="-1"
            ),
            DeclareLaunchArgument(
                "pointcloud_allow_no_texture_points",
                default_value="false",
            ),
            DeclareLaunchArgument(
                "pointcloud_ordered", default_value="false"
            ),
            DeclareLaunchArgument("start_imu_bridge", default_value="true"),
            DeclareLaunchArgument("start_openvins", default_value="false"),
            DeclareLaunchArgument("start_rviz", default_value="false"),
            DeclareLaunchArgument(
                "calibration_approved", default_value="false"
            ),
            DeclareLaunchArgument("openvins_config_path", default_value=""),
            imu_bridge,
            TimerAction(period=2.0, actions=[realsense]),
            TimerAction(period=4.0, actions=[start_openvins]),
        ]
    )
