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
                "use_stereo": "true",
                "max_cameras": "2",
            }.items(),
        )
    ]


def generate_launch_description():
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
                "enable_color": False,
                "enable_depth": True,
                "enable_infra1": True,
                "enable_infra2": True,
                "depth_module.depth_profile": "848x480x30",
                "depth_module.infra_profile": "848x480x30",
                "pointcloud.enable": True,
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
        package="uav_controller",
        executable="imu_bridge",
        name="imu_bridge",
        output="screen",
        condition=IfCondition(LaunchConfiguration("start_imu_bridge")),
        parameters=[
            {
                "sensor_combined_topic": "fmu/out/sensor_combined",
                "imu_topic_out": "/px4/imu",
                "moving_average_samples": 3,
            }
        ],
    )
    start_openvins = OpaqueFunction(function=_start_openvins)

    return LaunchDescription(
        [
            DeclareLaunchArgument("start_camera", default_value="true"),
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
