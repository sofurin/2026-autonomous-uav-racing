"""
Safe camera-only launcher for collecting rectangular-frame datasets.

This launch file does not start XRCE-DDS, OpenVINS, odometry forwarding or a
flight controller.  It is intended for a disarmed aircraft carried by hand.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    detector_config = PathJoinSubstitution([
        FindPackageShare("uav_perception"), "config", "obs_detector.yaml",
    ])
    serial_arg = DeclareLaunchArgument("serial_no", default_value="")
    record_arg = DeclareLaunchArgument("record_bag", default_value="true")
    rviz_arg = DeclareLaunchArgument("rviz_enable", default_value="true")
    output_arg = DeclareLaunchArgument(
        "bag_output_dir", default_value="/root/docker_ws/uav/bags")

    camera = Node(
        package="realsense2_camera",
        executable="realsense2_camera_node",
        namespace="camera",
        name="realsense2_camera",
        output="screen",
        parameters=[{
            "camera_name": "camera",
            "serial_no": LaunchConfiguration("serial_no"),
            "enable_color": False,
            "enable_depth": True,
            "enable_infra1": False,
            "enable_infra2": False,
            "depth_module.depth_profile": "848x480x15",
            "pointcloud.enable": False,
            # Match the flight configuration so recorded depth quality is
            # representative of the eventual onboard detector.
            "depth_module.emitter_enabled": 0,
            "depth_module.enable_auto_exposure": False,
            "depth_module.exposure": 8500,
            "depth_module.gain": 16,
            "enable_gyro": False,
            "enable_accel": False,
        }],
    )

    detector = Node(
        package="uav_perception",
        executable="obs_detector",
        name="obs_detector",
        output="screen",
        parameters=[detector_config, {
            "depth_topic": "/camera/realsense2_camera/depth/image_rect_raw",
            "camera_info_topic": "/camera/realsense2_camera/depth/camera_info",
        }],
    )

    bag_path = PythonExpression([
        "'", LaunchConfiguration("bag_output_dir"),
        "/perception_handheld_' + __import__('time').strftime('%Y%m%d_%H%M%S')",
    ])
    recorder = ExecuteProcess(
        cmd=[
            "ros2", "bag", "record",
            "--compression-mode", "file",
            "--compression-format", "zstd",
            "-o", bag_path,
            "/camera/realsense2_camera/depth/image_rect_raw",
            "/camera/realsense2_camera/depth/camera_info",
            "/perception/obs/valid",
            "/perception/obs/pose",
            "/perception/obs/size",
            "/perception/obs/nominal_opening_size",
            "/perception/obs/confidence",
            "/perception/obs/guidance_error",
            "/perception/obs/safe_half_clearance",
            "/perception/obs/geometry_passable",
            "/perception/obs/centered",
            "/perception/obs/guidance_valid",
            "/rosout",
        ],
        condition=IfCondition(LaunchConfiguration("record_bag")),
        output="screen",
        emulate_tty=True,
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="perception_rviz",
        condition=IfCondition(LaunchConfiguration("rviz_enable")),
    )

    return LaunchDescription([
        serial_arg,
        record_arg,
        rviz_arg,
        output_arg,
        camera,
        TimerAction(period=2.0, actions=[detector]),
        TimerAction(period=3.0, actions=[recorder]),
        TimerAction(period=3.0, actions=[rviz]),
    ])
