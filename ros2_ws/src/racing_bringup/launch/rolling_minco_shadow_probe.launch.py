"""Run the hardware perception-to-MINCO chain without flight authority."""

from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _start_probe_bag(context):
    enabled = LaunchConfiguration("record_bag").perform(context).lower()
    if enabled in {"false", "0", "off", "no"}:
        return []
    if enabled not in {"true", "1", "on", "yes"}:
        raise RuntimeError("record_bag must be true or false")

    output_dir = Path(LaunchConfiguration("bag_output_dir").perform(context))
    output_dir.mkdir(parents=True, exist_ok=True)
    now = datetime.now()
    date_directory = now.strftime("%Y-%m-%d")
    bag_name = now.strftime(
        "rolling_minco_shadow_probe_%Y%m%d_%H%M%S_%f"
    )
    topics = [
        "/fmu/out/sensor_combined",
        "/fmu/out/vehicle_status_v1",
        "/fmu/out/vehicle_local_position_v1",
        "/px4/imu",
        "/ov_msckf/odomimu",
        "/ov_msckf/poseimu",
        "/camera/realsense2_camera/depth/camera_info",
        "/camera/realsense2_camera/depth/image_rect_raw/compressedDepth",
        "/camera/realsense2_camera/infra1/image_rect_raw/compressed",
        "/camera/realsense2_camera/infra2/image_rect_raw/compressed",
        "/perception/gates/detections",
        "/perception/square_gate/pose",
        "/perception/square_gate/normal",
        "/perception/square_gate/valid",
        "/perception/square_gate/confidence",
        "/perception/square_gate/shape",
        "/perception/square_gate/guidance_error",
        "/perception/square_gate/guidance_valid",
        "/planning/shadow/selection",
        "/planning/shadow/rolling_minco_result",
        "/parameter_events",
        "/tf",
        "/tf_static",
        "/rosout",
    ]
    recorder = Node(
        package="racing_bringup",
        executable="mission_bag_recorder",
        name="rolling_minco_shadow_probe_bag_recorder",
        output="screen",
        parameters=[
            {
                "output_path": str(output_dir / date_directory / bag_name),
                "stop_delay_s": ParameterValue(
                    LaunchConfiguration("bag_stop_delay_s"),
                    value_type=float,
                ),
                "stop_on_mission_state": False,
                "maximum_duration_s": ParameterValue(
                    LaunchConfiguration("probe_duration_s"),
                    value_type=float,
                ),
                "topics": topics,
            }
        ],
    )
    return [
        RegisterEventHandler(
            OnProcessExit(
                target_action=recorder,
                on_exit=[
                    Shutdown(reason="Rolling MINCO shadow bag was closed")
                ],
            )
        ),
        recorder,
    ]


def generate_launch_description():
    bringup_share = Path(get_package_share_directory("racing_bringup"))
    openvins_share = Path(get_package_share_directory("ov_msckf"))
    perception_share = Path(get_package_share_directory("racing_perception"))
    planning_ros_share = Path(
        get_package_share_directory("racing_planning_ros")
    )

    openvins_config_path = LaunchConfiguration("openvins_config_path")
    perception_config_path = LaunchConfiguration("perception_config_path")
    rolling_minco_shadow_config_path = LaunchConfiguration(
        "rolling_minco_shadow_config_path"
    )
    xrce_agent_port = LaunchConfiguration("xrce_agent_port")

    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(bringup_share / "launch" / "hardware.launch.py")
        ),
        launch_arguments={
            "start_xrce_agent": "true",
            "xrce_transport": "udp4",
            "xrce_agent_port": xrce_agent_port,
            "start_vio_inputs": "true",
            "start_camera": "true",
            "pointcloud_enable": "false",
            "start_imu_bridge": "true",
            "start_openvins": "true",
            "start_rviz": "false",
            "calibration_approved": "true",
            "openvins_config_path": openvins_config_path,
            # The probe must not write VIO or any command into PX4.
            "start_visual_odometry_bridge": "false",
            "start_offboard_controller": "false",
            "allow_mission_start": "false",
            "allow_arming_command": "false",
            "auto_start": "false",
            "enable_gate_crossing": "false",
            "enable_continuous_gate_trajectory": "false",
        }.items(),
    )
    detector = Node(
        package="racing_perception_cpp",
        executable="square_gate_detector",
        name="square_gate_detector",
        output="screen",
        parameters=[
            perception_config_path,
            {
                "processing_rate_hz": ParameterValue(
                    LaunchConfiguration("cpp_processing_rate_hz"),
                    value_type=float,
                ),
                "enable_circle_detection": ParameterValue(
                    LaunchConfiguration("enable_circle_detection"),
                    value_type=bool,
                ),
                "expected_circle_opening_diameter_m": ParameterValue(
                    LaunchConfiguration(
                        "expected_circle_opening_diameter_m"
                    ),
                    value_type=float,
                ),
            },
        ],
    )
    shadow = Node(
        package="racing_planning_ros",
        executable="rolling_minco_shadow_node",
        name="rolling_minco_shadow",
        output="screen",
        parameters=[rolling_minco_shadow_config_path],
        respawn=False,
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "openvins_config_path",
                default_value=EnvironmentVariable(
                    "OPENVINS_CONFIG_PATH",
                    default_value=str(
                        openvins_share
                        / "config" / "d435" / "estimator_config.yaml"
                    ),
                ),
            ),
            DeclareLaunchArgument(
                "perception_config_path",
                default_value=str(
                    perception_share / "config" / "square_gate.yaml"
                ),
            ),
            DeclareLaunchArgument(
                "rolling_minco_shadow_config_path",
                default_value=EnvironmentVariable(
                    "ROLLING_MINCO_SHADOW_CONFIG_PATH",
                    default_value=str(
                        planning_ros_share
                        / "config" / "rolling_minco_shadow.yaml"
                    ),
                ),
            ),
            DeclareLaunchArgument("cpp_processing_rate_hz", default_value="10.0"),
            DeclareLaunchArgument(
                "enable_circle_detection", default_value="true"
            ),
            DeclareLaunchArgument(
                "expected_circle_opening_diameter_m", default_value="1.0"
            ),
            DeclareLaunchArgument("xrce_agent_port", default_value="8888"),
            DeclareLaunchArgument("record_bag", default_value="true"),
            DeclareLaunchArgument("bag_stop_delay_s", default_value="5.0"),
            DeclareLaunchArgument("probe_duration_s", default_value="120.0"),
            DeclareLaunchArgument(
                "bag_output_dir",
                default_value="/root/docker_ws/flight_data/rosbags",
            ),
            OpaqueFunction(function=_start_probe_bag),
            hardware,
            TimerAction(period=3.0, actions=[detector]),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=shadow,
                    on_exit=[
                        Shutdown(
                            reason=(
                                "Rolling MINCO shadow node exited; refusing "
                                "a hardware probe without planner evidence"
                            )
                        )
                    ],
                )
            ),
            shadow,
            LogInfo(
                msg=(
                    "Rolling MINCO hardware probe is observation-only: camera, "
                    "PX4 IMU, OpenVINS, C++ gate detection, shadow planning, "
                    "and rosbag are active; VIO-to-PX4, offboard control, "
                    "arming, and motion commands are disabled."
                )
            ),
        ]
    )
