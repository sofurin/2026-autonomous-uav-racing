"""hardware.launch.py — unified entry point for all real-aircraft missions.

Usage:
  ros2 launch uav_bringup hardware.launch.py \\
    mission_profile:=hover takeoff_altitude_m:=0.5 record_bag:=true

  ros2 launch uav_bringup hardware.launch.py \\
    mission_profile:=obs_crossing takeoff_altitude_m:=1.5 record_bag:=true
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
    LogInfo, SetEnvironmentVariable, TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration, PathJoinSubstitution, PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    cyclone_config = PathJoinSubstitution([
        FindPackageShare("uav_bringup"), "config", "cyclonedds_nuc.xml",
    ])

    args = [
        DeclareLaunchArgument("start_xrce_agent", default_value="true"),
        DeclareLaunchArgument("xrce_agent_port", default_value="8888"),
        DeclareLaunchArgument("enable_color", default_value="false"),
        DeclareLaunchArgument("color_profile", default_value="640x480x15"),
        DeclareLaunchArgument("openvins_config", default_value="d435"),
        DeclareLaunchArgument("vio_verbosity", default_value="ERROR"),
        DeclareLaunchArgument("rviz_enable", default_value="false"),
        DeclareLaunchArgument("max_position_prediction_error_m", default_value="0.15"),
        DeclareLaunchArgument("mission_profile", default_value="hover"),
        DeclareLaunchArgument("auto_start", default_value="true"),
        DeclareLaunchArgument(
            "start_perception",
            default_value=PythonExpression([
                "'true' if '", LaunchConfiguration("mission_profile"),
                "' == 'obs_crossing' else 'false'",
            ]),
        ),
        DeclareLaunchArgument("enable_obs_alignment", default_value="true"),
        DeclareLaunchArgument("enable_obs_crossing", default_value="true"),
        DeclareLaunchArgument("obs_search_hold_mode", default_value="false"),
        DeclareLaunchArgument("takeoff_altitude_m", default_value="0.5"),
        DeclareLaunchArgument("hover_duration_s", default_value="10.0"),
        DeclareLaunchArgument("square_side_m", default_value="0.5"),
        DeclareLaunchArgument("record_bag", default_value="false"),
        DeclareLaunchArgument("bag_output_dir", default_value="/root/docker_ws/uav/bags"),
    ]

    xrce = ExecuteProcess(
        cmd=["MicroXRCEAgent", "udp4", "-p", LaunchConfiguration("xrce_agent_port")],
        condition=IfCondition(LaunchConfiguration("start_xrce_agent")),
        output="screen", emulate_tty=True,
    )

    camera = Node(
        package="realsense2_camera", executable="realsense2_camera_node",
        namespace="camera", name="realsense2_camera", output="screen",
        parameters=[{
            "camera_name": "camera",
            "enable_color": ParameterValue(LaunchConfiguration("enable_color"), value_type=bool),
            "enable_depth": True,
            "enable_infra1": True, "enable_infra2": True,
            "rgb_camera.color_profile": LaunchConfiguration("color_profile"),
            "depth_module.depth_profile": "848x480x30",
            "depth_module.infra_profile": "848x480x30",
            "pointcloud.enable": False,
            "depth_module.emitter_enabled": 0,
            "depth_module.enable_auto_exposure": False,
            "depth_module.exposure": 8500, "depth_module.gain": 16,
            "enable_gyro": False, "enable_accel": False,
        }],
    )

    imu_bridge = Node(
        package="uav_controller", executable="imu_bridge",
        name="imu_bridge", output="log",
        parameters=[{"sensor_combined_topic": "fmu/out/sensor_combined", "imu_topic_out": "/px4/imu", "moving_average_samples": 3}],
    )

    odom_bridge = Node(
        package="uav_controller", executable="odom_bridge",
        name="odom_bridge", output="log",
        parameters=[{
            "odom_topic_in": "/ov_msckf/odomimu", "pose_topic_in": "/ov_msckf/poseimu",
            "pose_fallback_delay_s": 0.12, "max_output_rate_hz": 35.0,
            "forward_velocity": False,
            "max_position_variance_m2": 0.50, "max_attitude_variance_rad2": 0.50,
            "max_velocity_variance_m2_s2": 2.0, "max_position_step_m": 0.05,
            "max_position_prediction_error_m": ParameterValue(LaunchConfiguration("max_position_prediction_error_m"), value_type=float),
            "prediction_error_consecutive_samples": 5, "max_vio_speed_m_s": 2.0,
        }],
    )

    openvins = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("ov_msckf"), "launch", "subscribe.launch.py",
        ])),
        launch_arguments={
            "config_path": PathJoinSubstitution([
                FindPackageShare("ov_msckf"), "config", LaunchConfiguration("openvins_config"), "estimator_config.yaml",
            ]),
            "verbosity": LaunchConfiguration("vio_verbosity"),
            "use_stereo": "true", "max_cameras": "2",
            "rviz_enable": LaunchConfiguration("rviz_enable"), "ov_enable": "true",
        }.items(),
    )

    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("uav_perception"), "launch", "obs_detector.launch.py",
        ])),
        condition=IfCondition(LaunchConfiguration("start_perception")),
    )

    controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("uav_controller"), "launch", "offboard_mission.launch.py",
        ])),
        launch_arguments={
            "mission_profile": LaunchConfiguration("mission_profile"),
            "auto_start": LaunchConfiguration("auto_start"),
            "enable_obs_alignment": LaunchConfiguration("enable_obs_alignment"),
            "enable_obs_crossing": LaunchConfiguration("enable_obs_crossing"),
            "obs_search_hold_mode": LaunchConfiguration("obs_search_hold_mode"),
            "takeoff_altitude_m": LaunchConfiguration("takeoff_altitude_m"),
            "hover_duration_s": LaunchConfiguration("hover_duration_s"),
            "square_side_m": LaunchConfiguration("square_side_m"),
        }.items(),
    )

    bag_path = PythonExpression([
        "'", LaunchConfiguration("bag_output_dir"),
        "/' + '", LaunchConfiguration("mission_profile"),
        "' + '_' + __import__('time').strftime('%Y%m%d_%H%M%S')"
    ])
    bag = ExecuteProcess(
        cmd=["ros2", "bag", "record", "-o", bag_path,
            "/px4/imu", "/ov_msckf/odomimu", "/ov_msckf/poseimu",
            "/uav/vio_sanity_ok",
            "/fmu/out/sensor_combined", "/fmu/out/vehicle_control_mode",
            "/fmu/out/vehicle_status_v1", "/fmu/out/vehicle_local_position_v1",
            "/fmu/out/vehicle_attitude", "/fmu/out/vehicle_angular_velocity",
            "/fmu/out/vehicle_attitude_setpoint_v1",
            "/fmu/out/vehicle_rates_setpoint",
            "/fmu/out/vehicle_thrust_setpoint", "/fmu/out/vehicle_torque_setpoint",
            "/fmu/out/actuator_outputs", "/fmu/out/estimator_status_flags",
            "/fmu/out/vehicle_land_detected", "/fmu/out/failsafe_flags",
            "/fmu/out/manual_control_setpoint", "/fmu/out/vehicle_command_ack",
            "/fmu/in/vehicle_visual_odometry", "/fmu/in/trajectory_setpoint",
            "/fmu/in/offboard_control_mode", "/fmu/in/vehicle_command",
            "/perception/obs/valid", "/perception/obs/pose",
            "/perception/obs/confidence", "/perception/obs/guidance_error",
            "/perception/obs/guidance_valid", "/perception/obs/centered",
            "/hover_flight/state", "/obs_crossing_flight/state",
            "/rosout",
        ],
        condition=IfCondition(LaunchConfiguration("record_bag")),
        output="screen", emulate_tty=True,
    )

    return LaunchDescription([
        *args,
        SetEnvironmentVariable(
            "RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"),
        SetEnvironmentVariable(
            "CYCLONEDDS_URI", ["file://", cyclone_config]),
        LogInfo(msg="=== UAV Bringup ==="),
        xrce, imu_bridge,
        TimerAction(period=2.0, actions=[camera]),
        TimerAction(period=3.0, actions=[perception]),
        TimerAction(period=3.0, actions=[bag]),
        TimerAction(period=4.0, actions=[openvins]),
        TimerAction(period=5.0, actions=[odom_bridge]),
        TimerAction(period=6.0, actions=[controller]),
        LogInfo(msg="=== Ready ==="),
    ])
