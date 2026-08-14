"""Run the flight-proven square-gate alignment and crossing mission."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    enable_gate_crossing = LaunchConfiguration("enable_gate_crossing")

    base_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("uav_controller"), "launch", "uav_vio_control.launch.py"]
            )
        ),
        launch_arguments={
            "start_waypoint_controller": "false",
            "enable_depth": "true",
            "record_bag": LaunchConfiguration("record_bag"),
            # The two successful flight runs showed repeatable 0.06--0.069 m
            # motor-on VIO prediction transients. The latched safety checks
            # and all other VIO limits remain active.
            "max_position_prediction_error_m": "0.08",
        }.items(),
    )

    detector = Node(
        package="uav_perception",
        executable="square_gate_detector",
        name="square_gate_detector",
        output="screen",
        parameters=[
            PathJoinSubstitution(
                [FindPackageShare("uav_perception"), "config", "obs_detector.yaml"]
            )
        ],
    )

    controller = Node(
        package="uav_controller",
        executable="gate_crossing_flight_node",
        name="gate_crossing_flight",
        output="screen",
        parameters=[{
            "allow_mission_start": True,
            "allow_arming_command": False,
            "auto_start": False,
            "takeoff_altitude_m": 1.5,
            "forward_distance_m": 0.0,
            "hover_duration_s": 3.0,
            "planned_descent_rate_m_s": 0.15,
            "land_handoff_height_m": 0.10,
            "enable_gate_alignment": True,
            "enable_gate_crossing": ParameterValue(enable_gate_crossing, value_type=bool),
            "gate_search_hold_mode": True,
            "gate_search_min_altitude_m": 0.30,
            "gate_search_timeout_s": 8.0,
            "max_altitude_m": 1.6,
            "max_horizontal_distance_m": 2.5,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument("enable_gate_crossing", default_value="true"),
        DeclareLaunchArgument("record_bag", default_value="true"),
        base_stack,
        TimerAction(period=3.0, actions=[detector]),
        TimerAction(period=7.0, actions=[controller]),
        LogInfo(msg=(
            "Square-gate mission loaded. Arm with RC, then call "
            "/gate_crossing_flight/start to begin."
        )),
    ])
