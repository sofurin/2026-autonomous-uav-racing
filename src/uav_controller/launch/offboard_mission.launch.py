"""offboard_mission.launch.py — launch the appropriate C++ mission controller."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    waypoint = Node(
        package="uav_controller",
        executable="waypoint_flight_node",
        name="waypoint_flight",
        output="screen",
        condition=LaunchConfigurationEquals("mission_profile", "square"),
        parameters=[{
            "use_topic_version_suffix": True,
            "auto_takeoff_enable": True,
            "flight_mode": LaunchConfiguration("mission_profile"),
            "takeoff_altitude_m": ParameterValue(
                LaunchConfiguration("takeoff_altitude_m"), value_type=float),
            "hover_duration_s": ParameterValue(
                LaunchConfiguration("hover_duration_s"), value_type=float),
            "square_side_m": ParameterValue(
                LaunchConfiguration("square_side_m"), value_type=float),
            "planned_descent_rate_m_s": 0.15,
            "land_handoff_height_m": 0.10,
            "vio_odom_topic": "/ov_msckf/odomimu",
            "preflight_max_vio_speed_rms_m_s": 0.05,
        }],
    )

    hover = Node(
        package="uav_controller",
        executable="obs_crossing_flight_node",
        name="hover_flight",
        output="screen",
        condition=LaunchConfigurationEquals("mission_profile", "hover"),
        parameters=[{
            # Auto-start enters the mission state machine as soon as the node
            # comes up. The guarded state machine itself waits for a fresh
            # position and VIO/PX4 health before capturing home; the aircraft
            # must still be armed manually (allow_arming_command is false).
            "allow_mission_start": True,
            "allow_arming_command": False,
            "auto_start": ParameterValue(
                LaunchConfiguration("auto_start"), value_type=bool),
            "takeoff_altitude_m": ParameterValue(
                LaunchConfiguration("takeoff_altitude_m"), value_type=float),
            "forward_distance_m": 0.0,
            "hover_duration_s": ParameterValue(
                LaunchConfiguration("hover_duration_s"), value_type=float),
            "target_tolerance_m": 0.08,
            "target_max_speed_m_s": 0.15,
            "planned_descent_rate_m_s": 0.15,
            "land_handoff_height_m": 0.10,
            "enable_obs_alignment": False,
            "enable_obs_crossing": False,
            "obs_search_hold_mode": False,
            "max_altitude_m": 1.0,
            "max_horizontal_distance_m": 1.0,
        }],
    )

    obs_crossing = Node(
        package="uav_controller",
        executable="obs_crossing_flight_node",
        name="obs_crossing_flight",
        output="screen",
        condition=LaunchConfigurationEquals("mission_profile", "obs_crossing"),
        parameters=[{
            "allow_mission_start": True,
            "allow_arming_command": False,
            "auto_start": ParameterValue(
                LaunchConfiguration("auto_start"), value_type=bool),
            "takeoff_altitude_m": ParameterValue(
                LaunchConfiguration("takeoff_altitude_m"), value_type=float),
            "forward_distance_m": 0.0,
            "hover_duration_s": ParameterValue(
                LaunchConfiguration("hover_duration_s"), value_type=float),
            "target_max_speed_m_s": 0.15,
            "planned_descent_rate_m_s": 0.15,
            "land_handoff_height_m": 0.10,
            "enable_obs_alignment": ParameterValue(
                LaunchConfiguration("enable_obs_alignment"), value_type=bool),
            "enable_obs_crossing": ParameterValue(
                LaunchConfiguration("enable_obs_crossing"), value_type=bool),
            "obs_search_hold_mode": ParameterValue(
                LaunchConfiguration("obs_search_hold_mode"), value_type=bool),
            "obs_search_min_altitude_m": 0.30,
            "obs_search_timeout_s": 8.0,
            "max_altitude_m": 1.6,
            "max_horizontal_distance_m": 2.5,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument("mission_profile", default_value="hover"),
        DeclareLaunchArgument("auto_start", default_value="true"),
        DeclareLaunchArgument("enable_obs_alignment", default_value="true"),
        DeclareLaunchArgument("enable_obs_crossing", default_value="true"),
        DeclareLaunchArgument("obs_search_hold_mode", default_value="false"),
        DeclareLaunchArgument("takeoff_altitude_m", default_value="0.5"),
        DeclareLaunchArgument("hover_duration_s", default_value="10.0"),
        DeclareLaunchArgument("square_side_m", default_value="0.5"),
        waypoint,
        hover,
        obs_crossing,
    ])
