"""Regression tests for mission-profile routing and safety parameters."""

import importlib.util
import os
from pathlib import Path
import tempfile

# Keep launch's per-process logs inside the test/build filesystem. This must be
# set before importing launch because its logging configuration is process-wide.
os.environ.setdefault(
    "ROS_LOG_DIR", str(Path(tempfile.gettempdir()) / "uav_controller_launch_tests")
)

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities.evaluate_parameters import evaluate_parameters


LAUNCH_FILE = (
    Path(__file__).parents[1] / "launch" / "offboard_mission.launch.py"
)


def _load_launch_description():
    spec = importlib.util.spec_from_file_location("offboard_mission_launch", LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def _active_node(profile, **overrides):
    description = _load_launch_description()
    context = LaunchContext()
    context.launch_configurations["mission_profile"] = profile
    context.launch_configurations.update(overrides)

    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            if entity.name not in context.launch_configurations:
                context.launch_configurations[entity.name] = perform_substitutions(
                    context, entity.default_value
                )

    active = [
        entity
        for entity in description.entities
        if isinstance(entity, Node)
        and (entity.condition is None or entity.condition.evaluate(context))
    ]
    assert len(active) == 1
    node = active[0]
    parameters = evaluate_parameters(context, node._Node__parameters)[0]
    return node, parameters


def test_hover_uses_guarded_mission_controller():
    node, parameters = _active_node("hover")

    assert node._Node__node_executable == "obs_crossing_flight_node"
    assert node._Node__node_name == "hover_flight"
    assert parameters["allow_mission_start"] is True
    assert parameters["allow_arming_command"] is False
    assert parameters["auto_start"] is True
    assert parameters["forward_distance_m"] == 0.0
    assert parameters["target_tolerance_m"] == 0.08
    assert parameters["target_max_speed_m_s"] == 0.15
    assert parameters["max_horizontal_distance_m"] == 1.0
    assert parameters["enable_obs_alignment"] is False
    assert parameters["enable_obs_crossing"] is False
    assert parameters["obs_search_hold_mode"] is False


def test_square_still_uses_waypoint_controller():
    node, parameters = _active_node("square")

    assert node._Node__node_executable == "waypoint_flight_node"
    assert node._Node__node_name == "waypoint_flight"
    assert parameters["flight_mode"] == "square"


def test_obs_crossing_uses_obstacle_controller_configuration():
    node, parameters = _active_node("obs_crossing")

    assert node._Node__node_executable == "obs_crossing_flight_node"
    assert node._Node__node_name == "obs_crossing_flight"
    assert parameters["auto_start"] is True
    assert parameters["max_horizontal_distance_m"] == 2.5
    assert parameters["enable_obs_alignment"] is True
    assert parameters["enable_obs_crossing"] is True


def test_auto_start_can_be_explicitly_disabled_for_guarded_profiles():
    for profile in ("hover", "obs_crossing"):
        _, parameters = _active_node(profile, auto_start="false")

        assert parameters["auto_start"] is False
