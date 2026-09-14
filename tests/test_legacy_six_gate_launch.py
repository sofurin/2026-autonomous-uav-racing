"""Read/evaluate launch configuration without starting ROS nodes or hardware."""
from pathlib import Path
import importlib.util
import subprocess
from unittest.mock import patch
import pytest

from launch import LaunchContext
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, SetLaunchConfiguration, TimerAction,
)
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters, normalize_parameters
from ros2launch.api.api import parse_launch_arguments

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "ros2_ws/src/racing_px4_control"


def controller_parameters(overrides):
    path = PACKAGE / "launch/offboard_mission.launch.py"
    spec = importlib.util.spec_from_file_location("six_gate_offboard_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    captured = []
    def capture_node(**kwargs):
        captured.append(kwargs["parameters"])
        return Node(**kwargs)
    with patch.object(module, "get_package_share_directory", return_value=str(PACKAGE)):
        with patch.object(module, "Node", side_effect=capture_node):
            description = module.generate_launch_description()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    assert len(captured) == 1
    return evaluate_parameters(context, normalize_parameters(captured[0]))[-1]


def test_six_gate_parameters_default_off_and_forward_overrides():
    defaults = controller_parameters({})
    assert defaults["enable_three_plus_three"] is False
    assert defaults["task_sequence"] == ""
    assert defaults["row_max_position_variance_m2"] == 0.04
    assert defaults["row_max_tracking_error_m"] == 0.35
    assert defaults["row_vio_odometry_topic"] == "/ov_msckf/odomimu"
    # The turn-first profile was raised in 4c7a1c0; keep launch defaults aligned
    # with that existing controller profile while still checking overrides.
    assert defaults["row_cross_max_speed_m_s"] == 0.90
    assert defaults["row_cross_max_acceleration_m_s2"] == 0.60
    values = controller_parameters({
        "enable_three_plus_three": "true", "gate_count": "6",
        "hold_takeoff_yaw": "true", "row_shift_right_m": "2.3",
        "row_shift_speed_m_s": "0.25", "row_turn_yaw_rate_rad_s": "0.30",
        "row_max_position_variance_m2": "0.03", "row_max_tracking_error_m": "0.30",
        "row_vio_odometry_topic": "/test/odom",
        "row_cross_max_speed_m_s": "0.50", "row_cross_max_acceleration_m_s2": "0.70",
    })
    assert values["enable_three_plus_three"] is True
    assert values["gate_count"] == 6
    assert values["hold_takeoff_yaw"] is True
    assert values["row_shift_right_m"] == 2.3
    assert values["row_shift_speed_m_s"] == 0.25
    assert values["row_turn_yaw_rate_rad_s"] == 0.30
    assert values["row_max_position_variance_m2"] == 0.03
    assert values["row_max_tracking_error_m"] == 0.30
    assert values["row_vio_odometry_topic"] == "/test/odom"
    assert values["row_cross_max_speed_m_s"] == 0.50
    assert values["row_cross_max_acceleration_m_s2"] == 0.70
    assert values["auto_start"] is False
    assert values["allow_arming_command"] is False


@pytest.mark.parametrize("check_only", [False, True])
def test_standby_entry_keeps_old_flight_profile_and_never_calls_start(tmp_path, check_only):
    # A fake ros2 captures argv: this test must not launch any real node.
    fake = tmp_path / "ros2"
    fake.write_text(
        '#!/bin/sh\n'
        'if [ "$2" = racing_px4_control ]; then\n'
        '  echo "enable_three_plus_three row_gate_extra_clearance_m"\n'
        'else\n  printf "%s\\n" "$@"\nfi\n'
    )
    fake.chmod(0o755)
    import os
    result = subprocess.run(
        ["bash", str(ROOT / "scripts/launch_legacy_six_gate_standby.sh"),
         "row_shift_right_m:=2.3", "start_rolling_minco_shadow:=true"] +
        (["--check-only"] if check_only else []),
        env={**os.environ, "PATH": f"{tmp_path}:{os.environ['PATH']}"},
        capture_output=True, text=True, check=True, timeout=5,
    )
    arguments = result.stdout.splitlines()
    assert arguments[:3] == ["launch", "racing_bringup", "gate_alignment.launch.py"]
    if check_only:
        assert arguments.pop() == "--show-args"
    else:
        assert "--show-args" not in arguments
    params = dict(parse_launch_arguments(arguments[3:]))
    assert params["enable_three_plus_three"] == "true"
    assert params["gate_count"] == "6"
    assert "task_sequence" not in params  # Keep the launch file's empty default.
    assert params["hold_takeoff_yaw"] == "true"
    assert params["gate_search_full_rotation"] == "false"
    assert params["gate_search_yaw_amplitude_rad"] == "0.0"
    assert params["post_gate_local_search_amplitude_rad"] == "0.0"
    assert params["enable_continuous_gate_trajectory"] == "false"
    assert params["use_landing_target"] == "false"
    assert params["record_bag"] == "true"
    assert params["auto_start"] == "false"
    assert params["allow_arming_command"] == "false"
    assert params["row_shift_right_m"] == "2.3"
    assert params["start_rolling_minco_shadow"] == "true"


@pytest.mark.parametrize("reported_parameters", ["", "enable_three_plus_three"])
def test_standby_rejects_controller_without_complete_turn_first_contract(
    tmp_path, reported_parameters
):
    import os
    fake = tmp_path / "ros2"
    fake.write_text(f'#!/bin/sh\necho "{reported_parameters}"\n')
    fake.chmod(0o755)
    result = subprocess.run(
        ["bash", str(ROOT / "scripts/launch_legacy_six_gate_standby.sh")],
        env={**os.environ, "PATH": f"{tmp_path}:{os.environ['PATH']}"},
        capture_output=True, text=True, timeout=5,
    )
    assert result.returncode != 0
    assert "gate_alignment.launch.py" not in result.stdout
    assert "six-gate" in result.stderr


def test_parameters_survive_bringup_and_hardware_include_context(monkeypatch):
    """Only execute parameter declarations/assignments, never process actions."""
    monkeypatch.syspath_prepend(str(ROOT / "ros2_ws/src/racing_bringup"))
    context = LaunchContext()
    context.launch_configurations.update({
        "enable_three_plus_three": "true", "gate_count": "6",
        "hold_takeoff_yaw": "true", "row_shift_right_m": "2.2",
        "gate_search_full_rotation": "false",
        "row_max_position_variance_m2": "0.03", "row_max_tracking_error_m": "0.30",
        "row_cross_max_speed_m_s": "0.50", "row_cross_max_acceleration_m_s2": "0.70",
        "row_vio_odometry_topic": "/test/nested_odom",
    })
    for filename, child_name in [
        ("gate_alignment.launch.py", "hardware.launch.py"),
        ("hardware.launch.py", "offboard_mission.launch.py"),
    ]:
        path = ROOT / "ros2_ws/src/racing_bringup/launch" / filename
        spec = importlib.util.spec_from_file_location(f"six_gate_{filename}", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        included_paths = {}
        source_factory = module.PythonLaunchDescriptionSource
        def capture_source(path):
            source = source_factory(path)
            included_paths[id(source)] = path
            return source
        with patch.object(module, "get_package_share_directory",
                          side_effect=lambda name: str(ROOT / "ros2_ws/src" / name)):
            with patch.object(module, "PythonLaunchDescriptionSource",
                              side_effect=capture_source):
                description = module.generate_launch_description()
        found = False
        # Launch arguments are declared ahead of execution by the launch files;
        # hardware constructs its includes early but appends them after declares.
        actions = []
        for entity in description.entities:
            actions.extend(entity.actions if isinstance(entity, TimerAction) else [entity])
        for action in actions:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
            elif isinstance(action, IncludeLaunchDescription):
                if included_paths[id(action.launch_description_source)].endswith(child_name):
                    for name, value in action.launch_arguments:
                        SetLaunchConfiguration(name, value).execute(context)
                    found = True
                    break
        assert found, f"missing include {child_name}"
    params = controller_parameters(dict(context.launch_configurations))
    assert params["enable_three_plus_three"] is True
    assert params["gate_count"] == 6
    assert params["row_shift_right_m"] == 2.2
    assert params["row_max_position_variance_m2"] == 0.03
    assert params["row_max_tracking_error_m"] == 0.30
    assert params["row_cross_max_speed_m_s"] == 0.50
    assert params["row_cross_max_acceleration_m_s2"] == 0.70
    assert params["row_vio_odometry_topic"] == "/test/nested_odom"
    assert params["hold_takeoff_yaw"] is True
    assert params["enable_gate_crossing"] is True
    assert params["enable_gate_alignment"] is True
    assert params["auto_start"] is False
    assert params["allow_arming_command"] is False
