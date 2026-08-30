from __future__ import annotations

import os
import subprocess
from pathlib import Path


REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
SCRIPT = REPOSITORY_ROOT / "scripts" / "nuc_race.sh"
OFFBOARD_LAUNCH = (
    REPOSITORY_ROOT
    / "ros2_ws"
    / "src"
    / "racing_px4_control"
    / "launch"
    / "offboard_mission.launch.py"
)


def _fake_docker(tmp_path: Path, *, px4_msgs_prefix: str | None = None) -> tuple[Path, Path]:
    calls = tmp_path / "docker.calls"
    docker = tmp_path / "docker"
    expected_prefix = px4_msgs_prefix or "/root/docker_ws/uav/install/px4_msgs"
    docker.write_text(
        "#!/usr/bin/env bash\n"
        "printf '%s\\n' \"$*\" >> \"$DOCKER_CALLS\"\n"
        "if [[ \"$1\" == inspect && \"$*\" == *'.Mounts'* ]]; then\n"
        "  printf '%s\\t%s\\n' \"$FAKE_MOUNT_SOURCE\" \"$FAKE_MOUNT_DESTINATION\"\n"
        "  exit 0\n"
        "fi\n"
        "if [[ \"$1\" == inspect ]]; then\n"
        "  printf 'true\\n'\n"
        "  exit 0\n"
        "fi\n"
        "command_text=\"${*:5}\"\n"
        "if [[ \"$command_text\" == *'ros2 pkg prefix px4_msgs'* ]]; then\n"
        f"  printf '%s\\n' '{expected_prefix}'\n"
        "elif [[ \"$command_text\" == *'ros2 pkg prefix px4_ros2_cpp'* ]]; then\n"
        "  printf '%s\\n' '/root/docker_ws/uav/install/px4_ros2_cpp'\n"
        "elif [[ \"$command_text\" == *'cat '* && \"$command_text\" == *'nuc_race.pid'* ]]; then\n"
        "  if [[ -n \"${FAKE_PID:-}\" ]]; then printf '%s\\n' \"$FAKE_PID\"; else exit 1; fi\n"
        "elif [[ \"$command_text\" == *'grep -Fq'* && \"${FAKE_LAUNCH_NOT_RUNNING:-false}\" == true ]]; then\n"
        "  exit 1\n"
        "elif [[ \"$command_text\" == *'nohup bash -lc'* ]]; then\n"
        "  printf 'pid=4321 log=/root/docker_ws/log/nuc_race_test.log\\n'\n"
        "elif [[ \"$command_text\" == *'/uav/vio_sanity_ok'* ]]; then\n"
        "  printf 'data: true\\n'\n"
        "elif [[ \"$command_text\" == *'/fmu/out/vehicle_status_v1'* ]]; then\n"
        "  if [[ \"${FAKE_STATUS_UNAVAILABLE:-false}\" == true ]]; then exit 1; fi\n"
        "  printf 'arming_state: %s\\npre_flight_checks_pass: %s\\nfailsafe: false\\n' "
        "\"${FAKE_ARMING_STATE:-1}\" \"${FAKE_PREFLIGHT:-true}\"\n"
        "elif [[ \"$command_text\" == *'/fmu/out/failsafe_flags'* ]]; then\n"
        "  printf 'manual_control_signal_lost: %s\\n' \"${FAKE_MANUAL_LOST:-false}\"\n"
        "elif [[ \"$command_text\" == *'/offboard_mission/state'* ]]; then\n"
        "  printf 'data: standby\\n'\n"
        "elif [[ \"$command_text\" == *'kill -INT'* ]]; then\n"
        "  exit 0\n"
        "elif [[ \"$command_text\" == *'for _ in '* && \"$command_text\" == *'kill -0'* ]]; then\n"
        "  if [[ \"${FAKE_STOP_TIMEOUT:-false}\" == true ]]; then exit 1; fi\n"
        "  exit 0\n"
        "fi\n",
        encoding="utf-8",
    )
    docker.chmod(0o755)
    return docker, calls


def _run(tmp_path: Path, action: str, **env_overrides: str) -> tuple[subprocess.CompletedProcess[str], str]:
    docker, calls = _fake_docker(
        tmp_path,
        px4_msgs_prefix=env_overrides.pop("px4_msgs_prefix", None),
    )
    env = os.environ.copy()
    env.update(
        {
            "DOCKER_BIN": str(docker),
            "DOCKER_CALLS": str(calls),
            "NUC_CONTAINER": "ros2_humble_main",
            "NUC_REPO_IN_CONTAINER": "/root/docker_ws/multi-gate-runtime-38a971f",
        }
    )
    env.update(env_overrides)
    result = subprocess.run(
        ["bash", str(SCRIPT), action],
        cwd=REPOSITORY_ROOT,
        env=env,
        text=True,
        capture_output=True,
        check=False,
    )
    return result, calls.read_text(encoding="utf-8") if calls.exists() else ""


def test_start_uses_verified_underlay_and_cannot_start_or_arm_mission(tmp_path: Path) -> None:
    result, calls = _run(tmp_path, "start")

    assert result.returncode == 0, result.stderr
    assert calls.index("source /opt/ros/humble/setup.bash") < calls.index(
        "source /root/docker_ws/uav/install/setup.bash"
    ) < calls.index(
        "source /root/docker_ws/multi-gate-runtime-38a971f/ros2_ws/install/setup.bash"
    )
    assert "gate_count:=4" in calls
    assert "enable_circle_detection:=true" in calls
    assert "enable_continuous_gate_trajectory:=false" in calls
    assert "gate_search_full_rotation:=false" in calls
    assert "gate_search_yaw_amplitude_rad:=0.0" in calls
    assert "post_gate_local_search_amplitude_rad:=0.0" in calls
    assert "/offboard_mission/start" not in calls
    assert "allow_arming_command:=true" not in calls
    assert "auto_start:=true" not in calls
    assert "nohup setsid bash -lc" in calls


def test_start_can_explicitly_enable_continuous_gate_trajectory(tmp_path: Path) -> None:
    result, calls = _run(
        tmp_path,
        "start",
        NUC_ENABLE_CONTINUOUS_GATE_TRAJECTORY="true",
    )

    assert result.returncode == 0, result.stderr
    assert "enable_continuous_gate_trajectory:=true" in calls


def test_offboard_launch_forwards_post_gate_yaw_search_amplitude() -> None:
    source = OFFBOARD_LAUNCH.read_text(encoding="utf-8")

    assert source.count('"post_gate_local_search_amplitude_rad"') >= 2


def test_start_derives_worktree_path_from_the_container_bind_mount(tmp_path: Path) -> None:
    mount_source = REPOSITORY_ROOT.parents[1]
    expected_repository = (
        Path("/root/docker_ws") / REPOSITORY_ROOT.relative_to(mount_source)
    )
    result, calls = _run(
        tmp_path,
        "start",
        NUC_REPO_IN_CONTAINER="",
        FAKE_MOUNT_SOURCE=str(mount_source),
        FAKE_MOUNT_DESTINATION="/root/docker_ws",
    )

    assert result.returncode == 0, result.stderr
    assert f"source {expected_repository}/ros2_ws/install/setup.bash" in calls


def test_build_uses_the_pinned_runtime_underlay_and_runs_tests(tmp_path: Path) -> None:
    result, calls = _run(tmp_path, "build")

    assert result.returncode == 0, result.stderr
    assert calls.index("source /opt/ros/humble/setup.bash") < calls.index(
        "source /root/docker_ws/uav/install/setup.bash"
    )
    assert "px4_msgs_aed848_ws" not in calls
    assert "colcon build --symlink-install --cmake-clean-cache --executor sequential" in calls
    assert "colcon test --event-handlers console_cohesion+" in calls
    assert "colcon test-result --verbose" in calls


def test_build_refuses_while_the_flight_stack_is_running(tmp_path: Path) -> None:
    result, calls = _run(tmp_path, "build", FAKE_PID="4321")

    assert result.returncode != 0
    assert "仍在运行" in result.stderr
    assert "colcon build" not in calls


def test_start_refuses_a_conflicting_px4_msgs_underlay(tmp_path: Path) -> None:
    result, calls = _run(
        tmp_path,
        "start",
        px4_msgs_prefix="/root/docker_ws/px4_msgs_aed848_ws/install/px4_msgs",
    )

    assert result.returncode != 0
    assert "px4_msgs" in result.stderr
    assert "ABI" in result.stderr
    assert "nohup bash -lc" not in calls


def test_trigger_refuses_when_px4_preflight_checks_fail(tmp_path: Path) -> None:
    result, calls = _run(tmp_path, "trigger", FAKE_PREFLIGHT="false")

    assert result.returncode != 0
    assert "pre_flight_checks_pass=false" in result.stderr
    assert "/offboard_mission/start" not in calls


def test_trigger_refuses_when_manual_control_signal_is_lost(tmp_path: Path) -> None:
    result, calls = _run(tmp_path, "trigger", FAKE_MANUAL_LOST="true")

    assert result.returncode != 0
    assert "manual_control_signal_lost=true" in result.stderr
    assert "/offboard_mission/start" not in calls


def test_stop_requests_abort_but_does_not_kill_launch_while_armed(tmp_path: Path) -> None:
    result, calls = _run(tmp_path, "stop", FAKE_PID="4321", FAKE_ARMING_STATE="2")

    assert result.returncode != 0
    assert "/offboard_mission/abort" in calls
    assert "kill -INT" not in calls
    assert "仍处于解锁状态" in result.stderr


def test_stop_fails_closed_when_vehicle_status_is_unavailable(tmp_path: Path) -> None:
    result, calls = _run(
        tmp_path,
        "stop",
        FAKE_PID="4321",
        FAKE_STATUS_UNAVAILABLE="true",
    )

    assert result.returncode != 0
    assert "无法确认飞控已上锁" in result.stderr
    assert "kill -INT" not in calls


def test_stop_signals_the_entire_isolated_launch_process_group(tmp_path: Path) -> None:
    result, calls = _run(tmp_path, "stop", FAKE_PID="4321")

    assert result.returncode == 0, result.stderr
    assert "kill -INT -- -'4321'" in calls
    assert "kill -INT '4321'" not in calls


def test_stop_preserves_pid_file_when_process_group_does_not_exit(tmp_path: Path) -> None:
    result, calls = _run(
        tmp_path,
        "stop",
        FAKE_PID="4321",
        FAKE_STOP_TIMEOUT="true",
    )

    assert result.returncode != 0
    assert "未在 20 秒内退出" in result.stderr
    assert "rm -f '/root/docker_ws/run/nuc_race.pid'" not in calls


def test_stop_removes_stale_pid_file_after_launch_has_exited(tmp_path: Path) -> None:
    result, calls = _run(
        tmp_path,
        "stop",
        FAKE_PID="4321",
        FAKE_LAUNCH_NOT_RUNNING="true",
    )

    assert result.returncode == 0, result.stderr
    assert "Removed stale NUC race PID file" in result.stdout
    assert "rm -f '/root/docker_ws/run/nuc_race.pid'" in calls
    assert "kill -INT" not in calls
