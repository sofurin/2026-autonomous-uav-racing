#!/usr/bin/env bash
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: scripts/nuc_race.sh <build|start|status|trigger|stop>

  build    Rebuild and test with the pinned NUC runtime underlay.
  start    Start the four-gate stack in standby. Never arms or starts a mission.
  status   Show the launch process and current mission/PX4 health.
  trigger  Start the mission only after VIO and PX4 preflight checks pass.
  stop     Abort first; stop the launch only after PX4 reports disarmed.
EOF
}

action="${1:-}"
case "$action" in
  build|start|status|trigger|stop) ;;
  -h|--help)
    usage
    exit 0
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac

docker_bin="${DOCKER_BIN:-docker}"
container="${NUC_CONTAINER:-ros2_humble_main}"
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repository_root="$(cd -- "$script_dir/.." && pwd)"
repository_name="$(basename -- "$repository_root")"
repo_in_container="${NUC_REPO_IN_CONTAINER:-}"
ros_setup="${NUC_ROS_SETUP:-/opt/ros/humble/setup.bash}"
runtime_setup="${NUC_RUNTIME_SETUP:-/root/docker_ws/uav/install/setup.bash}"
runtime_prefix="$(dirname -- "$runtime_setup")"
pid_file="${NUC_RACE_PID_FILE:-/root/docker_ws/run/nuc_race.pid}"
log_dir="${NUC_RACE_LOG_DIR:-/root/docker_ws/log}"

command -v "$docker_bin" >/dev/null 2>&1 || {
  printf 'Docker command is unavailable: %s\n' "$docker_bin" >&2
  exit 127
}

container_running="$($docker_bin inspect --format '{{.State.Running}}' "$container" 2>/dev/null || true)"
[[ "$container_running" == "true" ]] || {
  printf 'NUC ROS container is not running: %s\n' "$container" >&2
  exit 2
}

if [[ -z "$repo_in_container" ]]; then
  best_mount_source=""
  best_mount_destination=""
  while IFS=$'\t' read -r mount_source mount_destination; do
    if [[ -n "$mount_source" && -n "$mount_destination" &&
      ("$repository_root" == "$mount_source" || "$repository_root" == "$mount_source/"*) &&
      ${#mount_source} -gt ${#best_mount_source} ]]
    then
      best_mount_source="$mount_source"
      best_mount_destination="$mount_destination"
    fi
  done < <(
    "$docker_bin" inspect --format \
      '{{range .Mounts}}{{printf "%s\t%s\n" .Source .Destination}}{{end}}' \
      "$container"
  )
  if [[ -n "$best_mount_source" ]]; then
    repo_in_container="$best_mount_destination${repository_root#"$best_mount_source"}"
  else
    repo_in_container="/root/docker_ws/$repository_name"
  fi
fi

project_setup="${NUC_PROJECT_SETUP:-$repo_in_container/ros2_ws/install/setup.bash}"

for container_path in \
  "$repo_in_container" "$ros_setup" "$runtime_setup" "$project_setup" "$pid_file" "$log_dir"; do
  [[ "$container_path" =~ ^/[A-Za-z0-9._/-]+$ ]] || {
    printf 'Unsafe container path: %s\n' "$container_path" >&2
    exit 2
  }
done

in_container() {
  "$docker_bin" exec "$container" bash -lc "$1"
}

base_source_chain="set +u && source $ros_setup && source $runtime_setup"
source_chain="$base_source_chain && source $project_setup && set -u"

check_base_runtime() {
  local required_file package actual expected
  for required_file in "$ros_setup" "$runtime_setup"; do
    in_container "test -f '$required_file'" || {
      printf 'Required setup file is missing in %s: %s\n' "$container" "$required_file" >&2
      return 2
    }
  done

  for package in px4_msgs px4_ros2_cpp; do
    actual="$(in_container "$base_source_chain && set -u && ros2 pkg prefix $package")"
    expected="$runtime_prefix/$package"
    [[ "$actual" == "$expected" ]] || {
      printf 'PX4 ABI guard failed: %s resolves to %s, expected %s\n' \
        "$package" "$actual" "$expected" >&2
      return 3
    }
  done
}

check_runtime() {
  check_base_runtime
  in_container "test -f '$project_setup'" || {
    printf 'Required setup file is missing in %s: %s\n' "$container" "$project_setup" >&2
    return 2
  }

  local package actual expected
  for package in px4_msgs px4_ros2_cpp; do
    actual="$(in_container "$source_chain && ros2 pkg prefix $package")"
    expected="$runtime_prefix/$package"
    [[ "$actual" == "$expected" ]] || {
      printf 'PX4 ABI guard failed: %s resolves to %s, expected %s\n' \
        "$package" "$actual" "$expected" >&2
      return 3
    }
  done
}

read_pid() {
  in_container "cat '$pid_file' 2>/dev/null" 2>/dev/null || true
}

launch_is_running() {
  local pid="${1:-}"
  [[ "$pid" =~ ^[0-9]+$ ]] && in_container \
    "kill -0 '$pid' 2>/dev/null && tr '\\0' ' ' <'/proc/$pid/cmdline' | grep -Fq 'ros2 launch racing_bringup gate_alignment.launch.py'"
}

topic_once() {
  local topic="$1"
  in_container "$source_chain && timeout 6 ros2 topic echo '$topic' --once"
}

base_topic_once() {
  local topic="$1"
  in_container "$base_source_chain && set -u && timeout 6 ros2 topic echo '$topic' --once"
}

mission_state() {
  topic_once /offboard_mission/state | sed -n 's/^data: //p' | head -n 1
}

vehicle_status() {
  topic_once /fmu/out/vehicle_status_v1
}

field_value() {
  local field="$1"
  sed -n "s/^${field}: //p" | head -n 1
}

case "$action" in
  build)
    check_base_runtime
    existing_pid="$(read_pid)"
    if launch_is_running "$existing_pid"; then
      printf '拒绝构建：飞行栈仍在运行（pid=%s）。\n' "$existing_pid" >&2
      exit 5
    fi
    status_text="$(base_topic_once /fmu/out/vehicle_status_v1 2>/dev/null || true)"
    arming_state="$(field_value arming_state <<<"$status_text")"
    if [[ -n "$arming_state" && "$arming_state" != "1" ]]; then
      printf '拒绝构建：飞控仍处于解锁状态（arming_state=%s）。\n' "$arming_state" >&2
      exit 5
    fi
    in_container "$base_source_chain && set -u && cd '$repo_in_container/ros2_ws' && CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon build --symlink-install --cmake-clean-cache --executor sequential && colcon test --event-handlers console_cohesion+ && colcon test-result --verbose"
    ;;

  start)
    check_runtime
    existing_pid="$(read_pid)"
    if launch_is_running "$existing_pid"; then
      printf 'NUC race stack is already running (pid=%s).\n' "$existing_pid"
      exit 0
    fi

    enable_continuous_gate_trajectory="${NUC_ENABLE_CONTINUOUS_GATE_TRAJECTORY:-false}"
    case "$enable_continuous_gate_trajectory" in
      true|false) ;;
      *)
        printf 'NUC_ENABLE_CONTINUOUS_GATE_TRAJECTORY must be true or false.\n' >&2
        exit 2
        ;;
    esac
    launch_command="$source_chain && exec ros2 launch racing_bringup gate_alignment.launch.py gate_count:=4 enable_circle_detection:=true enable_continuous_gate_trajectory:=$enable_continuous_gate_trajectory gate_search_full_rotation:=false gate_search_yaw_amplitude_rad:=0.0 post_gate_local_search_amplitude_rad:=0.0"
    printf -v quoted_launch '%q' "$launch_command"
    start_command="mkdir -p '$log_dir' '$(dirname -- "$pid_file")'; timestamp=\$(date +%Y%m%d_%H%M%S); log='$log_dir'/nuc_race_\${timestamp}.log; nohup setsid bash -lc $quoted_launch >\"\$log\" 2>&1 & pid=\$!; printf '%s\\n' \"\$pid\" >'$pid_file'; printf 'pid=%s log=%s\\n' \"\$pid\" \"\$log\""
    in_container "$start_command"
    ;;

  status)
    check_runtime
    current_pid="$(read_pid)"
    if launch_is_running "$current_pid"; then
      printf 'launch: running (pid=%s)\n' "$current_pid"
    else
      printf '%s\n' 'launch: stopped'
    fi
    printf 'mission_state: %s\n' "$(mission_state 2>/dev/null || printf unavailable)"
    printf '%s\n' 'vio:'
    topic_once /uav/vio_sanity_ok 2>/dev/null || printf '%s\n' 'unavailable'
    printf '%s\n' 'px4:'
    vehicle_status 2>/dev/null | sed -n \
      -e '/^arming_state:/p' \
      -e '/^failsafe:/p' \
      -e '/^gcs_connection_lost:/p' \
      -e '/^pre_flight_checks_pass:/p' || printf '%s\n' 'unavailable'
    ;;

  trigger)
    check_runtime
    state="$(mission_state)"
    [[ "$state" == "standby" ]] || {
      printf 'Mission trigger refused: state=%s, expected standby.\n' "${state:-unavailable}" >&2
      exit 4
    }

    vio="$(topic_once /uav/vio_sanity_ok)"
    grep -q '^data: true$' <<<"$vio" || {
      printf '%s\n' 'Mission trigger refused: VIO sanity is not true.' >&2
      exit 4
    }

    status_text="$(vehicle_status)"
    preflight="$(field_value pre_flight_checks_pass <<<"$status_text")"
    failsafe="$(field_value failsafe <<<"$status_text")"
    [[ "$preflight" == "true" ]] || {
      printf 'Mission trigger refused: pre_flight_checks_pass=%s.\n' "${preflight:-unavailable}" >&2
      exit 4
    }
    [[ "$failsafe" == "false" ]] || {
      printf 'Mission trigger refused: failsafe=%s.\n' "${failsafe:-unavailable}" >&2
      exit 4
    }
    failsafe_flags="$(topic_once /fmu/out/failsafe_flags)"
    manual_lost="$(field_value manual_control_signal_lost <<<"$failsafe_flags")"
    [[ "$manual_lost" == "false" ]] || {
      printf 'Mission trigger refused: manual_control_signal_lost=%s.\n' \
        "${manual_lost:-unavailable}" >&2
      exit 4
    }

    in_container "$source_chain && ros2 service call /offboard_mission/start std_srvs/srv/Trigger '{}'"
    ;;

  stop)
    current_pid="$(read_pid)"
    if ! launch_is_running "$current_pid"; then
      if [[ "$current_pid" =~ ^[0-9]+$ ]]; then
        in_container "rm -f '$pid_file'"
        printf 'Removed stale NUC race PID file (pid=%s).\n' "$current_pid"
      fi
      printf '%s\n' 'NUC race stack is already stopped.'
      exit 0
    fi

    # Abort is attempted before any process action. Killing Offboard while armed
    # is unsafe, so the launch remains alive until PX4 reports disarmed.
    in_container "$source_chain && timeout 6 ros2 service call /offboard_mission/abort std_srvs/srv/Trigger '{}'" \
      >/dev/null 2>&1 || true
    status_text="$(vehicle_status 2>/dev/null || true)"
    arming_state="$(field_value arming_state <<<"$status_text")"
    if [[ -z "$arming_state" ]]; then
      printf '%s\n' '已请求任务中止，但无法确认飞控已上锁；拒绝终止进程。' >&2
      exit 5
    fi
    if [[ "$arming_state" != "1" ]]; then
      printf '已请求任务中止，但飞控仍处于解锁状态（arming_state=%s）；为避免失去 Offboard 控制，拒绝终止进程。\n' \
        "$arming_state" >&2
      exit 5
    fi

    if ! in_container "/bin/kill -INT -- -'$current_pid'"; then
      printf '无法向飞行栈进程组发送停止信号（pgid=%s）；保留 PID 文件。\n' \
        "$current_pid" >&2
      exit 5
    fi
    if ! in_container \
      "for _ in \$(seq 1 200); do if ! kill -0 '$current_pid' 2>/dev/null; then exit 0; fi; sleep 0.1; done; exit 1"; then
      printf '飞行栈进程组未在 20 秒内退出（pgid=%s）；保留 PID 文件以便继续处理。\n' \
        "$current_pid" >&2
      exit 5
    fi
    in_container "rm -f '$pid_file'"
    printf 'Stopped NUC race stack (pid=%s).\n' "$current_pid"
    ;;
esac
