#!/usr/bin/env bash
set -euo pipefail

require_source_directory() {
  local variable_name="$1"
  local value="${!variable_name:-}"
  if [[ -z "$value" ]]; then
    printf '%s must name the source checkout used for flight.\n' \
      "$variable_name" >&2
    exit 2
  fi
  if [[ ! -d "$value" ]]; then
    printf '%s does not exist: %s\n' "$variable_name" "$value" >&2
    exit 2
  fi
}

redact_remote_credentials() {
  local url="$1"
  local scheme remainder
  if [[ "$url" == *"://"*"@"* ]]; then
    scheme="${url%%://*}://"
    remainder="${url#*://}"
    printf '%s<redacted>@%s\n' "$scheme" "${remainder#*@}"
    return
  fi
  printf '%s\n' "$url"
}

capture_component() {
  local component="$1"
  local ros_package="$2"
  local source_dir="$3"
  local ros_prefix repository raw_repository commit worktree_status

  ros_prefix="$(ros2 pkg prefix "$ros_package")"
  raw_repository="$(git -C "$source_dir" remote get-url origin)"
  repository="$(redact_remote_credentials "$raw_repository")"
  commit="$(git -C "$source_dir" rev-parse HEAD)"
  worktree_status="$(git -C "$source_dir" status --porcelain)"

  printf '%s\n' '-'
  printf '  component: %s\n' "$component"
  printf '  ros_package: %s\n' "$ros_package"
  printf '  ros_prefix: %s\n' "$ros_prefix"
  printf '  source_dir: %s\n' "$source_dir"
  printf '  repository: %s\n' "$repository"
  printf '  commit: %s\n' "$commit"
  if [[ -n "$worktree_status" ]]; then
    printf '%s\n' '  clean: false'
    printf '%s source checkout is dirty; preserve and review its patch before freezing.\n' \
      "$component" >&2
    return 4
  fi
  printf '%s\n' '  clean: true'
}

require_source_directory OPENVINS_SOURCE_DIR
require_source_directory UAV_CONTROLLER_SOURCE_DIR

command -v ros2 >/dev/null || {
  printf '%s\n' 'ros2 is unavailable; source the flight underlay first.' >&2
  exit 2
}
command -v git >/dev/null || {
  printf '%s\n' 'git is unavailable.' >&2
  exit 2
}

printf '%s\n' 'runtime_dependencies:'
dirty=false
capture_component OpenVINS ov_msckf "$OPENVINS_SOURCE_DIR" || {
  status=$?
  [[ "$status" -eq 4 ]] || exit "$status"
  dirty=true
}
capture_component uav_controller uav_controller "$UAV_CONTROLLER_SOURCE_DIR" || {
  status=$?
  [[ "$status" -eq 4 ]] || exit "$status"
  dirty=true
}

if [[ "$dirty" == true ]]; then
  exit 4
fi
