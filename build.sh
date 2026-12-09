#!/usr/bin/env bash

set -e

usage() {
  cat <<'EOF'
Usage: ./build.sh [-m MODE] [launch args...]

Modes: full (default), light, nav, real

Examples:
  ./build.sh
  ./build.sh -m light
  ./build.sh -m nav
  ./build.sh -m full mujoco:=false
EOF
}

mode="full"
while getopts ":m:h" option; do
  case "$option" in
    m) mode="$OPTARG" ;;
    h)
      usage
      exit 0
      ;;
    :)
      printf 'Option -%s requires an argument.\n' "$OPTARG" >&2
      usage >&2
      exit 2
      ;;
    \?)
      printf 'Unknown option: -%s\n' "$OPTARG" >&2
      usage >&2
      exit 2
      ;;
  esac
done
shift "$((OPTIND - 1))"

case "$mode" in
  full|light|nav|real) ;;
  *)
    printf 'Invalid mode: %s\n' "$mode" >&2
    usage >&2
    exit 2
    ;;
esac

workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$workspace_dir"

if [[ -n "${ROS_DISTRO:-}" ]]; then
  source "/opt/ros/${ROS_DISTRO}/setup.bash"
else
  shopt -s nullglob
  ros_setups=(/opt/ros/*/setup.bash)
  shopt -u nullglob
  if (( ${#ros_setups[@]} == 1 )); then
    source "${ros_setups[0]}"
  else
    printf 'Source /opt/ros/<distro>/setup.bash first, then re-run this script.\n' >&2
    exit 1
  fi
fi

colcon build --symlink-install
source install/setup.bash
exec ros2 launch robot_bringup robot.launch.py "mode:=$mode" "$@"
