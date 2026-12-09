#!/usr/bin/env bash

set -e

usage() {
  cat <<'EOF'
Usage: ./build.sh [launch args...]

Build the workspace and start the default full simulation.

Examples:
  ./build.sh
  ./build.sh mujoco:=false
  ./build.sh map:=/absolute/path/to/map.yaml
EOF
}

while getopts ":h" option; do
  case "$option" in
    h)
      usage
      exit 0
      ;;
    \?)
      printf 'Unknown option: -%s\n' "$OPTARG" >&2
      usage >&2
      exit 2
      ;;
  esac
done
shift "$((OPTIND - 1))"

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
exec ros2 launch robot_bringup robot.launch.py "$@"
