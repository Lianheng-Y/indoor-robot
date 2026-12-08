#!/usr/bin/env bash

set -e

workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
mode="full"
interactive=false

usage() {
  cat <<'EOF'
Usage: ./build.sh [-v] [-m MODE]

Options:
  -v          Prompt for the run mode
  -m MODE     Select full, light, nav, or real
  -h          Show this help
EOF
}

valid_mode() {
  case "$1" in
    full|light|nav|real) return 0 ;;
    *) return 1 ;;
  esac
}

while getopts ":vm:h" option; do
  case "$option" in
    v) interactive=true ;;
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

if (( $# > 0 )); then
  printf 'Unexpected argument: %s\n' "$1" >&2
  usage >&2
  exit 2
fi

if [[ "$interactive" == true ]]; then
  printf 'Select run mode (full/light/nav/real) [full]: '
  if ! IFS= read -r selected_mode; then
    printf '\nNo mode was entered.\n' >&2
    exit 2
  fi
  if [[ -n "$selected_mode" ]]; then
    mode="$selected_mode"
  fi
fi

if ! valid_mode "$mode"; then
  printf 'Invalid mode: %s. Choose full, light, nav, or real.\n' "$mode" >&2
  exit 2
fi

cd "$workspace_dir"
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
python3 -m pip install --user mujoco glfw
colcon build --symlink-install
source install/setup.bash
exec ros2 launch robot_bringup robot.launch.py "mode:=$mode"
