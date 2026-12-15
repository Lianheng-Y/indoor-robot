#!/usr/bin/env bash

set -e

usage() {
  cat <<'EOF'
Usage: ./build.sh [-v] [launch args...]

Build the workspace and start the simulation with RViz and keyboard teleop on, MuJoCo off.
  -v  Show original build and launch output.

Examples:
  ./build.sh
  ./build.sh teleop:=false
  ./build.sh rviz:=false mujoco:=true
  ./build.sh map:=/absolute/path/to/map.yaml
EOF
}

verbose=false
while getopts ":hv" option; do
  case "$option" in
    h)
      usage
      exit 0
      ;;
    v) verbose=true ;;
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

if $verbose; then
  colcon build --symlink-install
else
  printf '[构建] 正在构建工作空间...\n'
  colcon build --symlink-install --event-handlers console_start_end- status- terminal_title- summary-
fi
source install/setup.bash

# Ctrl+C 只杀 launch 包装进程，gz-sim-main 会被 systemd 收养并继续发 /clock 和 /tf，
# 下次启动会 TF_OLD_DATA 刷屏。启动前先清掉本项目的残留仿真器。
pkill -f 'gz-sim-main.*indoor_world' 2>/dev/null || true

# 局域网里有真机在发 FAST-LIO / RTK，SUBNET 发现会把两套系统混在一起
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

if ! $verbose; then
  printf '[启动] 等待各模块就绪，按 Ctrl+C 停止仿真。\n'
  exec > >(python3 -u src/robot_bringup/scripts/launch_output.py) 2>&1
fi
launch=(ros2 launch robot_bringup robot.launch.py rviz:=true mujoco:=false teleop:=true)
if [[ "$ROS_DISTRO" == lyrical ]]; then
  exec python3 -u src/robot_bringup/scripts/run_simulation.py "${launch[@]}" "$@"
fi
exec "${launch[@]}" "$@"
