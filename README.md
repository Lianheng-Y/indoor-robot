# ROS 2 室内移动机器人

差速室内移动机器人工作空间，包含 Gazebo 仿真、Nav2 导航、航点任务和 MuJoCo 可视化。统一启动入口为 `robot_bringup/robot.launch.py`。

## 快速开始

推荐环境为 Ubuntu 22.04 和 ROS 2 Humble。运行启动脚本会自动加载 ROS 环境、构建工作空间并启动 Gazebo + Nav2 仿真：

```bash
./build.sh
```

脚本优先使用当前终端的 ROS 2 发行版；新终端会自动识别 `/opt/ros` 下唯一安装的发行版（例如 Lyrical）。若安装了多个发行版，请先 `source /opt/ros/<distro>/setup.bash` 再运行脚本。系统依赖用 rosdep 安装一次即可：

```bash
rosdep install --from-paths src --ignore-src -r -y
```

启动内容：Gazebo 物理仿真、Nav2、任务节点和 MuJoCo 窗口。Gazebo 默认无 GUI，MuJoCo 默认开启。默认不会自动巡航或启动键盘遥控。没有 MuJoCo 依赖时，可运行 `./build.sh mujoco:=false`。除 `./build.sh` 自身选项外的参数都会透传给 launch。

## 新终端加载环境

`./build.sh` 只在启动它的那个终端里加载 ROS 和工作空间。另开终端执行 `ros2 action`、`ros2 topic`、`ros2 run` 等命令前，先加载：

```bash
source /opt/ros/lyrical/setup.bash
source ~/文档/indoor-robot/install/setup.bash
```

第一行换成实际安装的发行版（例如 Humble）。否则 `ros2 action send_goal` 会报 `The passed action type is invalid`。不想每次手敲可以把这两行加进 `~/.bashrc`。

## 地图与参数

Nav2 默认使用示例地图 `src/robot_bringup/maps/demo_map.yaml`。切换地图：

```bash
./build.sh map:=/absolute/path/to/map.yaml
```

常用 launch 参数：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `mujoco` | `true` | 是否启动 MuJoCo 可视化 |
| `gz_gui` | `false` | 是否打开 Gazebo 窗口 |
| `rviz` | `false` | 是否启动 RViz |
| `auto_start` | `false` | 启动后自动开始三点巡航 |
| `teleop` | `false` | 用 xterm 拉起 WASD 遥控 |
| `map` | 示例地图 | Nav2 静态地图 |

## 导航与任务

通过项目 action 发送单点目标，目标坐标使用 `odom` 坐标系：

```bash
ros2 action send_goal /navigate_to_pose_robot robot_interfaces/action/NavigateToPose \
  "{target_pose: {header: {frame_id: odom}, pose: {position: {x: 1.0, y: 0.5}, orientation: {w: 1.0}}}}"
```

也可以直接调用 Nav2 action，目标坐标使用 `map` 坐标系：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0}, orientation: {w: 1.0}}}}"
```

任务管理器支持巡航、暂停、继续、返航和停止：

```bash
ros2 topic pub --once /task_command std_msgs/msg/String "{data: patrol}"
ros2 topic pub --once /task_command std_msgs/msg/String "{data: pause}"
ros2 topic pub --once /task_command std_msgs/msg/String "{data: resume}"
ros2 topic pub --once /task_command std_msgs/msg/String "{data: home}"
ros2 topic pub --once /task_command std_msgs/msg/String "{data: stop}"
ros2 topic echo /task_status
```

启动时自动开始三点巡航：

```bash
./build.sh auto_start:=true
```

## 可视化与遥控

- Gazebo 底盘接收 `/cmd_vel_safe`。Nav2 与手动控制发布的 `/cmd_vel` 经激光和本地代价地图安全检查。前进或倒退方向的激光距离小于等于 0.32 m、代价地图中机器人前后 0.32 m 范围内有障碍时，底盘会停车；近距离有障碍时也会拦截原地转向。激光数据超时会阻止底盘移动。参数位于 `src/robot_bringup/config/robot.yaml` 的 `velocity_safety` 下。
- RViz 与 MuJoCo 根据 Gazebo 的位姿显示机器人。激光停障会在墙前留出距离，MuJoCo 当前使用跟随里程计的被动显示模式。
- MuJoCo 默认开启，关闭时传入 `mujoco:=false`。
- Gazebo 默认无 GUI，传入 `gz_gui:=true` 可打开 Gazebo 窗口。
- RViz 默认关闭，传入 `rviz:=true` 启动；也可单独运行 `rviz2 -d src/robot_bringup/config/rviz/default.rviz`。
- 键盘遥控默认关闭。Nav2 占用 `/cmd_vel`，手动遥控会和导航抢速度命令，仅在停掉导航或调试时使用。传入 `teleop:=true` 会通过 xterm 启动；也可另开终端运行 `ros2 run robot_bringup wasd_teleop`。按住 WASD 或方向键移动，松开后约 0.5 秒自动停车，空格急停，Shift 加速。

## 常用接口

| 名称 | 类型 | 说明 |
| --- | --- | --- |
| `/navigate_to_pose_robot` | `robot_interfaces/action/NavigateToPose` | 项目 action，由 `nav2_pose_bridge` 转发给 Nav2 |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Nav2 原生 action，目标在 `map` 坐标系 |
| `/navigate_waypoints` | `robot_interfaces/action/NavigateWaypoints` | 多航点导航任务 |
| `/task_command` | `std_msgs/msg/String` | 任务命令 |
| `/task_status` | `std_msgs/msg/String` | 当前任务状态 |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 底盘速度命令 |
| `/cmd_vel_safe` | `geometry_msgs/msg/Twist` | 激光安全节点输出，供 Gazebo 差速驱动使用 |
| `/odom` | `nav_msgs/msg/Odometry` | 里程计 |
| `/scan` | `sensor_msgs/msg/LaserScan` | Nav2 障碍物扫描输入 |

查看 action 名称和类型：

```bash
ros2 action list -t
```

查看速度命令和里程计：

```bash
ros2 topic echo /cmd_vel
ros2 topic echo /odom --once
ros2 topic hz /odom
```

`/odom` 会持续发布，因此不带 `--once` 的 `ros2 topic echo /odom` 会不断输出。

## 配置与开发

- `src/robot_bringup/config/robot.yaml`：底盘、点控制器和任务参数。
- `src/robot_bringup/config/nav2_params.yaml`：Nav2、代价地图和速度链参数。
- `src/robot_bringup/config/ros2_control.yaml`：控制器管理器和差速控制器参数。
- `src/robot_description/urdf/`：机器人 Xacro、传感器和 Gazebo 插件。
- `src/robot_description/worlds/`：Gazebo 与 MuJoCo 场景。

修改巡航点时，`waypoint_x` 和 `waypoint_y` 必须非空且长度相同。修改机器人轮径或轮距时，同步检查 MuJoCo 和 `ros2_control` 的参数。

构建和运行测试：

```bash
colcon build --symlink-install
colcon test --event-handlers console_direct+
colcon test-result --all --verbose
```

## 故障排查

查找最近一次启动的 ROS 日志：

```bash
RUN_LOG_DIR=$(readlink -f ~/.ros/log/latest)
rg -n -i "error|exception|failed|aborted|warn" "$RUN_LOG_DIR"
```

如果 action 返回 `ABORTED`，检查 `nav2_pose_bridge`、`planner_server`、`controller_server`、`bt_navigator` 和 costmap 日志。发送目标前，确认 action server 已启动：

```bash
ros2 action list -t
```

ROS 2 当前终端需要 source 工作空间环境：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```
