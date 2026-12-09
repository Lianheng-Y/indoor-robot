# ROS 2 室内移动机器人

差速室内移动机器人工作空间，包含 Gazebo 仿真、Nav2 导航、航点任务、MuJoCo 可视化和真实底盘接口。统一启动入口为 `robot_bringup/robot.launch.py`。

## 快速开始

推荐环境为 Ubuntu 22.04 和 ROS 2 Humble。运行启动脚本会自动加载 ROS 环境、构建工作空间并启动默认 `full` 仿真：

```bash
./build.sh
```

脚本优先使用当前终端的 ROS 2 发行版；新终端会自动识别 `/opt/ros` 下唯一安装的发行版（例如 Lyrical）。若安装了多个发行版，请先 `source /opt/ros/<distro>/setup.bash` 再运行脚本。系统依赖用 rosdep 安装一次即可：

```bash
rosdep install --from-paths src --ignore-src -r -y
```

其他模式用 `-m light | nav | real` 切换，详见[运行模式](#运行模式)。默认模式启动 Gazebo 物理仿真、Nav2、任务节点和 MuJoCo 窗口。Gazebo 默认无 GUI，MuJoCo 默认开启。默认不会自动巡航或启动键盘遥控。没有 MuJoCo 依赖时，可运行 `./build.sh mujoco:=false`。`-m` 之外的参数会透传给 launch。

## 新终端加载环境

`./build.sh` 只在启动它的那个终端里加载 ROS 和工作空间。另开终端执行 `ros2 action`、`ros2 topic`、`ros2 run` 等命令前，先加载：

```bash
source /opt/ros/lyrical/setup.bash
source ~/文档/indoor-robot/install/setup.bash
```

第一行换成实际安装的发行版（例如 Humble）。否则 `ros2 action send_goal` 会报 `The passed action type is invalid`。不想每次手敲可以把这两行加进 `~/.bashrc`。

## 运行模式

| 模式 | 底盘与导航 | 用途 |
| --- | --- | --- |
| `full`（默认） | Gazebo 物理仿真 + Nav2 | 完整仿真，使用 Gazebo 雷达 |
| `light` | 运动学底盘 + 点到点控制 | 轻量控制测试，不启动 Nav2 |
| `nav` | 运动学底盘 + Nav2 | 需要外部提供 `/scan` |
| `real` | `ros2_control` 真实底盘 | 对接串口或 CAN 硬件 |

```bash
./build.sh -m light
./build.sh -m nav
./build.sh -m real
```

Nav2 默认使用示例地图 `src/robot_bringup/maps/demo_map.yaml`。切换地图：

```bash
./build.sh -m nav map:=/absolute/path/to/map.yaml
```

真实底盘需要提供实现 `hardware_interface::SystemInterface` 的插件。下面的插件名是占位示例：

```bash
./build.sh -m real \
  hardware_plugin:=your_hardware_package/SerialCanHardware \
  transport:=serial serial_port:=/dev/ttyUSB0 baud_rate:=115200 \
  encoder_cpr:=4096 gear_ratio:=30.0
```

未指定 `hardware_plugin` 时使用 `mock_components/GenericSystem`，仅用于验证控制器配置，不能驱动电机。使用真实底盘时，可通过 `nav:=true` 同时启动 Nav2。

## 导航与任务

在 `full`、`nav` 或 `real nav:=true` 模式下，通过项目 action 发送单点目标。目标坐标使用 `odom` 坐标系：

```bash
ros2 action send_goal /navigate_to_pose_robot robot_interfaces/action/NavigateToPose \
  "{target_pose: {header: {frame_id: odom}, pose: {position: {x: 1.0, y: 0.5}, orientation: {w: 1.0}}}}"
```

也可以直接调用 Nav2 action，目标坐标使用 `map` 坐标系：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0}, orientation: {w: 1.0}}}}"
```

`light` 模式由项目点控制器提供 `/navigate_to_pose`：

```bash
ros2 action send_goal /navigate_to_pose robot_interfaces/action/NavigateToPose \
  "{target_pose: {header: {frame_id: odom}, pose: {position: {x: 1.0, y: 0.5}, orientation: {w: 1.0}}}}"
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
ros2 launch robot_bringup robot.launch.py auto_start:=true
```

## 可视化与遥控

- MuJoCo 默认开启，关闭时传入 `mujoco:=false`。
- Gazebo 默认无 GUI，传入 `gz_gui:=true` 可打开 Gazebo 窗口。
- RViz 默认关闭，传入 `rviz:=true` 启动；也可单独运行 `rviz2 -d src/robot_bringup/config/rviz/default.rviz`。
- 键盘遥控推荐使用 `light` 模式。先在一个终端启动底盘，再在另一个终端运行遥控节点：

  ```bash
  ./build.sh -m light
  ros2 run robot_bringup wasd_teleop
  ```

  键盘焦点需要保持在运行 `wasd_teleop` 的终端。按住 WASD 或方向键移动，松开后约 0.5 秒自动停车，空格急停，Shift 加速。`full` 和 `nav` 模式包含 Nav2 速度链，可能有其他节点同时发布速度命令，不适合直接进行手动遥控。传入 `teleop:=true` 会通过 xterm 启动遥控节点。

## 常用接口

| 名称 | 类型 | 说明 |
| --- | --- | --- |
| `/navigate_to_pose_robot` | `robot_interfaces/action/NavigateToPose` | 项目 action，由 `nav2_pose_bridge` 转发给 Nav2 |
| `/navigate_to_pose` | Nav2 或项目 action | `full`/`nav` 下为 Nav2 action；`light` 下为项目点控制 action |
| `/navigate_waypoints` | `robot_interfaces/action/NavigateWaypoints` | 多航点导航任务 |
| `/task_command` | `std_msgs/msg/String` | 任务命令 |
| `/task_status` | `std_msgs/msg/String` | 当前任务状态 |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 底盘速度命令 |
| `/cmd_vel_safe` | `geometry_msgs/msg/Twist` | 安全限幅后的速度命令 |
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

如果 action 返回 `ABORTED`，检查 `nav2_pose_bridge`、`planner_server`、`controller_server`、`bt_navigator` 和 costmap 日志。发送目标前，确认当前模式对应的 action server 已启动：

```bash
ros2 action list -t
```

ROS 2 当前终端需要 source 工作空间环境：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```
