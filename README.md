# ROS 2 室内自主移动机器人

这是一个基于 ROS 2 的差速室内移动机器人工作空间。唯一入口是 `robot.launch.py`，默认拉起最全的组合（Gazebo 物理 + Nav2 + 任务 + MuJoCo），也可用 `mode` 切换：

- **full（默认）**：Gazebo 物理、Nav2、任务、MuJoCo 展示。
- **light**：运动学底盘、点到点控制、多点巡航、MuJoCo。
- **nav**：运动学底盘 + Nav2 + MuJoCo（无 `/scan`，Nav2 需要真实雷达）。
- **real**：`ros2_control` 对接串口或 CAN 硬件 + MuJoCo。

## 环境与构建

推荐环境为 Ubuntu 22.04、ROS 2 Humble。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
python3 -m pip install --user mujoco glfw  # MuJoCo 展示需要
colcon build --symlink-install
source install/setup.bash
```

没有 MuJoCo 依赖时，可以关闭展示窗口：`mujoco:=false`。Gazebo 模式需要另外安装 `ros_gz_sim` 和 `ros_gz_bridge`。

运行测试：

```bash
colcon test --event-handlers console_direct+
colcon test-result --all --verbose
```

## 运行

### full（默认）：Gazebo + Nav2 + 任务 + MuJoCo

```bash
ros2 launch robot_bringup robot.launch.py
```

Gazebo 默认无 GUI（`gz_gui:=true` 打开），MuJoCo 是 3D 窗口。自动开始三点巡航：

```bash
ros2 launch robot_bringup robot.launch.py auto_start:=true
```

发送单点目标（经 `nav2_pose_bridge` 转给 Nav2）：

```bash
ros2 action send_goal /navigate_to_pose_robot robot_interfaces/action/NavigateToPose \
  "{target_pose: {header: {frame_id: odom}, pose: {position: {x: 1.0, y: 0.5}, orientation: {w: 1.0}}}}"
```

或直接调 Nav2：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0}, orientation: {w: 1.0}}}}"
```

任务与状态：

```bash
ros2 topic pub --once /task_command std_msgs/msg/String "{data: patrol}"
ros2 topic echo /task_status
ros2 topic echo /odom
```

任务命令包括 `patrol`、`pause`、`resume`、`home` 和 `stop`。

### light：轻量点控制

```bash
ros2 launch robot_bringup robot.launch.py mode:=light
```

发送单点目标：

```bash
ros2 action send_goal /navigate_to_pose robot_interfaces/action/NavigateToPose \
  "{target_pose: {header: {frame_id: odom}, pose: {position: {x: 1.0, y: 0.5}, orientation: {w: 1.0}}}}"
```

### nav：运动学 + Nav2

Nav2 需要 `/scan` 雷达数据。运动学底盘只发布 `/odom`，不会生成障碍物扫描。

```bash
ros2 launch robot_bringup robot.launch.py mode:=nav
ros2 launch robot_bringup robot.launch.py mode:=nav map:=/absolute/path/to/map.yaml
```

### real：真实底盘

真实硬件插件必须实现 `hardware_interface::SystemInterface`。

```bash
ros2 launch robot_bringup robot.launch.py mode:=real \
  hardware_plugin:=your_hardware_package/SerialCanHardware \
  transport:=serial serial_port:=/dev/ttyUSB0 baud_rate:=115200 \
  encoder_cpr:=4096 gear_ratio:=30.0
```

不传 `hardware_plugin` 时使用 `mock_components/GenericSystem`，只能用于验证控制器配置，不能驱动真实电机。`nav:=true` 在真实底盘上加 Nav2。

### 展示与遥控

- MuJoCo 默认开启（`mujoco:=false` 关闭）。
- RViz 默认关闭，调试 costmap 时 `rviz:=true` 或另开 `rviz2 -d src/robot_bringup/config/rviz/default.rviz`。
- WASD 遥控需在真实终端运行：`ros2 run robot_bringup wasd_teleop`（W 前 S 后 A 左 D 右，Shift 冲刺、空格急停）。`teleop:=true` 会用 xterm 拉起。

## 常用接口

| 接口 | 类型 | 说明 |
| --- | --- | --- |
| `/task_command` | `std_msgs/msg/String` | `patrol`、`pause`、`resume`、`home`、`stop` |
| `/task_status` | `std_msgs/msg/String` | 当前任务状态 |
| `/navigate_to_pose` | Action | Nav2：`nav2_msgs/action/NavigateToPose`；light 模式：`robot_interfaces/action/NavigateToPose` |
| `/navigate_to_pose_robot` | Action | full/nav 模式下 task_manager/goal_relay 的项目 action，由 `nav2_pose_bridge` 转发到 Nav2 |
| `/navigate_waypoints` | Action | 多点巡航任务 |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 速度命令输入 |
| `/cmd_vel_safe` | `geometry_msgs/msg/Twist` | 限速和超时处理后的命令 |
| `/odom` | `nav_msgs/msg/Odometry` | 机器人里程计 |
| `/scan` | `sensor_msgs/msg/LaserScan` | Nav2 雷达输入 |

## 包结构

| 包 | 职责 |
| --- | --- |
| `robot_interfaces` | Action 定义 |
| `robot_base_driver` | 速度安全层和开发用运动学底盘 |
| `robot_navigation` | 里程计反馈点控制器 |
| `robot_tasks` | 巡航、返航和多航点任务状态机 |
| `robot_description` | Xacro、传感器模型和 Gazebo 世界 |
| `robot_bringup` | 统一 launch、参数、地图、MuJoCo 展示和 Nav2 action 桥 |

## 配置与注意事项

- 机器人和任务参数位于 `src/robot_bringup/config/robot.yaml`。
- Nav2 参数位于 `src/robot_bringup/config/nav2_params.yaml`，控制器参数位于 `ros2_control.yaml`。
- 不要在 full 模式启动 `base_driver_node` 或 `point_controller_node`：会和 Gazebo/Nav2 产生重复的 `/odom` 和 `/cmd_vel`。
- 不要在 light 模式加 Nav2：静态 `map -> odom` 会与 AMCL 冲突。
- 修改巡航点时，`waypoint_x` 和 `waypoint_y` 的长度必须相同且不能为空。
