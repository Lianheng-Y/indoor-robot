# ROS 2 室内自主移动机器人

这是一个基于 ROS 2 的差速室内移动机器人工作空间，提供四种运行模式：

- **轻量点控制**：运动学底盘、点到点控制和多点巡航。
- **Nav2 导航**：地图、AMCL、全局规划和局部控制。
- **Gazebo Sim**：带碰撞、摩擦、LiDAR 和 IMU 的物理仿真。
- **真实底盘**：通过 `ros2_control` 对接串口或 CAN 硬件。

轻量点控制、Nav2 和真实底盘模式默认打开 MuJoCo 场景窗口。Gazebo 模式使用 Gazebo GUI，并可选启动 RViz。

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

### 轻量点控制

```bash
ros2 launch robot_bringup simulation.launch.py
```

启动时关闭 MuJoCo，或自动开始配置的巡航：

```bash
ros2 launch robot_bringup simulation.launch.py mujoco:=false
ros2 launch robot_bringup simulation.launch.py auto_start:=true
```

发送单点目标：

```bash
ros2 action send_goal /navigate_to_pose robot_interfaces/action/NavigateToPose \
  "{target_pose: {header: {frame_id: odom}, pose: {position: {x: 1.0, y: 0.5}, orientation: {w: 1.0}}}}"
```

控制任务并查看状态：

```bash
ros2 topic pub --once /task_command std_msgs/msg/String "{data: patrol}"
ros2 topic echo /task_status
ros2 topic echo /odom
```

任务命令包括 `patrol`、`pause`、`resume`、`home` 和 `stop`。键盘遥控可运行 `ros2 run robot_bringup wasd_teleop`。

### Nav2

Nav2 需要 `/scan` 雷达数据。轻量运动学底盘只发布 `/odom`，不会生成障碍物扫描。

```bash
ros2 launch robot_bringup navigation.launch.py
```

使用其他地图：

```bash
ros2 launch robot_bringup navigation.launch.py \
  map:=/absolute/path/to/map.yaml
```

初始位姿和目标可通过 `/initialpose` 与 `nav2_msgs/action/NavigateToPose` 下发，也可以另开终端启动 RViz：

```bash
rviz2 -d src/robot_bringup/config/rviz/default.rviz
```

### Gazebo Sim

```bash
ros2 launch robot_bringup gazebo.launch.py
```

关闭 RViz：

```bash
ros2 launch robot_bringup gazebo.launch.py rviz:=false
```

### 真实底盘

真实硬件插件必须实现 `hardware_interface::SystemInterface`。启动示例：

```bash
ros2 launch robot_bringup real_robot.launch.py \
  hardware_plugin:=your_hardware_package/SerialCanHardware \
  transport:=serial serial_port:=/dev/ttyUSB0 baud_rate:=115200 \
  encoder_cpr:=4096 gear_ratio:=30.0
```

不传 `hardware_plugin` 时使用 `mock_components/GenericSystem`，只能用于验证控制器配置，不能驱动真实电机。

## 常用接口

| 接口 | 类型 | 说明 |
| --- | --- | --- |
| `/task_command` | `std_msgs/msg/String` | `patrol`、`pause`、`resume`、`home`、`stop` |
| `/task_status` | `std_msgs/msg/String` | 当前任务状态 |
| `/navigate_to_pose` | Action | 轻量模式使用 `robot_interfaces/action/NavigateToPose`，Nav2 使用 `nav2_msgs/action/NavigateToPose` |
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
| `robot_bringup` | Launch、参数、地图和 MuJoCo 展示 |

## 配置与注意事项

- 机器人和任务参数位于 `src/robot_bringup/config/robot.yaml`。
- Nav2 参数位于 `src/robot_bringup/config/nav2_params.yaml`，控制器参数位于 `ros2_control.yaml`。
- 不要同时启动 `simulation.launch.py` 和 Nav2，它们会重复发布 `map -> odom`。
- Gazebo 和真实底盘模式不要启动 `base_driver_node`，否则会产生重复的里程计和速度消费者。
- 修改巡航点时，`waypoint_x` 和 `waypoint_y` 的长度必须相同且不能为空。
