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

`./build.sh` 默认启动 Gazebo 物理仿真、Nav2、任务节点、RViz 和键盘遥控终端。Gazebo 默认无 GUI，MuJoCo 和自动巡航默认关闭。除 `./build.sh` 自身选项外的参数都会透传给 launch，可覆盖脚本默认值。

终端默认精简显示构建进度、启动状态、告警和错误。排查问题时用 `./build.sh -v` 查看原始输出，建图时用 `./build.sh -v mapping:=true`。

## 新终端加载环境

`./build.sh` 只在启动它的那个终端里加载 ROS 和工作空间。另开终端执行 `ros2 action`、`ros2 topic`、`ros2 run` 等命令前，先加载：

```bash
source /opt/ros/lyrical/setup.bash
source ~/文档/indoor-robot/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

第一行换成实际安装的发行版（例如 Humble）。请保持新终端与 `build.sh` 的 ROS 发现范围一致。

## 地图与参数

默认室内场景为 16 × 16 m，保留客厅、厨房、卧室和书房。三个房门的净宽均为 2.4 m，家具周围的主要通行路线按机器人中心距障碍至少 0.75 m 检查，给车身和车轮转动留出余量。家具之间用于摆放的细小缝隙不作为通行路线。

场景源文件为 `src/robot_bringup/scripts/indoor_scene.py`，Gazebo、MuJoCo、RViz 环境和默认静态地图使用同一套几何数据。修改布局后可在项目根目录重新生成文件。

```bash
python3 src/robot_bringup/scripts/indoor_scene.py --write-sdf
python3 src/robot_bringup/scripts/indoor_scene.py --write-mjcf
python3 src/robot_bringup/scripts/indoor_scene.py --write-map
```

布局变更后需重启仿真。以前保存的 SLAM 地图对应旧场景，需要重新建图，或使用本次生成的默认静态地图。

Nav2 默认使用示例地图 `src/robot_bringup/maps/demo_map.yaml`。切换地图：

```bash
./build.sh map:=/absolute/path/to/map.yaml
```

`./build.sh` 的常用 launch 参数如下。直接运行 `ros2 launch robot_bringup robot.launch.py` 时，RViz 和键盘遥控默认关闭，MuJoCo 默认开启。

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `mujoco` | `false` | 是否启动 MuJoCo 可视化 |
| `gz_gui` | `false` | 是否打开 Gazebo 窗口 |
| `rviz` | `true` | 是否启动 RViz |
| `auto_start` | `false` | 启动后自动开始三点巡航 |
| `mapping` | `false` | 启用在线 SLAM 建图模式 |
| `teleop` | `true` | 用 `xdg-terminal-exec` 或 `xterm` 拉起 WASD 遥控 |
| `map` | 示例地图 | Nav2 静态地图 |

## 在线 SLAM 建图

`mapping:=true` 启动 `robot_slam` 中的异步 `slam_toolbox`，关闭 AMCL 和静态地图服务。建图使用 `/scan` 和里程计提供的 `odom → base_footprint` 变换，由 `slam_toolbox` 发布 `/map` 和 `map → odom`。仿真 IMU 尚未参与状态估计。

在桌面环境中可以同时启动 RViz 和键盘遥控。

```bash
./build.sh mapping:=true
```

也可以不打开图形窗口，分别在两个终端执行以下命令。新终端先按上文加载环境。

```bash
# 终端 1
./build.sh mapping:=true rviz:=false teleop:=false
# 终端 2
ros2 run robot_bringup wasd_teleop.py
```

看到启动摘要中的 `SLAM 建图` 显示成功后，用 WASD 缓慢探索房间。手动遥控期间不要同时发送导航任务。按空格停车，保持建图进程运行，在另一个已加载环境的终端保存地图。

```bash
ros2 run nav2_map_server map_saver_cli -f ~/indoor_map
```

确认生成 `~/indoor_map.yaml` 和 `~/indoor_map.pgm` 后，先用 Ctrl+C 退出遥控和建图，再加载保存的地图进行 AMCL 定位。两个地图文件需保存在同一目录。

```bash
./build.sh map:="$HOME/indoor_map.yaml"
```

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
- `./build.sh` 默认关闭 MuJoCo，传入 `mujoco:=true` 可开启。
- Gazebo 默认无 GUI，传入 `gz_gui:=true` 可打开 Gazebo 窗口。
- `./build.sh` 默认开启 RViz，传入 `rviz:=false` 可关闭。也可单独运行 `rviz2 -d src/robot_bringup/config/rviz/default.rviz`。
- `./build.sh` 默认打开键盘遥控终端，传入 `teleop:=false` 可关闭。遥控空闲时不发布速度指令。Nav2 和遥控共用 `/cmd_vel`，遥控前请先停止导航任务。按住 WASD 或方向键移动，松开后约 0.5 秒自动停车，空格停车，Shift 加速。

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

- `src/robot_bringup/config/robot.yaml`：底盘、安全检查和任务参数。
- `src/robot_bringup/config/nav2_params.yaml`：Nav2 的 MPPI 控制器、代价地图和速度链参数。
- `src/robot_slam/config/mapper_params_online_async.yaml` 配置激光范围、地图分辨率和建图更新阈值。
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
