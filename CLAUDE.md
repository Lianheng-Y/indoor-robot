# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 项目概述

ROS 2 Humble 室内差速移动机器人工作空间。四种运行模式共享同一套参数：轻量点控制栈、Nav2 传感器导航、Gazebo Sim 物理仿真、`ros2_control` 真实底盘。simulation / navigation / real_robot 用 MuJoCo 窗口展示公寓场景，Gazebo 模式仍用 Gazebo 自带 GUI + RViz。README.md 和面向用户的文档使用中文。

## 构建与测试

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

运行全部测试：

```bash
colcon test --event-handlers console_direct+
colcon test-result --all --verbose
```

运行单个包的测试：

```bash
colcon test --packages-select robot_base_driver --event-handlers console_direct+
```

构建后可直接运行 gtest 二进制（比 `colcon test` 更快）：

```bash
./build/robot_base_driver/test_safety
./build/robot_navigation/test_controller_math
./build/robot_tasks/test_task_policy
```

运行 bringup pytest：

```bash
python3 -m pytest src/robot_bringup/test/test_bringup.py
```

`robot_interfaces` 必须先于 `robot_navigation` 和 `robot_tasks` 构建（后两者从 action 生成头文件）。CI（`.github/workflows/`）会在 Humble 上构建并测试整个工作空间。

MuJoCo 展示需要 Python 绑定（单元测试不依赖它，CI 不装也能过）：

```bash
python3 -m pip install --user mujoco glfw
# 没有 pip 时（如 Ubuntu 26.04 / Python 3.14）：
uv pip install --python /usr/bin/python3 --target ~/.local/lib/python3.14/site-packages --no-deps mujoco mujoco-core glfw
```

## 架构

### 包职责与数据流

```
robot_interfaces   仅 action 定义（无节点）
robot_base_driver  速度安全层 + 仅开发用的运动学模拟器
robot_navigation   里程计反馈点控制器（不做路径规划）
robot_tasks        巡航 / 返航 / 多航点任务状态机
robot_description  参数化 xacro、Gazebo 插件、室内世界
robot_bringup      launch、YAML 参数、示例地图、MuJoCo 展示
```

轻量模式话题 / action 图：

```
task_manager --action NavigateToPose--> point_controller --/cmd_vel--> base_driver
base_driver --/odom + TF odom->base_footprint--> point_controller
base_driver --/cmd_vel_safe（限幅 + 超时停车）
mujoco_viewer <-- /odom /scan /task_markers  （仅可视化，不发布 TF / cmd_vel）
```

真实底盘路径（`real_robot.launch.py`）**不**启动 `base_driver_node`：

```
/cmd_vel -> velocity_safety_node -> /cmd_vel_safe
         -> diff_drive_controller -> hardware_interface（串口/CAN 插件）
轮编码器 -> diff_drive_controller -> /odom + odom TF
```

### 四种 launch 模式 —— 不要混用

| Launch | 运动来源 | 导航 | `map -> odom` | 3D 展示 |
| --- | --- | --- | --- | --- |
| `simulation.launch.py` | `base_driver_node`（运动学积分） | `point_controller_node` + `task_manager_node` | 静态 TF | MuJoCo（`mujoco:=false` 关闭） |
| `navigation.launch.py` | `base_driver_node` | Nav2（AMCL、NavFn、RPP） | AMCL | MuJoCo（`mujoco:=false` 关闭） |
| `gazebo.launch.py` | Gazebo `gz-sim-diff-drive-system` | Nav2 | AMCL | Gazebo GUI + RViz（`rviz:=false` 关闭 RViz） |
| `real_robot.launch.py` | `ros2_control` + `velocity_safety_node` | 无（需要时另启 Nav2） | `diff_drive_controller` | MuJoCo（`mujoco:=false` 关闭） |

`simulation` / `navigation` / `real_robot` 默认启动 `mujoco_viewer.py`（参数 `mujoco:=true`），不再启动 RViz。`gazebo.launch.py` 仍用 `rviz:=true/false` 控制 RViz。`task_manager` 在 `/task_markers` 发布 `MarkerArray`（航点球、连线、序号、当前目标高亮），颜色随任务状态变化。`indoor_scene.py` 在 `/environment_markers` 发布公寓场景（地板、墙、家具），并可用 `--write-sdf` / `--write-mjcf` / `--write-map` 重新生成 `indoor_world.sdf`、`indoor_world.xml` 和 `demo_map.pgm`——改场景只改 `indoor_scene.py` 里的几何，四种表示不要手改漂移。默认巡逻点 `(1,0) (1,1) (0,0)` 在客厅空地上，不要把家具或墙放进这个区域。

轻量模式手动控制：`simulation.launch.py` 额外启动 `goal_relay.py`，把 `/goal_pose` 转发给 `/navigate_to_pose`（原来对接 RViz 2D Goal Pose；没有 RViz 时可 `ros2 topic pub /goal_pose`），**不要**加到 Nav2 模式（会和 BT Navigator 抢 `/goal_pose`）。键盘遥控用 `ros2 run robot_bringup wasd_teleop`（标准 WASD/方向键：W 前 S 后 A 左 D 右，Shift 冲刺、空格急停，按住生效松开即停），需要在真实终端运行。点控制器空闲时不再刷零速 `/cmd_vel`，否则会和遥控打架。

必须避免的冲突（README 已写明，很容易重新引入）：

- 不要把 `simulation.launch.py` 和 Nav2 一起启动：静态 `map -> odom` 会与 AMCL 冲突。
- 不要在 Gazebo 或真实底盘模式启动 `base_driver_node`：会产生重复 `/odom` 和多余的 `/cmd_vel` 消费者。
- `navigation.launch.py` 仍使用运动学 `base_driver_node`，不会伪造 `/scan`。Nav2 需要真实雷达（或 Gazebo 激光）。
- 不要在 MuJoCo 模式启动 `indoor_scene.py` 或 RViz：那是 Gazebo/RViz 路径的场景发布，MuJoCo 直接读 `indoor_world.xml`。

`simulation.launch.py` 和 `navigation.launch.py` 在没有 `xacro` 时回退到预生成的 `robot.urdf`；`gazebo.launch.py` 和 `real_robot.launch.py` 依赖 xacro。

### 节点职责

- **`base_driver_node`**（`robot_base_driver`）：仅开发模拟器。订阅 `/cmd_vel`，限幅并超时停车，积分差速运动学，发布 `/odom`、`/cmd_vel_safe` 和 TF `odom -> base_footprint`。
- **`velocity_safety_node`**（`robot_base_driver`）：生产安全层。`/cmd_vel` -> `/cmd_vel_safe`，同样的限幅/超时；不发布里程计。
- **`point_controller_node`**（`robot_navigation`）：action 服务端 `/navigate_to_pose`（`robot_interfaces/action/NavigateToPose`）。两阶段控制：DRIVING（航向 + 前进速度，`allow_reverse` 开启后可倒车）然后 ALIGNING（原地转Yaw）。包含里程计一阶滤波、跳变拒绝（`max_odom_jump`）、加减速限幅和指令指数平滑。拒绝 `goal_frame`（默认 `odom`）以外的目标。
- **`task_manager_node`**（`robot_tasks`）：action 服务端 `/navigate_waypoints`，同时是 `/navigate_to_pose` 的客户端。`/task_command` 命令：`patrol`、`pause`、`resume`、`home`、`stop`（README 只提到 patrol/home/stop，代码里还有 pause/resume）。发布 `/task_status`。单点超时/重试/跳过，`/battery_state` 低电量自动返航，状态写入 `state_file` 供 `resume_on_start` 恢复。
- **`mujoco_viewer`**（`robot_bringup`，Python）：纯可视化，不参与控制。加载 `indoor_world.xml` 并用 `mujoco.viewer.launch_passive` 渲染公寓和差速机器人；订阅 `/odom`（位姿 + 轮速积分）、`/scan`（雷达点）、`/task_markers`（航点/连线/当前目标）、`/task_status`、`/joint_states`（有则优先用真实轮角）。不发布 TF、不消费 `/cmd_vel`、不调用 `mj_step`。机器人尺寸参数默认与 `robot.xacro` 一致，改 xacro 轮距/轮径时要同步。依赖 `mujoco` 和 `glfw` Python 包。

### 参数

所有可调参数集中在 `src/robot_bringup/config/`：

- `robot.yaml` — `base_driver`、`velocity_safety`、`point_controller`、`task_manager`。launch 中的节点名必须与这些 YAML 键一致。
- `nav2_params.yaml` — 完整 Nav2 栈。
- `ros2_control.yaml` — controller manager 与 `diff_drive_controller`（轮距/轮径必须与 `robot.xacro` 默认值一致：0.45 m / 0.10 m）。

`task_manager` 要求 `waypoint_x` 和 `waypoint_y` 长度相同且非空，否则构造时抛异常。`robot_bringup/test/test_bringup.py` 断言出厂配置保持三个航点。

## 代码组织模式

**纯逻辑放在安装的头文件里，ROS 封装放在 `src/`。** 可单元测试的数学与策略位于 `include/` 下的 header-only 文件，测试时无需启动节点：

- `robot_base_driver/safety_math.hpp` — 有限性检查、限幅、命令新鲜度、差速积分
- `robot_navigation/controller_math.hpp` — 角度归一化、速率限制、到达判定、`compute_point_command` 两阶段控制律、`OdometryFilter` 里程计滤波/跳变拒绝
- `robot_tasks/task_policy.hpp` — `transition(State, command)` 状态机、`failure_action` 重试/跳过/结束、`advance_after_dwell` 航点推进

新增控制或任务逻辑时，把数学/策略放进这些头文件（或新建头文件）并在对应 `test/` gtest 中覆盖。节点构造函数保持轻薄：声明并校验参数、连接话题、在定时器里调用头文件函数。

**CMake 双路径。** 每个 C++ 包同时支持 `ament_target_dependencies`（Humble）和现代 `target_link_libraries` 命名空间目标（新版 ROS）。新增目标时沿用该模式。编译选项 `-Wall -Wextra -Wpedantic`，C++17。

**边界校验。** 节点拒绝非有限 twist/pose、无效四元数模长、里程计跳变、错误目标坐标系，参数越界时启动即抛 `std::invalid_argument`，非法 action 目标直接 REJECT。修改输入路径时保留这些行为。

## Launch / Xacro 说明

- `robot.xacro` 负责装配机器人本体和 `ros2_control` 块。硬件插件、传输方式、串口/CAN、编码器 CPR 和减速比是 xacro 参数，由 `real_robot.launch.py` 传入。电机 ID、帧格式和错误码属于具体硬件插件，不要塞进通用导航节点。
- `gazebo.xacro`（差速驱动 + joint state）、`sensors.xacro`（GPU LiDAR、IMU）、`materials.xacro` 由 `robot.xacro` include。
- TF 树固定为 `map -> odom -> base_footprint -> base_link -> {left_wheel, right_wheel, lidar_link}`；`test_bringup.py` 强制每个 child 只有一个 parent，且 `simulation.launch.py` 只发布一个静态 `map -> odom`。
