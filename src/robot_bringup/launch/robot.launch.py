from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

try:
    import xacro
except ModuleNotFoundError:
    xacro = None


def _mode_in(*names: str) -> IfCondition:
    quoted = ", ".join(f"'{n}'" for n in names)
    return IfCondition(
        PythonExpression(["'", LaunchConfiguration("mode"), f"' in [{quoted}]"])
    )


def _mode_not(*names: str) -> UnlessCondition:
    quoted = ", ".join(f"'{n}'" for n in names)
    return UnlessCondition(
        PythonExpression(["'", LaunchConfiguration("mode"), f"' in [{quoted}]"])
    )


def _nav2_on() -> IfCondition:
    return IfCondition(
        PythonExpression(
            [
                "'", LaunchConfiguration("mode"), "' in ['full', 'nav'] or ('",
                LaunchConfiguration("mode"), "' == 'real' and '",
                LaunchConfiguration("nav"), "' == 'true')",
            ]
        )
    )


def generate_launch_description():
    bringup_share = Path(get_package_share_directory("robot_bringup"))
    description_share = Path(get_package_share_directory("robot_description"))
    nav2_share = Path(get_package_share_directory("nav2_bringup"))
    gz_share = Path(get_package_share_directory("ros_gz_sim"))

    mode = LaunchConfiguration("mode")
    use_sim_time = LaunchConfiguration("use_sim_time")
    auto_start = LaunchConfiguration("auto_start")
    parameters = str(bringup_share / "config" / "robot.yaml")
    xacro_path = description_share / "urdf" / "robot.xacro"

    if xacro is None:
        robot_description = (description_share / "urdf" / "robot.urdf").read_text(
            encoding="utf-8"
        )
    else:
        robot_description = ParameterValue(
            Command(
                [
                    "xacro ", str(xacro_path),
                    " hardware_plugin:=", LaunchConfiguration("hardware_plugin"),
                    " transport:=", LaunchConfiguration("transport"),
                    " serial_port:=", LaunchConfiguration("serial_port"),
                    " baud_rate:=", LaunchConfiguration("baud_rate"),
                    " can_interface:=", LaunchConfiguration("can_interface"),
                    " encoder_cpr:=", LaunchConfiguration("encoder_cpr"),
                    " gear_ratio:=", LaunchConfiguration("gear_ratio"),
                ]
            ),
            value_type=str,
        )

    sim_time_param = {
        "use_sim_time": ParameterValue(use_sim_time, value_type=bool)
    }
    task_params = [
        parameters,
        {
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            "auto_start": ParameterValue(auto_start, value_type=bool),
        },
    ]
    mujoco_params = [
        {
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            "xml": str(description_share / "worlds" / "indoor_world.xml"),
        }
    ]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mode",
                default_value="full",
                description=(
                    "full=Gazebo+Nav2+tasks+MuJoCo; "
                    "light=kinematic+point controller+tasks+MuJoCo; "
                    "nav=kinematic+Nav2+MuJoCo; "
                    "real=ros2_control+MuJoCo"
                ),
                choices=["full", "light", "nav", "real"],
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value=PythonExpression(
                    ["'true' if '", mode, "' == 'full' else 'false'"]
                ),
                description="Use the Gazebo clock (default: true in full mode)",
            ),
            DeclareLaunchArgument("auto_start", default_value="false"),
            DeclareLaunchArgument("mujoco", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="false"),
            DeclareLaunchArgument(
                "nav",
                default_value="false",
                description="Also start Nav2 in real mode (ignored in full/nav)",
            ),
            DeclareLaunchArgument("autostart", default_value="true"),
            DeclareLaunchArgument("teleop", default_value="false"),
            DeclareLaunchArgument("gz_gui", default_value="false"),
            DeclareLaunchArgument(
                "world",
                default_value=str(description_share / "worlds" / "indoor_world.sdf"),
            ),
            DeclareLaunchArgument(
                "map", default_value=str(bringup_share / "maps" / "demo_map.yaml")
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=str(bringup_share / "config" / "nav2_params.yaml"),
            ),
            DeclareLaunchArgument(
                "hardware_plugin",
                default_value="mock_components/GenericSystem",
                description="ros2_control plugin (real mode)",
            ),
            DeclareLaunchArgument("transport", default_value="serial"),
            DeclareLaunchArgument("serial_port", default_value="/dev/ttyUSB0"),
            DeclareLaunchArgument("baud_rate", default_value="115200"),
            DeclareLaunchArgument("can_interface", default_value="can0"),
            DeclareLaunchArgument("encoder_cpr", default_value="4096"),
            DeclareLaunchArgument("gear_ratio", default_value="1.0"),
            LogInfo(msg=["robot.launch mode: ", mode]),
            LogInfo(
                msg="WASD teleop (real terminal): ros2 run robot_bringup wasd_teleop"
            ),
            # --- Gazebo physics (full) ---
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(gz_share / "launch" / "gz_sim.launch.py")
                ),
                launch_arguments={
                    "gz_args": PythonExpression(
                        [
                            "('-r -s -v 3 ' if '",
                            LaunchConfiguration("gz_gui"),
                            "' == 'false' else '-r -v 3 ') + '",
                            LaunchConfiguration("world"),
                            "'",
                        ]
                    )
                }.items(),
                condition=_mode_in("full"),
            ),
            Node(
                package="ros_gz_sim",
                executable="create",
                name="spawn_robot",
                arguments=["-topic", "robot_description", "-name", "indoor_robot"],
                output="screen",
                condition=_mode_in("full"),
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="ros_gz_bridge",
                arguments=[
                    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                    "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                    "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                    "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
                    "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
                    "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
                    "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
                ],
                parameters=[sim_time_param],
                output="screen",
                condition=_mode_in("full"),
            ),
            # --- robot description ---
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                parameters=[{"robot_description": robot_description, **sim_time_param}],
                output="screen",
            ),
            # --- static map -> odom when Nav2/AMCL is not publishing it ---
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="map_to_odom",
                arguments=[
                    "--x", "0", "--y", "0", "--z", "0", "--yaw", "0",
                    "--frame-id", "map", "--child-frame-id", "odom",
                ],
                parameters=[sim_time_param],
                output="screen",
                condition=_mode_in("light"),
            ),
            # --- kinematic simulator (light / nav) ---
            Node(
                package="robot_base_driver",
                executable="base_driver_node",
                name="base_driver",
                parameters=[parameters, sim_time_param],
                output="screen",
                condition=_mode_in("light", "nav"),
            ),
            # --- point controller (light only; Nav2 owns /cmd_vel elsewhere) ---
            Node(
                package="robot_navigation",
                executable="point_controller_node",
                name="point_controller",
                parameters=[parameters, sim_time_param],
                output="screen",
                condition=_mode_in("light"),
            ),
            # --- tasks ---
            Node(
                package="robot_tasks",
                executable="task_manager_node",
                name="task_manager",
                parameters=task_params,
                output="screen",
                condition=_mode_in("light"),
            ),
            Node(
                package="robot_tasks",
                executable="task_manager_node",
                name="task_manager",
                parameters=task_params,
                remappings=[("navigate_to_pose", "navigate_to_pose_robot")],
                output="screen",
                condition=_nav2_on(),
            ),
            # --- Nav2 ---
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(nav2_share / "launch" / "bringup_launch.py")
                ),
                launch_arguments={
                    "map": LaunchConfiguration("map"),
                    "use_sim_time": use_sim_time,
                    "params_file": LaunchConfiguration("params_file"),
                    "autostart": LaunchConfiguration("autostart"),
                    "use_composition": "False",
                }.items(),
                condition=_nav2_on(),
            ),
            Node(
                package="robot_bringup",
                executable="nav2_pose_bridge.py",
                name="nav2_pose_bridge",
                parameters=[sim_time_param],
                output="screen",
                condition=_nav2_on(),
            ),
            # --- goal relay (light: point controller; Nav2 modes: bridge) ---
            Node(
                package="robot_bringup",
                executable="goal_relay.py",
                name="goal_relay",
                parameters=[sim_time_param],
                output="screen",
                condition=_mode_in("light"),
            ),
            Node(
                package="robot_bringup",
                executable="goal_relay.py",
                name="goal_relay",
                parameters=[sim_time_param],
                remappings=[("navigate_to_pose", "navigate_to_pose_robot")],
                output="screen",
                condition=_nav2_on(),
            ),
            # --- real robot ros2_control ---
            Node(
                package="robot_base_driver",
                executable="velocity_safety_node",
                name="velocity_safety",
                parameters=[parameters, sim_time_param],
                output="screen",
                condition=_mode_in("real"),
            ),
            Node(
                package="controller_manager",
                executable="ros2_control_node",
                name="controller_manager",
                parameters=[
                    str(bringup_share / "config" / "ros2_control.yaml"),
                    {"robot_description": robot_description},
                ],
                remappings=[
                    ("~/robot_description", "/robot_description"),
                    ("/diff_drive_controller/cmd_vel_unstamped", "/cmd_vel_safe"),
                    ("/diff_drive_controller/odom", "/odom"),
                ],
                output="screen",
                condition=_mode_in("real"),
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
                output="screen",
                condition=_mode_in("real"),
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["diff_drive_controller", "--controller-manager", "/controller_manager"],
                output="screen",
                condition=_mode_in("real"),
            ),
            # --- visualization ---
            Node(
                package="robot_bringup",
                executable="mujoco_viewer.py",
                name="mujoco_viewer",
                parameters=mujoco_params,
                output="screen",
                condition=IfCondition(LaunchConfiguration("mujoco")),
            ),
            Node(
                package="robot_bringup",
                executable="indoor_scene.py",
                name="indoor_scene",
                parameters=[sim_time_param],
                output="screen",
                condition=IfCondition(LaunchConfiguration("rviz")),
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", str(bringup_share / "config" / "rviz" / "default.rviz")],
                parameters=[sim_time_param],
                output="screen",
                condition=IfCondition(LaunchConfiguration("rviz")),
            ),
            ExecuteProcess(
                cmd=["xterm", "-e", "ros2", "run", "robot_bringup", "wasd_teleop"],
                condition=IfCondition(LaunchConfiguration("teleop")),
                output="screen",
            ),
        ]
    )
