import os
from pathlib import Path
from shutil import which

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    AndSubstitution,
    Command,
    IfElseSubstitution,
    LaunchConfiguration,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


try:
    import xacro
except ModuleNotFoundError:
    xacro = None


def generate_launch_description():
    bringup_share = Path(get_package_share_directory("robot_bringup"))
    description_share = Path(get_package_share_directory("robot_description"))
    slam_share = Path(get_package_share_directory("robot_slam"))
    nav2_share = Path(get_package_share_directory("nav2_bringup"))
    gz_share = Path(get_package_share_directory("ros_gz_sim"))

    use_sim_time = LaunchConfiguration("use_sim_time")
    auto_start = LaunchConfiguration("auto_start")
    mapping = LaunchConfiguration("mapping")
    static_localization = IfElseSubstitution(mapping, "False", "True")
    nav2_launch = str(nav2_share / "launch" / "bringup_launch.py")
    lyrical = os.environ.get("ROS_DISTRO") == "lyrical"
    use_composition = "True"
    # Keep Fast DDS loaded until the last discovery callbacks have stopped.
    dds_env = {}
    if lyrical and os.environ.get("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp") == "rmw_fastrtps_cpp":
        preload = os.environ.get("LD_PRELOAD", "")
        dds_env["LD_PRELOAD"] = f"librmw_fastrtps_cpp.so {preload}".strip()

    if os.environ.get("ROS_DISTRO") == "humble":
        # Humble bringup always starts localization when its own SLAM is off.
        nav2_launch = IfElseSubstitution(
            mapping, str(nav2_share / "launch" / "navigation_launch.py"), nav2_launch
        )
        use_composition = static_localization
    terminal = ["xdg-terminal-exec", "--"] if which("xdg-terminal-exec") else ["xterm", "-e"]
    parameters = str(bringup_share / "config" / "robot.yaml")
    xacro_path = description_share / "urdf" / "robot.xacro"

    if xacro is None:
        robot_description = (description_share / "urdf" / "robot.urdf").read_text(
            encoding="utf-8"
        )
    else:
        robot_description = ParameterValue(
            Command(["xacro ", str(xacro_path)]),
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

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "use_sim_time": use_sim_time,
            "slam": "False",
            "use_localization": static_localization,
            "serve_static_map": static_localization,
            "params_file": LaunchConfiguration("params_file"),
            "autostart": LaunchConfiguration("autostart"),
            "log_level": "error",
            "use_keepout_zones": "False",
            "use_speed_zones": "False",
            "use_composition": use_composition,
        }.items(),
    )
    if lyrical:
        # Keep the plugins owning lifecycle callbacks loaded until context teardown.
        preload = dds_env.get("LD_PRELOAD", os.environ.get("LD_PRELOAD", ""))
        nav2_preload = f"libsimple_charging_dock.so libnav2_lifecycle_manager_core.so {preload}"
        nav2 = GroupAction([SetEnvironmentVariable("LD_PRELOAD", nav2_preload.strip()), nav2])

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use the Gazebo clock",
            ),
            DeclareLaunchArgument("auto_start", default_value="false"),
            DeclareLaunchArgument("mapping", default_value="false"),
            DeclareLaunchArgument("mujoco", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="false"),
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
            LogInfo(msg="robot.launch mode: full"),
            # --- Gazebo physics ---
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(gz_share / "launch" / "gz_sim.launch.py")
                ),
                launch_arguments={
                    "gz_args": PythonExpression(
                        [
                            "('-r -s --headless-rendering -v 0 ' if '",
                            LaunchConfiguration("gz_gui"),
                            "' == 'false' else '-r -v 0 ') + '",
                            LaunchConfiguration("world"),
                            "'",
                        ]
                    )
                }.items(),
            ),
            Node(
                package="ros_gz_sim",
                executable="create",
                name="spawn_robot",
                arguments=["-topic", "robot_description", "-name", "indoor_robot"],
                output="log",
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                additional_env=dds_env,
                name="ros_gz_bridge",
                arguments=[
                    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                    "/cmd_vel_safe@geometry_msgs/msg/Twist]gz.msgs.Twist",
                    "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                    "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
                    "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
                    "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
                    "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
                ],
                parameters=[sim_time_param],
                output="log",
            ),
            Node(
                package="robot_base_driver",
                executable="velocity_safety_node",
                name="velocity_safety",
                parameters=[parameters],
                output="log",
            ),
            # --- robot description ---
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                additional_env=dds_env,
                name="robot_state_publisher",
                parameters=[{"robot_description": robot_description, **sim_time_param}],
                output="log",
            ),
            # --- tasks ---
            Node(
                package="robot_tasks",
                executable="task_manager_node",
                name="task_manager",
                parameters=task_params,
                remappings=[("navigate_to_pose", "navigate_to_pose_robot")],
                output="log",
            ),
            # --- SLAM and Nav2 ---
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(slam_share / "launch" / "online_async_launch.py")
                ),
                launch_arguments={"use_sim_time": use_sim_time}.items(),
                condition=IfCondition(mapping),
            ),
            nav2,
            Node(
                package="robot_bringup",
                executable="nav2_pose_bridge.py",
                name="nav2_pose_bridge",
                parameters=[sim_time_param],
                output="log",
            ),
            # --- visualization ---
            Node(
                package="robot_bringup",
                executable="mujoco_viewer.py",
                name="mujoco_viewer",
                parameters=mujoco_params,
                output="log",
                condition=IfCondition(LaunchConfiguration("mujoco")),
            ),
            Node(
                package="robot_bringup",
                executable="indoor_scene.py",
                name="indoor_scene",
                parameters=[sim_time_param],
                output="log",
                condition=IfCondition(AndSubstitution(LaunchConfiguration("rviz"), static_localization)),
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                additional_env=dds_env,
                name="rviz2",
                arguments=["-d", str(bringup_share / "config" / "rviz" / "default.rviz")],
                parameters=[sim_time_param],
                output="log",
                condition=IfCondition(LaunchConfiguration("rviz")),
            ),
            ExecuteProcess(
                cmd=[*terminal, "ros2", "run", "robot_bringup", "wasd_teleop.py"],
                condition=IfCondition(LaunchConfiguration("teleop")),
                output="screen",
            ),
            Node(
                package="robot_bringup",
                executable="startup_status.py",
                name="startup_status",
                parameters=[
                    {
                        "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                        "mapping": ParameterValue(mapping, value_type=bool),
                        "mujoco": ParameterValue(LaunchConfiguration("mujoco"), value_type=bool),
                        "rviz": ParameterValue(LaunchConfiguration("rviz"), value_type=bool),
                        "teleop": ParameterValue(LaunchConfiguration("teleop"), value_type=bool),
                        "status_timeout": 40.0,
                    }
                ],
                output="screen",
            ),
        ]
    )
