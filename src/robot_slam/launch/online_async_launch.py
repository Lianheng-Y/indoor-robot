from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    slam_share = Path(get_package_share_directory("robot_slam"))
    slam_toolbox_share = Path(get_package_share_directory("slam_toolbox"))

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(slam_toolbox_share / "launch" / "online_async_launch.py")
                ),
                launch_arguments={
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "slam_params_file": str(
                        slam_share / "config" / "mapper_params_online_async.yaml"
                    ),
                }.items(),
            ),
        ]
    )
