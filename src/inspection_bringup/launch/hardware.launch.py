"""真车启动：不启 Gazebo，改用串口底盘桥。

    ros2 launch inspection_bringup hardware.launch.py port:=/dev/ttyUSB0

本 launch 只负责底盘桥与描述文件；导航与任务仍由 navigation / mission 提供，
用 sim:=false 调用即可：

    ros2 launch inspection_bringup mission.launch.py sim:=false use_sim_time:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    bringup_dir = get_package_share_directory("inspection_bringup")

    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, "launch", "description.launch.py")
        ),
        launch_arguments={"use_sim_time": "false"}.items(),
    )

    base = Node(
        package="inspection_core",
        executable="base_node",
        name="base_node",
        output="screen",
        parameters=[
            {
                "port": LaunchConfiguration("port"),
                "baud": LaunchConfiguration("baud"),
                "wheel_separation": LaunchConfiguration("wheel_separation"),
                "wheel_radius": LaunchConfiguration("wheel_radius"),
                "ticks_per_rev": LaunchConfiguration("ticks_per_rev"),
                "use_sim_time": False,
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("port", default_value="/dev/ttyUSB0"),
            DeclareLaunchArgument("baud", default_value="115200"),
            DeclareLaunchArgument("wheel_separation", default_value="0.36"),
            DeclareLaunchArgument("wheel_radius", default_value="0.075"),
            DeclareLaunchArgument("ticks_per_rev", default_value="1024.0"),
            description,
            base,
        ]
    )
