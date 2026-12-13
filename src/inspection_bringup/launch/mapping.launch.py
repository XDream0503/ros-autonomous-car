"""建图：仿真/真车 + SLAM Toolbox + 速度安全层 + RViz。

流程
----
1. ros2 launch inspection_bringup mapping.launch.py
2. 另一个终端遥控跑一圈：ros2 run teleop_twist_keyboard teleop_twist_keyboard
3. 存图：ros2 run nav2_map_server map_saver_cli -f ~/maps/hangar
4. 换 navigation.launch.py 用这张图定位导航
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    bringup_dir = get_package_share_directory("inspection_bringup")
    launch_dir = os.path.join(bringup_dir, "launch")

    use_sim_time = LaunchConfiguration("use_sim_time")
    sim = LaunchConfiguration("sim")
    use_rviz = LaunchConfiguration("use_rviz")

    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "description.launch.py")),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "sim.launch.py")),
        condition=IfCondition(sim),
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("slam_toolbox"),
                "launch",
                "online_async_launch.py",
            )
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "slam_params_file": os.path.join(bringup_dir, "config", "slam_toolbox.yaml"),
        }.items(),
    )

    guard = Node(
        package="inspection_core",
        executable="guard_node",
        name="guard_node",
        output="screen",
        parameters=[
            os.path.join(bringup_dir, "config", "guard.yaml"),
            {"use_sim_time": use_sim_time},
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", os.path.join(bringup_dir, "rviz", "mapping.rviz")],
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "sim", default_value="true", description="true 用 Gazebo，false 接真车"
            ),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            description,
            simulation,
            guard,
            slam,
            rviz,
        ]
    )
