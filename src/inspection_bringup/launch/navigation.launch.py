"""定位导航：已有地图 + AMCL + Nav2 + 速度安全层 + RViz。

地图默认用包内附带的参考地图，换成自己建的那张：

    ros2 launch inspection_bringup navigation.launch.py map:=$HOME/maps/hangar.yaml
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
    map_file = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")

    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "description.launch.py")),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "sim.launch.py")),
        condition=IfCondition(sim),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("nav2_bringup"), "launch", "bringup_launch.py"
            )
        ),
        launch_arguments={
            "map": map_file,
            "use_sim_time": use_sim_time,
            "params_file": params_file,
            "autostart": "true",
            "slam": "False",
            "use_composition": "False",
            "use_respawn": "False",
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
        arguments=["-d", os.path.join(bringup_dir, "rviz", "navigation.rviz")],
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("sim", default_value="true"),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument(
                "map",
                default_value=os.path.join(bringup_dir, "maps", "hangar.yaml"),
                description="地图 yaml 路径",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(bringup_dir, "config", "nav2_params.yaml"),
                description="Nav2 参数文件",
            ),
            description,
            simulation,
            guard,
            navigation,
            rviz,
        ]
    )
