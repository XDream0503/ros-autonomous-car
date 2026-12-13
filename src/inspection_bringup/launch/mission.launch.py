"""完整巡检：定位导航 + 视觉检测 + 任务协调。

启动后调用一次服务即可开跑：

    ros2 service call /inspection/start inspection_msgs/srv/StartMission "{start: true}"

观察状态：

    ros2 topic echo /inspection/status
    ros2 topic echo /defects

中途停车与故障复位：

    ros2 service call /inspection/stop  inspection_msgs/srv/StartMission "{start: false}"
    ros2 service call /inspection/reset inspection_msgs/srv/StartMission "{start: false}"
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
    use_vision = LaunchConfiguration("use_vision")

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "navigation.launch.py")),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "sim": LaunchConfiguration("sim"),
            "use_rviz": LaunchConfiguration("use_rviz"),
            "map": LaunchConfiguration("map"),
            "params_file": LaunchConfiguration("params_file"),
        }.items(),
    )

    vision = Node(
        package="inspection_vision",
        executable="vision_node",
        name="vision_node",
        output="screen",
        parameters=[
            os.path.join(bringup_dir, "config", "vision.yaml"),
            {"use_sim_time": use_sim_time},
        ],
        condition=IfCondition(use_vision),
    )

    mission = Node(
        package="inspection_core",
        executable="mission_node",
        name="mission_node",
        output="screen",
        parameters=[
            os.path.join(bringup_dir, "config", "mission.yaml"),
            {"use_sim_time": use_sim_time},
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("sim", default_value="true"),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("use_vision", default_value="true"),
            DeclareLaunchArgument(
                "map",
                default_value=os.path.join(bringup_dir, "maps", "hangar.yaml"),
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(bringup_dir, "config", "nav2_params.yaml"),
            ),
            navigation,
            vision,
            mission,
        ]
    )
