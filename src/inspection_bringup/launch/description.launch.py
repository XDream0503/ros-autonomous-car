"""发布机器人模型与静态坐标系。

robot_state_publisher 负责 base_footprint -> base_link -> 各传感器连杆的静态变换。
仿真与真车都需要它，所以单独拆一个 launch，被其他 launch 引用。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    bringup_dir = get_package_share_directory("inspection_bringup")
    xacro_file = os.path.join(bringup_dir, "urdf", "inspection_car.urdf.xacro")

    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="仿真时置 true，接真车时置 false",
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[
                    {
                        "robot_description": ParameterValue(
                            Command(["xacro ", xacro_file]), value_type=str
                        ),
                        "use_sim_time": use_sim_time,
                    }
                ],
            ),
        ]
    )
