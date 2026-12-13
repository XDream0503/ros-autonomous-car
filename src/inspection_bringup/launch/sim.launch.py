"""启动 Gazebo 仿真：世界、机器人、ROS 与 Gazebo 的话题桥。

话题桥的对应关系
----------------
    Gazebo /scan                 ->  ROS /scan
    Gazebo /camera/image_raw     ->  ROS /camera/image_raw
    Gazebo /camera/camera_info   ->  ROS /camera/camera_info
    Gazebo /odom                 ->  ROS /odom
    Gazebo /tf                   ->  ROS /tf
    ROS    /cmd_vel_safe         ->  Gazebo /cmd_vel_safe（差速插件消费）

差速插件在 URDF 里把 cmd_vel 话题指向 /cmd_vel_safe，速度指令因此必经安全层。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


BRIDGE_TOPICS = [
    "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
    "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
    "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
    "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
    "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
    "/cmd_vel_safe@geometry_msgs/msg/Twist]gz.msgs.Twist",
]


def generate_launch_description() -> LaunchDescription:
    bringup_dir = get_package_share_directory("inspection_bringup")
    world_file = os.path.join(bringup_dir, "worlds", "hangar.sdf")

    start_gazebo = LaunchConfiguration("start_gazebo")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_yaw = LaunchConfiguration("spawn_yaw")

    gz_args = ["-v4", "-r", world_file]
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
            )
        ),
        launch_arguments={
            "gz_args": " ".join(gz_args),
            "on_exit_shutdown": "true",
        }.items(),
        condition=IfCondition(start_gazebo),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "start_gazebo",
                default_value="true",
                description="是否由本 launch 启动 Gazebo，接真车时置 false",
            ),
            DeclareLaunchArgument("spawn_x", default_value="1.0"),
            DeclareLaunchArgument("spawn_y", default_value="1.0"),
            DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
            SetEnvironmentVariable(
                name="GZ_SIM_RESOURCE_PATH",
                value=os.path.join(bringup_dir, "worlds"),
            ),
            gz_sim,
            Node(
                package="ros_gz_sim",
                executable="create",
                name="spawn_inspection_car",
                output="screen",
                arguments=[
                    "-topic", "robot_description",
                    "-name", "inspection_car",
                    "-x", spawn_x,
                    "-y", spawn_y,
                    "-z", "0.05",
                    "-Y", spawn_yaw,
                ],
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="gz_bridge",
                output="screen",
                arguments=BRIDGE_TOPICS,
            ),
        ]
    )
