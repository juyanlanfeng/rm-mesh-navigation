import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    interfaces_file = LaunchConfiguration("interfaces_file")
    return LaunchDescription([
        DeclareLaunchArgument(
            "interfaces_file",
            default_value=os.path.join(
                get_package_share_directory("pb_vehicle_adapter"), "config", "interfaces.yaml"),
            description="导航协调器参数"),
        Node(
            package="meshnav_bringup",
            executable="meshnav_navigator",
            name="meshnav_navigator",
            output="screen",
            parameters=[interfaces_file, {"use_sim_time": False}],
        ),
    ])
