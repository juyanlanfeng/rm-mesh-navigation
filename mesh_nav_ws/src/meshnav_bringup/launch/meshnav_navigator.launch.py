import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _coordinator(context):
    interfaces_file = LaunchConfiguration("interfaces_file").perform(context)
    parameters = [interfaces_file] if interfaces_file else []
    return [Node(
        package="meshnav_bringup", executable="meshnav_navigator", name="meshnav_navigator",
        output="screen", parameters=[*parameters, {"use_sim_time": False}],
    )]


def generate_launch_description():
    default_file = os.path.join(
        get_package_share_directory("meshnav_bringup"), "config", "interfaces.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("interfaces_file", default_value=default_file,
                              description="协调器接口配置，留空使用节点默认参数"),
        OpaqueFunction(function=_coordinator),
    ])
