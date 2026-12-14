"""Start the PB simulation and connect the current SCAN-Planner branch.

MeshNav keeps its full planning chain and publishes the path. Its velocity
goes to /cmd_vel_temp. SCAN reads the simulation odometry and cloud, follows
that path, and is the only source allowed to drive the chassis.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pb_share = get_package_share_directory("pb_vehicle_adapter")
    scan_share = get_package_share_directory("sentry_scan_adapter_cpp")
    start_sim = LaunchConfiguration("start_sim")
    start_rviz = LaunchConfiguration("start_rviz")
    return LaunchDescription([
        DeclareLaunchArgument(
            "start_sim",
            default_value="True",
            description="是否启动 Gazebo。false 时接到已经运行的仿真，并切换速度来源。",
        ),
        DeclareLaunchArgument(
            "start_rviz",
            default_value="true",
            description="是否打开 SCAN 的 RViz，用于发送二维目标。",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pb_share, "launch", "meshnav_pb_sim.launch.py")),
            launch_arguments={
                "start_sim": start_sim,
                "start_navigation": "true",
                "control_source": "scan",
                "cmd_vel_topic": "/cmd_vel_temp",
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(scan_share, "launch", "sentry_scan_shadow.launch.py")),
            launch_arguments={
                "live_sim": "true",
                "use_sim_time": "true",
                "navi_mode": "3",
                # MeshNav 路径和 /odom 都以 base_footprint 为高度基准。
                "body_height": "0.0",
                "odom_topic": "/odom",
                "velocity_topic": "/odom",
                "velocity_frame": "odom",
                "cloud_topic": "/cloud",
                # 仿真没有 Super-LIO 的雷达里程计，射线原点改由 TF 查询。
                "sensor_pose_topic": "",
                "planning_frame": "odom",
                "body_frame": "base_footprint",
                "sensor_frame": "front_mid360",
                "controller_cmdvel_topic": "/pb/scan_cmd_vel",
                "start_rviz": start_rviz,
            }.items(),
        ),
    ])
