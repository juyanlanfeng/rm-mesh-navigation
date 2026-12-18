"""MeshNav 导航入口，按 YAML 选择是否启动实车速度适配器。"""


import atexit
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _load_yaml(path):
    with open(path, encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError(f"配置文件必须是 YAML 字典：{path}")
    return config


def _parameters(config, name):
    params = config.get(name, {}).get("ros__parameters", {})
    if not isinstance(params, dict):
        raise ValueError(f"{name}.ros__parameters 必须是字典")
    return params


def _boolean(value):
    if isinstance(value, bool):
        return value
    if str(value).lower() in ("true", "1"):
        return True
    if str(value).lower() in ("false", "0"):
        return False
    raise ValueError(f"start_rviz 必须为 true 或 false：{value}")


def _topic(display, key, value):
    """保留 RViz 话题字段的 QoS 配置，仅替换话题名。"""
    if isinstance(display.get(key), dict):
        display[key]["Value"] = value
    else:
        display[key] = value


def _rviz_file(source, global_frame, robot_frame, navigator, view):
    """生成临时视图，使接口配置生效；不修改仓库中的 .rviz 文件。"""
    config = _load_yaml(source)
    manager = config["Visualization Manager"]
    manager.setdefault("Global Options", {})["Fixed Frame"] = global_frame
    current_view = manager.get("Views", {}).get("Current", {})
    if current_view.get("Target Frame") == "base_footprint":
        current_view["Target Frame"] = robot_frame
    displays = manager.setdefault("Displays", [])
    obstacle_found = False

    def update(items):
        nonlocal obstacle_found
        for display in items:
            kind = display.get("Class")
            if kind == "rviz_default_plugins/Grid":
                display["Reference Frame"] = global_frame
            elif kind == "rviz_default_plugins/RobotModel":
                _topic(display, "Description Topic", view["robot_description_topic"])
            elif kind == "rviz_default_plugins/PointCloud2":
                topic = display.get("Topic", {})
                name = topic.get("Value") if isinstance(topic, dict) else topic
                if name == "/dynamic_obstacles":
                    _topic(display, "Topic", view["obstacle_topic"])
                    obstacle_found = True
                elif name in ("/cloud", "/cloud_registered"):
                    _topic(display, "Topic", view["cloud_topic"])
            elif kind == "rviz_default_plugins/Path":
                # 使用协调器全局路径的话题与 QoS。
                topic = display.get("Topic")
                if not isinstance(topic, dict):
                    display["Topic"] = {}
                    topic = display["Topic"]
                topic["Value"] = view["path_topic"]
                topic["Depth"] = 10
                topic["Durability Policy"] = "Volatile"
                topic["History Policy"] = "Keep Last"
                topic["Reliability Policy"] = "Reliable"
            update(display.get("Displays", []))

    update(displays)
    if not obstacle_found:
        displays.append({
            "Class": "rviz_default_plugins/PointCloud2",
            "Name": "Dynamic Obstacles", "Enabled": True,
            "Color Transformer": "FlatColor", "Color": "255; 80; 30",
            "Position Transformer": "XYZ", "Style": "Points", "Size (Pixels)": 3,
            "Topic": {"Value": view["obstacle_topic"], "Depth": 1,
                      "Reliability Policy": "Best Effort", "Durability Policy": "Volatile",
                      "History Policy": "Keep Last"},
        })
    for tool in manager.get("Tools", []):
        if tool.get("Class") in ("rviz_mesh_tools_plugins/MeshGoal",
                                  "rviz_default_plugins/SetGoal"):
            _topic(tool, "Topic", navigator["goal_topic"])

    # 临时文件保持到 RViz 退出；正常 launch 关闭及解释器退出均会清理。
    temporary = tempfile.TemporaryDirectory(prefix="meshnav_rviz_")
    atexit.register(temporary.cleanup)
    path = os.path.join(temporary.name, "navigation.rviz")
    with open(path, "w", encoding="utf-8") as stream:
        yaml.safe_dump(config, stream, allow_unicode=True, sort_keys=False)
    return path, temporary


def _create_nodes(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    nav_file = argument("navigation_params_file")
    interfaces_file = argument("interfaces_file")
    config = _load_yaml(nav_file)
    interfaces = _load_yaml(interfaces_file) if interfaces_file else {}
    parameter_files = [nav_file]
    if interfaces_file:
        parameter_files.append(interfaces_file)
    nav_options = _parameters(config, "meshnav_launch")

    mbf_params = dict(_parameters(config, "move_base_flex"))
    mbf_params.update(_parameters(interfaces, "move_base_flex"))
    navigator = dict(_parameters(config, "meshnav_navigator"))
    navigator.update(_parameters(interfaces, "meshnav_navigator"))
    adapter = dict(_parameters(config, "cmd_vel_adapter"))
    adapter.update(_parameters(interfaces, "cmd_vel_adapter"))
    start_adapter = _boolean(nav_options.get("start_cmd_vel_adapter", bool(adapter)))
    if start_adapter and not adapter:
        raise ValueError("接口配置需要 cmd_vel_adapter.ros__parameters")
    for group, selection in (("planners", "planner"), ("controllers", "controller")):
        loaded = mbf_params.get(group, [])
        if not loaded:
            raise ValueError(f"move_base_flex.{group} 至少需要一个插件实例")
        navigator.setdefault(selection, loaded[0])
        if navigator[selection] not in loaded:
            raise ValueError(f"协调器的 {selection} '{navigator[selection]}' 未在 MBF {group} 中配置")
    navigator.setdefault("goal_topic", "/rviz/goal_pose")
    navigator.setdefault("get_path_action", "/move_base_flex/get_path")
    navigator.setdefault("exe_path_action", "/move_base_flex/exe_path")
    navigator.setdefault("check_path_service", "/move_base_flex/check_path_cost")

    robot_frame = mbf_params.get("robot_frame", "base_footprint")
    if start_adapter and robot_frame.lstrip("/") != adapter.get("base_frame", "base_footprint").lstrip("/"):
        raise ValueError("move_base_flex.robot_frame 必须与 cmd_vel_adapter.base_frame 一致")
    overrides = {}
    # 可在部署时覆盖地图和可写的 HDF5 缓存路径，无需修改导航 YAML。
    for name, parameter in (("mesh_map_path", "mesh_map.mesh_file"),
                            ("mesh_map_working_path", "mesh_map.mesh_working_file")):
        if argument(name):
            overrides[parameter] = argument(name)

    remappings = []
    if start_adapter:
        remappings.append(("/move_base_flex/cmd_vel", adapter.get("input_topic", "/nav/cmd_vel")))

    meshnav = Node(
        package="mbf_mesh_nav", executable="mbf_mesh_nav", name="move_base_flex",
        output="screen", parameters=parameter_files + ([overrides] if overrides else []),
        remappings=remappings + [
            ("/move_base_flex/get_path", navigator["get_path_action"]),
            ("/move_base_flex/exe_path", navigator["exe_path_action"]),
            ("/move_base_flex/check_path_cost", navigator["check_path_service"]),
        ],
    )
    coordinator = Node(
        package="meshnav_bringup", executable="meshnav_navigator", name="meshnav_navigator",
        output="screen", parameters=parameter_files + [navigator],
    )
    nodes = [meshnav, coordinator]
    if start_adapter:
        nodes.append(Node(
            package="meshnav_bringup", executable="cmd_vel_adapter", name="cmd_vel_adapter",
            output="screen", parameters=parameter_files,
        ))
    start_rviz = argument("start_rviz") or nav_options.get("start_rviz", True)
    if _boolean(start_rviz):
        bringup_share = get_package_share_directory("meshnav_bringup")
        source = argument("rviz_config") or os.path.join(
            bringup_share, "rviz", nav_options.get("meshnav_rviz_config", "meshnav.rviz"))
        view = {"cloud_topic": "/cloud_registered", "obstacle_topic": "/dynamic_obstacles",
                "robot_description_topic": "/robot_description",
                "path_topic": "/move_base_flex/path"}
        view.update(_parameters(config, "meshnav_rviz"))
        view.update(_parameters(interfaces, "meshnav_rviz"))
        path, temporary = _rviz_file(
            source, mbf_params.get("global_frame", "map"), robot_frame, navigator, view)
        nodes.append(RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda context: temporary.cleanup()),
        ])))
        nodes.append(Node(
            package="rviz2", executable="rviz2", name="rviz2_meshnav", output="screen",
            arguments=["-d", path], parameters=parameter_files,
        ))
    # 进程异步启动。外部 TF、定位和障碍点云是否就绪仍需单独确认。
    return nodes


def generate_launch_description():
    bringup_share = get_package_share_directory("meshnav_bringup")
    return LaunchDescription([
        DeclareLaunchArgument("navigation_params_file", default_value=os.path.join(
            bringup_share, "config", "mesh_nav.yaml"), description="完整 MeshNav 导航参数文件"),
        DeclareLaunchArgument("interfaces_file", default_value="", description="可选的实车接口覆盖文件"),
        DeclareLaunchArgument("mesh_map_path", default_value="", description="PLY 地图；空值沿用导航 YAML"),
        DeclareLaunchArgument("mesh_map_working_path", default_value="",
                              description="可写 HDF5 缓存；空值沿用导航 YAML"),
        DeclareLaunchArgument("start_rviz", default_value="",
                              description="true/false；空值沿用导航 YAML"),
        DeclareLaunchArgument("rviz_config", default_value="", description="RViz 模板；空值使用包内配置"),
        OpaqueFunction(function=_create_nodes),
    ])
