#!/usr/bin/env bash
# 仿真、点云差分、导航各开一个窗口，原终端 Ctrl+C 统一停止。
set -eo pipefail
cd "$(dirname "$(realpath "$0")")/mesh_nav_ws"
source /opt/ros/humble/setup.bash
source install/setup.bash
export PB_THIRD_PARTY="$(realpath ../third_party)"
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH="$PWD/../third_party/pb2025_install/rmoss_gz_plugins/plugins:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}"

exec /usr/bin/python3 -u - <<'PY'
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import time

import rclpy
import yaml
from ament_index_python.packages import get_packages_with_prefixes
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

sim = "pb_vehicle_adapter"
pcl = "pcl_obstacle_point_subtraction"
nav = "meshnav_bringup"
titles = {sim: "PB · Gazebo 仿真", pcl: "PCL · 点云差分", nav: "MeshNav · 导航与 RViz"}
if not (os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")) or not shutil.which("gnome-terminal"):
    raise SystemExit("分窗口启动需要图形桌面和 gnome-terminal，已保留缓存。")
missing = sorted({sim, pcl, nav, "mesh_navigation_tutorials_sim", "pb_gazebo_sim_support", "mbf_mesh_nav", "mesh_controller"} - get_packages_with_prefixes().keys())
if missing:
    raise SystemExit("缺少已安装的 ROS 包，保留缓存：" + ", ".join(missing))

config = Path("src/meshnav_bringup/config/mesh_nav.yaml").absolute()
mesh = yaml.safe_load(config.read_text())["move_base_flex"]["ros__parameters"]["mesh_map"]
source = Path(mesh["mesh_file"])
cache = Path(mesh["mesh_working_file"])
if not source.is_file() or source.suffix != ".ply" or cache != source.with_suffix(".h5"):
    raise SystemExit(f"地图不存在或缓存与地图不同名，停止清理：{source} / {cache}")

windows = {}
runtime = tempfile.TemporaryDirectory(prefix="meshnav-")

def launch(package, file, *args):
    print("打开窗口", titles[package])
    # --wait 跟踪窗口内的命令。GNOME Terminal 由独立服务创建进程，
    # 记录窗口内的进程组，避免退出时只停止 gnome-terminal 客户端。
    pidfile = Path(runtime.name) / package
    window = subprocess.Popen([
        "gnome-terminal", "--window", "--wait", "--title", titles[package],
        "--working-directory", str(Path.cwd()), "--",
        "/bin/bash", "-c", 'echo "$$" > "$1" || exit 1; shift; exec "$@"',
        package, str(pidfile), shutil.which("ros2"), "launch", package, file, *args,
    ], start_new_session=True)
    windows[package] = (window, pidfile)
    deadline = time.monotonic() + 15
    while not pidfile.exists():
        check_launches()
        if time.monotonic() >= deadline:
            raise SystemExit(f"{titles[package]} 窗口启动超时")
        time.sleep(0.05)

def check_launches():
    for package, (window, _) in windows.items():
        if window.poll() is not None:
            print(f"{titles[package]} 已退出，停止本次启动的其他窗口。")
            raise SystemExit(window.returncode)

def close_windows():
    for sig, delay in [(signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 1)]:
        sent = set()
        end = time.monotonic() + delay
        while time.monotonic() < end:
            running = False
            for window, pidfile in reversed(windows.values()):
                if window.poll() is not None:
                    continue
                running = True
                if window in sent:
                    continue
                try:
                    pid = int(pidfile.read_text())
                    os.killpg(pid, sig)
                    sent.add(window)
                except (FileNotFoundError, ValueError, ProcessLookupError):
                    # Ctrl+C 可能发生在窗口创建和写入 PID 之间。
                    continue
            if not running:
                return
            time.sleep(0.1)
    for window, _ in windows.values():
        if window.poll() is None:
            window.kill()
            window.wait()

def stop(*_):
    raise KeyboardInterrupt

rclpy.init()
signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGHUP, stop)
try:
    node = rclpy.create_node("meshnav_sim_start")
    pending = {"/clock", "/odom"}
    node.create_subscription(Clock, "/clock", lambda _: pending.discard("/clock"), qos_profile_sensor_data)
    node.create_subscription(Odometry, "/odom", lambda _: pending.discard("/odom"), qos_profile_sensor_data)
    print("清理缓存", cache)
    cache.unlink(missing_ok=True)
    launch(sim, "meshnav_pb_sim.launch.py")
    deadline = time.monotonic() + 90
    while pending:
        check_launches()
        if time.monotonic() > deadline:
            raise SystemExit("仿真启动超时，未收到 " + ", ".join(sorted(pending)))
        rclpy.spin_once(node, timeout_sec=0.2)

    launch(pcl, "pcl_obstacle_point_subtraction.launch.py",
           f"params_file:={Path('src') / pcl / 'config' / (pcl + '.yaml')}")
    launch(nav, "meshnav_navigator.launch.py", f"navigation_params_file:={config}")
    print("在此终端按 Ctrl+C 统一停止。关闭任一子窗口也会停止整组。")
    while True:
        check_launches()
        rclpy.spin_once(node, timeout_sec=0.2)
except KeyboardInterrupt:
    pass
finally:
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, signal.SIG_IGN)
    close_windows()
    runtime.cleanup()
    rclpy.try_shutdown()
PY
