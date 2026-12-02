#!/usr/bin/env bash
# MeshNav 实车一键启动：传感器/LIO/重定位/TF/点云 + PCL + MeshNav
#
# 用法：
#   ./mesh_test.sh                     # 默认在机器人上启动 RViz
#   START_RVIZ=false ./mesh_test.sh    # 关闭导航 RViz
#   SENSOR_WS=../26_Sentry ./mesh_test.sh  # 相对路径从本脚本所在目录算起
#
# 顺序：
#   1 Livox 驱动
#   2 FAST-LIVO2
#   3 registration（mesh_nav_ws，新地图）
#   4 hnurm_uart
#   5 tf_transformer
#   6 hnurm_bringup test.launch.py（地面分割/pointcloud_to_laserscan/滤波）
#   7 PCL 背景差分
#   8 MeshNav（等 registration 进入 TRACKING 后再启动）
#
# 注意：
# - 传感器/LIO/UART/TF 默认来自仓库旁的 26_Sentry。
# - registration/PCL/MeshNav 默认来自仓库内的 mesh_nav_ws。地图和缓存相对该工作空间。
# - PCL 首次加载 1,216,145 点背景并建树需要一点时间；
#   以日志 "Loaded background point cloud" 为准，之后再看 /dynamic_obstacles。
# - 每个终端都 source 各自工作空间的 install/setup.bash，不能混用。

set -eu

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
SENSOR_WS="$(realpath -m -- "${SENSOR_WS:-../27_Navigation}")"
NAV_WS="$(realpath -m -- "${NAV_WS:-mesh_nav_ws}")"
ROS_SETUP="$(realpath -m -- "${ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}")"
START_RVIZ="${START_RVIZ:-true}"

cache_dir="$NAV_WS/cache"
if [ -d "$cache_dir" ]; then
  find "$cache_dir" -mindepth 1 -delete
  echo "已删除缓存文件：$cache_dir"
else
  echo "缓存目录不存在，跳过：$cache_dir"
fi

for f in "$ROS_SETUP" "$SENSOR_WS/install/setup.bash" "$NAV_WS/install/setup.bash"; do
  if [ ! -f "$f" ]; then
    echo "缺少 $f，请先完成对应工作空间的构建。"
    exit 1
  fi
done

if ! command -v gnome-terminal >/dev/null 2>&1; then
  echo "未找到 gnome-terminal；请在图形终端运行，或按本文件顺序手动启动。"
  exit 1
fi

# 显式指定每个终端的工作目录。节点可直接读取工作空间下的 maps/ 和 cache/。
launch_term() {
  local workspace="$1" title="$2"
  shift 2
  gnome-terminal --working-directory="$workspace" --title="$title" -- bash -c '
    if source "$1" && source ./install/setup.bash; then
      shift
      ros2 launch "$@"
    fi
    exec bash' meshnav-terminal "$ROS_SETUP" "$@"
}

echo "== 1/8 Livox 驱动"
launch_term "$SENSOR_WS" livox livox_ros_driver2 msg_MID360_launch.py
sleep 4

echo "== 2/8 FAST-LIVO2"
launch_term "$SENSOR_WS" super_lio super_lio Livox_mid360.py
sleep 4

echo "== 3/8 registration（新地图）"
launch_term "$SENSOR_WS" registration registration registration.launch.py
sleep 4

echo "== 4/8 hnurm_uart"
launch_term "$SENSOR_WS" uart hnurm_uart hnurm_uart.launch.py
sleep 4

echo "== 5/8 tf_transformer"
launch_term "$SENSOR_WS" tf hnurm_bringup tf_transformer.launch.py
sleep 4

echo "== 7/8 等待 registration TRACKING"
# ROS 2 的 setup.bash 不是 set -u 安全的，source 期间临时关闭 nounset。
set +u
source "$ROS_SETUP"
source "$NAV_WS/install/setup.bash"
set -u
if ! python3 - <<'PY'
import subprocess
import sys
import time

for _ in range(90):
    try:
        out = subprocess.run(
            ['ros2', 'topic', 'echo', '/registration_status', '--once', '--field', 'data'],
            capture_output=True, text=True, timeout=3).stdout
    except Exception:
        out = ''
    if 'TRACKING' in out:
        print('registration status: TRACKING')
        sys.exit(0)
    time.sleep(1)

print('registration status: not TRACKING (timeout)')
sys.exit(1)
PY
then
    echo "registration 未达到 TRACKING，PCL / MeshNav 未启动。"
    echo "确认 registration 正常后，手动执行："
    printf '  cd -- %q\n' "$NAV_WS"
    printf '  source %q\n' "$ROS_SETUP"
    echo "  source install/setup.bash"
    echo "  ros2 launch pcl_obstacle_point_subtraction pcl_obstacle_point_subtraction.launch.py"
    echo "  ros2 launch meshnav_bringup meshnav_navigator.launch.py start_rviz:=$START_RVIZ"
    exit 1
fi

echo "== 8/8 PCL + MeshNav（map->odom 已就绪）"
launch_term "$NAV_WS" pcl pcl_obstacle_point_subtraction pcl_obstacle_point_subtraction.launch.py
sleep 3
launch_term "$NAV_WS" MeshNav meshnav_bringup meshnav_navigator.launch.py "start_rviz:=$START_RVIZ"

echo "启动顺序已执行完成。"
echo "PCL 加载 1.2M 背景后才会出 /dynamic_obstacles；以 'Loaded background' 为准。"
echo "导航 RViz 启动参数 start_rviz=$START_RVIZ。"
