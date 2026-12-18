# RMUC2027 仿真

本目录把 RMUC2027 Gazebo 场景接入 Mesh Navigation，也可以把 SCAN-Planner 接到同一辆车上。JIE 和 DDDMR 已经不再接入。

启动前 source ROS 2 Humble、`mesh_nav_ws/install/setup.bash`，SCAN 还要再 source `scan_VI_26_Sentry/install/setup.bash`。

```bash
# 从仓库根目录启动 PolarBear 2025、点云差分和 MeshNav
./start_mesh_nav.sh

# 仅启动 PB 底盘和 Gazebo，不与上面的脚本同时运行
ros2 launch pb_vehicle_adapter meshnav_pb_sim.launch.py

# SCAN-Planner，不启动 MeshNav
ros2 launch pb_vehicle_adapter scan_pb_sim.launch.py
```

检查 canonical 地图和 ROS 副本是否一致：

```bash
cd /home/rainple/rm-mesh-navigation
python3 field/verify_rmuc_project.py
```
