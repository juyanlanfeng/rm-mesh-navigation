# RMUC2026 仿真

本目录把 RMUC2026 Gazebo 场景接入 Mesh Navigation，也可以把 SCAN-Planner 接到同一辆车上。JIE 和 DDDMR 已经不再接入。

启动前 source ROS 2 Humble、`mesh_nav_ws/install/setup.bash`，SCAN 还要再 source `scan_VI_26_Sentry/install/setup.bash`。

```bash
# MeshNav
ros2 launch pb_vehicle_adapter meshnav_pb_sim.launch.py

# SCAN-Planner，不启动 MeshNav
ros2 launch pb_vehicle_adapter scan_pb_sim.launch.py
```

检查 canonical 地图和 ROS 副本是否一致：

```bash
cd /home/rainple/rm-mesh-navigation
python3 field/verify_rmuc_project.py
```
