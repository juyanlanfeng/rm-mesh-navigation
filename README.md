# MeshNav 实车导航

在仓库根目录运行 `./mesh_test.sh`。重定位进入 `TRACKING` 后，脚本启动点云背景差分和 `meshnav_bringup/meshnav_navigator.launch.py`，默认打开 RViz。使用 `START_RVIZ=false ./mesh_test.sh` 可关闭导航 RViz。

构建前安装 LVR2 25.2.4 开发包（Ubuntu 22.04 amd64 使用 `liblvr2-meshnav-dev`）。使用 rosdep 安装其余依赖时加上 `--skip-keys lvr2`。重定位包 `registration` 由外部传感器工作空间提供，启动脚本默认使用仓库同级的 `27_Navigation`，可通过 `SENSOR_WS` 指定其他路径。

从仓库根目录构建导航工作空间。

```bash
source /opt/ros/humble/setup.bash
cd mesh_nav_ws
colcon build --packages-up-to meshnav_bringup pcl_obstacle_point_subtraction
```

实车导航接口和行为树位于 `mesh_nav_ws/src/meshnav_bringup/config/`。MBF 将速度发布到 `/nav/cmd_vel`（`TwistStamped`），`cmd_vel_adapter` 向底盘发布 `/cmd_vel`（`Twist`）。
