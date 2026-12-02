# MeshNav 实车导航

在仓库根目录运行 `./mesh_test.sh`。重定位进入 `TRACKING` 后，脚本启动点云背景差分和 `meshnav_bringup/meshnav_navigator.launch.py`，默认打开 RViz。使用 `START_RVIZ=false ./mesh_test.sh` 可关闭导航 RViz。

在实车上配置好依赖后，可从仓库根目录构建导航工作空间。

```bash
source /opt/ros/humble/setup.bash
cd mesh_nav_ws
colcon build --packages-up-to meshnav_bringup pcl_obstacle_point_subtraction registration
```

实车导航接口和行为树位于 `mesh_nav_ws/src/meshnav_bringup/config/`。MBF 将速度发布到 `/nav/cmd_vel`（`TwistStamped`），`cmd_vel_adapter` 向底盘发布 `/cmd_vel`（`Twist`）。
