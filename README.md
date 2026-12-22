# MeshNav 实车导航

在仓库根目录运行 `./mesh_test.sh`。脚本会先删除 `mesh_nav_ws/cache` 里的网格缓存。重定位进入 `TRACKING` 后，启动 `meshnav_bringup/meshnav_navigator.launch.py`，默认打开 RViz。使用 `START_RVIZ=false ./mesh_test.sh` 可关闭导航 RViz。

安装 LVR2 25.2.4 开发包（Ubuntu 22.04 amd64 使用 `liblvr2-meshnav-dev`）。用 rosdep 安装其他依赖时加上 `--skip-keys lvr2`。脚本从外部传感器工作空间（默认 `../27_Navigation`，可设置 `SENSOR_WS`）启动 `registration`。

从仓库根目录构建导航工作空间。

```bash
source /opt/ros/humble/setup.bash
cd mesh_nav_ws
colcon build --packages-up-to meshnav_bringup pcl_obstacle_point_subtraction
```

实车导航接口和行为树位于 `mesh_nav_ws/src/meshnav_bringup/config/`。协调器向 `/sentry_scan/task/path_in` 发布 `scan_planner_msgs/ReferencePath`，由外部 SCAN 局部规划器执行。RViz 使用 `/meshnav_navigator/global_path_view` 显示路径。工作空间包含实车版 `scan_planner_msgs` 消息定义，部署时请保持与局部规划器版本一致。
