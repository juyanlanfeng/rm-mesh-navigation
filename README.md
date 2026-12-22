# MeshNav 实车导航

在仓库根目录运行 `./mesh_test.sh`。脚本会先删除 `mesh_nav_ws/cache` 里的网格缓存。重定位进入 `TRACKING` 后，启动 `meshnav_bringup/meshnav_navigator.launch.py`，默认打开 RViz。使用 `START_RVIZ=false ./mesh_test.sh` 可关闭导航 RViz。

在实车上配置好依赖后，可从仓库根目录构建导航工作空间。

```bash
source /opt/ros/humble/setup.bash
cd mesh_nav_ws
colcon build --packages-up-to meshnav_bringup registration
```

实车导航接口和行为树位于 `mesh_nav_ws/src/meshnav_bringup/config/`。协调器把全局路径发布到 `/meshnav/global_path`，由局部规划器执行，本包不向底盘发布速度。
