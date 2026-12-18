# PolarBear 2025 仿真底盘

车模、PI 驱动配置、真值定位和驻停控制取自 ee49e30。仓库根目录执行 `./start_mesh_nav.sh` 启动完整仿真。单独启动底盘使用 `ros2 launch pb_vehicle_adapter meshnav_pb_sim.launch.py`。资源目录由 PB_THIRD_PARTY 指定，PB_GUI=false 可关闭 Gazebo GUI。
