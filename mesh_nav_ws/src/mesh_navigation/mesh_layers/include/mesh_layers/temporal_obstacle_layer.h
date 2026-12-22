#ifndef MESH_LAYERS__TEMPORAL_OBSTACLE_LAYER_H
#define MESH_LAYERS__TEMPORAL_OBSTACLE_LAYER_H

#include <mesh_layers/obstacle_layer.h>

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

/* ============================================================================
 * TemporalObstacleLayer —— STVL 风格的"带记忆"障碍层
 *
 * 核心思想：不存储"哪里是障碍"，只存储"什么时候在哪里看到过东西"；每帧由
 * 存活的历史记录重新推导出 lethal 顶点集合。几何投影（TF、距离裁剪、向下
 * 打射线）由父类 ObstacleLayer 完成，本类只负责时间维度：记忆、去重、过期。
 *
 * 每帧数据流：
 *   /dynamic_obstacles
 *     │ 父类 projectObservations()：回波沿 down_axis 投到网格面
 *     ▼
 *   ObservationRecord（体素+面 去重）
 *     │ ① 本帧看到的记录被"覆盖刷新"
 *     │ ② 本帧没看到的记录按清除策略老化，到期删除
 *     ▼
 *   active 顶点并集 → commitLethalSet() → obstacle_inflation → final
 *
 * 三条不变量：
 *   1. 只有合法且新鲜的帧才能修改历史；其余帧只丢日志（断流时障碍保持原样）。
 *   2. 先标记、后老化：避免断流后刚看到的障碍被旧年龄立即清除。
 *   3. 时间用整数纳秒；时钟跳变只通过 epoch 计数传递，回调里不改历史。
 * ========================================================================== */

namespace mesh_layers
{
// 视锥几何实现位于 src/stvl_frustum/（STVL 上游裁剪版，见其 UPSTREAM.md）。
namespace stvl { class ThreeDimensionalLidarFrustum; }

class TemporalObstacleLayer : public ObstacleLayer
{
public:
  TemporalObstacleLayer();
  ~TemporalObstacleLayer() override;

protected:
  // 读参数 + 校验，然后交给父类声明投影参数、创建视锥与订阅。
  bool initialize() override;
  // 把 YAML 的仰角上下限换算成视锥模型的竖直张角与中心偏移。
  bool configureProjection() override;
  // 每帧点云的主流程；各步骤由下方的私有方法实现。
  void processPointCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) override;

private:
  friend struct TemporalObstacleLayerTestAccess;

  // ---- 历史表的数据类型 ------------------------------------------------
  // 键 = 三维体素索引 + 命中面 ID：体素化吸收回波的微小抖动，face 区分同一
  // 体素内朝向不同的面（桌子侧面与桌面边缘的顶点集不同，不能合并）。
  struct ObservationKey
  {
    int64_t x, y, z;
    size_t face;
    bool operator==(const ObservationKey& other) const;
  };

  // face 种子 + boost 风格哈希混合，避免相邻体素产生相近的哈希值。
  struct KeyHash { size_t operator()(const ObservationKey& key) const; };

  // 一条存活记录 = 某个体素+面最近被观测到过。
  struct ObservationRecord
  {
    Eigen::Vector3d point_in_map;   // 回波真实三维位置（视锥判断要用真实高度）
    std::array<lvr2::VertexHandle, 3> vertices;  // 命中面的三个顶点
    int64_t last_seen;              // 最后一次被看到的帧时间戳 [ns]
    std::optional<int64_t> visible_missing_since;  // 仅 visible_timeout：视野内连续缺失起点 [ns]
    double decay_age = 0.0;         // 累计虚拟年龄 [s]（含视野加速量）
    int64_t decay_updated = 0;      // decay_age 的记账基准时刻 [ns]
  };

  // 一帧解析出的坐标变换（lookupTransforms() 的返回值）。
  // 测量原点在点云坐标系的位姿 = cloud_from_lidar * Translation(sensor_offset_)，
  // 由 processPointCloud() 负责拼接。
  struct Transforms
  {
    Eigen::Isometry3d cloud_from_lidar;   // 点云坐标系 ← 雷达 link
    Eigen::Isometry3d map_from_reference; // map ← 定位参考系(odom)
  };

  // 一帧的位姿快照，仅用于检测定位跳变。
  struct PoseState
  {
    Eigen::Isometry3d map_from_reference;
    Eigen::Isometry3d map_from_sensor;
    int64_t stamp;
  };

  // ---- 初始化 ----------------------------------------------------------
  void resetState();
  bool readParameters();
  // 所有跨参数约束集中在此校验，返回 false 表示配置非法、拒绝启动。
  bool validConfiguration(double keep, double visible, double max_age,
                          double jump_interval, double jump_degrees,
                          const std::vector<double>& offset) const;
  // 注册时钟跳变回调：只推进 epoch，清理推迟到下一帧有效数据。
  void registerClockJumpHandler();

  // ---- 每帧处理的步骤 ---------------------------------------------------
  bool validFrame(const sensor_msgs::msg::PointCloud2& msg) const;
  std::optional<Transforms> lookupTransforms(const mesh_map::MeshMap& map,
                                             const std::string& cloud_frame) const;
  // 预计算所有键；任一坐标非法则返回 nullopt，整帧丢弃，绝不半帧提交。
  std::optional<std::vector<ObservationKey>> keysOf(const ProjectedFrame& frame) const;
  void updateFrustum(const Eigen::Isometry3d& map_from_sensor);
  // 先标记：本帧看到的记录整体覆盖（年龄归零），必须在老化之前调用。
  void markSeen(const ProjectedFrame& frame, const std::vector<ObservationKey>& keys, int64_t ns);
  // 后老化：返回本帧应存活的全部顶点（本帧看到的 + 尚未过期的）。
  std::set<lvr2::VertexHandle> ageHistory(int64_t ns);
  bool applyStvlDecay(ObservationRecord& record, int64_t ns) const;   // 返回 true 表示过期
  bool visibleTimeoutExpired(ObservationRecord& record, int64_t ns) const;
  void warnStaleCloud(int64_t ns, int64_t now) const;
  void warnStaleAfterProjection(int64_t ns, int64_t now) const;

  // ---- 工具 ------------------------------------------------------------
  std::optional<ObservationKey> makeKey(const ProjectedObservation& observation) const;
  bool fresh(int64_t stamp, int64_t now) const;
  bool poseJumped(const PoseState& pose) const;
  uint64_t observeClock(int64_t now);

  // ---- 参数（全部 read_only：改 YAML 后重启生效）------------------------
  std::string clearing_mode_ = "stvl";   // stvl | visible_timeout
  int64_t decay_model_ = 0;              // -1 持久 | 0 线性 | 1 指数
  double decay_acceleration_ = 0.0;      // 视野加速项 a [1/s^2]，0 关闭
  double history_voxel_size_ = 0.05;     // 去重体素边长 [m]
  int64_t keep_ns_ = 10000000000LL;      // 寿命 [ns]（语义随 decay_model 变化）
  int64_t visible_ns_ = 100000000LL;     // visible_timeout 的缺失窗口 [ns]
  int64_t max_age_ns_ = 300000000LL;     // 点云最大年龄 [ns]，超龄帧不采纳
  std::string sensor_frame_;             // 雷达 TF 坐标系
  Eigen::Vector3d sensor_offset_ = Eigen::Vector3d::Zero();  // 测量原点相对 link 的偏移 [m]
  double min_sensor_range_ = 0.10;       // 球面最小有效距离 [m]
  double horizontal_fov_deg_ = 360.0;    // 水平 FOV [deg]
  double vertical_min_deg_ = -7.0;       // 竖直 FOV 下界 [deg]
  double vertical_max_deg_ = 52.0;       // 竖直 FOV 上界 [deg]
  std::string reference_frame_;          // 定位参考系（用于跳变检测）
  double jump_translation_ = 0.75;       // 平移跳变阈值 [m]
  double jump_rotation_ = M_PI / 4.0;    // 旋转跳变阈值 [rad]
  int64_t jump_interval_ns_ = 200000000LL;  // 只在此时长内比较雷达位姿跳变 [ns]

  // ---- 状态 ------------------------------------------------------------
  std::unique_ptr<stvl::ThreeDimensionalLidarFrustum> frustum_;
  // 全部历史记录；只在订阅回调（互斥回调组）中读写，因此无需加锁。
  std::unordered_map<ObservationKey, ObservationRecord, KeyHash> history_;
  std::optional<PoseState> previous_pose_;
  std::optional<int64_t> last_stamp_;    // 上次接受帧的时间戳 [ns]
  std::optional<int64_t> last_clock_;    // 上次 observeClock 的时间 [ns]
  std::weak_ptr<const void> history_mesh_;  // 历史所基于的网格（换图时整体作废）
  std::atomic<uint64_t> clock_epoch_{0};    // 时钟纪元计数（跨线程安全）
  uint64_t accepted_epoch_ = 0;             // history_ 建立时的 epoch
  rclcpp::JumpHandler::SharedPtr clock_jump_handler_;
};
}  // namespace mesh_layers

#endif  // MESH_LAYERS__TEMPORAL_OBSTACLE_LAYER_H
