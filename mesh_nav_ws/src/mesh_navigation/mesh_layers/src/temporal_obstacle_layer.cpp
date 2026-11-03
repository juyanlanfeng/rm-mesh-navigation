#include <mesh_layers/temporal_obstacle_layer.h>
#include <mesh_map/mesh_map.h>
#include <mesh_map/timer.h>
#include "stvl_frustum/three_dimensional_lidar_frustum.hpp"

#include <chrono>
#include <cmath>
#include <pluginlib/class_list_macros.hpp>

namespace mesh_layers
{
  namespace
  {
    // 参数时间量的上限：只为"秒 → 纳秒"换算留 int64 余量，不是物理限制。
    constexpr double kMaxDurationSeconds = 1e9;
    // 允许点云时间戳最多领先墙钟 1 ms，只用于吸收时钟精度误差。
    constexpr int64_t kFutureToleranceNs = 1000000;
    // 周期告警的节流周期 [ms]。
    constexpr int kLogThrottleMs = 5000;
    // STVL 时间模型（与 YAML 的 decay_model 取值一致）。
    constexpr int64_t kLinearDecay = 0;
    constexpr int64_t kExponentialDecay = 1;
    constexpr int64_t kPersistentDecay = -1;
    // 清除模式（与 YAML 的 clearing_mode 取值一致）。
    constexpr const char* kStvlClearing = "stvl";
    constexpr const char* kVisibleTimeoutClearing = "visible_timeout";

    bool validDuration(double seconds) {
      return std::isfinite(seconds) && seconds >= 0.0 && seconds <= kMaxDurationSeconds;
    }

  }  // namespace

  /* ------------------------------------------------------------------------
   * 历史键
   * ---------------------------------------------------------------------- */
  TemporalObstacleLayer::TemporalObstacleLayer() = default;
  TemporalObstacleLayer::~TemporalObstacleLayer() = default;

  bool TemporalObstacleLayer::ObservationKey::operator==(const ObservationKey& other) const
  {
    return x == other.x && y == other.y && z == other.z && face == other.face;
  }

  size_t TemporalObstacleLayer::KeyHash::operator()(const ObservationKey& key) const
  {
    size_t seed = std::hash<size_t>{}(key.face);
    for (const auto value : {key.x, key.y, key.z})
      seed ^= std::hash<int64_t>{}(value) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    return seed;
  }

  /* ------------------------------------------------------------------------
   * 初始化
   * ---------------------------------------------------------------------- */
  bool TemporalObstacleLayer::initialize()
  {
    // 本层所有参数只读（改 YAML 后重启），并由该标志让父类也跳过热更新回调。
    fixed_parameters_ = true;
    // 交给父类做参数声明默认值的兜底；YAML 中的同名参数会覆盖它们。
    config_.max_obstacle_dist = 8.0;
    config_.robot_height = 0.50;

    resetState();
    if (!readParameters()) return false;
    registerClockJumpHandler();

    // 父类声明 topic/qos/robot_height/max_obstacle_dist，调用 configureProjection()
    // 创建 frustum_，最后创建订阅。订阅一旦建立就可能立刻回调，故顺序不可颠倒。
    return ObstacleLayer::initialize();
  }

  void TemporalObstacleLayer::resetState()
  {
    history_.clear();
    previous_pose_.reset();
    last_stamp_.reset();
    last_clock_.reset();
    history_mesh_.reset();
  }

  bool TemporalObstacleLayer::readParameters()
  {
    // 统一声明：read_only + 追加"改 YAML 重启"提醒。
    // 重复调用 declare_parameter 返回已声明的值，因此 YAML 配置优先于默认值。
    const auto parameter = [this](const std::string& name, const auto& value,
                                const std::string& description)
    {
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      descriptor.read_only = true;
      descriptor.description = description + " Change YAML and restart to reconfigure.";
      return node_->declare_parameter(layer_namespace_ + "." + name, value, descriptor);
    };

    history_voxel_size_ = parameter("history_voxel_size", 0.05, "History deduplication voxel size [m].");
    clearing_mode_ = parameter("clearing_mode", std::string(kStvlClearing),
      "Temporal clearing: stvl (age decay) or visible_timeout (legacy missing-return window).");
    decay_model_ = parameter("decay_model", int64_t{0}, "STVL decay model: 0 linear, 1 exponential, -1 persistent.");
    decay_acceleration_ = parameter("decay_acceleration", 0.0,
      "STVL frustum acceleration [1/s^2]; zero disables accelerated clearing of unobserved surfaces.");
    const double keep = parameter("obstacle_keep_time", 10.0,
      "STVL voxel_decay parameter; linear lifetime [s], exponential scale, ignored for persistent.");
    const double visible = parameter("visible_keep_time", 0.10,
      "Legacy visible_timeout mode only: continuous missing-in-view window [s].");
    const double max_age = parameter("max_observation_age", 0.30, "Maximum observation age at commit [s].");
    sensor_frame_ = parameter("sensor_frame", std::string("front_mid360"), "Lidar TF frame.");
    const auto offset = parameter("sensor_offset_xyz", std::vector<double>{0.0, 0.0, 0.03},
      "Measurement origin offset in the lidar link frame [m].");
    min_sensor_range_ = parameter("min_sensor_range", 0.10, "Minimum spherical clearing range [m].");
    horizontal_fov_deg_ = parameter("horizontal_fov_deg", 360.0, "Horizontal FOV about sensor +X [deg].");
    vertical_min_deg_ = parameter("vertical_fov_min_deg", -7.0, "Minimum elevation [deg].");
    vertical_max_deg_ = parameter("vertical_fov_max_deg", 52.0, "Maximum elevation [deg].");
    reference_frame_ = parameter("localization_reference_frame", std::string("odom"),
      "Continuous odometry reference used to detect localization jumps.");
    jump_translation_ = parameter("pose_jump_translation", 0.75, "Pose jump translation threshold [m].");
    const double jump_degrees = parameter("pose_jump_rotation_deg", 45.0, "Pose jump angle threshold [deg].");
    const double jump_interval = parameter("pose_jump_max_interval", 0.20,
      "Maximum frame interval for sensor-pose jump checks [s].");

    if (!validConfiguration(keep, visible, max_age, jump_interval, jump_degrees, offset))
      return false;

    // Eigen 不检查 NaN/Inf，偏移向量需单独验证。
    sensor_offset_ = Eigen::Vector3d(offset[0], offset[1], offset[2]);
    if (!sensor_offset_.allFinite())
    {
      RCLCPP_ERROR(get_logger(), "sensor_offset_xyz must contain three finite values");
      return false;
    }

    // 秒 → 纳秒只在这里做一次，运行期全部是整数运算。
    keep_ns_ = rclcpp::Duration::from_seconds(keep).nanoseconds();
    visible_ns_ = rclcpp::Duration::from_seconds(visible).nanoseconds();
    max_age_ns_ = rclcpp::Duration::from_seconds(max_age).nanoseconds();
    jump_interval_ns_ = rclcpp::Duration::from_seconds(jump_interval).nanoseconds();
    jump_rotation_ = jump_degrees * M_PI / 180.0;
    return true;
  }

  bool TemporalObstacleLayer::validConfiguration(
    double keep, double visible, double max_age, double jump_interval,
    double jump_degrees, const std::vector<double>& offset) const
  {
    // 按五组约束校验；每组用独立的布尔量表达，报错信息统一。
    const bool mode_ok =
      clearing_mode_ == kStvlClearing || clearing_mode_ == kVisibleTimeoutClearing;
    const bool model_ok =
      decay_model_ == kPersistentDecay || decay_model_ == kLinearDecay || decay_model_ == kExponentialDecay;
    const bool timing_ok =
      std::isfinite(decay_acceleration_) && decay_acceleration_ >= 0.0 &&
      std::isfinite(history_voxel_size_) && history_voxel_size_ > 0.0 &&
      validDuration(keep) && validDuration(visible) && validDuration(max_age) &&
      validDuration(jump_interval) &&
      // 视野内缺失窗口不能长于总寿命，否则永远等不到它先到期。
      (clearing_mode_ != kVisibleTimeoutClearing || visible <= keep);
    const bool sensor_ok =
      !sensor_frame_.empty() && !reference_frame_.empty() && offset.size() == 3 &&
      std::isfinite(min_sensor_range_) && min_sensor_range_ >= 0.0 &&
      std::isfinite(horizontal_fov_deg_) && horizontal_fov_deg_ > 0.0 &&
      horizontal_fov_deg_ <= 360.0 &&
      // 仰角必须留在 (-90°, 90°) 内，否则 tan 发散、视锥张角算不出来。
      std::isfinite(vertical_min_deg_) && std::isfinite(vertical_max_deg_) &&
      vertical_min_deg_ > -90.0 && vertical_max_deg_ < 90.0 &&
      vertical_min_deg_ < vertical_max_deg_;
    const bool jump_ok =
      std::isfinite(jump_translation_) && jump_translation_ > 0.0 &&
      std::isfinite(jump_degrees) && jump_degrees > 0.0 && jump_degrees <= 180.0;

    if (mode_ok && model_ok && timing_ok && sensor_ok && jump_ok) return true;

    RCLCPP_ERROR(get_logger(), "Invalid temporal obstacle parameters; check ranges, lifetimes and FOV limits");
    return false;
  }

  void TemporalObstacleLayer::registerClockJumpHandler()
  {
    // 时间源切换、倒退、复位都会触发回调。回调可能在任意线程执行，因此只推进
    // 原子 epoch，不碰 history_；真正的清理推迟到下一帧有效数据。
    rcl_jump_threshold_t threshold{};
    threshold.on_clock_change = true;
    threshold.min_backward.nanoseconds = -1;
    clock_jump_handler_ = node_->get_clock()->create_jump_callback(nullptr,
      [this](const rcl_time_jump_t&) { clock_epoch_.fetch_add(1); }, threshold);
    accepted_epoch_ = clock_epoch_.load();
  }

  bool TemporalObstacleLayer::configureProjection()
  {
    if (min_sensor_range_ >= config_.max_obstacle_dist)
    {
      RCLCPP_ERROR(get_logger(), "min_sensor_range must be smaller than max_obstacle_dist");
      return false;
    }
    // 仰角换成竖直斜率 l = tan(min)、u = tan(max)，再换算成视锥模型需要的
    // 总张角与中心偏移：vFOV = 2·atan((u−l)/2)，offset = atan((u+l)/2)。
    // MID360 的 -7°~+52° 是非对称视野，offset 不为 0，必须单独传入。
    const double lower = std::tan(vertical_min_deg_ * M_PI / 180.0);
    const double upper = std::tan(vertical_max_deg_ * M_PI / 180.0);
    // 参数顺序：vFOV, vFOV offset, padding, hFOV, min_dist, max_dist
    frustum_ = std::make_unique<stvl::ThreeDimensionalLidarFrustum>(
      2.0 * std::atan((upper - lower) / 2.0), std::atan((upper + lower) / 2.0), 0.0,
      horizontal_fov_deg_ * M_PI / 180.0, min_sensor_range_, config_.max_obstacle_dist);
    return true;
  }

  /* ------------------------------------------------------------------------
   * 每帧处理的步骤
   * ---------------------------------------------------------------------- */
  bool TemporalObstacleLayer::validFrame(const sensor_msgs::msg::PointCloud2& msg) const
  {
    // 时间戳字段越界或点云布局/长度不可解析：这一帧无法解释，保留历史。
    if (msg.header.stamp.sec >= 0 && msg.header.stamp.nanosec < 1000000000U && validCloudLayout(msg))
      return true;

    RCLCPP_WARN_THROTTLE(get_logger(), *node_->get_clock(), kLogThrottleMs,
      "Skipping obstacle cloud: invalid timestamp or XYZ layout (frame='%s', points=%u x %u)",
      msg.header.frame_id.c_str(), msg.width, msg.height);
    return false;
  }

  std::optional<TemporalObstacleLayer::Transforms> TemporalObstacleLayer::lookupTransforms(
    const mesh_map::MeshMap& map, const std::string& cloud_frame) const
  {
    try
    {
      // 用"最新可用"TF 而不是点云时间戳：odom→base_link 是 10 Hz 且紧贴点云发布，
      // 按点云时刻查会请求未来变换，在这个单线程回调里等待并超时。
      const auto sensor_tf = map.tf2Buffer().lookupTransform(
        cloud_frame, sensor_frame_, rclcpp::Time(0), config_.tf_tolerance);
      const auto reference_tf = map.tf2Buffer().lookupTransform(
        map.mapFrame(), reference_frame_, rclcpp::Time(0), config_.tf_tolerance);
      Transforms transforms;
      if (!transformToEigen(sensor_tf.transform, transforms.cloud_from_lidar) ||
          !transformToEigen(reference_tf.transform, transforms.map_from_reference))
        return std::nullopt;
      return transforms;
    }
    catch (const tf2::TransformException& ex)
    {
      // TF 缺失不等于"这一帧是空的"：保留历史，不能让旧障碍被清掉。
      RCLCPP_WARN_THROTTLE(get_logger(), *node_->get_clock(), kLogThrottleMs,
        "Keeping obstacle history: required sensor/localization TF unavailable: %s", ex.what());
      return std::nullopt;
    }
  }

  std::optional<std::vector<TemporalObstacleLayer::ObservationKey>>
  TemporalObstacleLayer::keysOf(const ProjectedFrame& frame) const
  {
    // 先把所有键算完再动 history_：任一坐标溢出 int64 就整帧丢弃，
    // 历史中不会出现"一半本帧、一半旧帧"的中间状态。
    std::vector<ObservationKey> keys;
    keys.reserve(frame.observations.size());
    for (const auto& observation : frame.observations)
    {
      const auto key = makeKey(observation);
      if (!key) return std::nullopt;
      keys.push_back(*key);
    }
    return keys;
  }

  void TemporalObstacleLayer::updateFrustum(const Eigen::Isometry3d& map_from_sensor)
  {
    // SetPosition/SetOrientation 只存值并让模型失效，TransformModel() 才真正
    // 预计算；漏掉最后一步会让 IsInside() 恒为 false（静默失效）。
    geometry_msgs::msg::Point position;
    position.x = map_from_sensor.translation().x();
    position.y = map_from_sensor.translation().y();
    position.z = map_from_sensor.translation().z();
    const Eigen::Quaterniond rotation(map_from_sensor.rotation());
    geometry_msgs::msg::Quaternion orientation;
    orientation.w = rotation.w();
    orientation.x = rotation.x();
    orientation.y = rotation.y();
    orientation.z = rotation.z();
    frustum_->SetPosition(position);
    frustum_->SetOrientation(orientation);
    frustum_->TransformModel();
  }

  void TemporalObstacleLayer::markSeen(const ProjectedFrame& frame,
    const std::vector<ObservationKey>& keys, int64_t ns)
  {
    for (size_t i = 0; i < frame.observations.size(); ++i)
    {
      // 覆盖而不是续命：年龄归零、缺失窗口清空，从本帧重新计时。
      const auto& observation = frame.observations[i];
      history_.insert_or_assign(keys[i], ObservationRecord{
        observation.point_in_map, observation.vertices, ns, std::nullopt, 0.0, ns});
    }
  }

  std::set<lvr2::VertexHandle> TemporalObstacleLayer::ageHistory(int64_t ns)
  {
    std::set<lvr2::VertexHandle> active;
    for (auto it = history_.begin(); it != history_.end();)
    {
      ObservationRecord& record = it->second;
      // 本帧标记过的记录（last_seen == ns）不老化，只并入顶点集。
      const bool expired = record.last_seen != ns &&
        (clearing_mode_ == kStvlClearing ? applyStvlDecay(record, ns)
                                         : visibleTimeoutExpired(record, ns));
      if (expired)
      {
        it = history_.erase(it);
        continue;
      }
      // 多个记录可能共享顶点，std::set 自动去重。
      active.insert(record.vertices.begin(), record.vertices.end());
      ++it;
    }
    return active;
  }

  bool TemporalObstacleLayer::applyStvlDecay(ObservationRecord& record, int64_t ns) const
  {
    // 与上游 STVL 的有效观测时间一致：
    //   age        = 累计年龄 + 距上次记账的真实时间
    //   remaining  = lifetime − age（线性）或 lifetime·e^(−age)（指数）
    //   acceleration = a·age³/6（仅当点在视锥内且 a > 0）
    //   remaining < acceleration 时过期（严格小于，沿用上游边界），
    //   否则把加速量累加进 age，使下次老化更快。
    if (decay_model_ == kPersistentDecay) return false;

    const double age = record.decay_age + (ns - record.decay_updated) / 1e9;
    const double lifetime = keep_ns_ / 1e9;
    const double remaining = decay_model_ == kLinearDecay
      ? lifetime - age : lifetime * std::exp(-age);
    const double acceleration =
      decay_acceleration_ > 0.0 && frustum_->IsInside(record.point_in_map)
        ? decay_acceleration_ * age * age * age / 6.0 : 0.0;
    if (remaining - acceleration < 0.0) return true;

    record.decay_age = age + acceleration;
    record.decay_updated = ns;
    return false;
  }

  bool TemporalObstacleLayer::visibleTimeoutExpired(ObservationRecord& record, int64_t ns) const
  {
    // 绝对寿命到期。
    if (ns - record.last_seen >= keep_ns_) return true;

    // 已离开视野：缺失窗口作废，等重新进入视野再重新计时。
    if (!frustum_->IsInside(record.point_in_map))
    {
      record.visible_missing_since.reset();
      return false;
    }
    // 在视野内却连续缺失超过 visible_ns_：视为已清除。
    if (!record.visible_missing_since) record.visible_missing_since = ns;
    return ns - *record.visible_missing_since >= visible_ns_;
  }

  void TemporalObstacleLayer::warnStaleCloud(int64_t ns, int64_t now) const
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *node_->get_clock(), kLogThrottleMs,
      "Keeping obstacle history: cloud age %.3f s is outside [-0.001, %.3f] s; "
      "check upstream processing/queue latency and clock synchronization",
      (now - ns) / 1e9, max_age_ns_ / 1e9);
  }

  void TemporalObstacleLayer::warnStaleAfterProjection(int64_t ns, int64_t now) const
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *node_->get_clock(), kLogThrottleMs,
      "Keeping obstacle history: cloud age %.3f s after TF/projection is outside [-0.001, %.3f] s",
      (now - ns) / 1e9, max_age_ns_ / 1e9);
  }

  /* ------------------------------------------------------------------------
   * 工具
   * ---------------------------------------------------------------------- */
  std::optional<TemporalObstacleLayer::ObservationKey> TemporalObstacleLayer::makeKey(
    const ProjectedObservation& observation) const
  {
    // 体素索引用 floor：负坐标也能落到正确的格子。
    // 上界用 ldexp(1,63) 作独占上界（INT64_MAX 转 double 会进位）；
    // 越界或 NaN 返回 nullopt，调用方据此整帧丢弃。
    std::array<int64_t, 3> index;
    for (size_t axis = 0; axis < index.size(); ++axis)
    {
      const double value = std::floor(observation.point_in_map[axis] / history_voxel_size_);
      if (!(value >= -std::ldexp(1.0, 63) && value < std::ldexp(1.0, 63)))
        return std::nullopt;
      index[axis] = static_cast<int64_t>(value);
    }
    return ObservationKey{index[0], index[1], index[2], observation.face.idx()};
  }

  bool TemporalObstacleLayer::fresh(int64_t stamp, int64_t now) const
  {
    // 只接受年龄落在 [−1 ms, max_age] 的帧：负侧容忍 1 ms 时钟精度误差，
    // 正侧拒绝积压的旧帧，避免旧数据覆盖新历史。
    return stamp > 0 && now >= 0 &&
      now - stamp >= -kFutureToleranceNs && now - stamp <= max_age_ns_;
  }

  bool TemporalObstacleLayer::poseJumped(const PoseState& pose) const
  {
    if (!previous_pose_) return false;

    const auto jumped = [this](const Eigen::Isometry3d& before, const Eigen::Isometry3d& after)
    {
      return (before.translation() - after.translation()).norm() > jump_translation_ ||
        Eigen::Quaterniond(before.rotation()).angularDistance(
          Eigen::Quaterniond(after.rotation())) > jump_rotation_;
    };
    // 定位参考系（map←odom）任何间隔下的突变都不可信。
    if (jumped(previous_pose_->map_from_reference, pose.map_from_reference)) return true;
    // 雷达位姿正常情况下随行驶变化，只在短间隔内比较，长间隔位移不算跳变。
    const auto interval = pose.stamp - previous_pose_->stamp;
    return interval >= 0 && interval <= jump_interval_ns_ &&
      jumped(previous_pose_->map_from_sensor, pose.map_from_sensor);
  }

  uint64_t TemporalObstacleLayer::observeClock(int64_t now)
  {
    // 时间倒退（时钟重置/仿真时间重来）时推进 epoch；返回最新 epoch 供调用方
    // 判断这一帧是否跨越了时钟跳变。
    if (last_clock_ && now < *last_clock_) clock_epoch_.fetch_add(1);
    last_clock_ = now;
    return clock_epoch_.load();
  }

  /* ------------------------------------------------------------------------
   * 主流程
   * ---------------------------------------------------------------------- */
  void TemporalObstacleLayer::processPointCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg)
  {
    using Timer = mesh_map::LayerTimer;
    const auto start = Timer::Clock::now();
    const int64_t now = node_->now().nanoseconds();
    const uint64_t epoch = observeClock(now);

    // 1. 帧合法性、新鲜度、顺序。任何一项不过关都只丢这一帧，历史保持原样。
    if (!validFrame(*msg)) return;
    const rclcpp::Time stamp(msg->header.stamp, node_->get_clock()->get_clock_type());
    const int64_t ns = stamp.nanoseconds();
    if (!fresh(ns, now)) { warnStaleCloud(ns, now); return; }
    // 同一 epoch 内时间戳不增 = 重复或乱序帧，丢弃以免状态被旧帧回退。
    if (epoch == accepted_epoch_ && last_stamp_ && ns <= *last_stamp_) return;

    // 2. TF + 投影。测量原点 = 雷达 link 位姿 × 局部偏移，用于径向裁剪。
    const auto map = map_ptr_.lock();
    if (!map || !map->mesh()) return;
    const auto transforms = lookupTransforms(*map, msg->header.frame_id);
    if (!transforms) return;
    const Eigen::Isometry3d cloud_from_sensor =
      transforms->cloud_from_lidar * Eigen::Translation3d(sensor_offset_);
    const auto tf_ready = Timer::Clock::now();

    ProjectedFrame frame;
    if (!projectObservations(*msg, frame, cloud_from_sensor.translation())) return;
    const auto projected = Timer::Clock::now();

    // 3. 键预检 + 提交前复检（TF/投影期间时钟可能跳变，帧也可能变旧）。
    const auto keys = keysOf(frame);
    if (!keys) return;
    const int64_t commit_now = node_->now().nanoseconds();
    if (observeClock(commit_now) != epoch) return;
    if (!fresh(ns, commit_now)) { warnStaleAfterProjection(ns, commit_now); return; }

    // 4. 更新世界锚点：时钟跳变、换网格、定位跳变都会让旧历史失去意义。
    const PoseState pose{
      transforms->map_from_reference, frame.map_from_cloud * cloud_from_sensor, ns};
    const bool reset = epoch != accepted_epoch_ ||
      history_mesh_.lock().get() != map->mesh().get() || poseJumped(pose);
    if (reset) history_.clear();

    // 5. 先标记、后老化，得到本帧应存活的全部顶点。
    updateFrustum(pose.map_from_sensor);
    markSeen(frame, *keys, ns);
    std::set<lvr2::VertexHandle> active = ageHistory(ns);

    // 6. 帧被完整接受后才推进状态基准；中途 return 时基准保持不变。
    accepted_epoch_ = epoch;
    last_stamp_ = ns;
    previous_pose_ = pose;
    history_mesh_ = map->mesh();
    const auto history_done = Timer::Clock::now();
    // 父类只在 lethal 集合真变化时通知下游，纯刷新不会触发重算。
    const size_t changed = commitLethalSet(stamp, std::move(active));
    const auto finished = Timer::Clock::now();

    Timer::recordUpdateDuration(layer_name_, stamp, tf_ready - start,
      history_done - tf_ready, finished - history_done);
    const auto milliseconds =
      [](auto duration) { return std::chrono::duration<double, std::milli>(duration).count(); };
    RCLCPP_DEBUG_THROTTLE(get_logger(), *node_->get_clock(), kLogThrottleMs,
      "Temporal obstacles: records=%zu changed=%zu age=%.1fms TF=%.2fms projection=%.2fms "
      "history=%.2fms downstream=%.2fms",
      history_.size(), changed, (commit_now - ns) / 1e6, milliseconds(tf_ready - start),
      milliseconds(projected - tf_ready), milliseconds(history_done - projected),
      milliseconds(finished - history_done));
  }
}  // namespace mesh_layers

PLUGINLIB_EXPORT_CLASS(mesh_layers::TemporalObstacleLayer, mesh_map::AbstractLayer)
