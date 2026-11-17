建议把改造分成两件事：**用 C++ 封装可靠的 MBF 通信和任务生命周期，再用行为树编排导航策略。** 巡航、追击、等待、恢复都复用这套执行能力。

我看了当前 Python navigator、两个 C++ 草稿、启动配置，以及 MBF 对应的 Action 实现。下面先讲现有实现，再给出可以按阶段落地的方案。

---

先明确 navigator 在系统中的位置。它负责“什么时候规划、执行哪条路径、何时取消和重试”，实际规划和速度计算在 MBF 内完成。

```mermaid
flowchart TD
    A["RViz 目标 /rviz/goal_pose"] --> B["meshnav_navigator<br/>任务协调"]
    B -->|"GetPath：请求规划"| C["MBF / mesh_planner"]
    C -->|"返回路径"| B
    B -->|"ExePath：执行路径"| D["MBF / mesh_controller"]
    D -->|"当前位置、剩余距离、执行结果"| B
    B -->|"CheckPath：检查剩余路线"| E["当前网格代价"]
    E --> B
    D -->|"/nav/cmd_vel<br/>TwistStamped"| F["速度适配器"]
    F -->|"/cmd_vel<br/>Twist"| G["底盘驱动"]
```

因此，你正在改造的两个节点职责不同：

| 节点 | 职责 |
|---|---|
| `meshnav_navigator` | 接收目标，协调规划、路径执行、路线检查、取消和重试 |
| `pb_cmd_vel_adapter` | 检查速度消息的坐标系、数值和时效，转换格式，失效时持续发零速 |

行为树主要进入 navigator。速度适配器适合保持为独立 C++ 节点。

### 现有 navigator 是怎么工作的

核心代码在 [meshnav_navigator.py](/home/rainple/nav_test_fix/mesh_nav_ws/src/pb_vehicle_adapter/pb_vehicle_adapter/meshnav_navigator.py:80)。

它没有显式的 `enum State`，而是用 `target`、`active_path`、`plan_busy`、`check_busy`、`executions` 等变量组合出状态，再由 **20 Hz 的 `tick()`** 推进。

完整流程可以按下面七步理解。

**1. 收到新目标，先结束旧任务。**

`new_goal()` 检查目标：

- 坐标系非空；
- 位置和四元数分量都是有限数；
- 四元数不是全零。

随后把目标保存到 `queued_target`，调用 `stop("replacing_goal")`。

这里采用的是“最新目标覆盖待启动目标”的策略。如果连续收到 A、B、C，而旧任务还在取消，最终启动 C。

**2. 等旧任务退出，再启动新任务。**

`stop()` 会：

- 增加 `epoch`，使旧任务回调失效；
- 清空当前目标和路径；
- 异步取消已接收的规划、执行 Action；
- 发布停止原因。

它不会同步等到取消完成。后续 `tick()` 会继续检查旧请求是否结束，确认释放后才启动排队目标。

所以：

> 调用取消接口成功，只表示取消请求已受理；`canceled` 状态才表示当前代码确认旧任务已经退出。

目前如果取消一直不结束，节点会周期性报告 `cancel_timeout`，继续等待，不会强行启动下一任务。

**3. 通过 GetPath 请求规划。**

`request_plan()` 发送：

```text
GetPath.Goal
  target_pose = 当前目标
  use_start_pose = false
  planner = mesh_planner
```

`use_start_pose=false` 表示起点由 MBF 从当前机器人 TF 获取。

Action 分为两段：

```text
发送目标 → 返回是否接收及 goal handle → 返回最终规划结果
```

对应代码是：

```text
request_plan()
    ↓
plan_accepted()
    ↓
plan_done()
    ↓
adopt_plan()
```

规划成功必须同时满足：

```text
ROS Action 状态为 SUCCEEDED
且 MBF outcome 为 SUCCESS
且路径非空
```

不能只检查其中一项。

**4. 通过 ExePath 执行路径。**

`adopt_plan()` 保存路径，增加路径序号，再发送：

```text
ExePath.Goal
  path = 规划结果
  controller = mesh_controller
```

执行期间的 `feedback()` 保存：

- 当前机器人位姿；
- 到目标的距离；
- 最近收到反馈的单调时钟时间。

注意：navigator 自己不计算底盘速度。速度由 MBF 的 `MeshController` 产生。

**5. 定期检查旧路径，畅通就继续执行。**

当前配置中的：

```yaml
planner_frequency: 2.0
```

实际上是**剩余路线检查频率**，不是每秒重新规划两次。

检查前，`remaining_path()` 会构造：

```text
机器人当前位置 → 旧路径上的连接点 → 后续尚未经过的路径
```

它有两个重要作用：

- 不再检查已经走过的路段，避免后方障碍触发重规划；
- 保留机器人回到旧路径的连接段，避免偏离路径时漏检中间障碍。

搜索连接点时，只从上次进度向前搜索一定距离，降低交叉路线处跳到后续路段的可能。

随后调用 `/move_base_flex/check_path_cost`，读取当前网格代价。

**6. 确认受阻，取消旧执行，再规划。**

检查结果对应的行为是：

| 检查结果 | 当前处理 |
|---|---|
| `FREE` | 保持当前执行，不重新规划 |
| `LETHAL`、`OUTSIDE` | 取消旧路径，等待结束，再请求新路径 |
| `UNKNOWN` 等其他状态 | 停止任务并报告失败 |

因此当前策略是：

```text
旧路有效 → 继续走
旧路受阻 → 取消旧执行 → 等待结束 → 重新规划
```

受阻后，如果暂时遇到 `NO_PATH_FOUND`、`BLOCKED_START`、`BLOCKED_GOAL`，会每隔 `0.5 s` 重试，最长等待 `15 s`。

这里有一个容易忽略的区别：**这套重试针对受阻后的替换路径；初次规划失败并不会自动进入相同的等待重试流程。**

**7. 执行完成，结束任务。**

`execution_done()` 同样同时检查 ROS Action 状态和 MBF `outcome`，然后发布 `succeeded` 或 `failed`。

当前主要参数及其实际含义在 [interfaces.yaml](/home/rainple/nav_test_fix/mesh_nav_ws/src/pb_vehicle_adapter/config/interfaces.yaml:4)：

| 参数 | 当前值 | 含义 |
|---|---:|---|
| `planner_frequency` | 2 Hz | 检查当前剩余路线 |
| `pose_timeout` | 2 s | 路线检查所用的反馈位姿允许多久不更新 |
| `path_progress_window` | 2 m | 搜索旧路连接点的前向窗口 |
| `action_timeout` | 15 s | 规划、检查、目标接收等异步请求超时 |
| `replan_patience` | 15 s | 受阻后等待替换路径的时限 |
| `replan_retry_period` | 0.5 s | 暂时无路时的重试间隔 |

`action_timeout` 不是整个导航任务只能执行 15 秒。

### 最需要保留的是异步请求管理

这部分比把 `if/else` 改成 XML 更关键。

当前代码有两个版本号：

| 字段 | 区分什么 | 解决什么问题 |
|---|---|---|
| `epoch` | 前后两个导航任务 | A 任务的迟到结果不能影响 B |
| `sequence` | 同一任务内前后两条执行路径 | 旧路径的取消结果不能结束新路径 |

例如：

```text
任务 A 发出规划请求
    ↓
收到目标 B，取消 A
    ↓
A 的规划结果迟到
```

没有 `epoch`，A 的路径可能被当成 B 的路径执行。

再例如：

```text
路径 P1 受阻，准备换 P2
    ↓
P2 已开始执行
    ↓
P1 返回 CANCELED
```

没有 `sequence`，P1 的取消可能被误认为整个任务失败。

另一个关键变量是 `pending_sends`：**目标已经发出，但尚未收到接收结果，此时还没有可以取消的 handle。** 必须等 handle 迟到后识别它属于旧任务并立即取消。

行为树仍然需要处理这些情况。树节点变为 `FAILURE` 或被 `halt()`，不会自动让远端 MBF 停止。

另外，当前代码所说的“停车后重规划”，实际确认的是 **ExePath 已结束**，没有用真实速度反馈确认车体已经静止。以后若加入“停稳后才能规划”的要求，需要可靠的速度反馈；你前面提到的 `/Odometry.twist` 问题会影响这一判断。

### 你现在的 C++ 草稿到了哪一步

| 文件 | 当前状态及需要处理的地方 |
|---|---|
| [meshnav_navigator.cpp](/home/rainple/nav_test_fix/mesh_nav_ws/src/pb_vehicle_adapter/pb_vehicle_adapter/meshnav_navigator.cpp:25) | 已迁移部分成员变量和参数，`tick()` 为空，尚无完整通信接口和 `main()` |
| [cmd_vel_publisher.cpp](/home/rainple/nav_test_fix/mesh_nav_ws/src/pb_vehicle_adapter/pb_vehicle_adapter/cmd_vel_publisher.cpp:61) | 已有主体，但接收超时检查存在问题，且若干 Python 校验尚未迁移 |
| [package.xml](/home/rainple/nav_test_fix/mesh_nav_ws/src/pb_vehicle_adapter/package.xml:10) | 仍是 `ament_python` |
| [启动文件](/home/rainple/nav_test_fix/mesh_nav_ws/src/pb_vehicle_adapter/launch/meshnav_pb_sim.launch.py:156) | 仍运行 Python 入口，C++ 尚未接入 |

速度草稿中，优先修正这段逻辑：

```cpp
received_age_s = steady_now - last_received_;

if (received_age_s > timeout_s_ || 时间戳无效) {
    error_handle();
    return;
}
```

`last_received_` 只有接收成功后才更新，但首次接收时就检查它，会导致第一条有效消息无法被接受；发生长时间断流后也可能无法恢复。

应该分开处理：

```text
接收回调：
校验本条消息 → 保存命令和接收时间

输出定时器：
检查接收间隔、原始时间戳 → 输出有效命令或零速
```

同时补齐六个速度分量的有限值检查、坐标系检查、参数检查、输入输出话题冲突检查和正常退出发零速。现有 Python 适配器可以直接作为行为规范。

### 建议采用的 C++ 和行为树结构

建议划分成四层：

```text
任务入口
  RViz / 单点导航 Action / 巡航 Action / 追击 Action
                         ↓
TaskSupervisor
  当前任务、抢占、取消、任务代号、切换前清理
                         ↓
BehaviorTree.CPP
  规划 → 执行与检查 → 等待/重试/恢复
                         ↓
MbfGateway + RouteGeometry
  Action/Service 通信、句柄管理、剩余路线计算
                         ↓
现有 MBF 规划器和控制器
```

各层职责需要明确：

- **TaskSupervisor**：保证同一时刻只有一个任务拥有运动执行权，负责新任务抢占、取消和退出清理。
- **行为树**：描述业务策略，例如受阻后等多久、失败是否重试、巡航下一个点是什么。
- **MbfGateway**：统一持有 Action 客户端、请求记录和 goal handle，处理迟到回调。
- **RouteGeometry**：纯几何模块，负责路径裁剪、进度跟踪，便于独立测试。

行为树里的一个节点通常是进程内的一个 C++ 类，不需要为每个叶子节点再启动一个 ROS 节点。

本机已经安装 `behaviortree_cpp_v3 3.8.7`，第一版建议沿用这个版本，与 Humble 环境保持一致。

可以借鉴 Nav2 的组合方式。Humble 自带的[路径失效时重规划行为树](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bt_navigator/behavior_trees/navigate_w_replanning_only_if_path_becomes_invalid.xml)已经表达了相近策略。不过它的规划、执行节点连接 Nav2 接口，你这里需要编写连接 MBF 的节点。

### 第一棵树先实现现有单点导航

建议先实现下面这些节点：

| 节点 | 职责 | 主要返回规则 |
|---|---|---|
| `ValidateGoal` | 校验目标、坐标系、姿态 | 有效成功，无效失败 |
| `ComputeMeshPath` | 请求 MBF GetPath | 等待时 `RUNNING`，有效路径到达后成功 |
| `FollowMeshPath` | 请求 MBF ExePath | 执行中 `RUNNING`，到达后成功 |
| `MonitorRemainingPath` | 定期检查剩余路径 | 通行时保持 `RUNNING`，受阻或检查异常时失败 |
| `StopAndDrain` | 请求取消并等待旧请求结束 | 清理过程中 `RUNNING`，确认释放后成功 |
| `WaitRetry` | 非阻塞等待重试间隔 | 到期前 `RUNNING` |
| `RetryRecoverable` | 判断错误是否可重试，管理重规划时限 | 自定义控制节点 |

树的结构可以这样设计：

```xml
<root main_tree_to_execute="NavigateToPose">
  <BehaviorTree ID="NavigateToPose">
    <Sequence>
      <ValidateGoal goal="{goal}" error="{nav_error}"/>

      <RetryRecoverable error="{nav_error}" patience_s="15.0">

        <Sequence>
          <ComputeMeshPath
            goal="{goal}"
            path="{path}"
            error="{nav_error}"/>

          <Parallel success_threshold="1" failure_threshold="1">
            <MonitorRemainingPath
                path="{path}"
                check_hz="2.0"
                error="{nav_error}"/>

            <FollowMeshPath
                path="{path}"
                error="{nav_error}"/>
          </Parallel>
        </Sequence>

        <Sequence>
          <StopAndDrain/>
          <WaitRetry seconds="{retry_delay}"/>
        </Sequence>

      </RetryRecoverable>
    </Sequence>
  </BehaviorTree>
</root>
```

这是**拟实现的设计示意**，其中业务节点和 `RetryRecoverable` 都需要编写并注册，不能直接放入当前工程运行。

这棵树有几个需要明确的约定：

1. **检查节点在路线通行时返回 `RUNNING`。**  
   因为这里的 `Parallel` 任一子节点成功就结束；如果每次检查畅通都返回 `SUCCESS`，整段导航会立刻被误判完成。

2. **检查节点要等待当前执行的有效反馈。**  
   刚发送 ExePath 时还没有反馈，不能第一轮 tick 就判定位姿缺失；等待必须有上限，并且只接受当前路径版本的反馈。

3. **重试要区分错误类型和上下文。**  
   路线明确受阻后进入替换路径流程，暂时无路可以重试；目标无效、TF 错误、插件错误、检查结果未知等不能统一无限重试。

4. **15 秒从受阻事件开始计算。**  
   它限制一次替换路径过程，不限制正常行驶总时长。

5. **第一轮受阻重规划可以立即进行。**  
   为保持当前行为，`retry_delay` 在首次受阻时为 0，暂时无路后的再次请求为 `0.5 s`。

所有结束路径，包括不可重试失败、用户取消和任务抢占，都还要经过 Supervisor 的退出清理。

### C++ 异步实现需要遵守的约束

规划、执行、检查等节点建议基于 `BT::StatefulActionNode`：

```text
onStart()    发起异步请求，立即返回 RUNNING
onRunning()  查看请求记录，返回 RUNNING / SUCCESS / FAILURE
onHalted()   标记失效并发起取消，立即返回
```

这是 BehaviorTree.CPP 官方推荐的[异步请求实现方式](https://www.behaviortree.dev/docs/3.8/tutorial-basics/tutorial_04_sequence/)。

具体落地时，我建议：

- 第一版使用 `SingleThreadedExecutor`，让树 tick 和 ROS 回调串行执行，保留当前易于分析的时序。
- tick 中不调用阻塞等待、`sleep()` 或 `spin_until_future_complete()`。
- ROS 回调更新请求记录，树在 tick 时读取；回调不直接跨层切换任务。
- 每个请求都有独立记录，不再依靠几个全局 `busy` 标记管理所有请求。
- 回调不能依赖可能已被销毁的 BT 叶子对象，使用生命周期更长的 Gateway 和请求上下文。

建议请求记录至少包含：

```cpp
struct RequestToken
{
    uint64_t task_epoch;
    uint64_t path_sequence;
    uint64_t request_id;
};
```

之后做追击时，再加入 `goal_revision`，区分同一任务中不同版本的移动目标。

**取消管理必须由 Gateway 持续负责。** 因为 `onHalted()` 返回时，远端 Action 可能仍在执行。Gateway 要继续接收迟到 handle、发取消、等待最终结果；仅收到取消响应，还不能认定资源已经释放。

其中：

- 旧 ExePath 未确认结束，不允许新任务接管执行。
- 旧 GetPath 也应妥善结束，它可能涉及共享规划结果和向量场。
- 已失效的 CheckPath 服务响应可以丢弃，不必让一个无运动副作用的旧服务请求永久阻塞新任务。
- 主动取消产生的结果属于预期清理，不能覆盖最初的“路线受阻”等错误原因。

建议再为速度适配器增加**带有效期的运动授权**：任务运行且授权有效才允许输出导航速度，取消、树退出或授权超时则清空缓存并持续发零速。

原因很具体：navigator 进程退出后，MBF 可能仍持续发布有效速度；现有适配器只检查速度消息是否超时，无法识别任务协调器已经退出。授权恢复前仍需确认旧执行结束，避免重新放行旧任务。

### 巡航和追击如何在这个结构上扩展

**巡航最适合先做。** 它可以直接复用单点导航子树：

```text
读取当前航点
    ↓
NavigateToPose 子树
    ↓
到点等待
    ↓
更新航点索引
    ↓
下一个点 / 下一圈 / 完成
```

需要补充的主要是：

- 航点列表、当前索引、循环次数；
- 到点停留时间；
- 某个点失败后的重试、跳过或终止策略；
- 取消时同时结束导航和停留等待。

到点等待也应使用非阻塞 BT 节点，保证随时可取消。

**追击需要先区分“新任务”和“目标更新”。**

当前 `new_goal()` 每收到一次目标都会取消旧任务。如果把目标检测结果以 10 Hz 发到原 RViz 目标话题，就会反复取消、重启。

正确的数据关系应该是：

```text
启动一次追击任务，task_epoch 保持不变
    ↓
持续接收同一目标的位置，更新 goal_revision
    ↓
满足更新条件后重新规划或交接路径
```

追击还需要专门处理：

| 能力 | 具体要求 |
|---|---|
| 目标有效性 | 目标 ID、时间戳、置信度、超时 |
| 坐标变换 | 按观测时间变换到地图坐标系 |
| 目标点生成 | 根据跟随距离生成可通行目标，不能直接导航到人或目标物体内部 |
| 更新过滤 | 位移阈值、最小更新间隔，避免检测抖动触发连续重规划 |
| 目标丢失 | 停止、有限等待重新获取、超时结束 |
| 路径交接 | 旧规划结果对应旧目标版本时，不能误用 |

建议分两版：

- **追击第一版**：对目标更新限频，沿用取消、等待、重规划流程，先验证任务语义。
- **追击第二版**：实现连续行驶中的路径更新。

第二版已有可用基础：当前 [MBF 控制 Action](/home/rainple/nav_test_fix/mesh_nav_ws/src/move_base_flex/mbf_abstract_nav/src/controller_action.cpp:79) 支持同一控制器、同一 `concurrency_slot` 更新运行中的路径，不停止控制循环。

但还要验证 [MeshController::setPlan()](/home/rainple/nav_test_fix/mesh_nav_ws/src/mesh_navigation/mesh_controller/src/mesh_controller.cpp:220)：它会复制当前向量场。因此要保证**路径与对应向量场一致**，并正确处理旧目标被替换后返回的终止结果。建议第一版保持单个规划请求在途，避免多个目标版本的规划相互覆盖。

### 工程结构和构建迁移

建议把 C++ 从 Python 模块目录移到标准结构：

```text
pb_vehicle_adapter/
├── CMakeLists.txt
├── package.xml
├── include/pb_vehicle_adapter/
│   ├── task_context.hpp
│   ├── mbf_gateway.hpp
│   ├── route_geometry.hpp
│   └── navigator_node.hpp
├── src/
│   ├── navigator_main.cpp
│   ├── navigator_node.cpp
│   ├── mbf_gateway.cpp
│   ├── route_geometry.cpp
│   ├── cmd_vel_adapter_node.cpp
│   └── bt_nodes/
│       ├── compute_mesh_path.cpp
│       ├── follow_mesh_path.cpp
│       ├── monitor_remaining_path.cpp
│       ├── stop_and_drain.cpp
│       └── retry_recoverable.cpp
├── behavior_trees/
│   ├── navigate_to_pose.xml
│   ├── patrol.xml
│   └── follow_target.xml
├── config/
├── launch/
└── test/
```

构建改为 `ament_cmake`，增加 `rclcpp`、`rclcpp_action`、`behaviortree_cpp_v3` 等依赖，并把 `mbf_msgs` 等从运行依赖补为编译所需依赖。若过渡期继续安装 Python 基线，可以使用 `ament_cmake_python`。

启动文件可以继续保留 Python，实现语言不影响 launch。

过渡期建议：

```text
navigator_backend:=python | cpp
```

由参数选择一个实现，保持原节点名、目标话题、`~/cancel` 和 `~/status`。同一时刻只能启动一个协调器和一个速度适配器。

任务接口分阶段升级：

- 第一版保留 RViz `PoseStamped`、Trigger 取消和 JSON 状态，方便对比。
- 巡航、追击阶段新增独立接口包，例如 `meshnav_task_msgs`，提供有反馈、结果和取消语义的任务 Action。
- 状态增加任务 ID、任务类型、执行阶段、路径版本、重试次数和结构化错误原因。

### 按这个顺序落地

| 阶段 | 交付内容 | 验收条件 |
|---|---|---|
| 1. 固定基线 | 整理现有导航策略、接口和测试场景 | 明确哪些行为必须等价，哪些是后续改进 |
| 2. 速度适配器 C++ 化 | 修复首次接收问题，补齐 Python 校验，接入构建和 launch | 首条有效指令可用，断流停车后可恢复，异常指令清空旧速度 |
| 3. 提取公共 C++ 能力 | `RouteGeometry`、`MbfGateway`、请求记录、错误分类 | 使用模拟 MBF 验证取消、迟到结果和超时 |
| 4. 单点导航行为树 | Supervisor、基础 BT 节点、第一棵 XML | 保持旧路、受阻取消后重规划、有限重试行为与基线一致 |
| 5. 巡航 | 航点管理、停留、循环、失败策略 | 正确到点、切点、取消和恢复 |
| 6. 追击 | 同一任务内目标更新、目标超时、跟随目标生成 | 目标更新不会反复重启任务，丢失目标能停止 |
| 7. 连续路径更新 | MBF 运行中换路、路径与向量场交接 | 高频目标变化和迟到结果下仍只有一条有效执行链 |

第三、四阶段可以紧密推进，**没有必要先把整个 Python 状态机逐行翻译成 C++，再重新拆成行为树**。更合适的是直接迁移公共能力，让第一棵树调用它们。

迁移测试应重点覆盖时序问题：

- 目标发出但尚未接收时取消；
- 新目标到达后旧规划结果迟到；
- 新路径执行后旧路径返回取消结果；
- 路线受阻但旧执行未结束时，不发送新规划；
- 暂时无路在时限内重试，超过时限停止；
- 检查服务异常、反馈过期时停止；
- 树被停止或任务被抢占后，没有遗留执行；
- 速度首次接收、超时恢复、六分量校验、错误坐标系和时间戳。

现有 [navigator 测试](/home/rainple/nav_test_fix/mesh_nav_ws/src/pb_vehicle_adapter/test/test_meshnav_navigator.py:1)和[速度适配器测试](/home/rainple/nav_test_fix/mesh_nav_ws/src/pb_vehicle_adapter/test/test_cmd_vel_adapter.py:1)共 **33 项，本次运行全部通过**，可以作为迁移起点。这些是模拟对象测试，还需要补充可人为延迟、拒绝和乱序返回结果的 MBF 测试服务端。本次未修改代码。
