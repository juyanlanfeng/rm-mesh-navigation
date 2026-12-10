# field — RMUC 2026 场地资源转换工作区

本目录存放场地 CAD 模型或三维点云到 Gazebo 场地模型、MeshNav 导航面和诊断点云的
**转换脚本与说明文档**。支持两条独立输入流程：
`STP → mesh` 和 `PCD → mesh`。原始模型与转换产物**不纳入
git**,详见下文[资源文件说明](#资源文件说明)。

本文只说明离线转换和几何预检，不包含无仿真的地图预览启动步骤。仿真入口仍在
`mesh_navigation_tutorials_sim`、`pb_gazebo_sim_support` 和 `pb_vehicle_adapter`。

## 代码与文档清单

| 文件 | 用途 |
|---|---|
| `step_to_nav_maps.py` | STP → mesh 导航地图(主转换流程) |
| `pcd_to_nav_mesh.py` | PCD → 分层可行驶面候选 PLY；隧道/上下层需逐段验证 |
| `build_multilevel_nav_mesh.py` | 构建多层导航 mesh(含斜坡/隧道) |
| `build_component_collision_mesh.py` | 生成部件碰撞网格 |
| `postprocess_nav_maps.py` | 导航地图后处理 |
| `conversion_metadata.py` | 安全合并可重复生成字段与人工/运行验证 provenance |
| `verify_rmuc_project.py` | 校验转换项目完整性 |
| `test_step_to_nav_maps.py` | 测试:STP 实际转换、通用点云输出与导航元数据保留 |
| `test_compare_step_pcd_coverage.py` | 测试:通用 PCD 读取与体素覆盖比较 |
| `test_build_multilevel_nav_mesh.py` | 测试:多层导航 mesh |
| `test_pcd_to_nav_mesh.py` | 测试:PCD 解析、降采样与分层 mesh |
| `test_conversion_metadata.py` | 测试:干净重建后的 metadata 闭环与兼容性 |
| `test_verify_rmuc_project.py` | 测试:H5 与几何/参数输入的新鲜度判定 |
| `requirements-conversion.txt` | 转换脚本的 Python 依赖 |
| `RMUC2026_step_report.json` | STP 转换报告(元数据) |

## 资源文件说明

以下文件体积大(超出 GitHub 100MB 单文件限制)或属于可再生成的转换产物,
**已通过 .gitignore 排除,不随仓库分发**:

| 被排除路径 | 内容 | 大小 | 重建方式 |
|---|---|---|---|
| `RMUC2026_V2.0.0.stp` | RMUC 2026 场地原始 CAD | ~1.2 GB | 上游 CAD 来源,需人工获取 |
| `converted_rmuc2026/` | STP 转换产物:Gazebo 模型(含 `rmuc2026_field_visual.stl`)、`point_clouds/` 诊断采样、`mesh_planner/` 导航面和缓存 | ~300 MB | 运行 `step_to_nav_maps.py` / `build_multilevel_nav_mesh.py` 等脚本重新生成 |
| `.step_convert_venv/` | 转换用 Python 虚拟环境 | ~160 MB | 使用 `uv venv` 和 `requirements-conversion.txt` 重建 |

> 注意:`converted_rmuc2026/gazebo/models/.../rmuc2026_field_visual.stl`(107 MB)
> 是 Gazebo 仿真的视觉网格,超过 GitHub 单文件限制,故同样不纳入仓库。

## STP → MeshNav 导航地图

```bash
# 从项目根目录执行，确保下面的相对路径一致
cd /home/rainple/rm-mesh-navigation

# 1. 建立虚拟环境并安装依赖
uv venv --python /usr/bin/python3 field/.step_convert_venv
uv pip install --python field/.step_convert_venv/bin/python \
  -r field/requirements-conversion.txt

# 2. 放置 RMUC2026_V2.0.0.stp 于 field/，先检查 STEP 单位和边界
field/.step_convert_venv/bin/python field/step_to_nav_maps.py inspect \
  /home/rainple/maps/stp/RMUC2027_V1.0.0.stp \
  --report field/RMUC2027_step_report.json

# 3. 三角化 STEP 并生成基础/诊断资源；正式导航面还需执行多层网格构建
field/.step_convert_venv/bin/python field/step_to_nav_maps.py convert \
  /home/rainple/maps/stp/RMUC2027_V1.0.0.stp \
  --output field/converted_rmuc2027 \
  --model-name rmuc2027_field \
  --linear-deflection-mm 50 \
  --angular-deflection-deg 20 \
  --max-slope-deg 35 \
  --sample-spacing-m 0.08 \
  --min-points 10000 \
  --max-points 3000000 \
  --ground-bin-m 0.02 \
  --origin center-ground
```

转换输出的 `point_clouds/` 是从网格表面采样的诊断点云，不是完整占据地图，
不能直接视为实测背景 PCD 或已验收的导航地图。

继续从完整视觉 STL 提取多层可行驶面：

```bash
field/.step_convert_venv/bin/python field/build_multilevel_nav_mesh.py \
  field/converted_rmuc2027/gazebo/models/rmuc2027_field/meshes/rmuc2027_field_visual.stl \
  field/converted_rmuc2027/mesh_planner/rmuc2027_field.ply \
  --grid-m 0.05 \
  --max-slope-deg 35 \
  --robot-height-m 0.05 \
  --min-component-area-m2 1.0 \
  --report field/converted_rmuc2026/mesh_planner/rmuc2027_field.multilevel.json
```

以上参数是示例，坡度、机器人净高和连通面筛选阈值应按车辆及场地设置。
新场地不要启用 `--rmuc2026-profile`，它包含旧场地的专用区域。
`*_slope_candidates.ply` 仅供诊断，MeshNav 应使用上面单独构建的 PLY。

转换器同时生成 `gazebo/models/rmuc2026_field/` 和
`gazebo/worlds/rmuc2026_field.sdf`。可先在 Gazebo 中单独检查场地显示和碰撞：

```bash
cd /home/rainple/rm-mesh-navigation
IGN_GAZEBO_RESOURCE_PATH="$PWD/field/converted_rmuc2027/gazebo/models${IGN_GAZEBO_RESOURCE_PATH:+:$IGN_GAZEBO_RESOURCE_PATH}" \
  ign gazebo field/converted_rmuc2027/gazebo/worlds/rmuc2027_field.sdf
```

该命令只加载场地。接入机器人仿真时，还需把模型和世界放入仿真包资源目录，
并同步世界名称、机器人出生位姿、导航 PLY 及静态背景 PCD 路径。
这些资源必须使用同一套米制坐标；`--origin center-ground` 施加的原点平移记录在
`conversion_metadata.json` 中，独立提供的 PCD 需要施加相同配准。

若完整碰撞网格影响性能，可用 `build_component_collision_mesh.py` 按完整部件筛选，
先运行 `--help` 查看面数预算和高度阈值。更换碰撞网格后，应逐处验证坡道、隧道和墙体，
并检查机器人落地及通行行为。

### 离线资源校验

把模型和世界同步到 `mesh_navigation_tutorials/src/mesh_navigation_tutorials_sim/`
后，可检查生成资源、ROS 副本、导航报告和缓存时间是否一致：

```bash
cd /home/rainple/rm-mesh-navigation
field/.step_convert_venv/bin/python field/verify_rmuc_project.py \
  --base field/converted_rmuc2026 \
  --workspace mesh_navigation_tutorials \
  --model-name rmuc2026_field \
  --ros-map field/converted_rmuc2026/mesh_planner/rmuc2026_field.ply
```

`--ros-map` 应填写 MBF 实际使用的 PLY；省略时检查导航包 `maps/` 中的同名副本。
`--h5` 可指定实际缓存路径，默认检查所选运行地图旁的同名 H5；尚未生成缓存时提示首次
启动重建，已有但为空或早于输入文件的缓存则校验失败。使用 `--check-installed` 可追加
运行文件存在性检查。该工具仅做离线一致性校验，路线仍需单独通过 GetPath 和仿真验收。

可在转换环境中运行全部单元测试和小型 STEP 转换回归：

```bash
env -u PYTHONPATH field/.step_convert_venv/bin/python -m unittest discover -s field -p 'test_*.py'
```

## PCD → MeshNav 导航地图

MeshNav 的 PLY 是**可行驶表面**，不是整栋建筑的外观网格：墙、柱、顶面不能作为机器人
行走的三角面。原始 PCD 才是三维场景证据，导航 PLY 只保留候选可行驶面。
这条流程不做 Poisson 封闭重建，避免凭空封住隧道口，但也无法仅凭无射线信息的点云
自动证明每条通道可通行。生成 PLY 只是候选地图，必须检查连通性并实跑 GetPath。

2026-09-23 对 `field/pcd/map.pcd` 的实测：源点云 Z 为 -1.595～3.392 m，旧的
5 cm / 35° / 1 m² 产物仅保留 2 块，Z 为 -0.560～-0.350 m；它不能代表整个场景。
10 cm 网格的新候选 `site_v2.ply` 有 830 个原始连通块，筛选后仍有 4 块，最大一块
约 43.4 m²，整个候选地图 Z 为 -0.602～0.159 m。这**不是整栋场地导航已验收**。
用 0.22 m 内切半径、0.70 m 膨胀半径的 MeshNav 实测：局部路线
`(4.5,-1.2,-0.48) → (5.2,-0.7,-0.48)` 成功；`(-1,0,-0.5) → (3,0,-0.5)`
虽然几何连通，但两端距离网格边界分别约 0 和 0.10 m，小于 0.22 m 内切半径；
GetPath 返回 `Predecessor of the goal is not set! No path found!`。

目前另有从 `field/pcd/Map_converted.pcd` 生成的 `goudongv2.ply` 候选地图。
当前的 `site_v2.pcd_to_mesh.json` 已被一次 `goudongv2.ply` 转换覆盖：报告中
`output_ply` 指向 `goudongv2.ply`，筛选后有 17 个连通块，
`meshnav_getpath_tested` 为 `false`。因此不能拿上面的 `site_v2` 路线或报告
作为 `goudongv2` 的规划验收；使用报告时先核对 `source_pcd`、`output_ply` 和哈希。

### 1. 输入要求与检查

输入必须是 PCD v0.7，至少包含 `x y z`。支持 `DATA ascii` 和未压缩的
`DATA binary`，允许 intensity、rgb 等额外字段。如果带有有效的
`normal_x normal_y normal_z`，转换器会直接使用；没有法向或法向基本全为零时，会在体素
降采样后用局部 PCA 估计。`binary_compressed` 请先转换：

```bash
pcl_convert_pcd_ascii_binary input_compressed.pcd input_binary.pcd 1
```

PCL 1.12 在少数 `binary_compressed → binary` 转换中会在 `POINTS` 声明的数据后附加全零
填充。转换器会按字段和点数读取有效 payload，并在报告的 `trailing_padding_bytes` 中记录被忽略
的零/空白填充；如果尾部含非零未声明数据则报错，避免静默吞掉损坏或字段不匹配。

先检查字段、点数、边界、法向有效数和 SHA256，不生成地图：

```bash
cd /home/rainple/rm-mesh-navigation
field/.step_convert_venv/bin/python field/pcd_to_nav_mesh.py inspect \
  /path/to/map.pcd --report field/pcd_inspection.json
```

重点核对：坐标单位是否为米、Z 轴是否朝上、边界是否符合实际场地。毫米点云必须在转换时
显式使用 `--scale 0.001`。转换器不会猜单位，也不会自动配准坐标系。

### 2. 生成分层 PLY

本节命令中的 `field/...` 都相对于项目根目录 `/home/rainple/rm-mesh-navigation`。
如果当前在 `field/pcd`，先执行 `cd /home/rainple/rm-mesh-navigation`；
否则 Bash 会把 `field/...` 错误地解释成 `field/pcd/field/...`。

下面命令从 `Map_converted.pcd` 生成独立的 `guidong_v3.ply` 候选地图，
不会覆盖前面的 `site_v2.ply`：

```bash
cd /home/rainple/rm-mesh-navigation
field/.step_convert_venv/bin/python field/pcd_to_nav_mesh.py convert \
  /home/rainple/maps/pcd/map_with_ground_processed.pcd \
  field/converted_pcd/mesh_planner/map_with_ground.ply \
  --voxel-m 0.01 \
  --normal-k 24 \
  --grid-m 0.10 \
  --max-slope-deg 40 \
  --layer-merge-m 0.01 \
  --robot-height-m 0.05 \
  --min-points-per-cell 3 \
  --min-component-area-m2 1.0 \
  --report field/converted_pcd/mesh_planner/map_with_ground.pcd_to_mesh.json
```

对这份点云实测：302071 个有效点，最近邻间距中位数约 0.023 m。
`--grid-m 0.01 --min-points-per-cell 2` 只生成 1 个原始三角形，
随后被 1 m² 面积阈值过滤，故报 `component filtering removed every triangle`。
上述 0.10 m 网格保留 5 个面积至少 1 m² 的连通块，共 9898 个三角形；
最大块约 42.86 m²。输出仅覆盖部分源点云范围，**不能据此认定整个沟洞可导航**。
若要保留更多零散表面，可降低每格点数或面积阈值，但必须检查噪声、净空和错误连通，
不能通过把阈值调小来代替路径验收。

每次转换都要为 PLY 和 JSON 使用配套且独立的文件名；检查报告里的
`source_pcd`、`output_ply` 和哈希。旧 `site_v2.pcd_to_mesh.json` 曾被其他转换覆盖，
不能拿它代表 `site_v2.ply`。`guidong_v3` 也尚未通过 MeshNav GetPath 验收。

参数含义：

| 参数 | 含义 |
|---|---|
| `--scale` | 输入单位到米的倍率；米为 1，毫米为 0.001 |
| `--translate X Y Z` | 缩放后施加的米制平移，用于对齐 map 原点，不负责旋转配准 |
| `--voxel-m` | 三维体素边长（米）。同一体素内的点取坐标平均值，保留一个代表点；若输入没有有效法向，再用这些代表点估计法向。`0.025` 即 2.5 cm；增大会减少点数和计算量，但可能抹掉窄坡面、薄边缘或相邻表面的细节。这不是输出 PLY 的网格间距，后者由 `--grid-m` 控制。 |
| `--normal-k` | 无有效法向时，每点局部 PCA 的邻点数 |
| `--grid-m` | 输出导航网格分辨率；点间距大于格子时会破碎，增大后也必须检查是否误连墙/缺口 |
| `--max-slope-deg` | 可行驶面最大坡度 |
| `--layer-merge-m` | 同一 XY 柱内，视为同一表面的 Z 聚类阈值 |
| `--robot-height-m` | 从候选地面到上方下一表面的最小净高 |
| `--min-points-per-cell` | 一个 XY/Z 表面簇至少需要的点数；噪声多时提高到 2–3 |
| `--min-component-area-m2` | 保留的最小连通面面积；0 只保留最大连通面 |

场地存在互不相连但都要导航的平台时，设置合适的 `--min-component-area-m2`；只保留主场地时
使用 0。存在隧道时，`--robot-height-m` 必须使用真实碰撞包络高度加安全余量，不能填传感器
最高点，也不能填 0。

输出报告记录源 PCD/输出 PLY 哈希、输入字段、法向来源、各层和连通分量数量、边界及拓扑。
如果输出目录的上两级已有 `conversion_metadata.json`，还会写入独立的
`pcd_to_mesh_navigation` provenance，不会冒充 STP 产物。

不要只看总三角面数。检查 `raw_components`、`components_by_area`、
`selected_components`、`output_bounds_m`。当前 `map.pcd` 的大部分三维点是立面或顶面，
所以导航面 Z 范围显著小于场景范围是正常的；但 4 块之间无法规划跨块路线。
`meshnav_getpath_tested: false` 表示转换本身没有通过规划验收。

先对**具体**起终点做几何预检，Z 要填真实导航面高度。以下坐标仅适用于
`site_v2.ply`：

```bash
cd /home/rainple/rm-mesh-navigation
field/.step_convert_venv/bin/python field/check_nav_mesh_route.py \
  field/converted_pcd/mesh_planner/site_v2.ply \
  --start 4.5 -1.2 -0.48 --goal 5.2 -0.7 -0.48 \
  --clearance-m 0.22 \
  --report field/converted_pcd/mesh_planner/route_precheck.json
```

`geometry_precheck_pass: true` 仅说明两点距离网格不超过 0.2 m、所在三角形沿边连通、
起终点距网格边界不小于指定半径；它不会检查**整条路线**的机器人净空、墙后误连、
静态膨胀、能否实际 GetPath，更不能代表闭环验收。
预检失败时不要继续用这组点测试，先修正地图/选点。
在这份点云上，`(-1,0,-0.5) → (3,0,-0.5)` 虽在同一连通块，但 0.22 m 边界
距离预检失败，实际 GetPath 也失败。

若目标是**整个场地**导航，下一步需要补采或核实地面/坡道的点云覆盖，按原始 PCD
划定可行驶面、墙体和真实开口，并对缺洞逐处审查；只有测量支持的缺口才可补面。
不要把墙和顶棚直接塞进 MeshNav 的行驶网格，也不要靠盲目放大 `--grid-m` 或缩小机器人
半径去制造虚假的连通。随后对每个入口、隧道底/顶及坡道设置起终点，逐项运行
几何预检和实际 GetPath；局部路线成功不等于跨区域连通，更不等于闭环通过。

### 3. 验收与限制

先运行脚本测试：

```bash
cd /home/rainple/rm-mesh-navigation
PYTHONPATH=field field/.step_convert_venv/bin/python -m unittest \
  field/test_pcd_to_nav_mesh.py
```

然后至少检查 RViz 中的坡面连续性、隧道底面/顶面不串层、规划起终点连通、机器人净空，并做
闭环上下坡及重规划测试。点云只表达“测到了表面”，不表达传感器射线中的自由空间；缺点区域
是未知区域。无方向法向也不能仅凭几何区分地面正面与天花板背面。因此脚本成功、PLY 有三角面、
MeshNav 能加载都不能替代闭环验收。稀疏或遮挡严重的 PCD 应先补采/配准，不能靠调大
`--grid-m` 跨过真实缺口。
