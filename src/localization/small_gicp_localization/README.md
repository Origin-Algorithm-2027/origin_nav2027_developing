# small_gicp_localization（精度/速度增强版）

该版本以原 `small_gicp_localization` 为主体，参考 `sc_relocalization` 的地图预计算、局部子图复用和粗细两阶段 GICP 流程进行改造。节点需要一个大致初值；它不是 Scan Context 全局地点检索器。如果位置完全未知，应先由 `/initialpose`、Scan Context 或其他全局定位模块提供候选位置。

## 主要改动

1. 修复目标地图没有估计协方差的问题。地图的体素点云、KD-tree 和协方差在启动时一次性预计算，后续配准直接复用。
2. 修复 TF 语义。无论输入点云位于雷达、`base_link` 还是 `odom`，都先按点云时间戳转换到 `odom`，再转换到最新 `base_link`；GICP 输出 `map_T_base`，最终严格计算 `map_T_odom = map_T_base * inverse(odom_T_base)`。
3. 使用粗到细两级 GICP。首次定位、上次失败及每 `coarse_every_n` 次运行粗配准；稳定跟踪时只运行细配准。
4. 使用 Cauchy 鲁棒核，降低动态障碍物、地图变化和孤立点对结果的影响。
5. 输入点云协方差估计复用 OpenMP KD-tree，避免原接口每帧建立单线程临时树。
6. 缓存初值附近的局部地图；机器人移动超过 `local_map_recenter_distance` 后才重建。
7. 支持短窗口点云累计。每帧先放到 `odom`，因此不同时间的扫描可按里程计补偿后合并。
8. 初始或失败状态可执行多个 yaw 候选的快速打分，只对最优的 `top_k` 候选运行短 GICP。
9. 使用真实欧氏最近邻 RMSE（单位：m）、内点率、位姿跳变量和可选 Hessian 条件数共同验收结果。未达到优化器 epsilon 但几何质量合格的结果可被接受，避免因 epsilon 过严造成假失败。
10. 订阅端只保留最新数据，配准用互斥锁避免重入；`map→odom` 以独立高频定时器发布。
11. 内置 `map→odom` 人工修正能力。节点直接维护 `direction` 共享内存并发布最终 TF，
    不依赖也不需要启动 `modify_map_to_odom` 包。

## 编译

```bash
cd ~/origin_nav2026_developing
colcon build \
  --packages-select small_gicp_localization \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.zsh
```

仅在二进制始终运行于编译它的同一台机器时，可增加 CPU 本机指令优化：

```bash
colcon build \
  --packages-select small_gicp_localization \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DSMALL_GICP_NATIVE_OPTIMIZATION=ON
```

## 启动

```bash
ros2 launch small_gicp_localization small_gicp_localization.launch.py \
  pcd_file:=/absolute/path/map.pcd \
  cloud_topic:=/livox/lidar/pointcloud
```

默认参数文件为 `config/localization.yaml`。替换参数文件：

```bash
ros2 launch small_gicp_localization small_gicp_localization.launch.py \
  pcd_file:=/absolute/path/map.pcd \
  config_file:=/absolute/path/localization.yaml
```

启用 `enable_tf_modify`（默认）时，节点从启动开始发布 `map→odom`。首次匹配前，RViz
TF Shift 面板的 `X/Y/Rotation` 是绝对人工初值，同时供启动时的 GICP 请求使用。发布
`/initialpose` 时面板值立即清零，并以 `/initialpose` 作为新一轮 GICP 初值；首次匹配成功时
同样清零。之后使用已接受的 GICP `map→odom`，面板操作作为持久 `dx/dy/dyaw` 叠加其上。

不要同时启动 `modify_map_to_odom`，否则会有两个节点竞争发布同一条 TF。本功能完全位于
`small_gicp_localization` 包内。

## 输入与输出

| 类型 | 名称 | 说明 |
|---|---|---|
| 输入 | `cloud_registered_topic` | `PointCloud2`；允许雷达系、`base_link` 或 `odom`，但必须存在带时间戳的 TF |
| 输入 | `/initialpose` | 初始 `map_T_base`；非 `map` 坐标系时必须能转换到 `map` |
| 输出 | TF `map→odom` | 匹配前发布人工初值；匹配后发布已接受的 GICP 结果与人工修正的合成值 |
| 输出 | `localization_pose_topic` | 通过门限的 `map_T_base` 与基于 RMSE 的保守对角协方差 |
| 输出 | `aligned_cloud_topic` | 可选；`publish_aligned_cloud=true` 时发布细分辨率配准点云 |

## 参数与调节优先级

### 内置 TF modify 参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `enable_tf_modify` | `true` | 启用包内共享内存读取和人工 TF 修正 |
| `modify_shared_memory_key` | `direction` | 与 RViz TF Shift 面板一致的共享内存键 |
| `X` / `Y` | `0.0` | 首次匹配前的绝对平移；匹配或 `/initialpose` 后清零 |
| `Rotation` | `0.0` | 首次匹配前的绝对 yaw（rad）；匹配或 `/initialpose` 后清零 |

若设置 `enable_tf_modify: false`，则恢复为仅使用 GICP 内部 TF 发布状态。

### 1. 先保证点云坐标与初值正确

检查：

```bash
ros2 topic echo /livox/lidar/pointcloud --once --field header
ros2 run tf2_ros tf2_echo odom aft_mapped
ros2 run tf2_ros tf2_echo map odom
```

`base_link_frame` 必须是输入点云对应时刻可从 `odom` 查询到的机器人定位帧。若日志持续出现 `TF unavailable`，不要先放宽 GICP 参数，应先修复 TF 时间戳或 frame 名称。

### 2. 点数不足或不收敛

日志中的 `source=粗点数/细点数` 应明显大于 `min_source_points`。

- 单帧点云稀疏：将 `accumulation_frames` 从 `1` 调到 `3~5`。
- 输入本身已是累计局部地图：保持 `accumulation_frames: 1`，避免重复点和额外排序。
- 下采样后只有约 1000 点：将 `source_fine_leaf_size` 从 `0.20` 降到 `0.15`；同时确认 `num_neighbors` 不应大于局部点密度能稳定支持的范围。
- 初值误差大：将 `coarse_max_correspondence_distance` 从 `2.0` 调到 `3.0`，并将 `yaw_search_range_deg` 调到 `60`；不要直接放大细配准阈值。
- yaw 完全未知但位置大致已知：设置 `yaw_search_range_deg: 180`、`yaw_search_step_deg: 15`。这只应在首次/失败恢复时使用。

### 3. 精度不足

按以下顺序调整，每次只改一组：

1. `source_fine_leaf_size` 与 `map_fine_leaf_size`：从 `0.20` 降到 `0.15`，再评估耗时和 RMSE。
2. `fine_max_correspondence_distance`：从 `0.50` 降到 `0.35~0.40`，减少错误对应。
3. `num_neighbors`：点云连续且密集时从 `20` 调到 `25~30`；稀疏雷达不应盲目增大。
4. `max_fitness_rmse`：这是验收阈值，不会直接提高优化精度。应根据正常场景日志分布设置，而不是用它掩盖配准错误。
5. 地面机器人保持 `use_4dof: true`；真实 6DoF 运动平台才关闭。

### 4. 速度不足

1. 使用 `Release` 构建，并将 `num_threads` 固定为物理核心数进行对比测试。线程越多不一定越快。
2. 将 `coarse_every_n` 从 `10` 提到 `20`。发生失败后，节点仍会自动恢复粗配准。
3. 将 `local_map_radius` 从 `25` 降到 `15~20`，前提是初值误差与雷达最大有效距离允许。
4. 将 `source_coarse_leaf_size` 提到 `0.6~0.8`；粗层目标是扩大收敛域，不承担最终精度。
5. 设置合理的 `max_raw_source_points`，避免累计点云进入体素排序前过大。
6. 关闭 `publish_aligned_cloud`。该功能仅用于 RViz 调试。

## 质量日志

成功日志示例字段：

```text
GICP accepted: rmse=0.0831 m, inliers=1820/2310 (78.8%), ... coarse=off, preprocess=..., total=...
```

- `rmse`：最终投影位姿下的欧氏最近邻 RMSE，单位为米。
- `inliers`：距离不超过 `fine_max_correspondence_distance` 的点数。
- `coarse=off`：本轮跳过粗层，是稳定跟踪时的正常加速行为。
- `preprocess`：细源点云预处理以及可选粗层预处理/配准所覆盖的阶段耗时；`total` 是整轮耗时。

拒绝日志会明确给出原因：RMSE、内点率、跳变量、非有限结果或 Hessian 退化。`max_hessian_condition` 默认关闭，因为不同地图的正常数值尺度差异较大；应先记录正常与退化场景的条件数分布，再设置门限。

## 与旧参数的兼容

旧参数仍可读取，但会打印弃用警告：

| 旧参数 | 新参数 |
|---|---|
| `global_leaf_size` | `map_fine_leaf_size` |
| `registered_leaf_size` | `source_fine_leaf_size` |
| `max_dist_sq` | `fine_max_correspondence_distance`（新参数直接使用米，不再使用平方值） |

不要同时提供同一组新旧参数；若旧参数值大于 `0`，兼容逻辑会采用旧参数并打印警告。
