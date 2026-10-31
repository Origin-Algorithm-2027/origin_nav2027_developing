# 2027 启动与建图

`localization/Adaptive-LIO` 使用本地 `origin_nav2026_developing` 中的版本，
包含其 `config/mapping_m.yaml` 本地配置。里程计直接接收雷达和 IMU，
发布 `/odom`、TF 和 `/livox/scan`，不依赖地面分割结果。

`startup.launch.py` 不再查找或启动 linefit、Patchwork++ 或 pw_for_livox。
导航 RViz 显示 `/livox/scan`。现有动态地图配置仍直接读取该点云。

## 建图

```bash
ros2 launch bringup mapping.launch.py
```

建图启动雷达、Adaptive-LIO、点云转激光扫描节点和 SLAM Toolbox。
二维建图链路为 `/livox/scan` → 高度截取 → `/scan` → SLAM Toolbox。
`pointcloud_to_laserscan` 来自本地 2026 工作区，不包含地面分类算法。

高度范围以 `base_link` 为参考，默认保留 0.2～1.0 米：

```bash
ros2 launch bringup mapping.launch.py scan_min_height:=0.2 scan_max_height:=1.0
```

固定高度截取不会识别坡面；上下坡时应检查 `/scan` 和生成的地图。
三维点云地图由 Adaptive-LIO 的 `mapping_module` 配置控制；
保存路径沿用迁入的配置，可通过 `/save_map_service` 触发保存。
二维地图使用 SLAM Toolbox 的保存功能。

`mapping_m.yaml` 的实车硬件参数参考本地
`origin_sentry_nav2026/src/localization/Adaptive-LIO/config/mapping_m.yaml`：
主雷达及 IMU 使用 `192.168.1.163` 对应话题，副雷达使用 `192.168.1.160`；
`aft_mapped → base_link` 安装外参为 `[0.0, 0.257, -0.236, 0, 0, 3.1415]`
（平移单位米，旋转单位弧度），车身点云过滤范围为 X/Y ±0.3 米、Z ±0.2 米。
雷达类型、盲区、IMU 缩放和饱和阈值、LiDAR–IMU 外参已与该参考配置核对一致。
参考配置中的副雷达残差外参和时间偏移目前只记录为 YAML 注释，
当前 Adaptive-LIO 尚不读取或应用它们。
需要其他配置时，可传入 `adaptive_lio_cfg_dir:=/绝对路径/配置.yaml`。

仓库目录已更名，旧 `build/`、`install/` 中可能存在指向旧目录的缓存。
使用独立构建目录重新构建并加载对应的 `setup.bash`，不要把旧安装产物当作本次源码的构建结果。
