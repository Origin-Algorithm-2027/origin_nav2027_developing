# origin_nav2027_developing

ROS 2 导航、定位与建图工作区。构建环境：Ubuntu 24.04、ROS 2 Jazzy、
GCC 13、Ceres 2.2、PCL 1.14。

## 编译

在仓库根目录的 Bash 终端执行：

```bash
source /opt/ros/jazzy/setup.bash

# 首次配置环境时安装 package.xml 中声明的系统依赖
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y

# 独立目录避免混用旧工作区的 CMake 缓存和安装产物
CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2 colcon build \
  --build-base build/verified \
  --install-base install/verified \
  --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

source install/verified/setup.bash
```

上述命令构建当前 `src/` 下全部 26 个包。串行调度包、每包两个编译任务，
适合本工作区的 PCL / Eigen 模板编译内存开销。
Zsh 终端加载对应的 `setup.zsh`。

## 地图快照与规划器验证

完成全量构建后，启用导航执行器的定向测试：

```bash
CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2 colcon build \
  --build-base build/verified \
  --install-base install/verified \
  --packages-select nav_executor \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON

colcon test --build-base build/verified --install-base install/verified \
  --packages-select nav_executor --event-handlers console_direct+
colcon test-result --test-result-base build/verified/nav_executor/test_results --verbose
```

测试覆盖坐标转换、原始障碍与膨胀代价分离、未知区域阻塞、米制 EDT、
地图快照隔离，以及拓扑规划器的栅格路径生成与被占用目标拒绝。

## 本次构建兼容性修复

- `map_server` 的 `MapView`、栅格数据类型、距离场采样和 EDT 实现参考
  [OriginSim](https://github.com/Woah-woah/OriginSim)，来源固定为
  `ab6817a87f2fa0bef6de7d3bbf0019509c70e897`（`nav` 分支）。
  `derived_maps.hpp` 直接保留所需的 `SourceStatus` 值类型，
  `static_map.hpp` 仅引入快照数据结构。
- `costmap_snapshot.hpp/.cpp` 将当前 `Costmap2D` 转成规划器需要的不可变视图。
  原始障碍用于 EDT，膨胀代价独立保留；地图时效继续由 `CostmapClient` 检查。
- `nav_executor` 使用现有拓扑规划器的 `MapView` / `TopologyPlan` 接口，
  将完整路径交给当前执行器跟踪。
- Adaptive-LIO 已使用 `EigenQuaternionManifold`；构建不再引用或编译未使用的
  `LocalParameterization` 实现，并由 CMake 正常查找 Ceres 安装位置。
- Livox 驱动将当前架构的 SDK 动态库一并安装到 `lib/`，通过相对 RPATH
  查找，解决构建成功但安装后的组件无法加载 SDK 的问题。
- `bringup/pcd_map` 为可选安装目录。现场 PCD 地图未随本仓库或上述 OriginSim
  版本提供，运行依赖这些文件的定位启动项前，需要放入真实地图并重新构建
  `bringup`，或调整启动配置的地图路径。编译通过不代表传感器与现场地图已验证。

建图与启动说明见 [`src/bringup/README.md`](src/bringup/README.md)。

## Adaptive-LIO 来源与实车配置

当前 ADA 来自 `ECUST-Origin-Sentry-Team/Adaptive-LIO` 的
`fix/continuous-odom-rebuild` 分支，固定提交
`1d180a2df08e96b6a205875eb944f5c56c2f72ab`，对应上游 `src/Adaptive-LIO`。
来源记录见 `src/localization/Adaptive-LIO/UPSTREAM_VERSION.json`。

`config/mapping_m.yaml` 保留切换前的实车参数，包括 `.163` 主雷达及 IMU、
`.160` 副雷达、`gnorm=9.805`（按实车 IMU 的 g 单位转换为 m/s²）、安装外参、车身过滤范围和 `delay_time=0.05`。
新增算法选项采用该分支默认值；副雷达 bundle fusion 默认关闭，新增的残差
外参使用单位变换，未套用上游另一台设备的标定值。新分支拒绝的旧
`map_options`、`icpmodel`、运动补偿及 `beta_*` 参数已移除，采用新分支的
`IMU_DESKEW_END` 点时间模型；旧的 `preprocess.degenerate_window_num` 也已移除。

安装使用 `install/verified`。已运行的进程需要重启才会加载新版本；
编译与确定性测试通过不等于完成实车运动验证。
