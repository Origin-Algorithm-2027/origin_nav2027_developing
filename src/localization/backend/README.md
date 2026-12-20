# 定位后端

- apps/：ROS 参数、TF、点云、里程计健康度与 UWB 接口
- src/：关键帧管理、恢复、GTSAM 4.2 IncrementalFixedLagSmoother 与观测噪声
- include/backend/：核心接口。依赖 ../small_gicp_localization 与 ../uwb，构建时复用 ../sc_relocalization 的 ScanContext 源码
- config/backend.yaml 和仿真用的 config/backend_sim.yaml。backend.type 为 gtsam 或 simple。uwb.enabled 默认 false。
- test/：graph_test.cpp 与 localization_modes.py

需要带 gtsam_unstable 的 GTSAM 4.2（Jazzy 可安装 ros-jazzy-gtsam）。
本机也支持用户目录下从 apt 包提取的 ~/.local/opt/nav2027-gtsam42/opt/ros/jazzy。
在工作区根目录执行：

    source /opt/ros/jazzy/setup.bash
    colcon build --symlink-install --packages-up-to backend
    source install/setup.bash
    ctest --test-dir build/backend --output-on-failure
    python3 src/localization/backend/test/localization_modes.py
    ros2 launch backend backend.launch.py pcd_file:=/absolute/path/map.pcd

主启动文件已包含该节点，勿再启动第二份。正常跟踪时前端保持本地 odom，后端只更新 map → odom。
GTSAM 模式按 0.2 m、5° 或 0.5 s 选帧，窗口默认 15 s。相对运动、通过验收的配准位姿和
天线位置作为因子。UWB 使用观测时刻的 odom 坐标，转换到最近关键帧，最大间隔 1 s。
图异常时保持最后验收的变换，确认恢复后重新锚定。simple 模式沿用单步加权。
参考 https://github.com/T-DT-Algorithm/z-localization 的后端组织。
## 选择初值来源

在 config/backend.yaml 的 uwb 下设置 enabled，重启定位节点后生效。

- 家里（默认 false）不订阅 UWB。等待 RViz 的 /initialpose 后，对新点云进行 GICP。
  初值表示 map 下的 base_link_frame（默认 aft_mapped）。未通过验收时不发布初值 TF。
- 赛场（true，initialize: true）等待 /uwb_pose（geometry_msgs/PoseStamped）。
  坐标单位米，frame_id 默认 uwb，时间戳必须有效，姿态字段不参与计算。
  配置 zero_pose（地图下 UWB 原点及 yaw_deg）、antenna_position_body（aft_mapped 下的天线位置）、
  time_offset_seconds（运动时刻减消息时刻）。零值是占位，需按安装和场地标定。
  默认只用 XY，initial_body_z 为初始车体高度。UWB 不可用时仍可人工给 /initialpose。
- enabled: true 且 initialize: false 时，仅在人工初始化后进行 UWB 位置辅助。

UWB 初始航向未知时绕天线搜索 360°；30 秒内至少 5 个时刻对齐的位置对，且运动基线
达到 min_baseline（默认 3 m）后，尝试水平刚体拟合。残差过大则回到全角度搜索。
匹配结果必须符合天线位置约束且连续两次一致才能生效。对称场地可能出现航向歧义。
参考 https://github.com/T-DT-Algorithm/z-localization 的时空对齐方式，采用固定标定，
不在线估计时间偏移或外参。

/localization/status（std_msgs/String）报告 WAIT_INITIALPOSE 或 WAIT_UWB、
INITIALIZING 或 INITIALIZING_UWB、NORMAL、OBS_DEGRADED、SUSPECT、RECOVERING。
默认关闭自动恢复，连续三次配准失败后保留已验收的 TF，允许新的赛场 UWB 候选重新搜索，需两帧确认；
/odom/status 报告硬故障后停止发布并重新等待初值。前端故障本身仍需恢复里程计。

## 仿真自动恢复

仿真使用 backend_sim.yaml 的 automatic_recovery 与 mapping_m_sim.yaml 的
common.automatic_reset，配合 adaptive_lio 的 run.launch.py 使用。两端应一起更新。
正常跟踪沿用原有验收标准。进入 SUSPECT 后，停止刷新 map → odom，导航暂停并作废旧轨迹。
后端在先验地图上生成网格 Scan Context，检索最多 15 个候选，并保留最后可信位姿参与 GICP。
对于几何得分相近的对称解，优先使用与最后可信位姿连续的唯一解。仍有歧义时保持暂停，
可以用 RViz 的 /initialpose 指定已知位置。自动恢复需要两批独立点云确认。

连续三次全局恢复失败时，后端通过 /localization/reset_frontend 请求重置当前会话。
当激光帧持续被拒时，前端在 0.5 秒预测窗口后停发里程计与动态 TF，超过 2 秒主动报错退出。
运行时故障退出码 76 触发 launch 重建整个进程。LOST 期间清空旧图和扫描缓存，等待新会话
完成静止 IMU 初始化，再重新定位。恢复 NORMAL 后导航从当前位姿重规划。若启动超时，
传感器无输入或无法确认位姿，导航不会自动继续。

安装 bringup、adaptive_lio 和 backend 后，可以在工作区运行以下隔离测试。
它在 RMUC 先验图上合成静止双雷达观测，注入失配并验证进程重建和对称位置消歧。

    python3 src/localization/backend/test/runtime_loss.py
