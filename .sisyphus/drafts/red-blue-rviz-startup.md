# Draft: Red/Blue RViz Startup

## Requirements (confirmed)
- 比赛为红蓝双方
- 比赛启动时需要快速启动不同的 RViz
- 从 map 上不同位置启动
- 暂时使用相同地图

## Technical Decisions
- 待确认：采用单一入口 launch 通过参数切换阵营，还是双入口 launch（red/blue）
- 待确认：初始位姿注入方式（/initialpose 发布、Nav2 参数、或 launch 参数传递）
- 待确认：RViz 是否需要两份配置文件（仅初始视角/显示差异）

## Research Findings
- 待探索：现有比赛/系统启动 launch 结构
- 待探索：现有 RViz 启动与配置加载模式
- 待探索：现有 map server 与初始位姿相关配置
- 待探索：测试与验证基础设施（launch_testing/pytest/gtest）

## Open Questions
- 触发方式：手动命令、脚本快捷入口、还是比赛总启动链路自动分支
- 红蓝“不同位置”是否固定坐标（若固定，需要具体 x/y/yaw）
- 两边是否都需要一次性并发启动，还是单次只启动一方

## Scope Boundaries
- INCLUDE: 启动时按阵营快速启动对应 RViz + 初始位置差异化
- EXCLUDE: 地图替换与多地图管理（当前明确同一地图）
