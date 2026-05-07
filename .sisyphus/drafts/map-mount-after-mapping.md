# Draft: Map Mount After Mapping

## Requirements (confirmed)
- 用户已完成建图并得到 `tju.pcd`，需要挂载地图用于后续导航。
- 用户怀疑需在 `startup` 和 `sc` 重定位两处修改，要求确认具体修改点。
- 需要结合官方文档判断是否还有其他必须修改位置。

## Technical Decisions
- 先做仓库内定位：启动文件、参数文件、重定位相关配置中的地图路径与 map_server 参数。
- 并行核对官方 Nav2 map_server 文档，避免仅凭仓库经验给建议。

## Research Findings
- 待 background exploration 返回。

## Open Questions
- `sc重定位` 在仓库内对应具体包/launch 文件尚未确认。
- 最终使用地图是 `tju_map.yaml`（由 map_saver_cli 生成）还是其他命名路径，待确认实际挂载参数位。

## Scope Boundaries
- INCLUDE: 挂图配置点梳理、两处修改项确认、额外必要修改项核对。
- EXCLUDE: 实际执行代码修改与运行验证（当前仅给出决策完整说明）。
