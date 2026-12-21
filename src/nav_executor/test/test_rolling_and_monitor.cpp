#include "map_server/costmap_generator.hpp"
#include "map_server/edt_2d.hpp"
#include "map_server/map_view.hpp"
#include "minco_controller/timed_trajectory.hpp"
#include "nav_executor/path_collision.hpp"
#include "nav_executor/route_monitor.hpp"
#include "nav_executor/task_manager.hpp"

#include <chrono>
#include <cmath>
#include <gtest/gtest.h>
#include <memory>

namespace nav_executor
{
namespace
{

geometry_msgs::msg::PoseStamped makePose(double x, double y)
{
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = "map";
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.w = 1.0;
  return p;
}

topology_global_planner::TopologyPlan makeNormalPlan(double x0, double x1, double y, const std::string & region = "R1")
{
  topology_global_planner::TopologyPlan plan;
  plan.full_path.header.frame_id = "map";
  topology_global_planner::Segment seg;
  seg.type = topology_global_planner::SegmentType::NORMAL;
  seg.region_id = region;
  seg.path.header.frame_id = "map";
  for (int i = 0; i <= 20; ++i) {
    seg.path.poses.push_back(makePose(x0 + (x1 - x0) * static_cast<double>(i) / 20.0, y));
  }
  plan.full_path.poses = seg.path.poses;
  plan.segments.push_back(std::move(seg));
  return plan;
}

TEST(RollingAndMonitorTest, TaskManagerStageCommitAndSingleFlightCoalescing)
{
  // P0-A & P1 回归测试：独立局部/全局冷却、单飞合并、阶段式提交保持旧代次直至 t_anchor 生效、绕行侧滞回。
  TaskManager tm(0.05, 1.0, 0.5, 3, 0.05, 0.10);
  const auto t0 = TaskManager::Clock::now();
  ASSERT_TRUE(tm.setGoal(makePose(8.0, 2.0)));

  auto req = tm.nextRequest(true, t0, makePose(1.0, 2.0), 0.5);
  ASSERT_TRUE(req.has_value());
  EXPECT_EQ(req->scope, PlanningScope::GLOBAL_L1);

  PlanningResult initial;
  initial.identity = req->identity;
  initial.parent_identity = req->identity;
  initial.plan = makeNormalPlan(1.0, 8.0, 2.0, "R1");
  ASSERT_TRUE(tm.accept(initial, t0));
  const auto parent_id = tm.identity();

  // 触发滚动重规划：当前在 NORMAL 段，应自动选择 REGIONAL_L2 并携带 parent_identity
  ReplanEvent ev{parent_id, ReplanReason::DYNAMIC_AVOIDANCE, 3.0, 0.5, 0.0, 1u};
  auto roll_req = tm.beginRollingReplan(ev, t0 + std::chrono::milliseconds(150));
  ASSERT_TRUE(roll_req.has_value());
  EXPECT_EQ(roll_req->scope, PlanningScope::REGIONAL_L2);
  EXPECT_EQ(roll_req->parent_identity, parent_id);
  EXPECT_TRUE(roll_req->base_plan.has_value());

  // 单飞期间再次触发必须合并（不发第二个并发请求）
  auto second = tm.beginRollingReplan(ev, t0 + std::chrono::milliseconds(170));
  EXPECT_FALSE(second.has_value());

  // Stage 候选：旧代次在未到 t_anchor 前仍然保持确认有效
  PlanningResult roll_res;
  roll_res.identity = roll_req->identity;
  roll_res.parent_identity = parent_id;
  roll_res.plan = makeNormalPlan(1.5, 8.0, 2.5, "R1");
  ASSERT_TRUE(tm.stageRolling(roll_res));
  EXPECT_TRUE(tm.isPlanConfirmed(parent_id));
  EXPECT_TRUE(tm.hasStagedRolling());

  // 到达 t_anchor 原子提交
  ASSERT_TRUE(tm.commitStagedRolling(roll_req->identity, t0 + std::chrono::milliseconds(220)));
  EXPECT_EQ(tm.identity(), roll_req->identity);
  EXPECT_FALSE(tm.hasStagedRolling());

  // 合并待请求可取出
  auto coalesced = tm.takeCoalescedRollingEvent();
  EXPECT_TRUE(coalesced.has_value());

  // 绕行侧滞回生效与超时自动重置
  tm.updateAvoidanceSide(-1, "R1", t0);
  EXPECT_EQ(tm.lockedAvoidanceSide(t0 + std::chrono::seconds(1)), -1);
  EXPECT_EQ(tm.lockedAvoidanceSide(t0 + std::chrono::seconds(3)), 0);
}

TEST(RollingAndMonitorTest, RouteMonitorUsesTimedTrajectoryForSpacetimeIntersection)
{
  // P3 回归测试：RouteMonitor 直接采样 TimedTrajectory 与 CA-KF 预测轨迹，
  // 能在超过旧 2.5 m 硬编码距离处（如 3.6 m 前方 3.0 m/s 迎面接近）提前触发 DYNAMIC_AVOIDANCE。
  map_server::GridGeometry g{240, 120, 0.05, 0.0, 0.0};
  auto statics = std::make_shared<map_server::StaticMap>();
  statics->geometry = g;
  statics->occupancy = {g, std::vector<uint8_t>(g.size(), 0)};
  statics->region_id = {g, std::vector<map_server::RegionId>(g.size(), map_server::INVALID_REGION)};

  // 敌车在 x = 6.2 m，速度 -1.5 m/s；自车在 x = 1.0 m，沿 TimedTrajectory 以 3.0 m/s 向 +X 行驶。
  // 两者在 t = 5.2 / 4.5 = 1.15 s 交会于 x = 4.46 m（距自车 3.46 m > 旧硬编码 2.5 m！）
  map_server::TrackedObstacle enemy;
  enemy.id = 5;
  enemy.state = map_server::TrackState::MOVING;
  enemy.position = Eigen::Vector2d(6.2, 3.0);
  enemy.velocity = Eigen::Vector2d(-1.5, 0.0);
  enemy.radius_m = 0.30;

  auto dyn = std::make_shared<map_server::DynamicObstacleView>();
  dyn->version = 1;
  dyn->stamp_s = 1.0;
  dyn->tracks.push_back(enemy);

  auto derived = std::make_shared<map_server::DerivedMaps>();
  derived->version = 1;
  derived->dynamic_version = 1;
  derived->geometry = g;
  derived->dynamic_obstacles = dyn;
  derived->fused_obstacles = statics->occupancy;
  derived->distance_field = map_server::preciseEdt(derived->fused_obstacles);
  map_server::CostmapOptions cost_opts;
  cost_opts.robot_radius = 0.20;
  cost_opts.inflation_radius = 0.55;
  cost_opts.cost_scaling_factor = 5.0;
  map_server::generateCosts(*derived, cost_opts);
  const map_server::MapView map(statics, derived);

  // 构造匀速 3.0 m/s 的 TimedTrajectory：x(t) = 1.0 + 3.0 * t, y(t) = 3.0
  minco_controller::TimedTrajectory::PolyCoeff c = minco_controller::TimedTrajectory::PolyCoeff::Zero();
  c(0, 0) = 1.0; c(1, 0) = 3.0;
  c(0, 1) = 3.0;
  const int64_t t_now_ns = 1000000000LL;
  auto timed = std::make_shared<minco_controller::TimedTrajectory>(
    "map", t_now_ns, std::vector<double>{3.0}, std::vector<minco_controller::TimedTrajectory::PolyCoeff>{c});

  const auto plan = makeNormalPlan(1.0, 10.0, 3.0, "R1");
  map_server::Footprint fp;
  for (int i = 0; i < 16; ++i) {
    const double a = 2.0 * M_PI * i / 16.0;
    geometry_msgs::msg::Point pt;
    pt.x = 0.20 * std::cos(a);
    pt.y = 0.20 * std::sin(a);
    fp.push_back(pt);
  }

  RouteMonitorConfig cfg;
  cfg.dynamic_avoidance_enabled = true;
  cfg.dynamic_lookahead_distance = 5.5;
  cfg.dynamic_soft_margin_m = 0.20;
  cfg.ca_prediction_horizon_s = 1.5;
  RouteMonitor monitor(cfg);

  const auto event = monitor.observeBlocked(
    plan.full_path, PlanIdentity{1, 1}, makePose(1.0, 3.0), map,
    1000000000LL, fp, TaskManager::Clock::now(), timed, t_now_ns, 3.0);

  ASSERT_TRUE(event.has_value());
  EXPECT_EQ(event->reason, ReplanReason::DYNAMIC_AVOIDANCE);
  EXPECT_EQ(event->risk, ReplanRisk::PREDICTED_CONFLICT);
  EXPECT_LE(event->clearance_m, 0.0);
  EXPECT_GT(event->path_distance, 2.5);  // 突破原 2.5 m 硬编码限制
  EXPECT_LT(event->path_distance, 4.0);
}

topology_global_planner::TopologyPlan makeConnectorPlan()
{
  topology_global_planner::TopologyPlan plan;
  plan.full_path.header.frame_id = "map";

  topology_global_planner::Segment normal;
  normal.type = topology_global_planner::SegmentType::NORMAL;
  normal.region_id = "R1";
  normal.path.header.frame_id = "map";
  normal.path.poses = {makePose(1.0, 2.0), makePose(2.0, 2.0)};

  topology_global_planner::Segment conn;
  conn.type = topology_global_planner::SegmentType::CONNECTOR;
  conn.connector_id = "C2";
  conn.action = "down";
  conn.from_region = "R1";
  conn.to_region = "R2";
  conn.corridor_half_width = 0.8;
  conn.wait_pose = makePose(2.0, 2.0);
  conn.exit_pose = makePose(4.0, 2.0);
  conn.path.header.frame_id = "map";
  conn.path.poses = {makePose(2.0, 2.0), makePose(3.0, 2.0), makePose(4.0, 2.0)};

  topology_global_planner::Segment tail;
  tail.type = topology_global_planner::SegmentType::NORMAL;
  tail.region_id = "R2";
  tail.path.header.frame_id = "map";
  tail.path.poses = {makePose(4.0, 2.0), makePose(6.0, 2.0)};

  plan.full_path.poses = normal.path.poses;
  plan.full_path.poses.insert(
    plan.full_path.poses.end(), conn.path.poses.begin(), conn.path.poses.end());
  plan.full_path.poses.insert(
    plan.full_path.poses.end(), tail.path.poses.begin(), tail.path.poses.end());
  plan.segments = {normal, conn, tail};
  return plan;
}

TEST(RollingAndMonitorTest, OnlyConnectorCollisionRequiresTopologySearch)
{
  auto plan = makeNormalPlan(1.0, 3.0, 2.0);
  auto connector = makeNormalPlan(3.0, 5.0, 2.0).segments.front();
  connector.type = topology_global_planner::SegmentType::CONNECTOR;
  connector.wait_pose = makePose(3.0, 2.0);
  connector.exit_pose = makePose(5.0, 2.0);
  plan.segments.push_back(connector);
  const map_server::GridGeometry g{140, 80, 0.05, 0.0, 0.0};
  auto statics = std::make_shared<map_server::StaticMap>();
  statics->geometry = g;
  statics->occupancy = {g, std::vector<uint8_t>(g.size(), 0)};
  const auto blocked = [&](int x) {
      auto derived = std::make_shared<map_server::DerivedMaps>();
      derived->geometry = g;
      derived->fused_obstacles = statics->occupancy;
      derived->fused_obstacles.data[40 * g.width + x] = 1;
      derived->distance_field = map_server::preciseEdt(derived->fused_obstacles);
      return nextConnectorBlocked(plan, 0, map_server::MapView(statics, derived), 0.2);
    };
  EXPECT_FALSE(blocked(40));  // 区域内路径
  EXPECT_TRUE(blocked(59));   // 入口前一格，仍在区域内
  EXPECT_TRUE(blocked(80));   // 通道内部
  EXPECT_TRUE(blocked(100));  // 出口
  for (auto & pose : plan.segments[1].path.poses) {
    pose.pose.position.y += 0.4;
  }
  EXPECT_TRUE(blocked(60));   // 平滑轨迹偏移后，配置入口仍受阻
  EXPECT_FALSE(blocked(80));  // 端点检查不应把两端连成额外的直线障碍检测段
}

TEST(RollingAndMonitorTest, StoppedReplanKeepsConnectorAcrossRetries)
{
  TaskManager tm;
  auto now = TaskManager::Clock::now();
  const auto start = makePose(1.0, 2.0);
  ASSERT_TRUE(tm.setGoal(makePose(6.0, 2.0)));
  auto req = tm.nextRequest(true, now, start, 0.5);
  ASSERT_TRUE(req);
  PlanningResult initial;
  initial.identity = req->identity;
  initial.plan = makeConnectorPlan();
  ASSERT_TRUE(tm.accept(initial, now));

  ASSERT_TRUE(tm.routeInvalid({tm.identity(), ReplanReason::MPC_PREDICTED_COLLISION}, now));
  for (int attempt = 0; attempt < 2; ++attempt) {
    now += std::chrono::seconds(3);
    req = tm.nextRequest(true, now, start, 0.5);
    ASSERT_TRUE(req);
    ASSERT_EQ(req->scope, PlanningScope::REGIONAL_L2);
    ASSERT_TRUE(req->base_plan);
    EXPECT_EQ(req->base_plan->segments.at(req->base_segment_index + 1).connector_id, "C2");
    PlanningResult failed;
    failed.identity = req->identity;
    failed.error = "Temporary obstruction";
    failed.failure = PlanningFailure::GOAL_UNREACHABLE;
    tm.accept(failed, now);
  }
  ASSERT_TRUE(tm.setGoal(makePose(7.0, 2.0)));
  req = tm.nextRequest(true, now, start, 0.5);
  ASSERT_TRUE(req);
  EXPECT_EQ(req->scope, PlanningScope::GLOBAL_L1);
  EXPECT_FALSE(req->base_plan);
}

TEST(RollingAndMonitorTest, TransientMapChangeAfterEscapeDoesNotRestartRecovery)
{
  TaskManager tm;
  auto now = TaskManager::Clock::now();
  const auto start = makePose(1.0, 2.0);
  ASSERT_TRUE(tm.setGoal(makePose(6.0, 2.0)));
  auto req = tm.nextRequest(true, now, start, 0.5);
  ASSERT_TRUE(req);
  PlanningResult initial;
  initial.identity = req->identity;
  initial.plan = makeConnectorPlan();
  ASSERT_TRUE(tm.accept(initial, now));
  ASSERT_TRUE(tm.beginRecovery(tm.identity(), now, 3));
  ASSERT_TRUE(tm.finishRecovery(tm.identity(), true, "", now));
  req = tm.nextRequest(true, now, start, 0.5);
  ASSERT_TRUE(req);
  EXPECT_EQ(req->scope, PlanningScope::REGIONAL_L2);
  PlanningResult failure;
  failure.identity = req->identity;
  failure.error = "Map changed";
  failure.failure = PlanningFailure::MAP_CHANGED_TRANSIENT;
  ASSERT_TRUE(tm.accept(failure, now));
  EXPECT_EQ(tm.state(), TaskState::FAILED);
  now += std::chrono::seconds(1);
  req = tm.nextRequest(true, now, start, 0.5);
  ASSERT_TRUE(req);
  failure.identity = req->identity;
  failure.failure = PlanningFailure::START_BLOCKED;
  failure.recovery_start = start;
  ASSERT_TRUE(tm.accept(failure, now));
  EXPECT_EQ(tm.state(), TaskState::RECOVERY_PENDING);
}

TEST(RollingAndMonitorTest, TaskManagerRetreatsToConnectorEntryAfterThreeFailedRecoveries)
{
  TaskManager tm(0.05, 0.5, 0.5, 3, 0.05, 0.10);
  auto t = TaskManager::Clock::now();
  ASSERT_TRUE(tm.setGoal(makePose(6.0, 2.0)));

  auto req = tm.nextRequest(true, t, makePose(1.0, 2.0), 0.5);
  ASSERT_TRUE(req.has_value());
  PlanningResult init_res;
  init_res.identity = req->identity;
  init_res.parent_identity = req->identity;
  init_res.plan = makeConnectorPlan();
  ASSERT_TRUE(tm.accept(init_res, t));

  // 进入通道 C2（沿通道位置 0.8 m）
  tm.observeProgress(tm.identity(), makePose(1.5, 2.0), 0.5);
  tm.observeProgress(tm.identity(), makePose(2.0, 2.0), 0.5);
  tm.observeProgress(tm.identity(), makePose(2.8, 2.0), 0.5);
  ASSERT_NE(tm.currentSegment(), nullptr);
  EXPECT_EQ(tm.currentSegment()->type, topology_global_planner::SegmentType::CONNECTOR);

  // 连续 3 次 Recovery 失败（前 2 次进入 RECOVERY_PENDING，第 3 次失败后转入退回通道起点）
  ASSERT_TRUE(tm.beginRecovery(tm.identity(), t, 3));
  ASSERT_TRUE(tm.finishRecovery(tm.identity(), false, "attempt 1 failed", t));
  EXPECT_EQ(tm.state(), TaskState::RECOVERY_PENDING);
  EXPECT_FALSE(tm.canRetryRecovery(t));
  t += std::chrono::milliseconds(600);
  EXPECT_TRUE(tm.canRetryRecovery(t));

  ASSERT_TRUE(tm.beginRecovery(tm.identity(), t, 3));
  ASSERT_TRUE(tm.finishRecovery(tm.identity(), false, "attempt 2 failed", t));
  EXPECT_EQ(tm.state(), TaskState::RECOVERY_PENDING);
  t += std::chrono::milliseconds(600);

  ASSERT_TRUE(tm.beginRecovery(tm.identity(), t, 3));
  ASSERT_TRUE(tm.finishRecovery(tm.identity(), false, "attempt 3 failed", t));
  EXPECT_TRUE(tm.isRetreatingConnector());
  EXPECT_EQ(tm.state(), TaskState::WAITING_FOR_MAP);

  // 应发起退回通道起点 wait_pose (2.0, 2.0) 的规划请求，且不再锁定前进 active_connector
  auto retreat_req = tm.nextRequest(true, t, makePose(2.8, 2.0), 0.5);
  ASSERT_TRUE(retreat_req.has_value());
  EXPECT_EQ(retreat_req->scope, PlanningScope::CONNECTOR_RETREAT);
  ASSERT_TRUE(retreat_req->retreat_connector.has_value());
  EXPECT_EQ(retreat_req->retreat_connector->connector_id, "C2");
  EXPECT_FALSE(retreat_req->active_connector.has_value());
  EXPECT_DOUBLE_EQ(retreat_req->goal.pose.position.x, 2.0);
  EXPECT_DOUBLE_EQ(retreat_req->goal.pose.position.y, 2.0);

  // 决策树请求同目标重试时，不能从通道中段直接恢复向前规划。
  ASSERT_TRUE(tm.replan(true));
  retreat_req = tm.nextRequest(true, t, makePose(2.8, 2.0), 0.5);
  ASSERT_TRUE(retreat_req);
  ASSERT_EQ(retreat_req->scope, PlanningScope::CONNECTOR_RETREAT);

  // 接收并执行退回路径
  PlanningResult retreat_res;
  retreat_res.identity = retreat_req->identity;
  retreat_res.parent_identity = retreat_req->identity;
  retreat_res.plan.full_path.header.frame_id = "map";
  topology_global_planner::Segment retreat_seg;
  retreat_seg.type = topology_global_planner::SegmentType::CONNECTOR;
  retreat_seg.connector_id = "C2";
  retreat_seg.action = "down";
  retreat_seg.from_region = "R2";
  retreat_seg.to_region = "R1";
  retreat_seg.corridor_half_width = 0.8;
  retreat_seg.wait_pose = makePose(4.0, 2.0);
  retreat_seg.exit_pose = makePose(2.0, 2.0);
  retreat_seg.path.header.frame_id = "map";
  retreat_seg.path.poses = {makePose(2.8, 2.0), makePose(2.0, 2.0)};
  retreat_res.plan.full_path.poses = retreat_seg.path.poses;
  retreat_res.plan.segments.push_back(retreat_seg);
  ASSERT_TRUE(tm.accept(retreat_res, t));
  EXPECT_EQ(tm.state(), TaskState::PATH_READY);

  // 到达入口 wait_pose 后，不误报 SUCCEEDED，而是清除退回状态并重新全局规划前往原目标
  ASSERT_TRUE(tm.executionSucceeded(tm.identity()));
  EXPECT_FALSE(tm.isRetreatingConnector());
  EXPECT_EQ(tm.state(), TaskState::WAITING_FOR_MAP);

  auto replan_req = tm.nextRequest(true, t, makePose(2.0, 2.0), 0.5);
  ASSERT_TRUE(replan_req.has_value());
  EXPECT_EQ(replan_req->scope, PlanningScope::GLOBAL_L1);
  EXPECT_FALSE(replan_req->active_connector.has_value());
  EXPECT_DOUBLE_EQ(replan_req->goal.pose.position.x, 6.0);
  EXPECT_EQ(replan_req->retreated_connectors.count({"C2", "R1"}), 1u);
  EXPECT_EQ(replan_req->retreated_connectors.count({"C2", "R2"}), 0u);
  ASSERT_TRUE(tm.replan(true));
  replan_req = tm.nextRequest(true, t, makePose(2.0, 2.0), 0.5);
  ASSERT_TRUE(replan_req);
  EXPECT_EQ(replan_req->retreated_connectors.count({"C2", "R1"}), 1u);

  PlanningResult alternate;
  alternate.identity = replan_req->identity;
  alternate.plan = makeNormalPlan(2.0, 6.0, 2.0);
  ASSERT_TRUE(tm.accept(alternate, t));
  auto rolling = tm.beginRollingReplan({tm.identity(), ReplanReason::PATH_BLOCKED}, t);
  ASSERT_TRUE(rolling);
  EXPECT_EQ(rolling->retreated_connectors.count({"C2", "R1"}), 1u);
  ASSERT_TRUE(tm.setGoal(makePose(8.0, 2.0)));
  auto next = tm.nextRequest(true, t, makePose(2.0, 2.0), 0.5);
  ASSERT_TRUE(next);
  EXPECT_TRUE(next->retreated_connectors.empty());
}

map_server::Footprint makeCircleFootprintLocal(double radius, int count = 32)
{
  map_server::Footprint fp;
  for (int i = 0; i < count; ++i) {
    const double angle = 2.0 * M_PI * static_cast<double>(i) / static_cast<double>(count);
    geometry_msgs::msg::Point p;
    p.x = radius * std::cos(angle);
    p.y = radius * std::sin(angle);
    fp.push_back(p);
  }
  return fp;
}

map_server::MapView makeDynamicMap(const std::vector<map_server::TrackedObstacle> & tracks)
{
  map_server::GridGeometry g{240, 120, 0.05, 0.0, 0.0};
  auto statics = std::make_shared<map_server::StaticMap>();
  statics->geometry = g;
  statics->occupancy = {g, std::vector<uint8_t>(g.size(), 0)};
  statics->region_id = {g, std::vector<map_server::RegionId>(g.size(), map_server::INVALID_REGION)};

  auto dyn = std::make_shared<map_server::DynamicObstacleView>();
  dyn->version = 1;
  dyn->stamp_s = 1.0;
  dyn->tracks = tracks;

  auto derived = std::make_shared<map_server::DerivedMaps>();
  derived->version = 1;
  derived->dynamic_version = 1;
  derived->geometry = g;
  derived->dynamic_obstacles = dyn;
  derived->fused_obstacles = statics->occupancy;
  derived->distance_field = map_server::preciseEdt(derived->fused_obstacles);
  map_server::CostmapOptions cost_opts;
  cost_opts.robot_radius = 0.15;
  cost_opts.inflation_radius = 0.55;
  cost_opts.cost_scaling_factor = 5.0;
  map_server::generateCosts(*derived, cost_opts);
  return map_server::MapView(statics, derived);
}

std::shared_ptr<minco_controller::TimedTrajectory> makeLinearTimedTrajectory(
  double x0, double y0, double vx, int64_t t_now_ns, double duration = 2.0)
{
  minco_controller::TimedTrajectory::PolyCoeff c =
    minco_controller::TimedTrajectory::PolyCoeff::Zero();
  c(0, 0) = x0;
  c(1, 0) = vx;
  c(0, 1) = y0;
  return std::make_shared<minco_controller::TimedTrajectory>(
    "map", t_now_ns, std::vector<double>{duration},
    std::vector<minco_controller::TimedTrajectory::PolyCoeff>{c});
}

RouteMonitorConfig simSpacetimeMonitorConfig()
{
  RouteMonitorConfig cfg;
  cfg.blocked_safety_margin = 0.05;
  cfg.dynamic_avoidance_enabled = true;
  cfg.dynamic_lookahead_distance = 5.5;
  cfg.dynamic_soft_margin_m = 0.20;
  cfg.ca_prediction_horizon_s = 1.5;
  return cfg;
}

TEST(RollingAndMonitorTest, StaggeredCrossingProducesNoSpuriousReplanEvent)
{
  // 错时横穿：自车 (1.0,3.0) v=(3,0) r=0.15；障碍物 (1.32,2.10) v=(0,1) r=0.25。
  // 最小预测中心距约 0.754 m，安全包络余量 d(t) ≈ 0.238 m > soft_margin(0.20 m)，
  // 统一时空判据从源头不产生任何错误重规划事件（既不停车也不白耗热重规划）。
  map_server::TrackedObstacle track;
  track.id = 9;
  track.state = map_server::TrackState::MOVING;
  track.position = Eigen::Vector2d(1.32, 2.10);
  track.velocity = Eigen::Vector2d(0.0, 1.0);
  track.radius_m = 0.25;

  const auto map = makeDynamicMap({track});
  const auto fp = makeCircleFootprintLocal(0.15, 32);
  const int64_t t_now_ns = 1000000000LL;
  const auto timed = makeLinearTimedTrajectory(1.0, 3.0, 3.0, t_now_ns);
  const auto path = makeNormalPlan(1.0, 10.0, 3.0, "R1").full_path;

  // 有 TimedTrajectory
  RouteMonitor monitor_timed(simSpacetimeMonitorConfig());
  const auto ev_timed = monitor_timed.observeBlocked(
    path, PlanIdentity{1, 1}, makePose(1.0, 3.0), map,
    1000000000LL, fp, TaskManager::Clock::now(), timed, t_now_ns, 3.0);
  EXPECT_FALSE(ev_timed.has_value());

  // 无 TimedTrajectory 退化路径复用同一时空安全余量判据
  RouteMonitor monitor_fallback(simSpacetimeMonitorConfig());
  const auto ev_fallback = monitor_fallback.observeBlocked(
    path, PlanIdentity{1, 1}, makePose(1.0, 3.0), map,
    1000000000LL, fp, TaskManager::Clock::now(), nullptr, 0, 3.0);
  EXPECT_FALSE(ev_fallback.has_value());
}

TEST(RollingAndMonitorTest, NearMissSoftMarginTriggersRollingOnlyBeyondAnchorReach)
{
  // 擦肩接近：障碍物 (4.0, 3.65) v=(-2.0, 0.0) r=0.25，与自车在 t=0.60 s、s=1.80 m 处最近，
  // 中心距 0.65 m，R_safe ≈ 0.548 m，d(t) ≈ 0.102 m ∈ (0, 0.20]，标记为 SOFT_MARGIN。
  map_server::TrackedObstacle track;
  track.id = 10;
  track.state = map_server::TrackState::MOVING;
  track.position = Eigen::Vector2d(4.0, 3.65);
  track.velocity = Eigen::Vector2d(-2.0, 0.0);
  track.radius_m = 0.25;

  const auto map = makeDynamicMap({track});
  const auto fp = makeCircleFootprintLocal(0.15, 32);
  const int64_t t_now_ns = 1000000000LL;
  const auto timed = makeLinearTimedTrajectory(1.0, 3.0, 3.0, t_now_ns);
  const auto path = makeNormalPlan(1.0, 10.0, 3.0, "R1").full_path;

  RouteMonitor monitor(simSpacetimeMonitorConfig());
  const auto event = monitor.observeBlocked(
    path, PlanIdentity{1, 1}, makePose(1.0, 3.0), map,
    1000000000LL, fp, TaskManager::Clock::now(), timed, t_now_ns, 3.0);
  ASSERT_TRUE(event.has_value());
  EXPECT_EQ(event->reason, ReplanReason::DYNAMIC_AVOIDANCE);
  EXPECT_EQ(event->risk, ReplanRisk::SOFT_MARGIN);
  EXPECT_GT(event->clearance_m, 0.0);
  EXPECT_LE(event->clearance_m, 0.20);
  EXPECT_NEAR(event->ttc_s, 0.60, 0.06);

  // 最近接近点在锚点可达距离 (0.24 m) 之外：允许提前尝试滚动绕行，且绝不强停。
  const auto decision_far = decideReplanRoute(*event, 3.0, 4.5, 0.01, 0.07, 0.45);
  EXPECT_NEAR(decision_far.anchor_reach_distance, 0.24, 1e-6);
  EXPECT_NEAR(decision_far.safe_rolling_distance, 1.24, 1e-6);
  EXPECT_TRUE(decision_far.soft_margin_only);
  EXPECT_TRUE(decision_far.try_rolling);
  EXPECT_FALSE(decision_far.allow_stop_if_replan_unavailable);

  // 若软裕度最近点已在锚点之内（切轨前即已通过），不空跑重规划也不强停。
  auto inside_anchor = *event;
  inside_anchor.path_distance = 0.20;
  const auto decision_near = decideReplanRoute(inside_anchor, 3.0, 4.5, 0.01, 0.07, 0.45);
  EXPECT_FALSE(decision_near.try_rolling);
  EXPECT_FALSE(decision_near.allow_stop_if_replan_unavailable);
}

TEST(RollingAndMonitorTest, RealPredictedConflictOverridesEarlierSoftMarginAndKeepsBrakingGate)
{
  // 障碍 1：较近但仅擦肩 (t=0.20 s, x=1.60 m, y=3.62 m -> SOFT_MARGIN)
  map_server::TrackedObstacle soft_obs;
  soft_obs.id = 11;
  soft_obs.state = map_server::TrackState::MOVING;
  soft_obs.position = Eigen::Vector2d(1.80, 3.62);
  soft_obs.velocity = Eigen::Vector2d(-1.0, 0.0);
  soft_obs.radius_m = 0.25;

  // 障碍 2：稍远但发生真实时空碰撞 (t=0.30 s, x=1.90 m, y=3.10 m -> PREDICTED_CONFLICT)
  map_server::TrackedObstacle hard_obs;
  hard_obs.id = 12;
  hard_obs.state = map_server::TrackState::MOVING;
  hard_obs.position = Eigen::Vector2d(1.90, 2.80);
  hard_obs.velocity = Eigen::Vector2d(0.0, 1.0);
  hard_obs.radius_m = 0.25;

  const auto map = makeDynamicMap({soft_obs, hard_obs});
  const auto fp = makeCircleFootprintLocal(0.15, 32);
  const int64_t t_now_ns = 1000000000LL;
  const auto timed = makeLinearTimedTrajectory(1.0, 3.0, 3.0, t_now_ns);
  const auto path = makeNormalPlan(1.0, 10.0, 3.0, "R1").full_path;

  // 有 TimedTrajectory 与无 TimedTrajectory 两种路径下，较近软裕度均不得遮蔽较远真实碰撞。
  for (bool use_timed : {true, false}) {
    RouteMonitor monitor(simSpacetimeMonitorConfig());
    const auto event = monitor.observeBlocked(
      path, PlanIdentity{1, 1}, makePose(1.0, 3.0), map,
      1000000000LL, fp, TaskManager::Clock::now(),
      use_timed ? timed : nullptr, use_timed ? t_now_ns : 0, 3.0);
    ASSERT_TRUE(event.has_value());
    EXPECT_EQ(event->reason, ReplanReason::DYNAMIC_AVOIDANCE);
    EXPECT_EQ(event->risk, ReplanRisk::PREDICTED_CONFLICT);
    EXPECT_LE(event->clearance_m, 0.0);
    EXPECT_GT(event->ttc_s, 0.0);
    EXPECT_LT(event->ttc_s, 0.6);

    // 真实预测冲突仍受制动余量门槛保护：前方距离不足安全阈值时走停车保护分支。
    const auto decision = decideReplanRoute(*event, 3.0, 4.5, 0.05, 0.07, 0.45);
    EXPECT_FALSE(decision.soft_margin_only);
    EXPECT_GT(decision.safe_rolling_distance, event->path_distance);
    EXPECT_FALSE(decision.try_rolling);
    EXPECT_TRUE(decision.allow_stop_if_replan_unavailable);
  }
}

TEST(RollingAndMonitorTest, MapLossDuringRecoveryPreservesGoalAndLastAttempt)
{
  TaskManager tm;
  auto now = TaskManager::Clock::now();
  const auto start = makePose(1.0, 2.0);
  ASSERT_TRUE(tm.setGoal(makePose(6.0, 2.0)));
  const auto goal_id = tm.identity().goal_id;
  // 首次规划起点受阻时还没有已确认路径。反复断图不能耗尽最后一次脱困。
  for (int i = 0; i < 3; ++i) {
    auto req = tm.nextRequest(true, now, start, 0.5);
    ASSERT_TRUE(req);
    ASSERT_EQ(req->identity.goal_id, goal_id);
    PlanningResult failure;
    failure.identity = req->identity;
    failure.failure = PlanningFailure::START_BLOCKED;
    failure.error = "blocked";
    failure.recovery_start = start;
    ASSERT_TRUE(tm.accept(failure, now));
    const auto id = tm.identity();
    ASSERT_TRUE(tm.beginRecovery(id, now, 1));
    EXPECT_EQ(tm.recoveryAttempts(), 1u);
    if (i == 2) {
      ASSERT_TRUE(tm.finishRecovery(id, false, "real failure", now));
      EXPECT_EQ(tm.state(), TaskState::TERMINAL_FAILED);
      break;
    }
    ASSERT_TRUE(tm.mapUnavailable(id, "stale", now));
    EXPECT_EQ(tm.state(), TaskState::WAITING_FOR_MAP);
    EXPECT_FALSE(tm.finishRecovery(id, false, "late failure", now));
    now += std::chrono::seconds(1);
    EXPECT_FALSE(tm.nextRequest(false, now, start, 0.5));
  }
}

TEST(RollingAndMonitorTest, TaskManagerMapUnavailableWaitsAndAutoRecoversWithoutTerminalFailure)
{
  TaskManager tm(0.05, 1.0, 0.5, 3, 0.05, 0.10);
  const auto t0 = TaskManager::Clock::now();
  ASSERT_TRUE(tm.setGoal(makePose(8.0, 2.0)));

  auto req1 = tm.nextRequest(true, t0, makePose(1.0, 2.0), 0.5);
  ASSERT_TRUE(req1.has_value());
  PlanningResult res1;
  res1.identity = req1->identity;
  res1.parent_identity = req1->identity;
  res1.plan = makeNormalPlan(1.0, 8.0, 2.0, "R1");
  ASSERT_TRUE(tm.accept(res1, t0));
  ASSERT_EQ(tm.state(), TaskState::PATH_READY);
  const auto active_id = tm.identity();

  // 执行期间遇到 map_server 瞬态 STALE：安全停车，进入 WAITING_FOR_MAP，不得打成 TERMINAL_FAILED。
  const auto t1 = t0 + std::chrono::seconds(2);
  ASSERT_TRUE(tm.mapUnavailable(active_id, "全局或局部地图不可用，或地图数据已过期", t1));
  EXPECT_EQ(tm.state(), TaskState::WAITING_FOR_MAP);
  EXPECT_EQ(tm.lastPlanningFailure(), PlanningFailure::MAP_UNAVAILABLE);
  EXPECT_FALSE(tm.isPlanConfirmed(active_id));

  // 过期代次的重复回调应被安全忽略。
  EXPECT_FALSE(tm.mapUnavailable(active_id, "duplicate stale callback", t1));

  // 地图仍不可用时保持 WAITING_FOR_MAP，不触发规划。
  EXPECT_FALSE(tm.nextRequest(false, t1 + std::chrono::milliseconds(300), makePose(3.0, 2.0), 0.5).has_value());
  EXPECT_EQ(tm.state(), TaskState::WAITING_FOR_MAP);

  // 短暂退避窗内（200ms）防抖不触发规划风暴。
  EXPECT_FALSE(tm.nextRequest(true, t1 + std::chrono::milliseconds(50), makePose(3.0, 2.0), 0.5).has_value());

  // 地图恢复 VALID 且退避窗过后，自动重规划并保留原 goal_id。
  auto req2 = tm.nextRequest(true, t1 + std::chrono::milliseconds(250), makePose(3.0, 2.0), 0.5);
  ASSERT_TRUE(req2.has_value());
  EXPECT_EQ(req2->identity.goal_id, active_id.goal_id);
  EXPECT_GT(req2->identity.plan_generation, active_id.plan_generation);
  EXPECT_EQ(req2->scope, PlanningScope::REGIONAL_L2);

  PlanningResult res2;
  res2.identity = req2->identity;
  res2.parent_identity = req2->identity;
  res2.plan = makeNormalPlan(3.0, 8.0, 2.0, "R1");
  ASSERT_TRUE(tm.accept(res2, t1 + std::chrono::milliseconds(260)));
  EXPECT_EQ(tm.state(), TaskState::PATH_READY);

  // 连续多次瞬态地图中断也不会误消耗 max_planning_failures 导致 TERMINAL_FAILED。
  auto cur_t = t1 + std::chrono::seconds(1);
  for (int i = 0; i < 5; ++i) {
    ASSERT_TRUE(tm.mapUnavailable(tm.identity(), "transient stale", cur_t));
    EXPECT_EQ(tm.state(), TaskState::WAITING_FOR_MAP);
    auto r = tm.nextRequest(true, cur_t + std::chrono::milliseconds(250), makePose(4.0, 2.0), 0.5);
    ASSERT_TRUE(r.has_value());
    PlanningResult pr;
    pr.identity = r->identity;
    pr.parent_identity = r->identity;
    pr.plan = makeNormalPlan(4.0, 8.0, 2.0, "R1");
    ASSERT_TRUE(tm.accept(pr, cur_t + std::chrono::milliseconds(260)));
    EXPECT_EQ(tm.state(), TaskState::PATH_READY);
    cur_t += std::chrono::seconds(1);
  }
}

}  // namespace
}  // namespace nav_executor
