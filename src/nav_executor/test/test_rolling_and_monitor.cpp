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
  cfg.ca_prediction_horizon_s = 1.5;
  cfg.velocity_field.enabled = false;  // 关闭速度场，纯测 TimedTrajectory 时空交会判据
  RouteMonitor monitor(cfg);

  const auto event = monitor.observeBlocked(
    plan.full_path, PlanIdentity{1, 1}, makePose(1.0, 3.0), map,
    1000000000LL, fp, TaskManager::Clock::now(), timed, t_now_ns, 3.0);

  ASSERT_TRUE(event.has_value());
  EXPECT_EQ(event->reason, ReplanReason::DYNAMIC_AVOIDANCE);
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

map_server::MapView makeCrossingMap(map_server::TrackedObstacle &track,
                                    Eigen::Vector2d pos, Eigen::Vector2d vel)
{
  map_server::GridGeometry g{240, 120, 0.05, 0.0, 0.0};
  auto statics = std::make_shared<map_server::StaticMap>();
  statics->geometry = g;
  statics->occupancy = {g, std::vector<uint8_t>(g.size(), 0)};
  statics->region_id = {g, std::vector<map_server::RegionId>(g.size(), map_server::INVALID_REGION)};
  track.id = 9;
  track.state = map_server::TrackState::MOVING;
  track.position = pos;
  track.velocity = vel;
  track.radius_m = 0.25;
  auto dyn = std::make_shared<map_server::DynamicObstacleView>();
  dyn->version = 1;
  dyn->stamp_s = 1.0;
  dyn->tracks.push_back(track);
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

RouteMonitorConfig simMonitorConfig()
{
  RouteMonitorConfig cfg;
  cfg.blocked_safety_margin = 0.05;
  cfg.dynamic_avoidance_enabled = true;
  cfg.dynamic_lookahead_distance = 5.5;
  cfg.dynamic_trigger_phi = 0.30;
  cfg.ca_prediction_horizon_s = 1.5;
  cfg.velocity_field.enabled = true;
  cfg.velocity_field.min_speed_mps = 0.20;
  cfg.velocity_field.forward_horizon_s = 1.25;
  cfg.velocity_field.max_forward_length_m = 2.5;
  cfg.velocity_field.core_margin_m = 0.12;
  cfg.velocity_field.back_margin_m = 0.12;
  cfg.velocity_field.lateral_margin_m = 0.22;
  cfg.velocity_field.lateral_speed_gain_s = 0.10;
  cfg.velocity_field.cost_weight = 10.0;
  return cfg;
}

TEST(RollingAndMonitorTest, CrossingScenarioSoftRiskDoesNotForceStop)
{
  // 复现：机器人 (1.0,3.0) v=(3,0) r=0.15；障碍物 (1.32,2.10) v=(0,1) r=0.25。
  // 机器人约 0.107 s 通过交叉点，障碍物约 0.900 s 到达，真实最近中心距约 0.75 m，
  // 静态轮廓检查与时空交会检查均通过，仅速度场 phi 超阈值。
  map_server::TrackedObstacle track;
  const auto map = makeCrossingMap(track, Eigen::Vector2d(1.32, 2.10), Eigen::Vector2d(0.0, 1.0));
  const auto fp = makeCircleFootprintLocal(0.15, 32);
  minco_controller::TimedTrajectory::PolyCoeff c =
    minco_controller::TimedTrajectory::PolyCoeff::Zero();
  c(0, 0) = 1.0; c(1, 0) = 3.0;
  c(0, 1) = 3.0;
  const int64_t t_now_ns = 1000000000LL;
  auto timed = std::make_shared<minco_controller::TimedTrajectory>(
    "map", t_now_ns, std::vector<double>{1.5},
    std::vector<minco_controller::TimedTrajectory::PolyCoeff>{c});
  const auto path = makeNormalPlan(1.0, 10.0, 3.0, "R1").full_path;

  const minco_controller::TrajectorySafety safety(map, fp, 0.02, 0.15);
  minco_controller::State a{1.0, 3.0, 0.0, 3.0, 0.0, 0.0};
  minco_controller::State b{1.32, 3.0, 0.0, 3.0, 0.0, 0.0};
  ASSERT_NO_THROW(safety.checkMotion(a, b, "交叉测试静态检查"));
  ASSERT_NO_THROW(safety.checkDynamicMotion(a, b, 0.0, 0.1067, "交叉测试时空检查"));

  const auto cfg = simMonitorConfig();
  const map_server::VelocityFieldGenerator gen(cfg.velocity_field);
  const auto vf = gen.evaluatePoint(Eigen::Vector2d(1.20, 3.0), {track});
  EXPECT_NEAR(vf.phi, 0.3543, 1e-3);

  RouteMonitor monitor(cfg);
  const auto event = monitor.observeBlocked(
    path, PlanIdentity{1, 1}, makePose(1.0, 3.0), map,
    1000000000LL, fp, TaskManager::Clock::now(), timed, t_now_ns, 3.0);
  ASSERT_TRUE(event.has_value());
  EXPECT_EQ(event->reason, ReplanReason::DYNAMIC_AVOIDANCE);
  EXPECT_EQ(event->risk, DynamicRiskLevel::SOFT_RISK);
  EXPECT_GT(event->risk_phi, cfg.dynamic_trigger_phi);
  EXPECT_NEAR(event->path_distance, 0.20, 1e-6);

  // 旧逻辑以 path_distance(0.20) <= safe_rolling_dist(1.24) 拒绝滚动重规划并触发停车。
  const auto decision = decideReplanRoute(*event, 3.0, 4.5, 0.01, 0.07, 0.45);
  EXPECT_NEAR(decision.safe_rolling_distance, 1.24, 1e-6);
  EXPECT_TRUE(decision.soft_risk_only);
  EXPECT_TRUE(decision.try_rolling);  // 软风险允许提前尝试滚动绕行
  EXPECT_FALSE(decision.allow_stop_if_replan_unavailable);  // 锚点/冷却失败时绝不停车

  // 关闭速度场后不存在时空冲突，不应产生动态避让事件（与现有纯时空测试一致）。
  auto no_vf = cfg;
  no_vf.velocity_field.enabled = false;
  RouteMonitor monitor_no_vf(no_vf);
  const auto event_no_vf = monitor_no_vf.observeBlocked(
    path, PlanIdentity{1, 1}, makePose(1.0, 3.0), map,
    1000000000LL, fp, TaskManager::Clock::now(), timed, t_now_ns, 3.0);
  EXPECT_FALSE(event_no_vf.has_value());
}

TEST(RollingAndMonitorTest, RealCollisionControlStaysPredictedConflictAndRequiresSafeGate)
{
  // 真实碰撞对照：障碍物 (1.9,2.8) 以 1 m/s 沿 +Y 横穿，t=0.30 s 时与自车中心距仅约 0.10 m。
  map_server::TrackedObstacle track;
  const auto map = makeCrossingMap(track, Eigen::Vector2d(1.9, 2.8), Eigen::Vector2d(0.0, 1.0));
  const auto fp = makeCircleFootprintLocal(0.15, 32);
  minco_controller::TimedTrajectory::PolyCoeff c =
    minco_controller::TimedTrajectory::PolyCoeff::Zero();
  c(0, 0) = 1.0; c(1, 0) = 3.0;
  c(0, 1) = 3.0;
  const int64_t t_now_ns = 1000000000LL;
  auto timed = std::make_shared<minco_controller::TimedTrajectory>(
    "map", t_now_ns, std::vector<double>{1.5},
    std::vector<minco_controller::TimedTrajectory::PolyCoeff>{c});
  const auto path = makeNormalPlan(1.0, 10.0, 3.0, "R1").full_path;

  const minco_controller::TrajectorySafety safety(map, fp, 0.02, 0.15);
  minco_controller::State a{1.0, 3.0, 0.0, 3.0, 0.0, 0.0};
  minco_controller::State b{1.9, 3.0, 0.0, 3.0, 0.0, 0.0};
  EXPECT_THROW(
    safety.checkDynamicMotion(a, b, 0.0, 0.30, "真实碰撞时空检查"),
    minco_controller::FootprintObstacleViolation);

  RouteMonitor monitor(simMonitorConfig());
  const auto event = monitor.observeBlocked(
    path, PlanIdentity{1, 1}, makePose(1.0, 3.0), map,
    1000000000LL, fp, TaskManager::Clock::now(), timed, t_now_ns, 3.0);
  ASSERT_TRUE(event.has_value());
  EXPECT_EQ(event->reason, ReplanReason::DYNAMIC_AVOIDANCE);
  EXPECT_EQ(event->risk, DynamicRiskLevel::PREDICTED_CONFLICT);
  EXPECT_GT(event->ttc_s, 0.0);
  EXPECT_LT(event->ttc_s, 0.6);
  EXPECT_GE(event->path_distance, 0.30);
  EXPECT_LT(event->path_distance, 1.2);

  // 真实预测冲突仍受制动余量门槛保护：前方距离不足安全阈值时不得热切，必须走停车保护分支。
  const auto decision = decideReplanRoute(*event, 3.0, 4.5, 0.05, 0.07, 0.45);
  EXPECT_FALSE(decision.soft_risk_only);
  EXPECT_GT(decision.safe_rolling_distance, event->path_distance);
  EXPECT_FALSE(decision.try_rolling);
  EXPECT_TRUE(decision.allow_stop_if_replan_unavailable);
}

}  // namespace
}  // namespace nav_executor
