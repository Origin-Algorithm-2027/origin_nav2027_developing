#include "map_server/costmap_generator.hpp"
#include "map_server/edt_2d.hpp"
#include "map_server/map_view.hpp"
#include "minimum_jerk_smoother/smoother.hpp"

#include <cmath>
#include <gtest/gtest.h>
#include <memory>

namespace minimum_jerk_smoother
{
namespace
{

map_server::MapView makeOpenMap(
  unsigned int w = 240, unsigned int h = 120,
  const std::vector<map_server::TrackedObstacle> & tracks = {})
{
  map_server::GridGeometry g{w, h, 0.05, 0.0, 0.0};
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
  cost_opts.robot_radius = 0.20;
  cost_opts.inflation_radius = 0.55;
  cost_opts.cost_scaling_factor = 5.0;
  map_server::generateCosts(*derived, cost_opts);

  return map_server::MapView(statics, derived);
}

topology_global_planner::TopologyPlan makeStraightPlan(double x0, double x1, double y, int count = 80)
{
  topology_global_planner::TopologyPlan plan;
  plan.full_path.header.frame_id = "map";
  topology_global_planner::Segment seg;
  seg.type = topology_global_planner::SegmentType::NORMAL;
  seg.region_id = "R1";
  seg.path.header.frame_id = "map";
  for (int i = 0; i <= count; ++i) {
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = "map";
    p.pose.position.x = x0 + (x1 - x0) * static_cast<double>(i) / static_cast<double>(count);
    p.pose.position.y = y;
    p.pose.orientation.w = 1.0;
    seg.path.poses.push_back(p);
  }
  plan.full_path.poses = seg.path.poses;
  plan.segments.push_back(std::move(seg));
  return plan;
}

TEST(SmootherTrajectoryTest, EightMeterStraightLineTimeAllocationAndInitBoundary)
{
  // P0-B 核心验收：8 m 直线在 3.0 m/s / 4.5 m/s^2 下总时长应接近物理最优 (~3-4 s)，
  // 彻底解决旧逐段梯形分配 17.06 s 的失真，并精确满足初速度/初加速度及段间 C2 连续。
  const auto map = makeOpenMap(240, 120);
  const auto plan = makeStraightPlan(1.0, 9.0, 3.0, 80);

  Config cfg;
  cfg.enabled = true;
  cfg.timeout = 0.5;
  cfg.control_spacing = 0.4;
  cfg.corridor_range = 0.4;
  cfg.max_speed = 3.0;
  cfg.max_acceleration = 4.5;
  cfg.max_lateral_acceleration = 3.0;
  cfg.connector_speed = 1.4;
  Smoother smoother(cfg);

  BoundaryState boundary;
  boundary.use_init_vel = true;
  boundary.init_vel = Eigen::Vector2d(2.0, 0.0);
  boundary.use_init_acc = true;
  boundary.init_acc = Eigen::Vector2d(0.8, -0.2);
  boundary.fix_end_vel = true;
  boundary.end_vel = Eigen::Vector2d::Zero();

  const auto res = smoother.smooth(
    plan, map, 0.20,
    [](const topology_global_planner::TopologyPlan &) {return true;},
    []() {return false;},
    boundary);

  ASSERT_TRUE(res.smoothed) << "failure=" << failureName(res.failure) << " reason=" << res.reason;
  ASSERT_TRUE(res.has_timed_trajectory);
  ASSERT_EQ(res.segment_durations.size(), res.poly_coeffs.size());
  ASSERT_FALSE(res.poly_coeffs.empty());

  // 8 m 直线从 2.0 m/s 加速至 3.0 m/s 再刹停：理论最短约 3.1 s，远小于旧方案 17.06 s
  EXPECT_GT(res.total_duration_s, 2.5);
  EXPECT_LT(res.total_duration_s, 5.0);

  // 起点物理速度 c1 与物理加速度 2*c2 精确匹配锚点边界
  const auto & c0 = res.poly_coeffs.front();
  EXPECT_NEAR(c0(1, 0), 2.0, 1e-3);
  EXPECT_NEAR(c0(1, 1), 0.0, 1e-3);
  EXPECT_NEAR(2.0 * c0(2, 0), 0.8, 1e-3);
  EXPECT_NEAR(2.0 * c0(2, 1), -0.2, 1e-3);

  // 验证相邻段之间 p / v / a 满足物理时间 C2 连续
  for (size_t i = 0; i + 1 < res.poly_coeffs.size(); ++i) {
    const auto & a = res.poly_coeffs[i];
    const auto & b = res.poly_coeffs[i + 1];
    const double T = res.segment_durations[i];
    const double T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;
    for (int axis = 0; axis < 2; ++axis) {
      const double p_left = a(0, axis) + a(1, axis) * T + a(2, axis) * T2 +
        a(3, axis) * T3 + a(4, axis) * T4 + a(5, axis) * T5;
      const double v_left = a(1, axis) + 2.0 * a(2, axis) * T + 3.0 * a(3, axis) * T2 +
        4.0 * a(4, axis) * T3 + 5.0 * a(5, axis) * T4;
      const double a_left = 2.0 * a(2, axis) + 6.0 * a(3, axis) * T +
        12.0 * a(4, axis) * T2 + 20.0 * a(5, axis) * T3;
      EXPECT_NEAR(p_left, b(0, axis), 1e-4);
      EXPECT_NEAR(v_left, b(1, axis), 1e-4);
      EXPECT_NEAR(a_left, 2.0 * b(2, axis), 1e-3);
    }
  }
}

TEST(SmootherTrajectoryTest, RejectsSpacetimeCollisionWithMovingObstacle)
{
  // P0-B 动态时空复检：若平滑生成的 TimedTrajectory 与迎面 CA-KF 预测轨迹存在时空碰撞，必须拒绝。
  map_server::TrackedObstacle obs;
  obs.id = 99;
  obs.state = map_server::TrackState::MOVING;
  obs.position = Eigen::Vector2d(4.0, 3.0);
  obs.velocity = Eigen::Vector2d(-2.0, 0.0);
  obs.radius_m = 0.35;

  const auto map = makeOpenMap(240, 120, {obs});
  const auto plan = makeStraightPlan(1.0, 7.0, 3.0, 60);

  Config cfg;
  cfg.enabled = true;
  cfg.timeout = 0.5;
  cfg.max_speed = 3.0;
  cfg.max_acceleration = 4.5;
  cfg.dynamic_check_horizon_s = 1.5;
  Smoother smoother(cfg);

  BoundaryState boundary;
  boundary.use_init_vel = true;
  boundary.init_vel = Eigen::Vector2d(2.0, 0.0);

  const auto res = smoother.smooth(
    plan, map, 0.20,
    [](const topology_global_planner::TopologyPlan &) {return true;},
    []() {return false;},
    boundary);

  EXPECT_FALSE(res.smoothed);
  EXPECT_EQ(res.failure, Failure::DYNAMIC_COLLISION);
}

TEST(SmootherTrajectoryTest, SmoothsOnlyActiveNormalSegmentAndPreservesConnectorAndDownstream)
{
  const auto map = makeOpenMap(260, 140);

  auto makePose = [](double x, double y) {
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = "map";
    p.pose.position.x = x;
    p.pose.position.y = y;
    p.pose.orientation.w = 1.0;
    return p;
  };
  auto makePolyline = [&](const std::vector<std::pair<double, double>> & waypoints, int steps_per_edge) {
    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    for (size_t e = 0; e + 1 < waypoints.size(); ++e) {
      const auto [x0, y0] = waypoints[e];
      const auto [x1, y1] = waypoints[e + 1];
      const int start_k = (e == 0) ? 0 : 1;
      for (int k = start_k; k <= steps_per_edge; ++k) {
        const double f = static_cast<double>(k) / static_cast<double>(steps_per_edge);
        path.poses.push_back(makePose(x0 + (x1 - x0) * f, y0 + (y1 - y0) * f));
      }
    }
    return path;
  };

  topology_global_planner::TopologyPlan plan;
  plan.full_path.header.frame_id = "map";

  topology_global_planner::Segment seg0;
  seg0.type = topology_global_planner::SegmentType::NORMAL;
  seg0.region_id = "R1";
  seg0.path = makePolyline({{1.0, 2.5}, {3.0, 2.5}, {5.0, 3.5}}, 20);

  topology_global_planner::Segment conn;
  conn.type = topology_global_planner::SegmentType::CONNECTOR;
  conn.connector_id = "C2";
  conn.from_region = "R1";
  conn.to_region = "R2";
  conn.corridor_half_width = 0.8;
  conn.wait_pose = makePose(5.0, 3.5);
  conn.exit_pose = makePose(7.0, 3.5);
  conn.path = makePolyline({{5.0, 3.5}, {7.0, 3.5}}, 10);

  topology_global_planner::Segment seg2;
  seg2.type = topology_global_planner::SegmentType::NORMAL;
  seg2.region_id = "R2";
  seg2.path = makePolyline({{7.0, 3.5}, {9.0, 3.5}, {10.5, 5.0}}, 15);

  plan.segments = {seg0, conn, seg2};
  for (const auto & s : plan.segments) {
    plan.full_path.poses.insert(
      plan.full_path.poses.end(), s.path.poses.begin(), s.path.poses.end());
  }

  Config cfg;
  cfg.enabled = true;
  cfg.timeout = 0.5;
  cfg.max_speed = 3.0;
  cfg.max_acceleration = 4.5;
  cfg.connector_speed = 1.4;
  Smoother smoother(cfg);

  const auto res = smoother.smooth(
    plan, map, 0.20,
    [](const topology_global_planner::TopologyPlan &) {return true;});

  ASSERT_TRUE(res.smoothed) << "failure=" << failureName(res.failure) << " reason=" << res.reason;
  EXPECT_FALSE(res.has_timed_trajectory);
  ASSERT_EQ(res.plan.segments.size(), 3u);

  // 首段 NORMAL 已平滑，且与后续 CONNECTOR 交界点精确一致
  EXPECT_NE(res.plan.segments[0].path.poses, plan.segments[0].path.poses);
  EXPECT_EQ(res.plan.segments[0].path.poses.front().pose, plan.segments[0].path.poses.front().pose);
  EXPECT_EQ(res.plan.segments[0].path.poses.back().pose, plan.segments[1].path.poses.front().pose);

  // CONNECTOR 直线段与下游区域段必须完全原样保留，未做平滑修改
  EXPECT_EQ(res.plan.segments[1].path.poses, plan.segments[1].path.poses);
  EXPECT_EQ(res.plan.segments[2].path.poses, plan.segments[2].path.poses);

  // full_path 与各分段拼接严格一致
  std::vector<geometry_msgs::msg::PoseStamped> assembled;
  for (const auto & s : res.plan.segments) {
    assembled.insert(assembled.end(), s.path.poses.begin(), s.path.poses.end());
  }
  EXPECT_EQ(res.plan.full_path.poses, assembled);
}

TEST(SmootherTrajectoryTest, SkipsSmoothingWhenLeadingSegmentIsConnector)
{
  const auto map = makeOpenMap(240, 120);
  auto plan = makeStraightPlan(1.0, 3.0, 3.0, 20);
  plan.segments.front().type = topology_global_planner::SegmentType::CONNECTOR;
  plan.segments.front().connector_id = "C2";

  Config cfg;
  cfg.enabled = true;
  Smoother smoother(cfg);

  const auto res = smoother.smooth(
    plan, map, 0.20,
    [](const topology_global_planner::TopologyPlan &) {return true;});

  EXPECT_FALSE(res.smoothed);
  EXPECT_EQ(res.failure, Failure::DISABLED);
  EXPECT_EQ(res.plan.full_path.poses, plan.full_path.poses);
}

}  // namespace
}  // namespace minimum_jerk_smoother
