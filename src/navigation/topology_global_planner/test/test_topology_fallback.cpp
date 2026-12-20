#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <thread>
#include <unistd.h>

#include "map_server/costmap_generator.hpp"
#include "map_server/edt_2d.hpp"
#include "topology_global_planner/topology_global_planner.hpp"

namespace topology_global_planner
{
namespace
{
using Pose = geometry_msgs::msg::PoseStamped;

Pose pose(double x, double y)
{
  Pose p;
  p.header.frame_id = "map";
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.w = 1.0;
  return p;
}

std::string route(const TopologyPlan & plan)
{
  std::string ids;
  for (const auto & s : plan.segments) {
    if (s.type == SegmentType::CONNECTOR) {ids += s.connector_id;}
  }
  return ids;
}

class Fallback : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  map_server::GridGeometry g{120, 120, 0.05, -3, -3};
  map_server::CostmapOptions options;
  map_server::MapView view;
  TopologyGlobalPlanner planner;
  Pose start = pose(-1, 1), goal = pose(1, 1);
  Point2D c1{-1, 0.4}, c4{-0.4, 1};

  void update(std::initializer_list<Point2D> obstacles)
  {
    auto statics = std::make_shared<map_server::StaticMap>();
    statics->geometry = g;
    statics->occupancy = {g, std::vector<uint8_t>(g.size(), 0)};
    auto m = std::make_shared<map_server::DerivedMaps>();
    m->geometry = g;
    m->fused_obstacles = statics->occupancy;
    for (const auto & p : obstacles) {
      m->fused_obstacles.data.at(g.index({p.x, p.y}).value()) = 1;
    }
    m->distance_field = map_server::preciseEdt(m->fused_obstacles);
    map_server::generateCosts(*m, options);
    view = map_server::MapView(statics, m);
  }

  void init(YAML::Node config, double blocked_memory_s = 0.0, double blocked_penalty = 100.0)
  {
    auto file = std::filesystem::current_path() /
      ("topology_test_" + std::to_string(getpid()) + ".yaml");
    std::ofstream(file) << config;
    auto node = std::make_shared<rclcpp::Node>("topology_fallback_test");
    node->declare_parameter("TopoPlanner.topology_yaml", file.string());
    node->declare_parameter("TopoPlanner.grid.use_astar", true);
    if (blocked_memory_s > 0.0) {
      node->declare_parameter("TopoPlanner.connector_blocked_memory_s", blocked_memory_s);
      node->declare_parameter("TopoPlanner.connector_blocked_penalty", blocked_penalty);
    }
    planner.initialize(node, std::make_shared<tf2_ros::Buffer>(node->get_clock()),
      &view, "map", "base_link", "TopoPlanner", 0.15);
    std::filesystem::remove(file);
  }

  YAML::Node layout(int direct_cost)
  {
    // 四个相邻象限，直达通道的配置方向特意与请求方向相反。
    auto config = YAML::Load(R"(
regions:
  - {id: R1, name: R1, polygon: [{x: -3, y: 0}, {x: 0, y: 0}, {x: 0, y: 3}, {x: -3, y: 3}]}
  - {id: R2, name: R2, polygon: [{x: -3, y: -3}, {x: 0, y: -3}, {x: 0, y: 0}, {x: -3, y: 0}]}
  - {id: R3, name: R3, polygon: [{x: 0, y: -3}, {x: 3, y: -3}, {x: 3, y: 0}, {x: 0, y: 0}]}
  - {id: R4, name: R4, polygon: [{x: 0, y: 0}, {x: 3, y: 0}, {x: 3, y: 3}, {x: 0, y: 3}]}
connectors:
  - {id: C1, from: R1, to: R2, mode: two_way, action: down, cost: 1,
     portal: {start: {x: -1, y: 0.4}, end: {x: -1, y: -0.4}}}
  - {id: C2, from: R2, to: R3, mode: two_way, action: down, cost: 1,
     portal: {start: {x: -0.4, y: -1}, end: {x: 0.4, y: -1}}}
  - {id: C3, from: R3, to: R4, mode: two_way, action: down, cost: 1,
     portal: {start: {x: 1, y: -0.4}, end: {x: 1, y: 0.4}}}
  - {id: C4, from: R4, to: R1, mode: two_way, action: down,
     portal: {start: {x: 0.4, y: 1}, end: {x: -0.4, y: 1}}}
)");
    config["connectors"][3]["cost"] = direct_cost;
    return config;
  }

  TopologyPlan plan() {return planner.plan(start, goal, std::nullopt);}
};

TEST_F(Fallback, LowCostDetour)
{
  init(layout(4));
  update({});
  EXPECT_EQ(route(plan()), "C1C2C3");
  update({c1});
  EXPECT_EQ(route(plan()), "C4");
  update({{0.4, -1}});  // 第二通道出口受阻，不能保留已生成的 C1 前缀
  EXPECT_EQ(route(plan()), "C4");
  update({});
  EXPECT_EQ(route(plan()), "C1C2C3");
}

TEST_F(Fallback, LowCostDirect)
{
  init(layout(1));
  update({});
  EXPECT_EQ(route(plan()), "C4");
  update({c4});
  EXPECT_EQ(route(plan()), "C1C2C3");
  EXPECT_EQ(route(planner.plan(goal, start, std::nullopt)), "C3C2C1");
  update({});
  EXPECT_EQ(route(plan()), "C4");
}

TEST_F(Fallback, NoRouteAndRecovery)
{
  init(layout(4));
  update({c1, c4});
  try {
    plan();
    FAIL() << "Both entrances blocked";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("路线已耗尽"), std::string::npos);
  }
  update({{-1, 1}});
  EXPECT_THROW(plan(), grid::StartBlocked);
  update({});
  EXPECT_THROW(planner.plan(start, goal, std::nullopt, [] {return true;}), std::runtime_error);
  EXPECT_EQ(route(plan()), "C1C2C3");
}

TEST_F(Fallback, BlockedInteriorAndCommittedConnector)
{
  init(layout(1));
  update({});
  auto direct = plan();
  ASSERT_EQ(route(direct), "C4");
  const auto active = direct.segments.at(1);
  // 两端净空正常，通道中部横向封闭，必须放弃整条候选。
  update({{0, 0.1}, {0, 0.3}, {0, 0.5}, {0, 0.7}, {0, 0.9},
    {0, 1.1}, {0, 1.3}, {0, 1.5}, {0, 1.7}, {0, 1.9}});
  EXPECT_EQ(route(plan()), "C1C2C3");
  EXPECT_THROW(planner.plan(active.wait_pose, goal, active), grid::SegmentInfeasible);
}

TEST_F(Fallback, NoReverseOnOneWay)
{
  auto config = layout(1);
  config["connectors"][3]["mode"] = "one_way";
  init(config);
  update({});
  EXPECT_EQ(route(plan()), "C1C2C3");
  update({c1});
  EXPECT_THROW(plan(), std::runtime_error);
}

TEST_F(Fallback, ParallelConnectors)
{
  auto config = layout(1);
  auto alternative = YAML::Clone(config["connectors"][3]);
  alternative["id"] = "P";
  alternative["cost"] = 2;
  alternative["portal"]["end"]["y"] = 1.6;
  alternative["portal"]["start"]["y"] = 1.6;
  config["connectors"].push_back(alternative);
  init(config);
  update({c4});
  EXPECT_EQ(route(plan()), "P");
}

TEST_F(Fallback, RegionDetourKeepsSelectedTunnel)
{
  auto config = layout(1);
  for (int i = 1; i <= 2; ++i) {
    auto alternative = YAML::Clone(config["connectors"][3]);
    alternative["id"] = "P" + std::to_string(i);
    alternative["cost"] = i + 1;
    alternative["portal"]["end"]["y"] = 1.0 + 0.6 * i;
    alternative["portal"]["start"]["y"] = 1.0 + 0.6 * i;
    config["connectors"].push_back(alternative);
  }
  start = pose(-2.0, 1.0);
  init(config);
  update({c4});
  const auto selected = plan();
  ASSERT_EQ(route(selected), "P1");
  // 新快照只观测到区域内障碍。全局搜索会重新选择 C4，区域绕行必须保持 P1。
  update({{-1.2, 1.3}});
  ASSERT_EQ(route(plan()), "C4");
  const auto local = planner.planWithinRegion(selected, 0, start, goal);
  EXPECT_EQ(route(local.plan), "P1");
  EXPECT_NE(local.plan.segments.front().path.poses, selected.segments.front().path.poses);
}

TEST_F(Fallback, RetreatFromBlockedConnectorAndReplan)
{
  init(layout(1));
  update({});
  auto initial = plan();
  ASSERT_EQ(route(initial), "C4");
  const auto & conn = initial.segments.at(1);

  // 机器人已进入 C4 中段，出口侧被堵死，退至入口外并预留停车容差。
  update({{0.35, 1.0}});
  const auto inside_c4 = pose(0.0, 1.0);
  const auto retreat = planner.planConnectorRetreat(inside_c4, conn, {}, 1.02, 1.30);
  ASSERT_EQ(retreat.segments.size(), 1u);
  EXPECT_EQ(retreat.segments.front().type, SegmentType::CONNECTOR);
  EXPECT_EQ(retreat.segments.front().connector_id, "C4");
  const auto & stopped = retreat.full_path.poses.back();
  EXPECT_NEAR(stopped.pose.position.x, conn.wait_pose.pose.position.x - 1.30, 1e-4);
  EXPECT_NEAR(retreat.full_path.poses.back().pose.position.y, conn.wait_pose.pose.position.y, 1e-4);

  // 首选落点被占，仍要保证最早停车时入口在 0.55 m 过滤半径之外。
  update({{-1.70, 1.0}});
  const auto shorter = planner.planConnectorRetreat(inside_c4, conn, {}, 1.02, 1.30);
  EXPECT_GT(conn.wait_pose.pose.position.x - shorter.full_path.poses.back().pose.position.x - 0.30, 0.55);
  update({{-1.70, 1.0}, {-1.42, 1.0}});
  EXPECT_THROW(planner.planConnectorRetreat(inside_c4, conn, {}, 1.02, 1.30), PlanningError);
  update({{0.35, 1.0}});
  // 退回后，清空 active_connector 重新规划应自动绕走 C1C2C3。
  const auto rerouted = planner.plan(stopped, goal, std::nullopt);
  EXPECT_EQ(route(rerouted), "C1C2C3");

  // 复现入口附近的障碍从快照中消失，未携带退回记录时会立即再次选择 C4。
  update({});
  EXPECT_EQ(route(planner.plan(stopped, goal, std::nullopt)), "C4");
  const RetreatedConnectors excluded{{conn.connector_id, conn.from_region}};
  EXPECT_EQ(route(planner.plan(stopped, goal, std::nullopt, {}, excluded)), "C1C2C3");
  EXPECT_EQ(route(planner.plan(goal, start, std::nullopt, {}, excluded)), "C4");
  EXPECT_THROW(planner.plan(start, goal, std::nullopt, {}, {{"C4", "R1"}, {"C1", "R1"}}),
    PlanningError);
  EXPECT_EQ(route(plan()), "C4");
}

TEST_F(Fallback, BlockedConnectorMemoryPreventsC2C3PingPongAndExpires)
{
  auto config = YAML::Load(R"(
regions:
  - {id: R1, name: R1, polygon: [{x: -3, y: -3}, {x: 0, y: -3}, {x: 0, y: 3}, {x: -3, y: 3}]}
  - {id: R2, name: R2, polygon: [{x: 0, y: -3}, {x: 3, y: -3}, {x: 3, y: 3}, {x: 0, y: 3}]}
connectors:
  - {id: C1, from: R1, to: R2, mode: two_way, action: down, cost: 1,
     portal: {start: {x: -0.4, y: 2.0}, end: {x: 0.4, y: 2.0}}}
  - {id: C2, from: R1, to: R2, mode: two_way, action: down, cost: 1,
     portal: {start: {x: -0.4, y: 0.0}, end: {x: 0.4, y: 0.0}}}
  - {id: C3, from: R1, to: R2, mode: two_way, action: down, cost: 1,
     portal: {start: {x: -0.4, y: -1.2}, end: {x: 0.4, y: -1.2}}}
)");
  start = pose(-1.5, 0.0);
  goal = pose(1.5, 0.0);
  init(config, 0.25, 100.0);

  // 初始最近通道为 C2。
  update({});
  EXPECT_EQ(route(plan()), "C2");

  // C2 被堵 -> 改走次近的 C3，并记录 C2 短期受阻记忆。
  update({{-0.4, 0.0}});
  EXPECT_EQ(route(plan()), "C3");

  // 模拟离开 C2 雷达视野导致 C2 障碍从 1 s 记忆地图消失，同时在 C3 处发现 C3 被堵：
  // 由于 C2 仍在短期受阻记忆窗内，不应来回乒乓选回 C2，而应直接绕走远路 C1。
  update({{-0.4, -1.2}});
  EXPECT_EQ(route(plan()), "C1");

  // 若 C3 与 C1 同时被堵而 C2 实际已清空，软代价惩罚允许优雅回退到最早受阻的 C2，而非直接无解。
  update({{-0.4, -1.2}, {-0.4, 2.0}});
  EXPECT_EQ(route(plan()), "C2");

  // 重新记录 C2 受阻并等待记忆窗口超时后，应恢复优先选择 C2。
  update({{-0.4, 0.0}});
  EXPECT_EQ(route(plan()), "C3");
  update({});
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_EQ(route(plan()), "C2");
}
}  // namespace
}  // namespace topology_global_planner
