#include <gtest/gtest.h>

#include <limits>
#include "map_server/costmap_snapshot.hpp"
#include "topology_global_planner/grid/grid_planner.hpp"

TEST(PlannerSnapshot, PreservesGeometryAndSeparatesInflationFromObstacles)
{
  map_server::Costmap2D grid(20, 20, 0.1, -1.0, -1.0);
  grid.setCost(10, 10, map_server::LETHAL_OBSTACLE);
  grid.setCost(11, 10, map_server::INSCRIBED_INFLATED_OBSTACLE);
  grid.setCost(12, 10, 126);
  grid.setCost(0, 0, map_server::NO_INFORMATION);
  const auto view = map_server::makeCostmapSnapshot(grid, 0.15);
  ASSERT_TRUE(view.ready());
  EXPECT_DOUBLE_EQ(view.geometry().origin_x, -1.0);
  EXPECT_DOUBLE_EQ(view.geometry().resolution, 0.1);
  EXPECT_DOUBLE_EQ(view.derived().robot_radius_m, 0.15);
  EXPECT_TRUE(view.occupied(10, 10));
  EXPECT_TRUE(view.occupied(0, 0));
  EXPECT_FALSE(view.occupied(11, 10));
  EXPECT_TRUE(view.collision(11, 10));
  EXPECT_FALSE(view.collision(12, 10));
  EXPECT_FLOAT_EQ(view.cost(12, 10), 3.0f);
  EXPECT_NEAR(view.derived().distance_field.data[10 * 20 + 12], 0.2, 1e-6);
  unsigned x, y;
  ASSERT_TRUE(view.worldToCell(0.25, 0.05, x, y));
  EXPECT_EQ(x, 12u);
  EXPECT_EQ(y, 10u);
  EXPECT_FALSE(view.worldToCell(1.0, 0.0, x, y));

  // Subsequent updates must not change a planner's frozen view.
  grid.setCost(10, 10, map_server::FREE_SPACE);
  EXPECT_TRUE(view.occupied(10, 10));
  EXPECT_FLOAT_EQ(view.derived().distance_field.data[10 * 20 + 10], 0.0f);
}

TEST(PlannerSnapshot, DistanceSamplingAndClearanceUseMetricDistances)
{
  map_server::Costmap2D grid(20, 20, 0.1, 0.0, 0.0);
  grid.setCost(10, 10, map_server::LETHAL_OBSTACLE);
  const auto view = map_server::makeCostmapSnapshot(grid, 0.15);
  const auto mask = view.clearanceMask(0.15);
  EXPECT_EQ(mask.data[10 * 20 + 11], 1u);
  EXPECT_EQ(mask.data[10 * 20 + 12], 0u);
  EXPECT_EQ(mask.data[0], 1u);
  map_server::DistanceSample sample;
  ASSERT_TRUE(view.sampleDistance(1.25, 1.05, sample));
  EXPECT_NEAR(sample.distance, 0.2, 1e-6);
  EXPECT_NEAR(sample.dx, 1.0, 1e-6);
  EXPECT_FALSE(view.sampleDistance(-0.1, 1.0, sample));
}

TEST(PlannerSnapshot, RejectsInvalidInputsAndKeepsEmptyMapDistancesFinite)
{
  EXPECT_THROW(map_server::makeCostmapSnapshot(map_server::Costmap2D(), 0.1),
    std::invalid_argument);
  map_server::Costmap2D grid(20, 20, 0.1, 0.0, 0.0);
  EXPECT_THROW(map_server::makeCostmapSnapshot(grid, -0.1), std::invalid_argument);
  EXPECT_THROW(map_server::makeCostmapSnapshot(grid, std::numeric_limits<double>::quiet_NaN()),
    std::invalid_argument);
  const auto view = map_server::makeCostmapSnapshot(grid, 0.1);
  for (const float distance : view.derived().distance_field.data) {
    EXPECT_TRUE(std::isfinite(distance));
    EXPECT_GT(distance, 0.0f);
  }
  EXPECT_FLOAT_EQ(view.cost(10, 10), 1.0f);
}

TEST(PlannerSnapshot, PlannerAcceptsSnapshotAndRejectsBlockedGoal)
{
  map_server::Costmap2D grid(60, 60, 0.1, 0.0, 0.0);
  auto view = map_server::makeCostmapSnapshot(grid, 0.15);
  topology_global_planner::grid::GridPlanner::Options options;
  options.clearance_radius = 0.15;
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  topology_global_planner::grid::GridPlanner planner(&view, "map", clock, options);
  geometry_msgs::msg::PoseStamped start, goal;
  start.header.frame_id = goal.header.frame_id = "map";
  start.pose.orientation.w = goal.pose.orientation.w = 1.0;
  start.pose.position.x = 1.05;
  start.pose.position.y = 3.05;
  goal.pose.position.x = 4.05;
  goal.pose.position.y = 3.05;
  const auto path = planner.plan(start, goal,
    topology_global_planner::grid::GoalPolicy::EXACT, []() {return false;});
  ASSERT_GT(path.poses.size(), 1u);
  EXPECT_NEAR(path.poses.front().pose.position.x, start.pose.position.x, 1e-6);
  EXPECT_NEAR(path.poses.back().pose.position.x, goal.pose.position.x, 1e-6);

  grid.setCost(40, 30, map_server::NO_INFORMATION);
  view = map_server::makeCostmapSnapshot(grid, 0.15);
  EXPECT_THROW(planner.plan(start, goal,
    topology_global_planner::grid::GoalPolicy::EXACT, []() {return false;}), std::runtime_error);
}
