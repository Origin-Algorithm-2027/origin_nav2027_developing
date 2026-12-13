#include "map_server/costmap_generator.hpp"
#include "map_server/dynamic_clusterer.hpp"
#include "map_server/dynamic_tracker.hpp"
#include "map_server/edt_2d.hpp"
#include "map_server/velocity_field.hpp"

#include <cmath>
#include <gtest/gtest.h>

namespace map_server
{
namespace
{

DynamicCloud makeBoxCloud(double cx, double cy, double z0, double z1, double half_xy)
{
  DynamicCloud cloud;
  for (int ix = -2; ix <= 2; ++ix)
  {
    for (int iy = -2; iy <= 2; ++iy)
    {
      for (int iz = 0; iz <= 2; ++iz)
      {
        pcl::PointXYZ p;
        p.x = static_cast<float>(cx + half_xy * 0.5 * ix);
        p.y = static_cast<float>(cy + half_xy * 0.5 * iy);
        p.z = static_cast<float>(z0 + (z1 - z0) * 0.5 * iz);
        cloud.push_back(p);
      }
    }
  }
  return cloud;
}

TEST(DynamicClustererTest, SeparatesTwoNearbyRobotsAndRejectsNoise)
{
  DynamicCloud cloud;
  cloud += makeBoxCloud(1.0, 1.0, 0.1, 0.6, 0.2);
  cloud += makeBoxCloud(2.0, 1.0, 0.1, 0.6, 0.2);
  // 两个孤立噪点
  cloud.push_back(pcl::PointXYZ(5.0f, 5.0f, 0.3f));
  cloud.push_back(pcl::PointXYZ(5.05f, 5.02f, 0.3f));

  DbscanOptions opts;
  opts.eps_m = 0.22;
  opts.min_points = 8;
  DynamicClusterer clusterer(opts);
  const auto clusters = clusterer.cluster(cloud, 0.05);

  ASSERT_EQ(clusters.size(), 2u);
  const double dist = (clusters[0].center - clusters[1].center).norm();
  EXPECT_NEAR(dist, 1.0, 0.05);
  EXPECT_FALSE(clusters[0].cells.empty());
  EXPECT_FALSE(clusters[1].cells.empty());
}

TEST(DynamicTrackerTest, TracksMovingTargetWithoutGhostingAndExpiresCleanly)
{
  TrackerOptions opts;
  opts.min_hits = 2;
  opts.max_coast_s = 0.35;
  opts.moving_speed_on_mps = 0.25;
  DynamicTracker tracker(opts);

  // 模拟一个以 vx = 1.5 m/s 移动的机器人 + 一个静止临时障碍
  TrackerUpdateOutput out;
  for (int k = 0; k < 8; ++k)
  {
    const double t = 0.1 * k;
    DynamicCluster moving;
    moving.center = Eigen::Vector2d(1.0 + 1.5 * t, 2.0);
    moving.z_min = 0.1;
    moving.z_max = 0.6;
    moving.radius_m = 0.3;
    moving.bbox_size = Eigen::Vector3d(0.5, 0.5, 0.5);
    moving.cells = {DynamicCell{static_cast<int>(std::floor(moving.center.x() / 0.05)), 40}};

    DynamicCluster static_obs;
    static_obs.center = Eigen::Vector2d(6.0, 6.0);
    static_obs.z_min = 0.1;
    static_obs.z_max = 0.6;
    static_obs.radius_m = 0.3;
    static_obs.bbox_size = Eigen::Vector3d(0.5, 0.5, 0.5);
    static_obs.cells = {DynamicCell{120, 120}};

    out = tracker.update({moving, static_obs}, t);
  }

  ASSERT_EQ(out.tracks.size(), 2u);
  const TrackedObstacle *moving_track = nullptr;
  const TrackedObstacle *static_track = nullptr;
  for (const auto &tr : out.tracks)
  {
    if (tr.state == TrackState::MOVING)
    {
      moving_track = &tr;
    }
    else if (tr.state == TrackState::QUASI_STATIC)
    {
      static_track = &tr;
    }
  }
  ASSERT_NE(moving_track, nullptr);
  ASSERT_NE(static_track, nullptr);
  EXPECT_NEAR(moving_track->velocity.x(), 1.5, 0.25);
  EXPECT_NEAR(moving_track->velocity.y(), 0.0, 0.15);

  // 动静态双层分流：移动目标栅格不能污染 quasi_static_cells，仅静止障碍回流。
  ASSERT_EQ(out.quasi_static_cells.size(), 1u);
  EXPECT_EQ(out.quasi_static_cells[0].x, 120);
  EXPECT_EQ(out.quasi_static_cells[0].y, 120);
  ASSERT_EQ(out.moving_bodies.size(), 1u);

  // 超出 max_coast_s 后自动清除，无残余拖影。
  tracker.advance(0.7 + 0.5);
  EXPECT_TRUE(tracker.confirmedTracks().empty());
  EXPECT_TRUE(tracker.movingBodies().empty());
}

TEST(VelocityFieldTest, AsymmetricTeardropGradientAndCostmapInvariant)
{
  TrackedObstacle tr;
  tr.id = 35;
  tr.state = TrackState::MOVING;
  tr.position = Eigen::Vector2d(5.0, 5.0);
  tr.velocity = Eigen::Vector2d(1.2, 0.0);
  tr.radius_m = 0.3;

  VelocityFieldGenerator gen;
  const std::vector<TrackedObstacle> tracks{tr};

  // 前方 1.0m 仍有明显扩散，后方 1.0m 已归零（非对称水滴特征）
  const auto fwd = gen.evaluatePoint(Eigen::Vector2d(6.0, 5.0), tracks);
  const auto back = gen.evaluatePoint(Eigen::Vector2d(4.0, 5.0), tracks);
  EXPECT_GT(fwd.phi, 0.3);
  EXPECT_DOUBLE_EQ(back.phi, 0.0);

  // 解析梯度与中心有限差分一致
  const Eigen::Vector2d probe(5.7, 5.35);
  const auto s = gen.evaluatePoint(probe, tracks);
  constexpr double h = 1e-5;
  const double gx = (gen.evaluatePoint(probe + Eigen::Vector2d(h, 0.0), tracks).phi -
                     gen.evaluatePoint(probe - Eigen::Vector2d(h, 0.0), tracks).phi) /
                    (2.0 * h);
  const double gy = (gen.evaluatePoint(probe + Eigen::Vector2d(0.0, h), tracks).phi -
                     gen.evaluatePoint(probe - Eigen::Vector2d(0.0, h), tracks).phi) /
                    (2.0 * h);
  EXPECT_NEAR(s.grad_phi.x(), gx, 1e-4);
  EXPECT_NEAR(s.grad_phi.y(), gy, 1e-4);

  // applyToCostmap 不破坏 collision_mask == isinf(costmap) 不变式
  GridGeometry g{200, 200, 0.05, 0.0, 0.0};
  DerivedMaps maps;
  maps.geometry = g;
  maps.fused_obstacles = {g, std::vector<uint8_t>(g.size(), 0)};
  maps.fused_obstacles.data[100 * 200 + 100] = 1;
  maps.distance_field = preciseEdt(maps.fused_obstacles);
  CostmapOptions cost_opts;
  cost_opts.robot_radius = 0.15;
  cost_opts.inflation_radius = 0.55;
  generateCosts(maps, cost_opts);

  const auto viz = gen.applyToCostmap(tracks, 1.0, maps.costmap, maps.collision_mask, true);
  ASSERT_NE(viz, nullptr);
  EXPECT_FALSE(viz->cells.empty());
  for (size_t i = 0; i < g.size(); ++i)
  {
    EXPECT_EQ(maps.collision_mask.data[i] != 0, std::isinf(maps.costmap.data[i]));
    if (!maps.collision_mask.data[i])
    {
      EXPECT_GE(maps.costmap.data[i], 1.0f);
    }
  }
}

TEST(LocalEdtTest, MatchesFullEdtInsideExactPadAndConservativeOutside)
{
  GridGeometry g{160, 160, 0.05, 0.0, 0.0};
  BinaryGrid static_obs{g, std::vector<uint8_t>(g.size(), 0)};
  for (unsigned x = 0; x < g.width; ++x)
  {
    static_obs.data[x] = 1;
    static_obs.data[(g.height - 1) * g.width + x] = 1;
  }
  const auto static_edt = preciseEdt(static_obs);

  BinaryGrid fused = static_obs;
  fused.data[80 * g.width + 80] = 1;
  fused.data[81 * g.width + 80] = 1;

  const double exact_pad = 1.5;
  const auto full_edt = preciseEdt(fused);
  const auto cached_edt = preciseEdtWithStaticCache(fused, static_obs, static_edt, exact_pad);

  for (unsigned y = 0; y < g.height; ++y)
  {
    for (unsigned x = 0; x < g.width; ++x)
    {
      const size_t idx = static_cast<size_t>(y) * g.width + x;
      const double d_to_dyn = std::hypot((static_cast<double>(x) - 80.0) * g.resolution,
                                         (static_cast<double>(y) - 80.5) * g.resolution);
      if (d_to_dyn <= exact_pad - 0.1)
      {
        EXPECT_NEAR(cached_edt.data[idx], full_edt.data[idx], 1e-4);
      }
      else
      {
        // 窗口外保持保守下界（<= 真实距离），且非负有限
        EXPECT_LE(cached_edt.data[idx], full_edt.data[idx] + 1e-4);
        EXPECT_GE(cached_edt.data[idx], 0.0f);
      }
    }
  }
}

} // namespace
} // namespace map_server
