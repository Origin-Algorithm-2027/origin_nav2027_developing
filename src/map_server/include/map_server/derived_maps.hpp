#pragma once
#include "map_server/radar_target_cache.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>
namespace map_server
{
struct DynamicHealth
{
  SourceStatus cloud{SourceStatus::MISSING}, radar_allies{SourceStatus::MISSING},
      radar_enemies{SourceStatus::MISSING};
  double cloud_observation_age_s{INFINITY}, ally_observation_age_s{INFINITY},
      enemy_observation_age_s{INFINITY};
  bool self_filter_verified{false}, radar_time_degraded{false}, map_error{false};
};
struct ObstacleCircle
{
  Eigen::Vector2d center;
  double radius_m;
};
enum class TrackState : uint8_t
{
  TENTATIVE = 0,
  MOVING = 1,
  QUASI_STATIC = 2
};
struct PredictedMotion
{
  Eigen::Vector2d position{0.0, 0.0};
  Eigen::Vector2d velocity{0.0, 0.0};
  Eigen::Vector2d acceleration{0.0, 0.0};
};
struct TrackedObstacle
{
  uint32_t id{0};
  TrackState state{TrackState::TENTATIVE};
  Eigen::Vector2d position{0.0, 0.0};
  double z_center{0.3};
  Eigen::Vector2d velocity{0.0, 0.0};
  Eigen::Vector2d acceleration{0.0, 0.0};
  double radius_m{0.3};
  Eigen::Vector3d bbox_size{0.6, 0.6, 0.6};
  double confidence{0.0};
  double accel_damping{1.8};
  double uncertainty_rate_mps{0.08};
  double max_uncertainty_m{0.45};

  double speed() const
  {
    return velocity.norm();
  }

  PredictedMotion predictState(double dt) const
  {
    PredictedMotion out{position, velocity, acceleration};
    if (!std::isfinite(dt) || dt <= 0.0)
    {
      return out;
    }
    const double lambda = accel_damping;
    const bool damped = std::isfinite(lambda) && lambda > 1e-4;
    const auto kv = [&](double t) {
      return damped ? (1.0 - std::exp(-lambda * t)) / lambda : t;
    };
    const auto kp = [&](double t) {
      if (!damped)
      {
        return 0.5 * t * t;
      }
      const double lt = lambda * t;
      return (lt - 1.0 + std::exp(-lt)) / (lambda * lambda);
    };
    const auto ka = [&](double t) {
      return damped ? std::exp(-lambda * t) : 1.0;
    };

    const Eigen::Vector2d acc = acceleration.allFinite() ? acceleration : Eigen::Vector2d::Zero();
    const Eigen::Vector2d vel = velocity.allFinite() ? velocity : Eigen::Vector2d::Zero();
    const double s0 = vel.norm();
    const double kv_dt = kv(dt);
    const double kp_dt = kp(dt);
    const double ka_dt = ka(dt);

    if (s0 > 1e-6)
    {
      const Eigen::Vector2d u = vel / s0;
      const double a_par = acc.dot(u);
      const Eigen::Vector2d a_perp = acc - a_par * u;
      if (a_par < 0.0 && s0 + a_par * kv_dt <= 0.0)
      {
        // 缺少反向运动证据的急减速目标：切向速度降至零后冻结切向位移与切向速度，
        // 保留横向运动，确保位置/速度/加速度外推连续且物理一致。
        double t_stop = dt;
        if (damped)
        {
          const double ratio = std::clamp(lambda * s0 / (-a_par), 0.0, 1.0 - 1e-12);
          t_stop = std::clamp(-std::log(1.0 - ratio) / lambda, 0.0, dt);
        }
        else
        {
          t_stop = std::clamp(s0 / (-a_par), 0.0, dt);
        }
        const double dp_par = s0 * t_stop + a_par * kp(t_stop);
        out.position = position + dp_par * u + a_perp * kp_dt;
        out.velocity = a_perp * kv_dt;
        out.acceleration = a_perp * ka_dt;
        return out;
      }
    }

    out.position = position + vel * dt + acc * kp_dt;
    out.velocity = vel + acc * kv_dt;
    out.acceleration = acc * ka_dt;
    return out;
  }

  Eigen::Vector2d predictPosition(double dt) const
  {
    return predictState(dt).position;
  }

  double predictRadius(double dt) const
  {
    if (!std::isfinite(dt) || dt <= 0.0)
    {
      return radius_m;
    }
    const double grow = std::clamp(uncertainty_rate_mps * dt, 0.0, max_uncertainty_m);
    return radius_m + grow;
  }
};
struct DynamicObstacleView
{
  uint64_t input_version{0}, version{0};
  double stamp_s{0.0};
  std::shared_ptr<const BinaryGrid> cloud_mask;
  std::vector<ObstacleCircle> circles;
  std::vector<TrackedObstacle> tracks;
};
// 动态几何变化与输入心跳分离；静态环境不因收到同样的观测而重算 EDT。
inline bool sameDynamicGeometry(const DynamicObstacleView &a, const DynamicObstacleView &b)
{
  if (bool(a.cloud_mask) != bool(b.cloud_mask) || a.circles.size() != b.circles.size() ||
      a.tracks.size() != b.tracks.size())
  {
    return false;
  }
  if (a.cloud_mask && (!(a.cloud_mask->geometry == b.cloud_mask->geometry) ||
                       a.cloud_mask->data != b.cloud_mask->data))
  {
    return false;
  }
  for (size_t i = 0; i < a.circles.size(); ++i)
  {
    if (a.circles[i].center != b.circles[i].center ||
        a.circles[i].radius_m != b.circles[i].radius_m)
    {
      return false;
    }
  }
  for (size_t i = 0; i < a.tracks.size(); ++i)
  {
    const auto &ta = a.tracks[i];
    const auto &tb = b.tracks[i];
    if (ta.id != tb.id || ta.state != tb.state ||
        (ta.position - tb.position).squaredNorm() > 1e-6 ||
        (ta.velocity - tb.velocity).squaredNorm() > 1e-4 ||
        (ta.acceleration - tb.acceleration).squaredNorm() > 1e-3 ||
        std::abs(ta.radius_m - tb.radius_m) > 1e-3)
    {
      return false;
    }
  }
  return true;
}
struct DerivedMaps
{
  uint64_t version{0}, input_version{0}; // version = obstacle_version = derived_version
  uint64_t dynamic_version{0}; // 生成本地图时使用的动态几何水位，允许最新动态层继续前进。
  std::shared_ptr<const DynamicObstacleView> dynamic_obstacles;
  double robot_radius_m{0.15}, inflation_radius_m{0.55}, cost_scaling_factor{5.0};
  GridGeometry geometry;
  BinaryGrid fused_obstacles;
  DistanceGrid distance_field;
  CostGrid costmap;
  BinaryGrid collision_mask;
  double generated_at_s{0}, hard_radius_m{0}, grid_margin_m{0};
  double fusion_ms{0}, edt_ms{0}, costmap_ms{0}, cloud_ms{0};
};
} // namespace map_server
