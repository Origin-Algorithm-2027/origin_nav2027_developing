#pragma once

#include "map_server/derived_maps.hpp"
#include "map_server/dynamic_clusterer.hpp"
#include <Eigen/Core>
#include <cstdint>
#include <vector>

namespace map_server
{

struct TrackerOptions
{
  bool enabled{true};
  double association_gate_m{0.65};
  double association_speed_gain_s{0.35};
  int min_hits{2};
  double max_coast_s{0.35};
  double moving_speed_on_mps{0.25};
  double moving_speed_off_mps{0.15};
  double moving_displacement_m{0.25};
  double quasi_static_hold_s{0.5};
  double process_noise_accel{4.0};
  double measurement_noise_pos{0.06};
  double accel_decay_rate{1.0};
  double predict_accel_damping{1.8};
  double max_speed_mps{6.0};
  double max_accel_mps2{4.5};
  double uncertainty_rate_mps{0.08};
  double max_uncertainty_m{0.45};
  double max_dt_s{0.5};

  void validate() const;
};

struct TrackerUpdateOutput
{
  // 所有已确认目标（MOVING + QUASI_STATIC），供可视化与下游查询。
  std::vector<TrackedObstacle> tracks;
  // 仅包含处于 QUASI_STATIC 或尚未确认运动的目标栅格，用于写入 DynamicMemory；
  // MOVING 目标不写入 DynamicMemory，避免产生鬼影拖尾。
  std::vector<DynamicCell> quasi_static_cells;
  // 处于 MOVING 状态的当前瞬时物理本体，用于当帧硬占据（无衰减拖尾）。
  std::vector<ObstacleCircle> moving_bodies;
};

// 门控匈牙利关联 + 6 维阻尼恒加速（CA）卡尔曼滤波多目标追踪器。
class DynamicTracker
{
public:
  explicit DynamicTracker(TrackerOptions options = {});

  void clear();

  // 无新观测时推进时间，衰减速度并清理超时目标。
  void advance(double stamp_s);

  // 用当前帧 DBSCAN 聚类结果更新追踪器，并完成动静态双层分流。
  TrackerUpdateOutput update(const std::vector<DynamicCluster> &clusters, double stamp_s);

  std::vector<TrackedObstacle> confirmedTracks() const;
  std::vector<ObstacleCircle> movingBodies() const;

  const TrackerOptions &options() const
  {
    return options_;
  }

private:
  struct InternalTrack
  {
    using StateVec = Eigen::Matrix<double, 6, 1>;
    using CovMat = Eigen::Matrix<double, 6, 6>;

    uint32_t id{0};
    TrackState state{TrackState::TENTATIVE};
    StateVec x{StateVec::Zero()};
    CovMat P{CovMat::Identity()};
    Eigen::Vector2d birth_pos{0.0, 0.0};
    double z_center{0.3};
    double radius_m{0.3};
    Eigen::Vector3d bbox_size{0.5, 0.5, 0.5};
    double last_seen_s{0.0};
    double last_predict_s{0.0};
    double low_speed_since_s{-1.0};
    int hits{0};
    int misses{0};
    bool has_moved{false};
  };

  void predictTrack(InternalTrack &track, double dt) const;
  void correctTrack(InternalTrack &track, const DynamicCluster &cluster, double stamp_s) const;
  void updateTrackState(InternalTrack &track, double stamp_s) const;
  TrackedObstacle toPublic(const InternalTrack &track) const;

  TrackerOptions options_;
  std::vector<InternalTrack> tracks_;
  uint32_t next_id_{1};
  double last_time_s_{0.0};
  bool time_initialized_{false};
};

} // namespace map_server
