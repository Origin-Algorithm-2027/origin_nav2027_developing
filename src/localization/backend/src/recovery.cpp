#include "backend/localization_node.hpp"
#include "scantext_module/ScanContext.hpp"
#include <algorithm>
#include <cmath>

namespace backend
{
bool LocalizationNode::globalSearch() const
{
  return automatic_recovery_ && !uwb_seed_ && needs_confirmation_;
}

void LocalizationNode::enterLost()
{
  // All input and timer callbacks run on the node's mutually exclusive group.
  ++registration_request_generation_;
  if (graph_) {graph_->clear();}
  pairs_.clear();
  scan_buffer_.clear();
  new_scan_available_ = false;
  last_scan_ns_ = last_uwb_ns_ = anchor_ns_ = 0;
  candidate_valid_ = manual_seed_pending_ = seed_has_odom_ = uwb_seed_ = false;
  tracking_valid_ = transform_available_ = false;
  odom_fault_ = lost_ = needs_confirmation_ = true;
  recovery_failures_ = consecutive_failures_ = 0;
  setPhase("LOST");
}

void LocalizationNode::requestReset()
{
  std_msgs::msg::String request;
  request.data = session_;
  reset_pub_->publish(request);
}

bool LocalizationNode::findGlobalSeed(const InputCloud & cloud, Eigen::Isometry3d & guess)
{
  const auto source = preprocessSource(cloud, params_.source_coarse_leaf_size);
  if (!source) {return false;}
  scantext::SCParams sc;
  sc.max_radius = std::min(20.0, params_.max_scan_range);
  sc.use_scpp = false;
  scantext::ScanContext matcher(sc);
  // Build once from the same filtered prior used for GICP. Bound grid size
  // even when an outlier expands the PCD bounding box.
  if (descriptors_.empty()) {
    const auto & map = *coarse_map_.full_cloud;
    Eigen::Vector2d lo = map.front().getVector3fMap().head<2>().cast<double>();
    Eigen::Vector2d hi = lo;
    for (const auto & p : map) {
      lo = lo.cwiseMin(Eigen::Vector2d(p.x, p.y));
      hi = hi.cwiseMax(Eigen::Vector2d(p.x, p.y));
    }
    const double step = std::max(1.5, (hi - lo).maxCoeff() / 32.0);
    for (int i = 0; i * step <= hi.x() - lo.x(); ++i) {
      for (int j = 0; j * step <= hi.y() - lo.y(); ++j) {
        Eigen::Vector3d center(lo.x() + i * step, lo.y() + j * step,
          trusted_pose_.translation().z());
        InputCloud local;
        for (const auto & p : map) {
          pcl::PointXYZI q;
          q.getVector3fMap() = p.getVector3fMap() - center.cast<float>();
          if (q.z >= params_.scan_min_z && q.z <= params_.scan_max_z &&
            q.getVector3fMap().squaredNorm() <= sc.max_radius * sc.max_radius)
          {
            local.push_back(q);
          }
        }
        if (local.size() >= static_cast<size_t>(params_.min_source_points)) {
          descriptors_.emplace_back(center, matcher.makeScanContext(local));
        }
      }
    }
  }
  const auto query = matcher.makeScanContext(cloud);
  using Candidate = std::pair<double, Eigen::Isometry3d>;
  std::vector<Candidate> seeds;
  for (const auto & [center, descriptor] : descriptors_) {
    const auto [distance, shift] = matcher.distanceBtnScanContext(descriptor, query);
    if (!std::isfinite(distance) || distance >= 1.0) {continue;}
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = center;
    pose.rotate(Eigen::AngleAxisd(2 * M_PI * shift / sc.num_sector, Eigen::Vector3d::UnitZ()));
    seeds.emplace_back(distance, pose);
  }
  const auto by_cost = [](const Candidate & a, const Candidate & b) {return a.first < b.first;};
  std::sort(seeds.begin(), seeds.end(), by_cost);
  if (seeds.size() > 15) {seeds.resize(15);}
  if (have_trusted_pose_) {seeds.emplace_back(0., trusted_pose_);}
  std::vector<Candidate> matches;
  // Reuse the immutable full-map trees for spatially separated candidates.
  auto coarse = coarse_map_;
  coarse.active_cloud = coarse.full_cloud;
  coarse.active_tree = coarse.full_tree;
  auto fine = fine_map_;
  fine.active_cloud = fine.full_cloud;
  fine.active_tree = fine.full_tree;
  for (const auto & seed : seeds) {
    auto result = runRegistration(coarse, source, seed.second,
      params_.coarse_max_correspondence_distance, params_.coarse_max_iterations);
    if (!result.finite) {continue;}
    const auto pose = projectTo4DoF(result.transform);
    // Coarse voxels alias parallel walls. Rank on the fine map at the
    // resolution used for final acceptance, before comparing hypotheses.
    const auto refined = runRegistration(fine, source, pose,
      params_.fine_max_correspondence_distance, params_.fine_max_iterations);
    if (!refined.finite) {continue;}
    const auto aligned = projectTo4DoF(refined.transform);
    const auto quality = evaluateAlignment(fine, source, aligned,
      params_.fine_max_correspondence_distance);
    if (!quality.valid || quality.inlier_ratio < params_.min_inlier_ratio) {continue;}
    const double cost = quality.rmse + (1 - quality.inlier_ratio) *
      params_.fine_max_correspondence_distance;
    if (std::isfinite(cost)) {matches.emplace_back(cost, aligned);}
  }
  if (matches.empty()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No viable recovery candidate");
    return false;
  }
  std::sort(matches.begin(), matches.end(), by_cost);
  // The competition map is nearly invariant to a half turn. For tied
  // geometric scores, prefer a unique basin continuous with the last fix.
  // Never apply that prior to the new odom origin or to a clear global winner.
  const auto nearby = [this](const auto & a, const auto & b) {
      const auto delta = a.inverse() * b;
      return delta.translation().norm() <= params_.max_tracking_translation_correction &&
             Eigen::AngleAxisd(delta.linear()).angle() <=
             params_.max_tracking_rotation_correction_deg * M_PI / 180.;
    };
  const auto end = std::find_if(matches.begin(), matches.end(), [&](const Candidate & m) {
      return m.first > matches.front().first * 1.05;
    });
  const auto continuous = [&](const Candidate & m) {
      return have_trusted_pose_ && nearby(trusted_pose_, m.second);
    };
  const auto local = std::find_if(matches.begin(), end, continuous);
  guess = local == end ? matches.front().second : local->second;
  for (auto it = matches.begin(); it != end; ++it) {
    if (local != end && !continuous(*it)) {continue;}
    if (!nearby(guess, it->second)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Ambiguous recovery: (%.2f,%.2f) vs (%.2f,%.2f)",
        guess.translation().x(), guess.translation().y(),
        it->second.translation().x(), it->second.translation().y());
      return false;
    }
  }
  return true;
}
}  // namespace backend
