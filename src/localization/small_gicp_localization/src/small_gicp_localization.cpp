#include <small_gicp_localization/small_gicp_localization.hpp>

#include <Eigen/Eigenvalues>

#include <QSharedMemory>
#include <QString>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <small_gicp/factors/gicp_factor.hpp>
#include <small_gicp/factors/robust_kernel.hpp>
#include <small_gicp/pcl/pcl_point_traits.hpp>
#include <small_gicp/registration/reduction_omp.hpp>
#include <small_gicp/registration/registration.hpp>
#include <small_gicp/util/downsampling_omp.hpp>
#include <small_gicp/util/normal_estimation_omp.hpp>
#include <tf2/time.h>
#include <tf2_eigen/tf2_eigen.hpp>

#include <omp.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <functional>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace small_gicp_localization
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

double deg2rad(const double degrees) {return degrees * kPi / 180.0;}
double rad2deg(const double radians) {return radians * 180.0 / kPi;}

bool finiteTransform(const Eigen::Isometry3d & transform)
{
  return transform.matrix().allFinite() &&
         transform.matrix().row(3).isApprox(Eigen::RowVector4d(0.0, 0.0, 0.0, 1.0), 1e-9);
}

}  // namespace

SmallGicpLocalization::SmallGicpLocalization(const rclcpp::NodeOptions & options)
: Node("small_gicp_localization", options)
{
  declareAndLoadParameters();
  validateParameters();

  if (params_.enable_tf_modify && !initializeTfModifier()) {
    RCLCPP_WARN(
      get_logger(),
      "TF modify shared memory is unavailable; using the configured X/Y/Rotation values");
  }

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

  if (!loadPcdFile(params_.pcd_file)) {
    RCLCPP_FATAL(get_logger(), "Unable to initialize GICP map from '%s'", params_.pcd_file.c_str());
    throw std::runtime_error("small_gicp_localization map initialization failed");
  }

  pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    params_.localization_pose_topic, rclcpp::QoS(5).reliable());
  if (params_.publish_aligned_cloud) {
    aligned_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      params_.aligned_cloud_topic, rclcpp::QoS(1).best_effort());
  }

  cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    params_.cloud_registered_topic, rclcpp::SensorDataQoS().keep_last(1),
    std::bind(&SmallGicpLocalization::cloudCallback, this, std::placeholders::_1));
  init_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", rclcpp::QoS(10).reliable(),
    std::bind(&SmallGicpLocalization::initialPoseCallback, this, std::placeholders::_1));

  const auto publish_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / params_.publish_frequency));
  const auto localization_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / params_.localization_frequency));
  publish_timer_ = create_wall_timer(
    publish_period, std::bind(&SmallGicpLocalization::publishTransform, this));
  localization_timer_ = create_wall_timer(
    localization_period, std::bind(&SmallGicpLocalization::performLocalization, this));

  transform_available_ = params_.publish_before_first_match || params_.enable_tf_modify;
  RCLCPP_INFO(
    get_logger(),
    "GICP ready: threads=%d, map(coarse/fine)=%zu/%zu, leaf=%.3f/%.3f m, input='%s'",
    params_.num_threads, coarse_map_.full_cloud->size(), fine_map_.full_cloud->size(),
    params_.map_coarse_leaf_size, params_.map_fine_leaf_size,
    params_.cloud_registered_topic.c_str());
}

SmallGicpLocalization::~SmallGicpLocalization()
{
  std::lock_guard<std::mutex> lock(modify_mutex_);
  if (modify_shared_memory_ && modify_shared_memory_->isAttached()) {
    modify_shared_memory_->detach();
  }
}

void SmallGicpLocalization::declareAndLoadParameters()
{
  declare_parameter("num_threads", 0);
  declare_parameter("num_neighbors", 20);
  declare_parameter("accumulation_frames", 1);
  declare_parameter("min_source_points", 100);
  declare_parameter("min_target_points", 500);
  declare_parameter("coarse_max_iterations", 20);
  declare_parameter("fine_max_iterations", 15);
  declare_parameter("final_refine_iterations", 3);
  declare_parameter("coarse_every_n", 10);
  declare_parameter("yaw_search_top_k", 3);
  declare_parameter("yaw_search_max_iterations", 8);
  declare_parameter("max_raw_source_points", 0);

  declare_parameter("map_coarse_leaf_size", 0.50);
  declare_parameter("map_fine_leaf_size", 0.20);
  declare_parameter("source_coarse_leaf_size", 0.50);
  declare_parameter("source_fine_leaf_size", 0.20);
  declare_parameter("coarse_max_correspondence_distance", 2.0);
  declare_parameter("fine_max_correspondence_distance", 0.50);
  declare_parameter("rotation_epsilon_deg", 0.05);
  declare_parameter("translation_epsilon", 5e-4);
  declare_parameter("robust_kernel_width", 1.0);
  declare_parameter("min_scan_range", 0.50);
  declare_parameter("max_scan_range", 50.0);
  declare_parameter("scan_min_z", -2.0);
  declare_parameter("scan_max_z", 3.0);
  declare_parameter("map_min_z", -2.0);
  declare_parameter("map_max_z", 3.0);
  declare_parameter("local_map_radius", 25.0);
  declare_parameter("local_map_z_half_extent", 5.0);
  declare_parameter("local_map_recenter_distance", 5.0);
  declare_parameter("min_inlier_ratio", 0.25);
  declare_parameter("max_fitness_rmse", 0.30);
  declare_parameter("max_tracking_translation_correction", 2.0);
  declare_parameter("max_tracking_rotation_correction_deg", 30.0);
  declare_parameter("max_initial_translation_correction", 10.0);
  declare_parameter("max_initial_rotation_correction_deg", 180.0);
  declare_parameter("max_hessian_condition", 0.0);
  declare_parameter("yaw_search_range_deg", 30.0);
  declare_parameter("yaw_search_step_deg", 10.0);
  declare_parameter("localization_frequency", 5.0);
  declare_parameter("publish_frequency", 30.0);
  declare_parameter("tf_timeout", 0.10);

  declare_parameter("use_4dof", true);
  declare_parameter("require_convergence", false);
  declare_parameter("publish_before_first_match", false);
  declare_parameter("publish_aligned_cloud", false);
  declare_parameter("enable_tf_modify", true);
  declare_parameter("map_frame", "map");
  declare_parameter("odom_frame", "odom");
  declare_parameter("base_link_frame", "base_link");
  declare_parameter("pcd_file", "");
  declare_parameter("cloud_registered_topic", "cloud_registered");
  declare_parameter("localization_pose_topic", "localization_pose");
  declare_parameter("aligned_cloud_topic", "gicp_aligned_cloud");
  declare_parameter("modify_shared_memory_key", "direction");
  declare_parameter("X", 0.0);
  declare_parameter("Y", 0.0);
  declare_parameter("Rotation", 0.0);

  // Backward-compatible aliases from the original package.
  declare_parameter("global_leaf_size", -1.0);
  declare_parameter("registered_leaf_size", -1.0);
  declare_parameter("max_dist_sq", -1.0);

  get_parameter("num_threads", params_.num_threads);
  get_parameter("num_neighbors", params_.num_neighbors);
  get_parameter("accumulation_frames", params_.accumulation_frames);
  get_parameter("min_source_points", params_.min_source_points);
  get_parameter("min_target_points", params_.min_target_points);
  get_parameter("coarse_max_iterations", params_.coarse_max_iterations);
  get_parameter("fine_max_iterations", params_.fine_max_iterations);
  get_parameter("final_refine_iterations", params_.final_refine_iterations);
  get_parameter("coarse_every_n", params_.coarse_every_n);
  get_parameter("yaw_search_top_k", params_.yaw_search_top_k);
  get_parameter("yaw_search_max_iterations", params_.yaw_search_max_iterations);
  get_parameter("max_raw_source_points", params_.max_raw_source_points);
  get_parameter("map_coarse_leaf_size", params_.map_coarse_leaf_size);
  get_parameter("map_fine_leaf_size", params_.map_fine_leaf_size);
  get_parameter("source_coarse_leaf_size", params_.source_coarse_leaf_size);
  get_parameter("source_fine_leaf_size", params_.source_fine_leaf_size);
  get_parameter("coarse_max_correspondence_distance", params_.coarse_max_correspondence_distance);
  get_parameter("fine_max_correspondence_distance", params_.fine_max_correspondence_distance);
  get_parameter("rotation_epsilon_deg", params_.rotation_epsilon_deg);
  get_parameter("translation_epsilon", params_.translation_epsilon);
  get_parameter("robust_kernel_width", params_.robust_kernel_width);
  get_parameter("min_scan_range", params_.min_scan_range);
  get_parameter("max_scan_range", params_.max_scan_range);
  get_parameter("scan_min_z", params_.scan_min_z);
  get_parameter("scan_max_z", params_.scan_max_z);
  get_parameter("map_min_z", params_.map_min_z);
  get_parameter("map_max_z", params_.map_max_z);
  get_parameter("local_map_radius", params_.local_map_radius);
  get_parameter("local_map_z_half_extent", params_.local_map_z_half_extent);
  get_parameter("local_map_recenter_distance", params_.local_map_recenter_distance);
  get_parameter("min_inlier_ratio", params_.min_inlier_ratio);
  get_parameter("max_fitness_rmse", params_.max_fitness_rmse);
  get_parameter("max_tracking_translation_correction", params_.max_tracking_translation_correction);
  get_parameter(
    "max_tracking_rotation_correction_deg",
    params_.max_tracking_rotation_correction_deg);
  get_parameter("max_initial_translation_correction", params_.max_initial_translation_correction);
  get_parameter("max_initial_rotation_correction_deg", params_.max_initial_rotation_correction_deg);
  get_parameter("max_hessian_condition", params_.max_hessian_condition);
  get_parameter("yaw_search_range_deg", params_.yaw_search_range_deg);
  get_parameter("yaw_search_step_deg", params_.yaw_search_step_deg);
  get_parameter("localization_frequency", params_.localization_frequency);
  get_parameter("publish_frequency", params_.publish_frequency);
  get_parameter("tf_timeout", params_.tf_timeout);
  get_parameter("use_4dof", params_.use_4dof);
  get_parameter("require_convergence", params_.require_convergence);
  get_parameter("publish_before_first_match", params_.publish_before_first_match);
  get_parameter("publish_aligned_cloud", params_.publish_aligned_cloud);
  get_parameter("enable_tf_modify", params_.enable_tf_modify);
  get_parameter("map_frame", params_.map_frame);
  get_parameter("odom_frame", params_.odom_frame);
  get_parameter("base_link_frame", params_.base_link_frame);
  get_parameter("pcd_file", params_.pcd_file);
  get_parameter("cloud_registered_topic", params_.cloud_registered_topic);
  get_parameter("localization_pose_topic", params_.localization_pose_topic);
  get_parameter("aligned_cloud_topic", params_.aligned_cloud_topic);
  get_parameter("modify_shared_memory_key", params_.modify_shared_memory_key);
  get_parameter("X", params_.initial_tf_modify[0]);
  get_parameter("Y", params_.initial_tf_modify[1]);
  get_parameter("Rotation", params_.initial_tf_modify[2]);

  double legacy_value = -1.0;
  get_parameter("global_leaf_size", legacy_value);
  if (legacy_value > 0.0) {
    params_.map_fine_leaf_size = legacy_value;
    RCLCPP_WARN(get_logger(), "'global_leaf_size' is deprecated; use 'map_fine_leaf_size'");
  }
  get_parameter("registered_leaf_size", legacy_value);
  if (legacy_value > 0.0) {
    params_.source_fine_leaf_size = legacy_value;
    RCLCPP_WARN(get_logger(), "'registered_leaf_size' is deprecated; use 'source_fine_leaf_size'");
  }
  get_parameter("max_dist_sq", legacy_value);
  if (legacy_value > 0.0) {
    params_.fine_max_correspondence_distance = std::sqrt(legacy_value);
    RCLCPP_WARN(
      get_logger(),
      "'max_dist_sq' is deprecated; use 'fine_max_correspondence_distance'");
  }
  if (params_.num_threads <= 0) {
    params_.num_threads = std::max(1, omp_get_max_threads());
  }
}

void SmallGicpLocalization::validateParameters()
{
  params_.num_threads = std::max(1, params_.num_threads);
  params_.num_neighbors = std::max(5, params_.num_neighbors);
  params_.accumulation_frames = std::clamp(params_.accumulation_frames, 1, 20);
  params_.min_source_points = std::max(20, params_.min_source_points);
  params_.min_target_points = std::max(20, params_.min_target_points);
  params_.coarse_max_iterations = std::max(1, params_.coarse_max_iterations);
  params_.fine_max_iterations = std::max(1, params_.fine_max_iterations);
  params_.final_refine_iterations = std::max(0, params_.final_refine_iterations);
  params_.coarse_every_n = std::max(1, params_.coarse_every_n);
  params_.yaw_search_top_k = std::max(1, params_.yaw_search_top_k);
  params_.yaw_search_max_iterations = std::max(1, params_.yaw_search_max_iterations);

  const auto require_positive = [](const double value, const char * name) {
      if (!(value > 0.0) || !std::isfinite(value)) {
        throw std::invalid_argument(std::string(name) + " must be finite and > 0");
      }
    };
  require_positive(params_.map_coarse_leaf_size, "map_coarse_leaf_size");
  require_positive(params_.map_fine_leaf_size, "map_fine_leaf_size");
  require_positive(params_.source_coarse_leaf_size, "source_coarse_leaf_size");
  require_positive(params_.source_fine_leaf_size, "source_fine_leaf_size");
  require_positive(
    params_.coarse_max_correspondence_distance,
    "coarse_max_correspondence_distance");
  require_positive(params_.fine_max_correspondence_distance, "fine_max_correspondence_distance");
  require_positive(params_.rotation_epsilon_deg, "rotation_epsilon_deg");
  require_positive(params_.translation_epsilon, "translation_epsilon");
  require_positive(params_.robust_kernel_width, "robust_kernel_width");
  require_positive(params_.max_fitness_rmse, "max_fitness_rmse");
  require_positive(params_.localization_frequency, "localization_frequency");
  require_positive(params_.publish_frequency, "publish_frequency");

  if (params_.map_coarse_leaf_size < params_.map_fine_leaf_size) {
    RCLCPP_WARN(get_logger(), "map coarse leaf < fine leaf; swapping them");
    std::swap(params_.map_coarse_leaf_size, params_.map_fine_leaf_size);
  }
  if (params_.source_coarse_leaf_size < params_.source_fine_leaf_size) {
    RCLCPP_WARN(get_logger(), "source coarse leaf < fine leaf; swapping them");
    std::swap(params_.source_coarse_leaf_size, params_.source_fine_leaf_size);
  }
  if (params_.scan_min_z >= params_.scan_max_z || params_.map_min_z >= params_.map_max_z) {
    throw std::invalid_argument("minimum z filter must be smaller than maximum z filter");
  }
  if (params_.min_scan_range < 0.0 || params_.max_scan_range <= params_.min_scan_range) {
    throw std::invalid_argument("scan range limits are invalid");
  }
  if (params_.min_inlier_ratio <= 0.0 || params_.min_inlier_ratio > 1.0) {
    throw std::invalid_argument("min_inlier_ratio must be in (0, 1]");
  }
  if (params_.local_map_radius > 0.0 &&
    (params_.local_map_z_half_extent <= 0.0 || params_.local_map_recenter_distance <= 0.0))
  {
    throw std::invalid_argument("enabled local map requires positive z extent and recenter distance");
  }
  if (params_.yaw_search_range_deg < 0.0 || params_.yaw_search_range_deg > 180.0) {
    throw std::invalid_argument("yaw_search_range_deg must be in [0, 180]");
  }
  if (params_.pcd_file.empty()) {
    throw std::invalid_argument("pcd_file is empty");
  }
  if (params_.enable_tf_modify && params_.modify_shared_memory_key.empty()) {
    throw std::invalid_argument("modify_shared_memory_key is empty");
  }
  for (const double value : params_.initial_tf_modify) {
    if (!std::isfinite(value)) {
      throw std::invalid_argument("X, Y and Rotation must be finite");
    }
  }
}

bool SmallGicpLocalization::initializeTfModifier()
{
  std::lock_guard<std::mutex> lock(modify_mutex_);
  last_modify_values_ = params_.initial_tf_modify;
  modify_shared_memory_ = std::make_unique<QSharedMemory>();
  modify_shared_memory_->setKey(QString::fromStdString(params_.modify_shared_memory_key));

  if (!modify_shared_memory_->attach() &&
    !modify_shared_memory_->create(
      static_cast<int>(sizeof(double) * last_modify_values_.size())))
  {
    // Another process can create the segment between attach() and create().
    if (modify_shared_memory_->error() != QSharedMemory::AlreadyExists ||
      !modify_shared_memory_->attach())
    {
      RCLCPP_ERROR(
        get_logger(), "Failed to open TF modify shared memory '%s': %s",
        params_.modify_shared_memory_key.c_str(),
        modify_shared_memory_->errorString().toStdString().c_str());
      return false;
    }
  }

  if (modify_shared_memory_->size() <
    static_cast<int>(sizeof(double) * last_modify_values_.size()))
  {
    RCLCPP_ERROR(
      get_logger(), "TF modify shared memory '%s' is too small (%d bytes)",
      params_.modify_shared_memory_key.c_str(), modify_shared_memory_->size());
    modify_shared_memory_->detach();
    return false;
  }
  if (!modify_shared_memory_->lock()) {
    RCLCPP_ERROR(
      get_logger(), "Failed to lock TF modify shared memory: %s",
      modify_shared_memory_->errorString().toStdString().c_str());
    return false;
  }
  std::memcpy(
    modify_shared_memory_->data(), last_modify_values_.data(),
    sizeof(double) * last_modify_values_.size());
  modify_shared_memory_->unlock();
  RCLCPP_INFO(
    get_logger(),
    "Integrated TF modify enabled: key='%s', initial=(%.3f, %.3f, %.3f rad). "
    "Do not run modify_map_to_odom at the same time",
    params_.modify_shared_memory_key.c_str(), last_modify_values_[0],
    last_modify_values_[1], last_modify_values_[2]);
  return true;
}

std::array<double, 3> SmallGicpLocalization::readTfModifyValues()
{
  std::lock_guard<std::mutex> lock(modify_mutex_);
  if (!params_.enable_tf_modify || !modify_shared_memory_ ||
    !modify_shared_memory_->isAttached())
  {
    return last_modify_values_;
  }
  if (!modify_shared_memory_->lock()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "Unable to lock TF modify shared memory: %s",
      modify_shared_memory_->errorString().toStdString().c_str());
    return last_modify_values_;
  }
  std::array<double, 3> values{};
  std::memcpy(
    values.data(), modify_shared_memory_->constData(), sizeof(double) * values.size());
  modify_shared_memory_->unlock();
  if (!std::all_of(
      values.begin(), values.end(), [](const double value) {
        return std::isfinite(value);
      }))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "Ignoring non-finite TF modify values");
    return last_modify_values_;
  }
  last_modify_values_ = values;
  return values;
}

bool SmallGicpLocalization::writeTfModifyValues(const std::array<double, 3> & values)
{
  std::lock_guard<std::mutex> lock(modify_mutex_);
  return writeTfModifyValuesLocked(values);
}

bool SmallGicpLocalization::writeTfModifyValuesLocked(const std::array<double, 3> & values)
{
  if (!params_.enable_tf_modify || !modify_shared_memory_ ||
    !modify_shared_memory_->isAttached())
  {
    last_modify_values_ = values;
    return true;
  }
  if (!modify_shared_memory_->lock()) {
    RCLCPP_WARN(
      get_logger(), "Unable to reset TF modify shared memory: %s",
      modify_shared_memory_->errorString().toStdString().c_str());
    return false;
  }
  std::memcpy(
    modify_shared_memory_->data(), values.data(), sizeof(double) * values.size());
  modify_shared_memory_->unlock();
  last_modify_values_ = values;
  return true;
}

Eigen::Isometry3d SmallGicpLocalization::transformFromModifyValues(
  const std::array<double, 3> & values) const
{
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.translation() = Eigen::Vector3d(values[0], values[1], 0.0);
  transform.linear() = Eigen::AngleAxisd(values[2], Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return transform;
}

Eigen::Isometry3d SmallGicpLocalization::applyTfModify(
  const Eigen::Isometry3d & base, const std::array<double, 3> & values,
  const std::array<double, 3> & reference) const
{
  Eigen::Isometry3d corrected = base;
  corrected.translation().x() += values[0] - reference[0];
  corrected.translation().y() += values[1] - reference[1];
  corrected.linear() = Eigen::AngleAxisd(
    values[2] - reference[2], Eigen::Vector3d::UnitZ()).toRotationMatrix() * base.linear();
  return corrected;
}

bool SmallGicpLocalization::loadPcdFile(const std::string & pcd_file)
{
  const auto begin = std::chrono::steady_clock::now();
  InputCloud raw;
  if (pcl::io::loadPCDFile<pcl::PointXYZI>(pcd_file, raw) < 0) {
    RCLCPP_ERROR(get_logger(), "Failed to read PCD: %s", pcd_file.c_str());
    return false;
  }
  InputCloud filtered;
  filtered.reserve(raw.size());
  for (const auto & point : raw) {
    if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z) &&
      point.z >= params_.map_min_z && point.z <= params_.map_max_z)
    {
      filtered.push_back(point);
    }
  }
  if (filtered.size() < static_cast<std::size_t>(params_.min_target_points)) {
    RCLCPP_ERROR(
      get_logger(), "Map has too few valid points after filtering: %zu",
      filtered.size());
    return false;
  }
  if (!buildMapLevel(filtered, params_.map_fine_leaf_size, fine_map_)) {
    return false;
  }
  if (std::abs(params_.map_coarse_leaf_size - params_.map_fine_leaf_size) < 1e-9) {
    coarse_map_ = fine_map_;
  } else if (!buildMapLevel(filtered, params_.map_coarse_leaf_size, coarse_map_)) {
    return false;
  }
  map_ready_.store(true);
  const auto elapsed = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - begin).count();
  RCLCPP_INFO(
    get_logger(), "Map preprocessing: raw=%zu, filtered=%zu, coarse=%zu, fine=%zu, %.1f ms",
    raw.size(), filtered.size(), coarse_map_.full_cloud->size(),
    fine_map_.full_cloud->size(), elapsed);
  return true;
}

bool SmallGicpLocalization::buildMapLevel(
  const InputCloud & input, const double leaf_size, MapLevel & output)
{
  output.leaf_size = leaf_size;
  output.full_cloud = small_gicp::voxelgrid_sampling_omp<InputCloud, CovCloud>(
    input, leaf_size, params_.num_threads);
  if (!output.full_cloud ||
    output.full_cloud->size() < static_cast<std::size_t>(params_.min_target_points))
  {
    RCLCPP_ERROR(get_logger(), "Map level %.3f m has too few points", leaf_size);
    return false;
  }
  output.full_tree = std::make_shared<CovTree>(
    output.full_cloud, small_gicp::KdTreeBuilderOMP(params_.num_threads));
  // Essential GICP fix: the original node never estimated target covariances.
  small_gicp::estimate_covariances_omp(
    *output.full_cloud, *output.full_tree, params_.num_neighbors, params_.num_threads);
  output.active_cloud = output.full_cloud;
  output.active_tree = output.full_tree;
  return true;
}

bool SmallGicpLocalization::cropMapLevel(MapLevel & level, const Eigen::Vector3d & center)
{
  if (params_.local_map_radius <= 0.0) {
    level.active_cloud = level.full_cloud;
    level.active_tree = level.full_tree;
    return true;
  }
  const double radius_sq = params_.local_map_radius * params_.local_map_radius;
  auto local_cloud = std::make_shared<CovCloud>();
  local_cloud->reserve(std::min<std::size_t>(level.full_cloud->size(), 50000));
  for (const auto & point : *level.full_cloud) {
    const double dx = static_cast<double>(point.x) - center.x();
    const double dy = static_cast<double>(point.y) - center.y();
    const double dz = static_cast<double>(point.z) - center.z();
    if (dx * dx + dy * dy <= radius_sq && std::abs(dz) <= params_.local_map_z_half_extent) {
      local_cloud->push_back(point);
    }
  }
  if (local_cloud->size() < static_cast<std::size_t>(params_.min_target_points)) {
    RCLCPP_WARN(
      get_logger(), "Local map at (%.2f, %.2f, %.2f) is too small (%zu); using full map",
      center.x(), center.y(), center.z(), local_cloud->size());
    level.active_cloud = level.full_cloud;
    level.active_tree = level.full_tree;
    return true;
  }
  level.active_cloud = local_cloud;
  level.active_tree = std::make_shared<CovTree>(
    local_cloud, small_gicp::KdTreeBuilderOMP(params_.num_threads));
  return true;
}

bool SmallGicpLocalization::updateLocalMaps(const Eigen::Vector3d & center)
{
  if (params_.local_map_radius <= 0.0) {
    coarse_map_.active_cloud = coarse_map_.full_cloud;
    coarse_map_.active_tree = coarse_map_.full_tree;
    fine_map_.active_cloud = fine_map_.full_cloud;
    fine_map_.active_tree = fine_map_.full_tree;
    local_map_valid_ = true;
    local_map_center_ = center;
    return true;
  }
  const Eigen::Vector2d shift = (center - local_map_center_).head<2>();
  if (local_map_valid_ && shift.norm() < params_.local_map_recenter_distance) {
    return true;
  }
  const auto begin = std::chrono::steady_clock::now();
  if (!cropMapLevel(coarse_map_, center)) {
    return false;
  }
  if (fine_map_.full_cloud == coarse_map_.full_cloud) {
    fine_map_.active_cloud = coarse_map_.active_cloud;
    fine_map_.active_tree = coarse_map_.active_tree;
  } else if (!cropMapLevel(fine_map_, center)) {
    return false;
  }
  local_map_center_ = center;
  local_map_valid_ = true;
  const auto elapsed = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - begin).count();
  RCLCPP_INFO(
    get_logger(), "Local map: coarse=%zu, fine=%zu, center=(%.2f, %.2f), %.1f ms",
    coarse_map_.active_cloud->size(), fine_map_.active_cloud->size(), center.x(),
    center.y(), elapsed);
  return true;
}

bool SmallGicpLocalization::lookupTransform(
  const std::string & target_frame, const std::string & source_frame,
  const rclcpp::Time & stamp, Eigen::Isometry3d & transform) const
{
  if (target_frame == source_frame) {
    transform.setIdentity();
    return true;
  }
  try {
    const auto tf = tf_buffer_->lookupTransform(
      target_frame, source_frame, stamp, tf2::durationFromSec(params_.tf_timeout));
    transform = tf2::transformToEigen(tf);
    return true;
  } catch (const tf2::TransformException & exception) {
    RCLCPP_WARN(
      get_logger(), "TF unavailable %s <- %s at %.6f: %s", target_frame.c_str(),
      source_frame.c_str(), stamp.seconds(), exception.what());
    return false;
  }
}

void SmallGicpLocalization::cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg)
{
  if (!map_ready_.load()) {
    return;
  }
  const rclcpp::Time stamp(msg->header.stamp);
  const std::string cloud_frame = msg->header.frame_id;
  if (cloud_frame.empty()) {
    RCLCPP_WARN(get_logger(), "Dropping point cloud with empty frame_id");
    return;
  }
  Eigen::Isometry3d odom_T_cloud = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d odom_T_base = Eigen::Isometry3d::Identity();
  if (!lookupTransform(params_.odom_frame, cloud_frame, stamp, odom_T_cloud) ||
    !lookupTransform(params_.odom_frame, params_.base_link_frame, stamp, odom_T_base))
  {
    return;
  }

  InputCloud input;
  pcl::fromROSMsg(*msg, input);
  auto cloud_odom = std::make_shared<InputCloud>();
  cloud_odom->reserve(input.size());
  for (const auto & point : input) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    const Eigen::Vector4d q = odom_T_cloud * Eigen::Vector4d(point.x, point.y, point.z, 1.0);
    pcl::PointXYZI output;
    output.x = static_cast<float>(q.x());
    output.y = static_cast<float>(q.y());
    output.z = static_cast<float>(q.z());
    output.intensity = point.intensity;
    cloud_odom->push_back(output);
  }
  if (cloud_odom->empty()) {
    RCLCPP_WARN(get_logger(), "Dropping point cloud with no finite points");
    return;
  }

  ScanFrame frame;
  frame.cloud_odom = std::move(cloud_odom);
  frame.odom_T_base = odom_T_base;
  frame.stamp = stamp;
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    scan_buffer_.push_back(std::move(frame));
    while (scan_buffer_.size() > static_cast<std::size_t>(params_.accumulation_frames)) {
      scan_buffer_.pop_front();
    }
    new_scan_available_ = true;
  }
}

void SmallGicpLocalization::initialPoseCallback(
  const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr & msg)
{
  Eigen::Quaterniond quaternion(
    msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
    msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
  if (!quaternion.coeffs().allFinite() || quaternion.norm() < 1e-6) {
    RCLCPP_ERROR(get_logger(), "Rejected /initialpose with invalid quaternion");
    return;
  }
  quaternion.normalize();
  Eigen::Isometry3d frame_T_base = Eigen::Isometry3d::Identity();
  frame_T_base.translation() = Eigen::Vector3d(
    msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
  frame_T_base.linear() = quaternion.toRotationMatrix();

  const std::string pose_frame =
    msg->header.frame_id.empty() ? params_.map_frame : msg->header.frame_id;
  const bool zero_stamp = msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0;
  const rclcpp::Time stamp = zero_stamp ?
    rclcpp::Time(0, 0, get_clock()->get_clock_type()) : rclcpp::Time(msg->header.stamp);
  Eigen::Isometry3d map_T_frame = Eigen::Isometry3d::Identity();
  if (!lookupTransform(params_.map_frame, pose_frame, stamp, map_T_frame)) {
    return;
  }
  const Eigen::Isometry3d map_T_base = projectTo4DoF(map_T_frame * frame_T_base);
  Eigen::Isometry3d odom_T_base = Eigen::Isometry3d::Identity();
  const bool have_odom = lookupTransform(
    params_.odom_frame, params_.base_link_frame, stamp,
    odom_T_base);
  std::array<double, 3> modify_zero{};
  if (params_.enable_tf_modify && !writeTfModifyValues(modify_zero)) {
    modify_zero = readTfModifyValues();
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    manual_map_T_base_ = map_T_base;
    manual_seed_pending_ = true;
    tracking_valid_ = false;
    consecutive_failures_ = 0;
    modify_reference_valid_ = false;
    ++registration_request_generation_;
    if (have_odom) {
      map_T_odom_ = map_T_base * odom_T_base.inverse();
      transform_available_ = true;
      if (params_.enable_tf_modify) {
        // /initialpose starts from the GICP seed with a zero manual correction.
        modify_reference_ = modify_zero;
        modify_reference_valid_ = true;
      }
    }
  }
  RCLCPP_INFO(
    get_logger(), "Initial pose: xyz=(%.3f, %.3f, %.3f), yaw=%.2f deg",
    map_T_base.translation().x(), map_T_base.translation().y(), map_T_base.translation().z(),
    rad2deg(std::atan2(map_T_base.linear()(1, 0), map_T_base.linear()(0, 0))));
}

SmallGicpLocalization::InputCloud::Ptr SmallGicpLocalization::assembleSourceCloud(
  const std::vector<ScanFrame> & frames) const
{
  if (frames.empty()) {
    return std::make_shared<InputCloud>();
  }
  std::size_t total_points = 0;
  for (const auto & frame : frames) {
    total_points += frame.cloud_odom ? frame.cloud_odom->size() : 0;
  }
  std::size_t stride = 1;
  if (params_.max_raw_source_points > 0 &&
    total_points > static_cast<std::size_t>(params_.max_raw_source_points))
  {
    stride = static_cast<std::size_t>(std::ceil(
        static_cast<double>(total_points) / params_.max_raw_source_points));
  }
  const Eigen::Isometry3d base_T_odom = frames.back().odom_T_base.inverse();
  const double min_range_sq = params_.min_scan_range * params_.min_scan_range;
  const double max_range_sq = params_.max_scan_range * params_.max_scan_range;
  auto output = std::make_shared<InputCloud>();
  output->reserve(std::min<std::size_t>(total_points, 250000));
  std::size_t raw_index = 0;
  for (const auto & frame : frames) {
    if (!frame.cloud_odom) {
      continue;
    }
    for (const auto & point : *frame.cloud_odom) {
      if ((raw_index++ % stride) != 0) {
        continue;
      }
      const Eigen::Vector4d q = base_T_odom * Eigen::Vector4d(point.x, point.y, point.z, 1.0);
      const double range_sq = q.head<3>().squaredNorm();
      if (range_sq < min_range_sq || range_sq > max_range_sq ||
        q.z() < params_.scan_min_z || q.z() > params_.scan_max_z)
      {
        continue;
      }
      pcl::PointXYZI transformed;
      transformed.x = static_cast<float>(q.x());
      transformed.y = static_cast<float>(q.y());
      transformed.z = static_cast<float>(q.z());
      transformed.intensity = point.intensity;
      output->push_back(transformed);
    }
  }
  return output;
}

SmallGicpLocalization::CovCloud::Ptr SmallGicpLocalization::preprocessSource(
  const InputCloud & cloud, const double leaf_size) const
{
  auto downsampled = small_gicp::voxelgrid_sampling_omp<InputCloud, CovCloud>(
    cloud, leaf_size, params_.num_threads);
  if (!downsampled || downsampled->size() < static_cast<std::size_t>(params_.min_source_points)) {
    return nullptr;
  }
  // Reuse an OMP-built tree instead of creating a single-threaded temporary tree.
  auto source_tree = std::make_shared<CovTree>(
    downsampled, small_gicp::KdTreeBuilderOMP(params_.num_threads));
  small_gicp::estimate_covariances_omp(
    *downsampled, *source_tree, params_.num_neighbors, params_.num_threads);
  return downsampled;
}

SmallGicpLocalization::StageResult SmallGicpLocalization::runRegistration(
  const MapLevel & target, const CovCloud::Ptr & source,
  const Eigen::Isometry3d & initial_guess, const double max_correspondence_distance,
  const int max_iterations) const
{
  StageResult output;
  output.transform = initial_guess;
  if (!target.active_cloud || !target.active_tree || !source ||
    source->size() < static_cast<std::size_t>(params_.min_source_points))
  {
    return output;
  }
  using RobustGicpFactor =
    small_gicp::RobustFactor<small_gicp::Cauchy, small_gicp::GICPFactor>;
  small_gicp::Registration<RobustGicpFactor, small_gicp::ParallelReductionOMP> registration;
  registration.reduction.num_threads = params_.num_threads;
  registration.rejector.max_dist_sq = max_correspondence_distance * max_correspondence_distance;
  registration.criteria.rotation_eps = deg2rad(params_.rotation_epsilon_deg);
  registration.criteria.translation_eps = params_.translation_epsilon;
  registration.optimizer.max_iterations = std::max(1, max_iterations);
  registration.point_factor.robust_kernel.c = params_.robust_kernel_width;

  const auto result = registration.align(
    *target.active_cloud, *source, *target.active_tree, initial_guess);
  output.transform = result.T_target_source;
  output.hessian = result.H;
  output.finite = finiteTransform(output.transform) && output.hessian.allFinite();
  output.converged = result.converged;
  output.iterations = result.iterations + 1;
  return output;
}

SmallGicpLocalization::MatchQuality SmallGicpLocalization::evaluateAlignment(
  const MapLevel & target, const CovCloud::Ptr & source,
  const Eigen::Isometry3d & transform, const double max_correspondence_distance) const
{
  MatchQuality quality;
  if (!target.active_tree || !source || source->empty() || !finiteTransform(transform)) {
    return quality;
  }
  const double max_distance_sq = max_correspondence_distance * max_correspondence_distance;
  double sum_squared_distance = 0.0;
  std::int64_t inliers = 0;
#pragma omp parallel for num_threads(params_.num_threads) schedule(guided, 32) \
  reduction(+ : sum_squared_distance, inliers)
  for (std::int64_t i = 0; i < static_cast<std::int64_t>(source->size()); ++i) {
    const Eigen::Vector4d query = transform * small_gicp::traits::point(*source, i);
    std::size_t index = 0;
    double squared_distance = std::numeric_limits<double>::infinity();
    if (target.active_tree->nearest_neighbor_search(query, &index, &squared_distance) > 0 &&
      squared_distance <= max_distance_sq)
    {
      sum_squared_distance += squared_distance;
      ++inliers;
    }
  }
  if (inliers <= 0) {
    return quality;
  }
  quality.valid = true;
  quality.num_inliers = static_cast<std::size_t>(inliers);
  quality.inlier_ratio = static_cast<double>(inliers) / static_cast<double>(source->size());
  quality.rmse = std::sqrt(sum_squared_distance / static_cast<double>(inliers));
  return quality;
}

SmallGicpLocalization::StageResult SmallGicpLocalization::runCoarseRegistration(
  const CovCloud::Ptr & source, const Eigen::Isometry3d & initial_guess,
  const bool enable_yaw_search) const
{
  const Eigen::Isometry3d projected_initial = projectTo4DoF(initial_guess);
  if (!enable_yaw_search || params_.yaw_search_range_deg <= 0.0 ||
    params_.yaw_search_step_deg <= 0.0)
  {
    return runRegistration(
      coarse_map_, source, projected_initial, params_.coarse_max_correspondence_distance,
      params_.coarse_max_iterations);
  }

  struct Hypothesis
  {
    Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
    double score{std::numeric_limits<double>::infinity()};
  };
  std::vector<Hypothesis> hypotheses;
  for (double delta = -params_.yaw_search_range_deg;
    delta <= params_.yaw_search_range_deg + 1e-9; delta += params_.yaw_search_step_deg)
  {
    Eigen::Isometry3d pose = projected_initial;
    pose.linear() = Eigen::AngleAxisd(
      deg2rad(delta), Eigen::Vector3d::UnitZ()).toRotationMatrix() * projected_initial.linear();
    pose = projectTo4DoF(pose);
    const auto quality = evaluateAlignment(
      coarse_map_, source, pose, params_.coarse_max_correspondence_distance);
    hypotheses.push_back(
      {
        pose, quality.valid ? quality.rmse / std::max(0.05, quality.inlier_ratio) :
        std::numeric_limits<double>::infinity()});
  }
  std::sort(
    hypotheses.begin(), hypotheses.end(),
    [](const Hypothesis & lhs, const Hypothesis & rhs) {return lhs.score < rhs.score;});

  const std::size_t top_k = std::min<std::size_t>(
    hypotheses.size(), static_cast<std::size_t>(params_.yaw_search_top_k));
  StageResult best_short;
  double best_score = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < top_k; ++i) {
    auto candidate = runRegistration(
      coarse_map_, source, hypotheses[i].pose, params_.coarse_max_correspondence_distance,
      params_.yaw_search_max_iterations);
    if (!candidate.finite) {
      continue;
    }
    candidate.transform = projectTo4DoF(candidate.transform);
    const auto quality = evaluateAlignment(
      coarse_map_, source, candidate.transform, params_.coarse_max_correspondence_distance);
    const double score = quality.valid ? quality.rmse / std::max(0.05, quality.inlier_ratio) :
      std::numeric_limits<double>::infinity();
    if (score < best_score) {
      best_score = score;
      best_short = candidate;
    }
  }
  const Eigen::Isometry3d refinement_seed =
    best_short.finite ? best_short.transform : projected_initial;
  return runRegistration(
    coarse_map_, source, refinement_seed, params_.coarse_max_correspondence_distance,
    params_.coarse_max_iterations);
}

Eigen::Isometry3d SmallGicpLocalization::projectTo4DoF(const Eigen::Isometry3d & pose) const
{
  if (!params_.use_4dof) {
    return pose;
  }
  const double yaw = std::atan2(pose.linear()(1, 0), pose.linear()(0, 0));
  Eigen::Isometry3d projected = Eigen::Isometry3d::Identity();
  projected.translation() = pose.translation();
  projected.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return projected;
}

double SmallGicpLocalization::hessianCondition(
  const Eigen::Matrix<double, 6, 6> & hessian) const
{
  if (!hessian.allFinite()) {
    return std::numeric_limits<double>::infinity();
  }
  const Eigen::Matrix<double, 6, 6> symmetric = 0.5 * (hessian + hessian.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> solver(symmetric);
  if (solver.info() != Eigen::Success) {
    return std::numeric_limits<double>::infinity();
  }
  const double minimum = solver.eigenvalues().minCoeff();
  const double maximum = solver.eigenvalues().maxCoeff();
  if (minimum <= 1e-12 || maximum <= 0.0) {
    return std::numeric_limits<double>::infinity();
  }
  return maximum / minimum;
}

bool SmallGicpLocalization::passesQualityGates(
  const MatchQuality & quality, const StageResult & result,
  const Eigen::Isometry3d & initial_guess, const bool was_tracking,
  std::string & rejection_reason) const
{
  if (!result.finite || !quality.valid || !std::isfinite(quality.rmse)) {
    rejection_reason = "non-finite or empty result";
    return false;
  }
  if (params_.require_convergence && !result.converged) {
    rejection_reason = "optimizer did not meet convergence epsilon";
    return false;
  }
  if (quality.inlier_ratio < params_.min_inlier_ratio) {
    std::ostringstream stream;
    stream << "inlier ratio " << quality.inlier_ratio << " < " << params_.min_inlier_ratio;
    rejection_reason = stream.str();
    return false;
  }
  if (quality.rmse > params_.max_fitness_rmse) {
    std::ostringstream stream;
    stream << "RMSE " << quality.rmse << " m > " << params_.max_fitness_rmse << " m";
    rejection_reason = stream.str();
    return false;
  }

  const Eigen::Isometry3d correction = initial_guess.inverse() * result.transform;
  const double translation = correction.translation().norm();
  const double rotation = rad2deg(Eigen::AngleAxisd(correction.linear()).angle());
  const double max_translation = was_tracking ?
    params_.max_tracking_translation_correction : params_.max_initial_translation_correction;
  const double max_rotation = was_tracking ?
    params_.max_tracking_rotation_correction_deg : params_.max_initial_rotation_correction_deg;
  if (translation > max_translation || rotation > max_rotation) {
    std::ostringstream stream;
    stream << "correction jump " << translation << " m / " << rotation <<
      " deg exceeds " << max_translation << " m / " << max_rotation << " deg";
    rejection_reason = stream.str();
    return false;
  }

  if (params_.max_hessian_condition > 0.0) {
    const double condition = hessianCondition(result.hessian);
    if (!std::isfinite(condition) || condition > params_.max_hessian_condition) {
      std::ostringstream stream;
      stream << "Hessian condition " << condition << " > " << params_.max_hessian_condition;
      rejection_reason = stream.str();
      return false;
    }
  }
  return true;
}

void SmallGicpLocalization::performLocalization()
{
  std::unique_lock<std::mutex> registration_lock(registration_mutex_, std::try_to_lock);
  if (!registration_lock.owns_lock() || !map_ready_.load()) {
    return;
  }

  std::size_t request_generation = 0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (processed_registration_generation_ >= registration_request_generation_) {
      return;
    }
    request_generation = registration_request_generation_;
  }

  std::vector<ScanFrame> frames;
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    if (scan_buffer_.empty()) {
      return;
    }
    frames.assign(scan_buffer_.begin(), scan_buffer_.end());
    new_scan_available_ = false;
  }

  const auto total_begin = std::chrono::steady_clock::now();
  auto raw_source = assembleSourceCloud(frames);
  if (!raw_source || raw_source->size() < static_cast<std::size_t>(params_.min_source_points)) {
    RCLCPP_WARN(
      get_logger(), "Skipping registration: only %zu source points after filtering",
      raw_source ? raw_source->size() : 0UL);
    return;
  }

  bool was_tracking = false;
  bool seed_pending = false;
  std::size_t cycle = 0;
  std::size_t failures = 0;
  bool modify_reference_valid = false;
  std::array<double, 3> modify_reference{};
  const auto modify_values = readTfModifyValues();
  Eigen::Isometry3d initial_guess = Eigen::Isometry3d::Identity();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    was_tracking = tracking_valid_;
    seed_pending = manual_seed_pending_;
    cycle = registration_cycle_++;
    failures = consecutive_failures_;
    modify_reference_valid = modify_reference_valid_;
    modify_reference = modify_reference_;
    initial_guess = seed_pending ? manual_map_T_base_ : map_T_odom_ * frames.back().odom_T_base;
  }
  if (params_.enable_tf_modify && !was_tracking) {
    if (modify_reference_valid) {
      initial_guess = applyTfModify(initial_guess, modify_values, modify_reference);
    } else if (!seed_pending) {
      // Before the first successful match, X/Y/Rotation are an absolute map->odom guess.
      initial_guess = transformFromModifyValues(modify_values) * frames.back().odom_T_base;
    }
  }
  initial_guess = projectTo4DoF(initial_guess);
  if (!updateLocalMaps(initial_guess.translation())) {
    RCLCPP_ERROR(get_logger(), "Failed to prepare local target map");
    return;
  }

  const auto preprocess_begin = std::chrono::steady_clock::now();
  auto fine_source = preprocessSource(*raw_source, params_.source_fine_leaf_size);
  if (!fine_source) {
    RCLCPP_WARN(get_logger(), "Fine source cloud is too small after downsampling");
    return;
  }

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    processed_registration_generation_ = std::max(
      processed_registration_generation_, request_generation);
  }

  const bool run_coarse = !was_tracking || failures > 0 || params_.coarse_every_n <= 1 ||
    (cycle % static_cast<std::size_t>(params_.coarse_every_n) == 0);
  Eigen::Isometry3d stage_guess = initial_guess;
  StageResult coarse_result;
  std::size_t coarse_points = 0;
  if (run_coarse) {
    auto coarse_source = preprocessSource(*raw_source, params_.source_coarse_leaf_size);
    if (coarse_source) {
      coarse_points = coarse_source->size();
      coarse_result = runCoarseRegistration(
        coarse_source, initial_guess, !was_tracking || failures > 0 || seed_pending);
      if (coarse_result.finite) {
        stage_guess = projectTo4DoF(coarse_result.transform);
      }
    }
  }
  const auto preprocess_elapsed = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - preprocess_begin).count();

  StageResult final_result = runRegistration(
    fine_map_, fine_source, stage_guess, params_.fine_max_correspondence_distance,
    params_.fine_max_iterations);
  if (!final_result.finite) {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (request_generation == registration_request_generation_) {
        ++consecutive_failures_;
      }
    }
    RCLCPP_WARN(get_logger(), "GICP produced a non-finite fine result");
    return;
  }
  final_result.transform = projectTo4DoF(final_result.transform);
  const bool fine_converged = final_result.converged;
  if (params_.use_4dof && params_.final_refine_iterations > 0) {
    auto refined = runRegistration(
      fine_map_, fine_source, final_result.transform,
      params_.fine_max_correspondence_distance, params_.final_refine_iterations);
    if (refined.finite) {
      refined.transform = projectTo4DoF(refined.transform);
      refined.converged = refined.converged || fine_converged;
      final_result = refined;
    }
  }

  const MatchQuality quality = evaluateAlignment(
    fine_map_, fine_source, final_result.transform,
    params_.fine_max_correspondence_distance);
  std::string rejection_reason;
  if (!passesQualityGates(quality, final_result, initial_guess, was_tracking, rejection_reason)) {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (request_generation == registration_request_generation_) {
        ++consecutive_failures_;
      }
    }
    RCLCPP_WARN(
      get_logger(), "GICP rejected: %s (source=%zu/%zu, target=%zu, converged=%s, failures=%zu)",
      rejection_reason.c_str(), coarse_points, fine_source->size(), fine_map_.active_cloud->size(),
      final_result.converged ? "true" : "false", failures + 1);
    return;
  }

  const Eigen::Isometry3d map_T_base = final_result.transform;
  const Eigen::Isometry3d map_T_odom = map_T_base * frames.back().odom_T_base.inverse();
  bool stale_result = false;
  {
    // Lock both state domains so a newer /initialpose cannot be overwritten by this result.
    std::scoped_lock lock(modify_mutex_, state_mutex_);
    if (request_generation != registration_request_generation_) {
      stale_result = true;
    } else {
      map_T_odom_ = map_T_odom;
      if (params_.enable_tf_modify && !modify_reference_valid_) {
        std::array<double, 3> accepted_modify_reference{};
        if (!writeTfModifyValuesLocked(accepted_modify_reference)) {
          accepted_modify_reference = last_modify_values_;
        }
        // Once GICP takes ownership, clear the absolute manual seed. Later panel changes are
        // deltas on top of GICP, and accepting another request never erases those corrections.
        modify_reference_ = accepted_modify_reference;
        modify_reference_valid_ = true;
      }
      manual_seed_pending_ = false;
      tracking_valid_ = true;
      transform_available_ = true;
      consecutive_failures_ = 0;
    }
  }
  if (stale_result) {
    RCLCPP_INFO(
      get_logger(), "Discarding GICP result for generation %zu after a newer /initialpose",
      request_generation);
    return;
  }

  publishPose(map_T_base, frames.back().stamp, quality);
  publishAlignedCloud(fine_source, map_T_base, frames.back().stamp);
  const auto total_elapsed = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - total_begin).count();
  RCLCPP_INFO(
    get_logger(),
    "GICP accepted: rmse=%.4f m, inliers=%zu/%zu (%.1f%%), xyz=(%.3f, %.3f, %.3f), "
    "yaw=%.2f deg, coarse=%s, preprocess=%.1f ms, total=%.1f ms",
    quality.rmse, quality.num_inliers, fine_source->size(), quality.inlier_ratio * 100.0,
    map_T_base.translation().x(), map_T_base.translation().y(), map_T_base.translation().z(),
    rad2deg(std::atan2(map_T_base.linear()(1, 0), map_T_base.linear()(0, 0))),
    run_coarse ? "on" : "off", preprocess_elapsed, total_elapsed);
}

void SmallGicpLocalization::publishTransform()
{
  const auto modify_values = readTfModifyValues();
  Eigen::Isometry3d map_T_odom = Eigen::Isometry3d::Identity();
  bool available = false;
  bool modify_reference_valid = false;
  std::array<double, 3> modify_reference{};
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    available = transform_available_;
    map_T_odom = map_T_odom_;
    modify_reference_valid = modify_reference_valid_;
    modify_reference = modify_reference_;
  }
  if (!available) {
    return;
  }
  if (params_.enable_tf_modify) {
    map_T_odom = modify_reference_valid ?
      applyTfModify(map_T_odom, modify_values, modify_reference) :
      transformFromModifyValues(modify_values);
  }
  auto transform = tf2::eigenToTransform(map_T_odom);
  transform.header.stamp = now();
  transform.header.frame_id = params_.map_frame;
  transform.child_frame_id = params_.odom_frame;
  tf_broadcaster_->sendTransform(transform);
}

void SmallGicpLocalization::publishPose(
  const Eigen::Isometry3d & map_T_base, const rclcpp::Time & stamp,
  const MatchQuality & quality)
{
  geometry_msgs::msg::PoseWithCovarianceStamped message;
  message.header.stamp = stamp;
  message.header.frame_id = params_.map_frame;
  message.pose.pose.position.x = map_T_base.translation().x();
  message.pose.pose.position.y = map_T_base.translation().y();
  message.pose.pose.position.z = map_T_base.translation().z();
  const Eigen::Quaterniond quaternion(map_T_base.linear());
  message.pose.pose.orientation.x = quaternion.x();
  message.pose.pose.orientation.y = quaternion.y();
  message.pose.pose.orientation.z = quaternion.z();
  message.pose.pose.orientation.w = quaternion.w();

  std::fill(message.pose.covariance.begin(), message.pose.covariance.end(), 0.0);
  const double position_variance = std::max(1e-4, quality.rmse * quality.rmse);
  const double angle_variance = std::max(1e-4, position_variance * 0.25);
  message.pose.covariance[0] = position_variance;
  message.pose.covariance[7] = position_variance;
  message.pose.covariance[14] = position_variance;
  message.pose.covariance[21] = angle_variance;
  message.pose.covariance[28] = angle_variance;
  message.pose.covariance[35] = angle_variance;
  pose_pub_->publish(message);
}

void SmallGicpLocalization::publishAlignedCloud(
  const CovCloud::Ptr & source, const Eigen::Isometry3d & map_T_base,
  const rclcpp::Time & stamp)
{
  if (!aligned_cloud_pub_ || !source) {
    return;
  }
  pcl::PointCloud<pcl::PointXYZ> aligned;
  aligned.reserve(source->size());
  for (std::size_t i = 0; i < source->size(); ++i) {
    const Eigen::Vector4d point = map_T_base * small_gicp::traits::point(*source, i);
    pcl::PointXYZ output;
    output.x = static_cast<float>(point.x());
    output.y = static_cast<float>(point.y());
    output.z = static_cast<float>(point.z());
    aligned.push_back(output);
  }
  sensor_msgs::msg::PointCloud2 message;
  pcl::toROSMsg(aligned, message);
  message.header.stamp = stamp;
  message.header.frame_id = params_.map_frame;
  aligned_cloud_pub_->publish(message);
}

}  // namespace small_gicp_localization

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(small_gicp_localization::SmallGicpLocalization)
