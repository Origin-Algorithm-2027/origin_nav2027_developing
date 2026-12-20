#include "backend/localization_node.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <chrono>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSharedMemory>
#include <QString>

namespace backend {

LocalizationNode::LocalizationNode(const rclcpp::NodeOptions & options)
: Node("backend_node", options)
{
  declareAndLoadParameters();
  validateParameters();
  options_ = params_;
  params_.graph.four_dof = params_.use_4dof;
  if (params_.use_graph) {graph_ = std::make_unique<PoseGraph>(params_.graph);}
  RCLCPP_INFO(get_logger(), "Backend: %s, lag=%.1f s, UWB=%s",
    graph_ ? "gtsam" : "simple", params_.graph.lag, params_.uwb_enabled ? "on" : "off");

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
    std::bind(&LocalizationNode::cloudCallback, this, std::placeholders::_1));
  init_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", rclcpp::QoS(10).reliable(),
    std::bind(&LocalizationNode::initialPoseCallback, this, std::placeholders::_1));

  const auto publish_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / params_.publish_frequency));
  const auto localization_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / params_.localization_frequency));
  publish_timer_ = create_wall_timer(
    publish_period, std::bind(&LocalizationNode::publishTransform, this));
  localization_timer_ = create_wall_timer(
    localization_period, std::bind(&LocalizationNode::performLocalization, this));

  status_pub_ = create_publisher<std_msgs::msg::String>(
    "/localization/status", rclcpp::QoS(1).reliable().transient_local());
  if (params_.auto_initial_pose && !(params_.uwb_enabled && params_.auto_seed)) {
    manual_map_T_base_ = projectTo4DoF(transformFromModifyValues(params_.initial_tf_modify));
    seed_has_odom_ = false;
    manual_seed_pending_ = true;
    setPhase("INITIALIZING");
    RCLCPP_INFO(
      get_logger(),
      "Auto initial pose enabled: xyz=(%.3f, %.3f, 0.000), yaw=%.2f deg",
      params_.initial_tf_modify[0], params_.initial_tf_modify[1],
      params_.initial_tf_modify[2] * 180.0 / 3.14159265358979323846);
  } else {
    setPhase(params_.uwb_enabled && params_.auto_seed ? "WAIT_UWB" : "WAIT_INITIALPOSE");
  }
  automatic_recovery_ = declare_parameter<bool>("automatic_recovery", false);
  if (automatic_recovery_) {
    reset_pub_ = create_publisher<std_msgs::msg::String>("/localization/reset_frontend", 1);
  }
  health_sub_ = create_subscription<std_msgs::msg::String>(
    "/odom/status", rclcpp::QoS(1).reliable().transient_local(),
    [this](const std_msgs::msg::String & msg) {
      const auto health = QJsonDocument::fromJson(QByteArray::fromStdString(msg.data)).object();
      const auto phase = health.value("phase").toString();
      if (automatic_recovery_) {
        const auto session = health.value("session").toString().toStdString();
        // The frontend uses host monotonic ticks. A delayed status from an
        // earlier process must never switch us back to that odometry origin.
        if (session.empty() || session.size() < session_.size() ||
          (session.size() == session_.size() && session < session_)) {return;}
        if (session != session_) {
          if (!session_.empty()) {enterLost();}
          session_ = session;
          waiting_reset_ = false;
          session_start_ns_ = 0;
          odom_fault_ = true;
        }
        if (phase == "FAULT") {
          enterLost();
          waiting_reset_ = true;
          return;
        }
        if (waiting_reset_) {
          requestReset();
          return;
        }
        if (phase == "INITIALIZING") {
          odom_fault_ = true;
          return;
        }
        if (!session_start_ns_) {
          const double stamp = health.value("stamp").toDouble();
          if (!(stamp > 0 && stamp < 2147483648.)) {return;}
          session_start_ns_ = static_cast<int64_t>(stamp * 1e9);
          last_scan_ns_ = std::max(last_scan_ns_, session_start_ns_);
        }
        frontend_suspect_ = phase == "SUSPECT" || phase == "RECOVERING";
        if (lost_) {
          odom_fault_ = phase != "NORMAL";
          return;
        }
      }
      if (phase == "FAULT" || phase == "INITIALIZING") {
        odom_fault_ = true;
        if (tracking_valid_ || uwb_seed_ || phase == "FAULT") {
          if (graph_) {graph_->clear();}
          pairs_.clear();
          candidate_valid_ = needs_confirmation_ = uwb_seed_ = false;
          last_scan_ns_ = last_uwb_ns_ = anchor_ns_ = 0;
          scan_buffer_.clear();
          new_scan_available_ = false;
          transform_available_ = tracking_valid_ = false;
          manual_seed_pending_ = false;
          setPhase(params_.uwb_enabled && params_.auto_seed ? "WAIT_UWB" : "WAIT_INITIALPOSE");
        }
      } else if (phase == "NORMAL" || phase == "OBS_DEGRADED" ||
        phase == "SUSPECT" || phase == "RECOVERING")
      {
        odom_fault_ = false;
        if (tracking_valid_ && phase == "SUSPECT" && !needs_confirmation_) {
          needs_confirmation_ = true;
          setPhase("SUSPECT");
        }
      }
    });
  if (params_.uwb_enabled) {
    uwb_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      params_.uwb_topic, rclcpp::SensorDataQoS(),
      std::bind(&LocalizationNode::uwbCallback, this, std::placeholders::_1));
  }
  RCLCPP_INFO(
    get_logger(),
    "GICP ready: threads=%d, map(coarse/fine)=%zu/%zu, leaf=%.3f/%.3f m, input='%s'",
    params_.num_threads, coarse_map_.full_cloud->size(), fine_map_.full_cloud->size(),
    params_.map_coarse_leaf_size, params_.map_fine_leaf_size,
    params_.cloud_registered_topic.c_str());
}

LocalizationNode::~LocalizationNode()
{
  std::lock_guard<std::mutex> lock(modify_mutex_);
  if (modify_shared_memory_ && modify_shared_memory_->isAttached()) {
    modify_shared_memory_->detach();
  }
}

}  // namespace backend

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<backend::LocalizationNode>(rclcpp::NodeOptions{});
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("backend"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
