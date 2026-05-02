#include "force_recovery_bt/should_force_recovery.hpp"

#include <cmath>

#include "behaviortree_cpp/bt_factory.h"

namespace force_recovery_bt
{

ShouldForceRecovery::ShouldForceRecovery(
  const std::string & condition_name,
  const BT::NodeConfiguration & conf)
: BT::ConditionNode(condition_name, conf)
{
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive,
      false);
  callback_group_executor_.add_callback_group(callback_group_, node_->get_node_base_interface());
  rclcpp::SubscriptionOptions sub_option;
  sub_option.callback_group = callback_group_;

  region_sub_ = node_->create_subscription<std_msgs::msg::Int32>(
    "/region_int",
    rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
    [this](const std_msgs::msg::Int32::SharedPtr msg) {
      RCLCPP_INFO(node_->get_logger(),"ShouldForceRecovery???? : %d",msg->data);

      region_data_.store(msg->data);
      
    },
    sub_option);
  const std::string odom_topic_param = "force_recovery_odom_topic";
  std::string odom_topic = "/odom";
  if (!node_->has_parameter(odom_topic_param)) {
    node_->declare_parameter<std::string>(odom_topic_param, odom_topic);
  }
  node_->get_parameter(odom_topic_param, odom_topic);

  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    odom_topic,
    rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(),
    [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(pose_mutex_);
      current_x_ = msg->pose.pose.position.x;
      current_y_ = msg->pose.pose.position.y;
      has_pose_ = true;
    },
    sub_option);

  if (!(region_sub_ && odom_sub_))
  {
    RCLCPP_ERROR(node_->get_logger(), "Failed to create costmap subscription");
  }

  RCLCPP_INFO(node_->get_logger(), "Starting receive ");


  RCLCPP_INFO(
    node_->get_logger(),
    "ShouldForceRecovery BT node initialized, listening to [/region_int] and [%s]",
    odom_topic.c_str());
}


void ShouldForceRecovery::resetBaseline()
{
  std::lock_guard<std::mutex> lock(pose_mutex_);

  if (!has_pose_) {
    baseline_pose_set_ = false;
    return;
  }

  baseline_x_ = current_x_;
  baseline_y_ = current_y_;
  baseline_time_ = node_->now();
  baseline_pose_set_ = true;
   
}

BT::NodeStatus ShouldForceRecovery::tick()
{
  callback_group_executor_.spin_some();
  int region = region_data_.load();
  if (region != 1) {
    baseline_pose_set_ = false;
    return BT::NodeStatus::FAILURE;
  }

  double current_x = 0.0;
  double current_y = 0.0;
  {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (!has_pose_) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        2000,
        "ShouldForceRecovery waiting for odom pose message");
      return BT::NodeStatus::FAILURE;
    }
    current_x = current_x_;
    current_y = current_y_;
  }

  const auto now = node_->now();
  if (!baseline_pose_set_) {
    baseline_x_ = current_x;
    baseline_y_ = current_y;
    baseline_time_ = now;
    baseline_pose_set_ = true;
    return BT::NodeStatus::FAILURE;
  }

  const double moved_distance = std::hypot(current_x - baseline_x_, current_y - baseline_y_);
  const auto elapsed = now - baseline_time_;
  RCLCPP_INFO(node_->get_logger(),"ShouldForceRecovery : %2f",moved_distance);
  // Similar to SimpleProgressChecker: if enough movement is made, refresh baseline.
  if (moved_distance >= required_movement_radius_) {
    baseline_x_ = current_x;
    baseline_y_ = current_y;
    baseline_time_ = now;
    return BT::NodeStatus::FAILURE;
  }

  if (elapsed >= movement_time_allowance_) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      2000,
      "ShouldForceRecovery: moved %.3fm in %.2fs (< %.3fm), trigger recovery",
      moved_distance,
      elapsed.seconds(),
      required_movement_radius_);
    baseline_pose_set_ = false;
    return BT::NodeStatus::SUCCESS;
  }

  RCLCPP_DEBUG_THROTTLE(
    node_->get_logger(),
    *node_->get_clock(),
    2000,
    "ShouldForceRecovery waiting: moved=%.3fm elapsed=%.2fs threshold=%.3fm/%.2fs",
    moved_distance,
    elapsed.seconds(),
    required_movement_radius_,
    movement_time_allowance_.seconds());
  return BT::NodeStatus::FAILURE;
}

}  // namespace force_recovery_bt

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<force_recovery_bt::ShouldForceRecovery>(
    "ShouldForceRecovery");
}
