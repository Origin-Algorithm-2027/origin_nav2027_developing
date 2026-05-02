#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>

#include "behaviortree_cpp/condition_node.h"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"

namespace force_recovery_bt
{

class ShouldForceRecovery : public BT::ConditionNode
{
public:
  ShouldForceRecovery(
    const std::string & condition_name,
    const BT::NodeConfiguration & conf);

  ShouldForceRecovery() = delete;

  BT::NodeStatus tick() override;
  void resetBaseline();


  static BT::PortsList providedPorts() {return {};}

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr region_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_group_executor_;

  std::atomic_int region_data_{-1};

  std::mutex pose_mutex_;
  bool has_pose_{false};
  double current_x_{0.0};
  double current_y_{0.0};

  bool baseline_pose_set_{false};
  double baseline_x_{0.0};
  double baseline_y_{0.0};
  rclcpp::Time baseline_time_;

  double required_movement_radius_{0.5};
  rclcpp::Duration movement_time_allowance_{rclcpp::Duration::from_seconds(5.0)};
};

}  // namespace force_recovery_bt
