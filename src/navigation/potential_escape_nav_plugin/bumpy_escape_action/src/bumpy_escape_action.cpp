// Copyright (c) 2026 Your Name
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <string>
#include <memory>

#include "rm_interfaces/msg/gimbal_region_cmd.hpp"
#include "bumpy_escape_action/bumpy_escape_action.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <tf2/utils.h>

namespace nav2_behavior_tree
{

void BumpyEscapeAction::publishInEscape(bool in_escape)
{
  if (!in_escape_pub_)
  {
    return;
  }

  std_msgs::msg::Bool msg;
  msg.data = in_escape;
  in_escape_pub_->publish(msg);
}


std::optional<double> BumpyEscapeAction::calculate_escape_angle(
  const rm_interfaces::msg::GimbalRegionCmd & in_region_angle,
  double looking_radius,
  const std::string & map_frame_name,
  const std::string & robot_frame_name)
{
  (void)looking_radius;
  
  if (!tf_buffer_)
  {
    RCLCPP_ERROR(node_->get_logger(), "TF buffer not initialized");
    return std::nullopt;
  }
  
  try
  {
    geometry_msgs::msg::TransformStamped transform = tf_buffer_->lookupTransform(
        map_frame_name, robot_frame_name, tf2::TimePointZero);

    tf2::Quaternion q_robot_to_map;
    tf2::fromMsg(transform.transform.rotation, q_robot_to_map);
    const double base_yaw = tf2::getYaw(q_robot_to_map);
    auto dir_yaw = in_region_angle.region_angle_in_map_frame;
    auto angle = dir_yaw - base_yaw;


    angle += M_PI;
    
    angle = std::fmod(angle + M_PI, 2 * M_PI);

    if (angle < 0)
    {
        angle += 2.0 * M_PI;
    }
    angle -= M_PI;
    auto escape_angle = angle ;
    RCLCPP_INFO(node_->get_logger(), "dir_yaw = %f ",dir_yaw );
    RCLCPP_INFO(node_->get_logger(), "base_yaw = %f ",base_yaw);
    RCLCPP_INFO(node_->get_logger(), "escape_angle = %f ",escape_angle);
    
    return escape_angle;

  }
  catch (const tf2::TransformException &e)
  {
    RCLCPP_ERROR(node_->get_logger(), "TF lookup failed: %s", e.what());
    return std::nullopt;

  }

}
BumpyEscapeAction::BumpyEscapeAction(
  const std::string & xml_tag_name,
  const std::string & action_name,
  const BT::NodeConfiguration & conf)
: BtActionNode<nav2_msgs::action::BackUp>(xml_tag_name, action_name, conf)
{

    RCLCPP_INFO(node_->get_logger(), "Initializing EscapeAction");
    in_escape_pub_ = node_->create_publisher<std_msgs::msg::Bool>("/in_escape", 10);
    publishInEscape(false);
    // 初始化TF相关
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    getInput("robot_frame", robot_frame_);
    getInput("map_frame", map_frame_);

    getInput("backup_dist", backup_dist_);
    getInput("backup_speed", speed);
    getInput("time_allowance", time_allowance);
    getInput("looking_radius", radius);

    callback_group_ = node_->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive,
        false);
    callback_group_executor_.add_callback_group(callback_group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions sub_option;
    sub_option.callback_group = callback_group_;

    in_region_angle_sub_on = node_->create_subscription<rm_interfaces::msg::GimbalRegionCmd>(
        "/serial/gimbal_region_cmd",
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile(),
        [this](const rm_interfaces::msg::GimbalRegionCmd::SharedPtr msg)
        {
          RCLCPP_INFO(node_->get_logger(), "Success: in_region_angle received");
          std::lock_guard<std::mutex> lock(region_mutex_);
          in_region_angle_ = msg;
        },
        sub_option);


    if (!in_region_angle_sub_on)
    {
      RCLCPP_ERROR(node_->get_logger(), "Failed to create in_region_angle subscription");
    }

    RCLCPP_INFO(node_->get_logger(), "Initializing BumpyEscapeAction");
}

BumpyEscapeAction::~BumpyEscapeAction()
{
  // TODO: Cleanup resources
  RCLCPP_INFO(node_->get_logger(), "Stopping BumpyEscapeAction");
  publishInEscape(false);
}

void BumpyEscapeAction::on_tick()
{
  // TODO: Implement your action logic here
  // This method is called each time the behavior tree ticks
  // Set up the goal message for the behavior server
  
  // Example structure:
  // 1. Get parameters from behavior tree inputs
  // 2. Set goal_.target, goal_.speed, goal_.time_allowance
  // 3. Call increment_recovery_count() if this is a recovery action
  callback_group_executor_.spin_some();

  // 我也不知道为舍么要这样写，不这样写第一次就收不到消息，来自2026/5/3日

  callback_group_executor_.spin_some();

  rm_interfaces::msg::GimbalRegionCmd::SharedPtr in_region_angle;
  {
    std::lock_guard<std::mutex> lock(region_mutex_);
    in_region_angle = in_region_angle_;
  }

  
  
  goal_.target.x =  -backup_dist_;  
  goal_.target.y = 0.0;


  if (!in_region_angle)
  {
    RCLCPP_INFO(node_->get_logger(), "Failed : No in_region_angle available , using backup direction");
  }
  else
  {
    // Calculate escape direction
    auto angle = this->calculate_escape_angle(*in_region_angle, radius, map_frame_,robot_frame_);
    if (!angle)
    {
      RCLCPP_INFO(node_->get_logger(), "Failed to calculate escape direction , using backup direction");
    }
    else
    {
      goal_.target.x = backup_dist_ * std::cos(*angle);
      goal_.target.y = backup_dist_ * std::sin(*angle);
    }
  }
  goal_.target.z = 0.0;
  goal_.speed = speed;

  goal_.time_allowance = rclcpp::Duration::from_seconds(time_allowance);

  RCLCPP_INFO(node_->get_logger(), "BumpyEscapeAction Publishing goal: x = %.2f, y = %.2f, z = %.2f",
              goal_.target.x, goal_.target.y, goal_.target.z);
  increment_recovery_count();
}

void BumpyEscapeAction::on_wait_for_result(
  std::shared_ptr<const nav2_msgs::action::BackUp::Feedback> feedback)
{
  (void)feedback;
  publishInEscape(true);
}

BT::NodeStatus BumpyEscapeAction::on_success()
{
  publishInEscape(false);
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus BumpyEscapeAction::on_aborted()
{
  publishInEscape(false);
  return BT::NodeStatus::FAILURE;
}

BT::NodeStatus BumpyEscapeAction::on_cancelled()
{
  publishInEscape(false);
  return BT::NodeStatus::SUCCESS;
}


}  // namespace nav2_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  BT::NodeBuilder builder =
    [](const std::string & name, const BT::NodeConfiguration & config) {
      return std::make_unique<nav2_behavior_tree::BumpyEscapeAction>(
        name, "bumpy_escape", config);
    };

  factory.registerBuilder<nav2_behavior_tree::BumpyEscapeAction>("BumpyEscape", builder);
}
