#ifndef BUMPY_ESCAPE_ACTION_HPP
#define BUMPY_ESCAPE_ACTION_HPP

#include <string>
#include <memory>
#include <optional>

#include "nav2_msgs/action/back_up.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "rm_interfaces/msg/gimbal_region_cmd.hpp"
#include "std_msgs/msg/bool.hpp"

#include "behaviortree_cpp/bt_factory.h"
#include "nav2_behavior_tree/bt_action_node.hpp"

namespace nav2_behavior_tree
{

  /**
   * @brief
   * @note This is an Asynchronous (long-running) node which may return a RUNNING state while executing.
   *       It will re-initialize when halted.
   */
  class BumpyEscapeAction : public BtActionNode<nav2_msgs::action::BackUp>
  {
  public:
    BumpyEscapeAction(
        const std::string &xml_tag_name,
        const std::string &action_name,
        const BT::NodeConfiguration &conf);

    ~BumpyEscapeAction() override;

    void on_tick() override;
    void on_wait_for_result(
        std::shared_ptr<const nav2_msgs::action::BackUp::Feedback> feedback) override;
    BT::NodeStatus on_success() override;
    BT::NodeStatus on_aborted() override;
    BT::NodeStatus on_cancelled() override;

    static BT::PortsList providedPorts()
    {
      return providedBasicPorts(
          {
              BT::InputPort<double>("backup_dist", 0.15, "Distance to backup"),
              BT::InputPort<double>("backup_speed", 0.025, "Speed at which to backup"),
              BT::InputPort<double>("time_allowance", 10.0, "Allowed time for reversing"),
              BT::InputPort<double>("looking_radius", 0.5, "Planning radius in meters"),
              BT::InputPort<std::string>("map_frame", "  ", "map robot frame"),
              BT::InputPort<std::string>("robot_frame", "  ", "your robot frame"),
          });
    }

  private:
    std::optional<double> calculate_escape_angle(
        const rm_interfaces::msg::GimbalRegionCmd &in_region_angle,
        double looking_radius,
        const std::string &map_frame_name,
        const std::string &robot_frame_name);

    rclcpp::Subscription<rm_interfaces::msg::GimbalRegionCmd>::SharedPtr in_region_angle_sub_on;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rm_interfaces::msg::GimbalRegionCmd::SharedPtr in_region_angle_;
    std::mutex region_mutex_;
    double backup_dist_;
    double speed;
    double radius;
    double time_allowance;
    std::string robot_frame_;
    std::string map_frame_;

    rclcpp::CallbackGroup::SharedPtr callback_group_;
    rclcpp::executors::SingleThreadedExecutor callback_group_executor_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr in_escape_pub_;

    void publishInEscape(bool in_escape);

    // TODO: Add your private methods and variables here
  };

} // namespace nav2_behavior_tree

#endif // BUMPY_ESCAPE_ACTION_HPP
