#ifndef BUMPY_ESCAPE_HPP
#define BUMPY_ESCAPE_HPP

#include <memory>
#include <string>
#include <chrono>
#include <utility>

#include "nav2_behaviors/timed_behavior.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"
#include "nav2_msgs/action/back_up.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_core/behavior.hpp"

namespace nav2_behaviors
{
  using BumpyEscapeAction = nav2_msgs::action::BackUp;
  using BumpyEscapeActionResult = BumpyEscapeAction::Result;
  // class BumpyEscape : public nav2_core::Behavior
  class BumpyEscape : public TimedBehavior<nav2_msgs::action::BackUp>
  {
  public:
    BumpyEscape() 
            : TimedBehavior<nav2_msgs::action::BackUp>(),
              feedback_(std::make_shared<typename nav2_msgs::action::BackUp::Feedback>()),
              command_x_(0.0),
              command_y_(0.0),
              command_speed(0.0)
              // simulate_ahead_time_(0.0)
      {
      }
    ~BumpyEscape() = default;

    ResultStatus onRun(const std::shared_ptr<const BumpyEscapeAction::Goal> command) override;
    ResultStatus onCycleUpdate() override;
    nav2_core::CostmapInfoType getResourceInfo() override
    {
      return nav2_core::CostmapInfoType::LOCAL;
    }

  protected:
    // void onConfigure() override                      for --isCollisionFree
    // {
    //   auto node = this->node_.lock();
    //   if (!node)
    //   {
    //     throw std::runtime_error{"Failed to lock node"};
    //   }

    //   nav2_util::declare_parameter_if_not_declared(
    //       node,
    //       "simulate_ahead_time", rclcpp::ParameterValue(2.0));
    //   node->get_parameter("simulate_ahead_time", simulate_ahead_time_);
    // }        

    typename nav2_msgs::action::BackUp::Feedback::SharedPtr feedback_;

    geometry_msgs::msg::PoseStamped initial_pose_;
    double command_x_;
    double command_y_;

    double command_speed;

    rclcpp::Duration command_time_allowance_{0, 0};
    rclcpp::Time end_time_;

    // double simulate_ahead_time_;

  // private:
  //   // TODO: Add your private methods and variables here

  //   std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
  //   rclcpp::Logger logger_{rclcpp::get_logger("BumpyEscape")};
  };

} // namespace nav2_behaviors

#endif // BUMPY_ESCAPE_HPP
