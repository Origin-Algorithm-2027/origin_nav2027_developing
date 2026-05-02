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

#include "bumpy_escape/bumpy_escape.hpp"

namespace nav2_behaviors
{

  ResultStatus BumpyEscape::onRun(const std::shared_ptr<const BumpyEscapeAction::Goal> command)
  {
    if (command->target.z != 0.0)
    {
      RCLCPP_INFO(
          logger_,
          "Backing Z not supported, will only move in X and Y.");
      return ResultStatus{Status::FAILED, BumpyEscapeActionResult::INVALID_INPUT};
    }

    // Silently ensure that both the speed and direction are negative.
    command_x_ = command->target.x;
    command_y_ = command->target.y;

    command_speed = std::fabs(command->speed);

    command_time_allowance_ = command->time_allowance;

    end_time_ = this->clock_->now() + command_time_allowance_;

    if (!nav2_util::getCurrentPose(
            initial_pose_, *tf_, global_frame_, robot_base_frame_,
            transform_tolerance_))
    {
      RCLCPP_ERROR(logger_, "Initial robot pose is not available.");
      return ResultStatus{Status::FAILED, BumpyEscapeActionResult::TF_ERROR};
    }

    return ResultStatus{Status::SUCCEEDED, BumpyEscapeActionResult::NONE};
  }


  ResultStatus BumpyEscape::onCycleUpdate()
  {

    rclcpp::Duration time_remaining = end_time_ - this->clock_->now();
    if (time_remaining.seconds() < 0.0 && command_time_allowance_.seconds() > 0.0)
    {
      this->stopRobot();
      RCLCPP_WARN(
          logger_,
          "Exceeded time allowance before reaching the DriveOnHeading goal - Exiting DriveOnHeading");
      return ResultStatus{Status::FAILED, BumpyEscapeActionResult::TIMEOUT};
    }

    geometry_msgs::msg::PoseStamped current_pose;
    if (!nav2_util::getCurrentPose(
            current_pose, *this->tf_, this->global_frame_, this->robot_base_frame_,
            this->transform_tolerance_))
    {
      RCLCPP_ERROR(logger_, "Current robot pose is not available.");
      return ResultStatus{Status::FAILED, BumpyEscapeActionResult::TF_ERROR};
    }

    double diff_x = initial_pose_.pose.position.x - current_pose.pose.position.x;
    double diff_y = initial_pose_.pose.position.y - current_pose.pose.position.y;
    double distance = hypot(diff_x, diff_y);

    feedback_->distance_traveled = distance;
    this->action_server_->publish_feedback(feedback_);

    auto cmd_vel_stamped = std::make_unique<geometry_msgs::msg::TwistStamped>();
    cmd_vel_stamped->header.stamp = rclcpp::Clock().now();
    cmd_vel_stamped->header.frame_id = this->robot_base_frame_;       
    cmd_vel_stamped->twist.angular.z = 0.0;
    double dist = hypot(std::fabs(command_x_), std::fabs(command_y_));
    cmd_vel_stamped->twist.linear.x = command_speed / dist * std::fabs(command_x_) * (command_x_ > 0 ? 1.0 : -1.0);
    cmd_vel_stamped->twist.linear.y = command_speed / dist * std::fabs(command_y_) * (command_y_ > 0 ? 1.0 : -1.0);

    RCLCPP_INFO(logger_, "Publishing goal: vx = %.2f, vy = %.2f, x = %.2f, y = %.2f",
                cmd_vel_stamped->twist.linear.x, cmd_vel_stamped->twist.linear.y, command_x_, command_y_);


    this->vel_pub_->publish(std::move(cmd_vel_stamped));          //vel_pub_在 TimedBehavior基类 中定义


    if (distance >= hypot(std::fabs(command_x_), std::fabs(command_y_)))
    {
      this->stopRobot();
      return ResultStatus{Status::SUCCEEDED, BumpyEscapeActionResult::NONE};
    }


    return ResultStatus{Status::RUNNING, BumpyEscapeActionResult::NONE};
  }
}

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_behaviors::BumpyEscape, nav2_core::Behavior)