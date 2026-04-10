#include <chrono>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"

class CmdVelSpeedTestNode : public rclcpp::Node
{
public:
  CmdVelSpeedTestNode()
  : Node("cmd_vel_speed_test")
  {
    this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    this->declare_parameter<double>("publish_hz", 10.0);
    this->declare_parameter<double>("linear_x", 0.3);
    this->declare_parameter<double>("linear_y", 0.0);
    this->declare_parameter<double>("angular_z", 0.0);

    cmd_vel_topic_ = this->get_parameter("cmd_vel_topic").as_string();
    publish_hz_ = this->get_parameter("publish_hz").as_double();
    linear_x_ = this->get_parameter("linear_x").as_double();
    linear_y_ = this->get_parameter("linear_y").as_double();
    angular_z_ = this->get_parameter("angular_z").as_double();

    if (publish_hz_ <= 0.0) {
      RCLCPP_WARN(this->get_logger(), "publish_hz <= 0.0, fallback to 10.0");
      publish_hz_ = 10.0;
    }

    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);

    const auto timer_period = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(1.0 / publish_hz_));
    timer_ = this->create_wall_timer(
      timer_period,
      std::bind(&CmdVelSpeedTestNode::publishCmdVel, this));

    RCLCPP_INFO(
      this->get_logger(),
      "cmd_vel speed test started: topic=%s hz=%.2f x=%.3f y=%.3f wz=%.3f",
      cmd_vel_topic_.c_str(),
      publish_hz_,
      linear_x_,
      linear_y_,
      angular_z_);
  }

private:
  void publishCmdVel()
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = linear_x_;
    msg.linear.y = linear_y_;
    msg.angular.z = angular_z_;
    publisher_->publish(msg);
  }

  std::string cmd_vel_topic_;
  double publish_hz_{10.0};
  double linear_x_{0.0};
  double linear_y_{0.0};
  double angular_z_{0.0};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CmdVelSpeedTestNode>());
  rclcpp::shutdown();
  return 0;
}
