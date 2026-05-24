#include <cstddef>
#include <functional>
#include <string>

#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>

namespace livox_to_pointcloud2 {

class LivoxCustomDownsampleNode : public rclcpp::Node {
public:
  LivoxCustomDownsampleNode()
  : Node("livox_custom_downsample_node") {
    input_topic_ = declare_parameter<std::string>("input_topic", "/livox/lidar");
    output_topic_ = declare_parameter<std::string>("output_topic", "/livox/custom");
    downsample_step_ = declare_parameter<int>("downsample_step", 2);

    if (downsample_step_ < 1) {
      RCLCPP_WARN(get_logger(), "Invalid downsample_step=%d, force to 1", downsample_step_);
      downsample_step_ = 1;
    }

    publisher_ = create_publisher<livox_ros_driver2::msg::CustomMsg>(
      output_topic_,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable());

    subscription_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
      input_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&LivoxCustomDownsampleNode::pointCloudCallback, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "Livox downsample node started. input=%s output=%s step=%d",
      input_topic_.c_str(),
      output_topic_.c_str(),
      downsample_step_);
  }

private:
  void pointCloudCallback(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg) {
    livox_ros_driver2::msg::CustomMsg out_msg;
    out_msg.header = msg->header;
    out_msg.timebase = msg->timebase;
    out_msg.lidar_id = msg->lidar_id;
    out_msg.rsvd = msg->rsvd;

    const std::size_t step = static_cast<std::size_t>(downsample_step_);
    const std::size_t point_size = msg->points.size();

    if (step == 1 || point_size == 0U) {
      out_msg.points = msg->points;
    } else {
      out_msg.points.reserve((point_size + step - 1U) / step);
      for (std::size_t i = 0; i < point_size; i += step) {
        out_msg.points.push_back(msg->points[i]);
      }
    }

    out_msg.point_num = static_cast<uint32_t>(out_msg.points.size());
    publisher_->publish(out_msg);
  }

  std::string input_topic_;
  std::string output_topic_;
  int downsample_step_ = 1;

  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr subscription_;
  rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr publisher_;
};

}  // namespace livox_to_pointcloud2

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<livox_to_pointcloud2::LivoxCustomDownsampleNode>());
  rclcpp::shutdown();
  return 0;
}
