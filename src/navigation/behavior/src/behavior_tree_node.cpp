#include <chrono>
#include <memory>
#include <string>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"

#include "behavior/action.h"
#include "behavior/condition.h"

namespace behavior
{

class BehaviorTreeNode : public rclcpp::Node
{
public:
  BehaviorTreeNode()
  : Node("behavior_tree_node"),
    blackboard_(BT::Blackboard::create())
  {
    const auto package_share = ament_index_cpp::get_package_share_directory("behavior");
    const auto default_xml = package_share + "/xml/escape.xml";

    declare_parameter<std::string>("bt_xml_path", default_xml);
    const auto xml_path = get_parameter("bt_xml_path").as_string();

    factory_.registerNodeType<behavior::InRegionCondition>("InRegion");
    factory_.registerNodeType<behavior::EscapeAction>("Escape");
    factory_.registerNodeType<behavior::AlwaysSuccessAction>("AlwaysSuccess");

    blackboard_->set<int>("region_int", -1);
    blackboard_->set<int>("data", -1);

    tree_ = factory_.createTreeFromFile(xml_path, blackboard_);

    region_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/region_int", rclcpp::QoS(10),
      [this](const std_msgs::msg::Int32::SharedPtr msg)
      {
        blackboard_->set<int>("region_int", msg->data);
        blackboard_->set<int>("data", msg->data);
      });

    tick_timer_ = create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&BehaviorTreeNode::tickTree, this));

    RCLCPP_INFO(get_logger(), "Behavior tree loaded from: %s", xml_path.c_str());
  }

private:
  void tickTree()
  {
    const auto status = tree_.tickOnce();
    if (status == BT::NodeStatus::FAILURE) {
      RCLCPP_DEBUG(get_logger(), "BT root returned FAILURE");
    }
  }

  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr blackboard_;
  BT::Tree tree_;

  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr region_sub_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
};

}  // namespace behavior

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<behavior::BehaviorTreeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
