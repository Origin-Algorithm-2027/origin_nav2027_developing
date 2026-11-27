#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>
#include <chrono>
#include <functional>
#include <memory>
#include <string>

class FakeBaselink : public rclcpp::Node
{
public:
    FakeBaselink(const rclcpp::NodeOptions & options)
        : Node("fake_baselink", options)
    {
        this->declare_parameter("odom_frame_id", "odom");
        this->declare_parameter("base_link_frame_id", "base_link");
        this->declare_parameter("base_link_fake_frame_id", "base_link_fake");
        this->declare_parameter("cmd_vel_topic_name", "cmd_vel");
        this->declare_parameter("cmd_vel_after_topic_name", "cmd_vel_chassis");
        this->declare_parameter("forward_distance", 0.2);
        this->declare_parameter("cmd_vel_marker_topic_name", "cmd_vel_chassis_marker");
        this->declare_parameter("cmd_vel_marker_frame_id", "base_link");
        this->declare_parameter("cmd_vel_marker_scale", 2.0);

        this->get_parameter("odom_frame_id", odom_frame_id);
        this->get_parameter("base_link_frame_id", base_link_frame_id);
        this->get_parameter("base_link_fake_frame_id", base_link_fake_frame_id);
        this->get_parameter("cmd_vel_topic_name", cmd_vel_topic_name);
        this->get_parameter("cmd_vel_after_topic_name", cmd_vel_after_topic_name);
        this->get_parameter("forward_distance", forward_distance);
        this->get_parameter("cmd_vel_marker_topic_name", cmd_vel_marker_topic_name_);
        this->get_parameter("cmd_vel_marker_frame_id", cmd_vel_marker_frame_id_);
        this->get_parameter("cmd_vel_marker_scale", cmd_vel_marker_scale_);

        tf2_buffer = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf2_listener = std::make_unique<tf2_ros::TransformListener>(*tf2_buffer);
        tf2_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(this);

        cmd_vel_sub = this->create_subscription<geometry_msgs::msg::Twist>(
            cmd_vel_topic_name, 1,
            std::bind(&FakeBaselink::cmd_vel_callback, this, std::placeholders::_1));
        cmd_vel_after_pub = this->create_publisher<geometry_msgs::msg::Twist>(
            cmd_vel_after_topic_name, 10);
        cmd_vel_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            cmd_vel_marker_topic_name_, 10);
        pub_fake_timer = this->create_wall_timer(
            std::chrono::milliseconds(20), std::bind(&FakeBaselink::pub_fake_callback, this));
        init_base_link_fake();
    }

    void init_base_link_fake()
    {
        geometry_msgs::msg::TransformStamped odom_to_base_link, fake_trans;
        while (rclcpp::ok())
        {
            try
            {
                odom_to_base_link = tf2_buffer->lookupTransform(
                    odom_frame_id, base_link_frame_id, rclcpp::Time(0));
                break;
            }
            catch (...)
            {
                rclcpp::sleep_for(std::chrono::milliseconds(20));
            }
        }
        if (!rclcpp::ok()) return;
        fake_q = odom_to_base_link.transform.rotation;
        base_link_translation = odom_to_base_link.transform.translation;
        fake_trans.header.stamp = odom_to_base_link.header.stamp;
        fake_trans.header.frame_id = odom_frame_id;
        fake_trans.child_frame_id = base_link_fake_frame_id;
        fake_trans.transform.translation = base_link_translation;
        fake_trans.transform.rotation = fake_q;
        tf2_broadcaster->sendTransform(fake_trans);
        ready = true;
    }

    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr cmd_vel)
    {
        if (!ready) return;
        geometry_msgs::msg::TransformStamped odom_to_base_link;
        try
        {
            odom_to_base_link = tf2_buffer->lookupTransform(
                odom_frame_id, base_link_frame_id, rclcpp::Time(0));
        }
        catch (...)
        {
            return;
        }
        double base_link_angle = tf2::getYaw(odom_to_base_link.transform.rotation);
        double angle_diff = base_link_angle - tf2::getYaw(fake_q);
        geometry_msgs::msg::Twist cmd_vel_after;
        cmd_vel_after.angular.z = cmd_vel->angular.z;
        cmd_vel_after.linear.x = cmd_vel->linear.x * std::cos(angle_diff) + cmd_vel->linear.y * std::sin(angle_diff);
        cmd_vel_after.linear.y = -cmd_vel->linear.x * std::sin(angle_diff) + cmd_vel->linear.y * std::cos(angle_diff);
        cmd_vel_after_pub->publish(cmd_vel_after);
        publish_cmd_vel_marker(cmd_vel_after);
    }

    void publish_cmd_vel_marker(const geometry_msgs::msg::Twist & vel)
    {
        visualization_msgs::msg::MarkerArray marker_array;
        visualization_msgs::msg::Marker arrow;
        arrow.header.frame_id = cmd_vel_marker_frame_id_;
        arrow.header.stamp = this->now();
        arrow.ns = "cmd_vel_chassis";
        arrow.id = 0;
        arrow.type = visualization_msgs::msg::Marker::ARROW;
        arrow.action = visualization_msgs::msg::Marker::ADD;
        arrow.pose.orientation.w = 1.0;
        const double speed = std::hypot(vel.linear.x, vel.linear.y);
        if (!std::isfinite(speed) || speed < 1e-4 ||
            !std::isfinite(cmd_vel_marker_scale_) || cmd_vel_marker_scale_ <= 0.0)
        {
            arrow.action = visualization_msgs::msg::Marker::DELETE;
        }
        else
        {
            geometry_msgs::msg::Point p0, p1;
            p1.x = vel.linear.x * cmd_vel_marker_scale_;
            p1.y = vel.linear.y * cmd_vel_marker_scale_;
            arrow.points = {p0, p1};
            arrow.scale.x = 0.3;
            arrow.scale.y = 0.6;
            arrow.scale.z = 0.8;
            arrow.color.g = 1.0;
            arrow.color.a = 1.0;
            arrow.frame_locked = true;
            arrow.lifetime = rclcpp::Duration::from_seconds(0.5);
        }
        marker_array.markers.push_back(arrow);
        cmd_vel_marker_pub_->publish(marker_array);
    }

    void pub_fake_callback()
    {
        if (!ready) return;
        geometry_msgs::msg::TransformStamped fake_trans, odom_to_base_link;
        try
        {
            odom_to_base_link = tf2_buffer->lookupTransform(
                odom_frame_id, base_link_frame_id, rclcpp::Time(0));
            base_link_translation = odom_to_base_link.transform.translation;
        }
        catch (...) {}
        fake_trans.header.stamp = odom_to_base_link.header.stamp;
        fake_trans.header.frame_id = odom_frame_id;
        fake_trans.child_frame_id = base_link_fake_frame_id;
        fake_trans.transform.translation = base_link_translation;
        fake_trans.transform.rotation = fake_q;
        tf2_broadcaster->sendTransform(fake_trans);
    }

private:
    std::string odom_frame_id, base_link_frame_id, base_link_fake_frame_id;
    std::string cmd_vel_topic_name, cmd_vel_after_topic_name;
    std::string cmd_vel_marker_topic_name_, cmd_vel_marker_frame_id_;
    double cmd_vel_marker_scale_ = 2.0;
    bool ready = false;
    double forward_distance = 0.2;
    geometry_msgs::msg::Quaternion fake_q;
    geometry_msgs::msg::Vector3 base_link_translation;
    std::unique_ptr<tf2_ros::Buffer> tf2_buffer;
    std::unique_ptr<tf2_ros::TransformListener> tf2_listener;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf2_broadcaster;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_after_pub;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr cmd_vel_marker_pub_;
    rclcpp::TimerBase::SharedPtr pub_fake_timer;
};

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(FakeBaselink)