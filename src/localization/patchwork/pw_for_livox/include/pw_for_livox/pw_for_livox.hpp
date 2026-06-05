#ifndef PW_FOR_LIVOX_HPP
#define PW_FOR_LIVOX_HPP

#include <deque>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>                            
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/conditional_removal.h>

#include <pcl/common/transforms.h>
#include <pcl_ros/transforms.hpp>

class CloudAccumulator : public rclcpp::Node {
public:
    CloudAccumulator() : Node("cloud_accumulator") {
        this->declare_parameter("lidar_frame", "");
        this->declare_parameter("odom_frame", "");
        this->declare_parameter("lidar_topic", "");
        this->declare_parameter("output_topic", "");

        this->get_parameter("lidar_frame", lidar_frame);
        this->get_parameter("odom_frame", odom_frame);
        this->get_parameter("lidar_topic", lidar_topic);
        this->get_parameter("output_topic", output_topic);
        rclcpp::QoS qos(rclcpp::KeepLast(5));
        qos.reliable();
        qos.durability_volatile();
        // subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        //     lidar_topic, rclcpp::SensorDataQoS(), std::bind(&CloudAccumulator::topic_callback, this, std::placeholders::_1));
        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            lidar_topic, rclcpp::SensorDataQoS(), std::bind(&CloudAccumulator::topic_callback, this, std::placeholders::_1));
            // lidar_topic, rclcpp::SensorDataQoS(), std::bind(&CloudAccumulator::topic_callback, this, std::placeholders::_1));
        
        publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(output_topic, rclcpp::SensorDataQoS());
        
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    }

private:
    void topic_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        sensor_msgs::msg::PointCloud2 lidar_msg;
        geometry_msgs::msg::TransformStamped tf_stamped;

        try {
            tf_stamped = tf_buffer_->lookupTransform(
                lidar_frame, 
                odom_frame, 
                msg->header.stamp
            );

            tf2::doTransform(*msg, lidar_msg, tf_stamped);
        } catch (const tf2::TransformException &ex) {
            RCLCPP_WARN(this->get_logger(), "Could not transform: %s", ex.what());
        }

        lidar_msg.header.frame_id = lidar_frame;
        lidar_msg.header.stamp = msg->header.stamp;

        publisher_->publish(lidar_msg);
    }

    int frame_count_;
    std::string lidar_frame;
    std::string odom_frame;
    std::string lidar_topic;
    std::string output_topic;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
    
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

#endif