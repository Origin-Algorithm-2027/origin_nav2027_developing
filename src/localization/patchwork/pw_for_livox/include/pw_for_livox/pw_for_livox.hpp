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

#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>
#include <pcl_ros/transforms.hpp>

class CloudAccumulator : public rclcpp::Node {
public:
    CloudAccumulator() : Node("cloud_accumulator") {
        this->declare_parameter("accumulate_frames", 5);
        this->declare_parameter("lidar_frame", "");
        this->declare_parameter("odom_frame", "");
        this->declare_parameter("lidar_topic", "");
        this->declare_parameter("output_topic", "");

        this->get_parameter("accumulate_frames", frame_count_);
        this->get_parameter("lidar_frame", lidar_frame);
        this->get_parameter("odom_frame", odom_frame);
        this->get_parameter("lidar_topic", lidar_topic);
        this->get_parameter("output_topic", output_topic);

        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            lidar_topic, 10, std::bind(&CloudAccumulator::topic_callback, this, std::placeholders::_1));
        
        publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(output_topic, 10);
        
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    }

private:
    void topic_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        pcl::PointCloud<pcl::PointXYZI>::Ptr current_pcl(new pcl::PointCloud<pcl::PointXYZI>);
        pcl::fromROSMsg(*msg, *current_pcl);

        pcl_queue_.push_back(current_pcl);
        if (pcl_queue_.size() > (size_t)frame_count_) {
            pcl_queue_.pop_front();
        }
        publisher_->publish(combine_clouds());
    }

    sensor_msgs::msg::PointCloud2 combine_clouds() {
        pcl::PointCloud<pcl::PointXYZI>::Ptr combined_pcl(new pcl::PointCloud<pcl::PointXYZI>);

        for (const auto& cloud_ptr : pcl_queue_) {
            *combined_pcl += *cloud_ptr;
        }

        pcl::VoxelGrid<pcl::PointXYZI> sor;
        sor.setInputCloud(combined_pcl);
        sor.setLeafSize(0.05f, 0.05f, 0.05f); 
        sor.filter(*combined_pcl);

        sensor_msgs::msg::PointCloud2 odom_msg;
        sensor_msgs::msg::PointCloud2 lidar_msg;
        pcl::toROSMsg(*combined_pcl, odom_msg);
        odom_msg.header.frame_id = odom_frame;
        odom_msg.header.stamp = this->get_clock()->now();

        try {
            auto transform_stamped = tf_buffer_->lookupTransform(
                lidar_frame, 
                odom_frame, 
                tf2::TimePointZero
            );

            tf2::doTransform(odom_msg, lidar_msg, transform_stamped);
        } catch (const tf2::TransformException &ex) {
            RCLCPP_WARN(this->get_logger(), "Could not transform: %s", ex.what());
        }
        lidar_msg.header.frame_id = lidar_frame;
        lidar_msg.header.stamp = this->get_clock()->now();
        
        return lidar_msg;
    }

    int frame_count_;
    std::string lidar_frame;
    std::string odom_frame;
    std::string lidar_topic;
    std::string output_topic;

    using PointT = pcl::PointXYZI;
    using PointCloudT = pcl::PointCloud<PointT>;

    std::deque<PointCloudT::Ptr> pcl_queue_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
    
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};