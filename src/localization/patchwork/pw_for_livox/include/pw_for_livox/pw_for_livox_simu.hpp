#ifndef PW_FOR_LIVOX_SIMU_HPP
#define PW_FOR_LIVOX_SIMU_HPP

#include <deque>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include <sensor_msgs/point_cloud2_iterator.hpp>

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

#include "builtin_interfaces/msg/time.hpp"

class CloudAccumulator : public rclcpp::Node {
public:
    CloudAccumulator() : Node("cloud_accumulator") {
        this->declare_parameter("accumulate_frames", 5);
        this->declare_parameter("lidar_frame", "");
        this->declare_parameter ("odom_frame", "");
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
        PointCloudT::Ptr current_pcl(new PointCloudT);
        current_pcl->width = msg->width;
        current_pcl->height = msg->height;
        current_pcl->is_dense = msg->is_dense;
        current_pcl->points.resize(msg->width * msg->height);
        current_pcl->header.frame_id = msg->header.frame_id;

        last_stamp = msg->header.stamp;

        sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");
        
        const float max_dist_sq = 40.0f * 40.0f;
        for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
            // 先把值取出来存为局部变量，确保安全且高效
            float tx = *iter_x;
            float ty = *iter_y;
            float tz = *iter_z;

            // 过滤 NaN
            if (std::isnan(tx) || std::isnan(ty) || std::isnan(tz)) continue;

            // 距离判定
            if ((tx * tx + ty * ty) < max_dist_sq) {
                pcl::PointXYZI pt;
                pt.x = tx;
                pt.y = ty;
                pt.z = tz;
                pt.intensity = 1.0f;
                current_pcl->points.push_back(pt); // 确保只在这里写入
            }
        }

        current_pcl->width = current_pcl->points.size();
        current_pcl->height = 1;
        current_pcl->is_dense = true;

        pcl_queue_.push_back(current_pcl);
        if (pcl_queue_.size() > (size_t)frame_count_) {
            pcl_queue_.pop_front();
        }
        publisher_->publish(combine_clouds());
    }

    sensor_msgs::msg::PointCloud2 combine_clouds() {
        PointCloudT::Ptr combined_pcl(new PointCloudT);

        for (const auto& cloud_ptr : pcl_queue_) {
            *combined_pcl += *cloud_ptr;
        }

        pcl::VoxelGrid<PointT> sor;
        sor.setInputCloud(combined_pcl);
        sor.setLeafSize(0.1f, 0.1f, 0.1f); 
        sor.filter(*combined_pcl);

        sensor_msgs::msg::PointCloud2 lidar_msg;
        pcl::toROSMsg(*combined_pcl, lidar_msg);
        lidar_msg.header.frame_id = lidar_frame;
        lidar_msg.header.stamp = last_stamp;

        return lidar_msg;
    }

    int frame_count_;
    std::string lidar_frame;
    std::string odom_frame;
    std::string lidar_topic;
    std::string output_topic;

    builtin_interfaces::msg::Time last_stamp;

    using PointT = pcl::PointXYZI;
    using PointCloudT = pcl::PointCloud<PointT>;

    std::deque<PointCloudT::Ptr> pcl_queue_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
    
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

#endif