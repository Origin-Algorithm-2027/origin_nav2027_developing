/*
 * @LastEditors: Tonytpc ykq31415926@163.com
 * @Date: 2025-09-19 15:01:30
 * @LastEditTime: 2025-09-29 07:09:34
 * @FilePath: decide_shoot_and_pose.cpp
 */
#include "calculate_attack_pose_if_available/decide_shoot_and_pose.hpp"

DecideShootAndPose::DecideShootAndPose()
    : Node("decide_shot_and_pose")
{
    this->declare_parameter("base_link_frame_id", "aft_mapped");
    this->declare_parameter("chase_visualize", true);
    this->declare_parameter("our_color", "red");

    this->get_parameter("base_link_frame_id", base_link_frame_id);
    this->get_parameter("chase_visualize", chase_visualize);
    this->get_parameter("our_color", our_color);
    std::transform(our_color.begin(), our_color.end(), our_color.begin(), ::tolower);
    if (our_color != "red" && our_color != "blue")
    {
        RCLCPP_WARN(this->get_logger(), "Invalid our_color: %s, fallback to red", our_color.c_str());
        our_color = "red";
    }
    RCLCPP_INFO(this->get_logger(), "our_color: %s", our_color.c_str());

    tf2_buffer = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf2_listener = std::make_unique<tf2_ros::TransformListener>(*tf2_buffer);
    tf2_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(this);

    rclcpp::SubscriptionOptions sub_opts;
    callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    sub_opts.callback_group = callback_group_;

    client_get_region_ = this->create_client<region_behavior::srv::GetRegion>(
        "/region_behavior/get_region",
        rmw_qos_profile_services_default,
        callback_group_);
    gimbal_cmd_sub_ = this->create_subscription<rm_interfaces::msg::GimbalCmd>(
        "/serial/process_gimbal", rclcpp::SensorDataQoS(),
        std::bind(&DecideShootAndPose::gimbal_cmd_callback, this, std::placeholders::_1));
    gimbal_sub_ = this->create_subscription<rm_interfaces::msg::Gimbal>(
        "/serial/gimbal_status", rclcpp::SensorDataQoS(),
        std::bind(&DecideShootAndPose::gimbal_callback, this, std::placeholders::_1));
    lob_base_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "request_lob_base", rclcpp::QoS(rclcpp::KeepLast(10)),
        std::bind(&DecideShootAndPose::lob_base_callback, this, std::placeholders::_1),
        sub_opts);

    gimbal_cmd_pub_ = this->create_publisher<rm_interfaces::msg::GimbalCmd>(
        "/serial/process_gimbal_aft_inv", rclcpp::SensorDataQoS());
    lob_base_pub_ = this->create_publisher<std_msgs::msg::Bool>(
        "/serial/lob_base_status_req", rclcpp::QoS(rclcpp::KeepLast(10)));
    enemy_area_pub_ = this->create_publisher<std_msgs::msg::Bool>(
        "/tree/enemy_area", rclcpp::QoS(rclcpp::KeepLast(10)));
    send_enemy_area_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100), std::bind(&DecideShootAndPose::send_enemy_area, this));
    marker_array_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("enemy_markers", 10);
    has_auto_aim_start_time_ = this->now();
}

void DecideShootAndPose::inquire_enemy_status(geometry_msgs::msg::Point enemy_pos)
{
    if (!client_get_region_->wait_for_service(std::chrono::seconds(2)))
    {
        RCLCPP_WARN(this->get_logger(), "Service /get_region not available.");
        gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
        return;
    }
    auto request = std::make_shared<region_behavior::srv::GetRegion::Request>();
    std::vector<geometry_msgs::msg::Point> enemy_pos_vec;
    enemy_pos_vec.push_back(enemy_pos);
    request->locations = enemy_pos_vec;

    using ServiceResponseFuture =
        rclcpp::Client<region_behavior::srv::GetRegion>::SharedFuture;

    // 设 response == 3 为 自己是红方的时候敌人进入了特殊区域
    // 设 response == 4 为 自己是蓝方的时候敌人进入了特殊区域
    const int target_region_id = (our_color == "red") ? 3 : 4;
    auto response_callback = [this, target_region_id](ServiceResponseFuture future)
    {
        auto response = future.get();
        for (size_t i = 0; i < response->region_ids.size(); ++i)
        {
            if (response->region_ids[i] == target_region_id)
            {
                RCLCPP_INFO(this->get_logger(), "Enemy in special area");
                gimbal_cmd_msg_.pitch = 0.0;
                gimbal_cmd_msg_.big_yaw = 0.0;
                gimbal_cmd_msg_.small_yaw = 0.0;

                gimbal_cmd_msg_.fire_advice = false;
                enemy_area_msg.data = true;
                gimbal_cmd_pub_->publish(gimbal_cmd_msg_);

                return;
                // return response->region_ids[i];
            }
            else
            {
                gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
            }
        }
    };

    client_get_region_->async_send_request(request, response_callback);
}

void DecideShootAndPose::send_enemy_area()
{
    enemy_area_pub_->publish(enemy_area_msg);
}
void DecideShootAndPose::gimbal_cmd_callback(const rm_interfaces::msg::GimbalCmd::SharedPtr msg)
{
    enemy_area_msg.data = false;
    gimbal_cmd_msg_ = *msg;
    lob_base_status_msg_.data = false;

    // 没瞄到原样发出
    if (fabs(msg->pitch) < 1e-7 && fabs(msg->big_yaw) < 1e-7 && fabs(msg->small_yaw) < 1e-7)
    {
        // 当离开自瞄状态超过一定时间下，进入特殊逻辑
        if (this->now() - has_auto_aim_start_time_ > rclcpp::Duration(0.2, 0))
        {
            if (request_lob_base)
            {
                try
                {
                    geometry_msgs::msg::TransformStamped base_to_enemy_base =
                        tf2_buffer->lookupTransform("base_link", "enemy_base", rclcpp::Time(0));

                    const double enemy_base_x = base_to_enemy_base.transform.translation.x;
                    const double enemy_base_y = base_to_enemy_base.transform.translation.y;
                    const double enemy_base_yaw_in_base = (std::atan2(enemy_base_y, enemy_base_x) * 180.0 / M_PI) + 180.0;

                    lob_base_big_yaw = static_cast<double>(
                        normalize_angle(static_cast<float>(gimbal_msg_.big_yaw + enemy_base_yaw_in_base)));
                    gimbal_cmd_msg_.big_yaw = lob_base_big_yaw;
                    gimbal_cmd_msg_.pitch = 0.0;
                    gimbal_cmd_msg_.small_yaw = 0.0;
                    gimbal_cmd_msg_.fire_advice = false;
                    lob_base_status_msg_.data = true;
                }
                catch (const tf2::TransformException &ex)
                {
                    RCLCPP_WARN(this->get_logger(), "Could not transform %s to enemy_base: %s",
                                base_link_frame_id.c_str(), ex.what());
                }
            }
        }
        gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
        lob_base_pub_->publish(lob_base_status_msg_);

        return;
    }

    // 进入自瞄时间刻
    has_auto_aim_start_time_ = this->now();
    lob_base_pub_->publish(lob_base_status_msg_);

    // 全向感知原样输出
    if (msg->target_distance == 0)
    {
        gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
        return;
    }

    try
    {
        if (msg->target_distance > 0) // 主相机
        {
            geometry_msgs::msg::TransformStamped map_to_base = tf2_buffer->lookupTransform("map", base_link_frame_id, rclcpp::Time(0));
            robot_position_x = map_to_base.transform.translation.x;
            robot_position_y = map_to_base.transform.translation.y;

            float yaw_diff = -normalize_angle(gimbal_msg_.big_yaw - msg->big_yaw);
            RCLCPP_INFO(this->get_logger(), "%f", yaw_diff);
            // get enemy position
            geometry_msgs::msg::PointStamped enemy_pos_in_baselink;
            enemy_pos_in_baselink.header.frame_id = base_link_frame_id;
            enemy_pos_in_baselink.header.stamp = this->now();
            enemy_pos_in_baselink.point.x = msg->target_distance * cos(yaw_diff / 180.0 * M_PI) * cos(msg->pitch / 180.0 * M_PI);

            enemy_pos_in_baselink.point.y = msg->target_distance * sin(yaw_diff / 180.0 * M_PI) * cos(msg->pitch / 180.0 * M_PI);
            //

            enemy_pos_in_baselink.point.z = msg->target_distance * sin(msg->pitch / 180.0 * M_PI);
            /// sin(gimbal_cmd_msg_.pitch_diff / 180.0 * 3.14);
            geometry_msgs::msg::PointStamped enemy_pos_in_map;
            tf2::doTransform(enemy_pos_in_baselink, enemy_pos_in_map, map_to_base);
            inquire_enemy_status(enemy_pos_in_map.point);

            if (chase_visualize)
            {
                publish_enemy_marker(enemy_pos_in_map.point);
            }
        }
    }
    catch (const std::exception &ex)
    {
        RCLCPP_ERROR(this->get_logger(), "Could not transform enemy position: %s", ex.what());
    }
}

void DecideShootAndPose::gimbal_callback(const rm_interfaces::msg::Gimbal::SharedPtr msg)
{
    gimbal_msg_ = *msg;
}

void DecideShootAndPose::lob_base_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    request_lob_base = msg->data;
}
float DecideShootAndPose::normalize_angle(float angle)
{
    while (angle > 180.0)
        angle -= 2.0 * 180.0;
    while (angle < -180.0)
        angle += 2.0 * 180.0;
    return angle;
}

void DecideShootAndPose::publish_enemy_marker(
    const geometry_msgs::msg::Point &position)
{
    visualization_msgs::msg::MarkerArray marker_array;

    visualization_msgs::msg::Marker enemy_marker;
    enemy_marker.header.frame_id = "map";
    enemy_marker.header.stamp = this->now();
    enemy_marker.ns = "enemy";
    enemy_marker.id = 0;
    enemy_marker.type = visualization_msgs::msg::Marker::SPHERE;
    enemy_marker.action = visualization_msgs::msg::Marker::ADD;

    enemy_marker.pose.position = position;
    enemy_marker.pose.orientation.w = 1.0;

    enemy_marker.scale.x = 0.2;
    enemy_marker.scale.y = 0.2;
    enemy_marker.scale.z = 0.2;

    enemy_marker.color.r = 1.0;
    enemy_marker.color.g = 0.0;
    enemy_marker.color.b = 0.0;
    enemy_marker.color.a = 1.0;

    enemy_marker.lifetime = rclcpp::Duration::from_seconds(0.5);

    marker_array.markers.push_back(enemy_marker);

    marker_array_pub_->publish(marker_array);
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DecideShootAndPose>();

    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}