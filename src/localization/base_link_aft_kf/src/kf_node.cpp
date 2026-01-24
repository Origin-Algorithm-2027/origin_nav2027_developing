#include "base_link_aft_kf/kf_node.hpp"

#include <deque>
#include <mutex>

// 通过 TF 直接获取 odom->base_link（替代订阅 /odom 的 odomCallback）
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <builtin_interfaces/msg/time.hpp>

// 说明：你的问题是“高转速时卡尔曼不收敛、方向振荡”，并且 odom 是滞后的。
// 该节点原来在收到 odom 时直接 update()，等价于用“过去的观测”去纠正“当前的状态”，
// 在高角速度时会形成典型的相位滞后振荡。
//
// 解决思路：
// 1) 用 odom 的 header.stamp 作为观测时间；
// 2) 在 IMU 预测时缓存一段时间内的滤波器快照；
// 3) odom 到来时回滚到对应时间点做 update，然后用缓存 IMU 重新前推到当前时刻。
namespace
{
struct ImuHistoryEntry
{
  rclcpp::Time stamp;
  Eigen::Vector3d gyro{Eigen::Vector3d::Zero()};
  double dt{0.0};
  RPYKalmanFilter kf;  // 该 stamp 时刻(完成 predict 后)的滤波器快照
};

std::deque<ImuHistoryEntry> g_imu_hist;
std::mutex g_kf_mutex;

constexpr double kHistorySec = 2.0;     // 缓存 2s IMU 足够覆盖一般的 odom 处理延迟
constexpr double kMaxImuDtSec = 0.2;    // IMU 时间间隔异常则认为时间轴断裂

// TF: 直接查询 odom->base_link（替代订阅 /odom）
std::shared_ptr<tf2_ros::Buffer> tf2_buffer;
std::shared_ptr<tf2_ros::TransformListener> tf2_listener;

// 避免“同一帧 TF”被重复 update()（否则会反复用相同观测收缩协方差）
builtin_interfaces::msg::Time g_last_tf_stamp{};
bool g_has_tf_meas{false};

// 你要 lookup 的两个 frame（保持你给的变量名）
std::string odom_frame_id{"odom"};
std::string base_link_frame_id{"base_link"};
}  // namespace

RPYKFNode::RPYKFNode()
    : Node("base_link_aft_kf")
{
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/livox/imu_192_168_1_160", 200,
      std::bind(&RPYKFNode::imuCallback, this, std::placeholders::_1));

  // ===== 不再订阅 /odom（按你的要求改为 TF lookupTransform） =====
  // odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
  //     "/odom", 10,
  //     std::bind(&RPYKFNode::odomCallback, this, std::placeholders::_1));

  // TF Buffer + Listener
  tf2_buffer = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf2_listener = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer);

  // 允许用参数覆盖 frame 名（可选，不用也行）
  try { this->declare_parameter<std::string>("odom_frame_id", odom_frame_id); } catch (...) {}
  try { this->declare_parameter<std::string>("base_link_frame_id", base_link_frame_id); } catch (...) {}
  this->get_parameter("odom_frame_id", odom_frame_id);
  this->get_parameter("base_link_frame_id", base_link_frame_id);

  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

  // 注意：直接用 now() 初始化在回放 bag 或 use_sim_time 时可能与 IMU stamp 不一致。
  // 在 imuCallback 内会对 dt 做保护，并在需要时重置。
  last_imu_time_ = now();
}

void RPYKFNode::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(g_kf_mutex);

  const rclcpp::Time current_time(msg->header.stamp);
  const double dt = (current_time - last_imu_time_).seconds();

  // dt 保护：
  // - dt<=0：时间戳乱序或首帧
  // - dt 过大：认为有断帧/时间源切换，避免一次性积分导致姿态爆炸
  if (!(dt > 0.0) || dt > kMaxImuDtSec)
  {
    last_imu_time_ = current_time;
    g_imu_hist.clear();
    return;
  }
  last_imu_time_ = current_time;

  const Eigen::Vector3d gyro(
      msg->angular_velocity.x,
      msg->angular_velocity.y,
      msg->angular_velocity.z);

  // 1) 预测
  kf_.predict(gyro, dt);

  // 2) 存历史（用于 odom 延迟补偿）
  ImuHistoryEntry e;
  e.stamp = current_time;
  e.gyro = gyro;
  e.dt = dt;
  e.kf = kf_;
  g_imu_hist.push_back(e);

  // 3) 裁剪历史
  while (!g_imu_hist.empty() && (current_time - g_imu_hist.front().stamp).seconds() > kHistorySec)
  {
    g_imu_hist.pop_front();
  }

  // 4) ===== 用 TF 读取 odom->base_link（替代 odomCallback） =====
  //    按你要求的写法：try { lookupTransform(...) } catch(...) {}
  geometry_msgs::msg::TransformStamped odom_to_base_link;
  try
  {
    odom_to_base_link = tf2_buffer->lookupTransform(odom_frame_id, base_link_frame_id, rclcpp::Time(0));
  }
  catch (...)
  {
    // TF 暂不可用：仅做 IMU 预测并发布（如果已经拿到过位姿则继续发布）
    publishTF(current_time);
    return;
  }

  // ===== XYZ 直接来自 TF（等价于 odom 的 position） =====
  position_xyz_.x() = odom_to_base_link.transform.translation.x;
  position_xyz_.y() = odom_to_base_link.transform.translation.y;
  position_xyz_.z() = odom_to_base_link.transform.translation.z;
  has_odom_ = true;

  // ===== 姿态观测来自 TF（等价于 odom 的 orientation） =====
  const bool is_new_meas =
      (!g_has_tf_meas) ||
      (odom_to_base_link.header.stamp.sec != g_last_tf_stamp.sec) ||
      (odom_to_base_link.header.stamp.nanosec != g_last_tf_stamp.nanosec);

  if (is_new_meas)
  {
    g_has_tf_meas = true;
    g_last_tf_stamp = odom_to_base_link.header.stamp;

    tf2::Quaternion q_meas(
      odom_to_base_link.transform.rotation.x,
      odom_to_base_link.transform.rotation.y,
      odom_to_base_link.transform.rotation.z,
      odom_to_base_link.transform.rotation.w);

    double r, p, y;
    tf2::Matrix3x3(q_meas).getRPY(r, p, y);

    const Eigen::Vector3d rpy_meas(r, p, y);
    const rclcpp::Time t_meas(odom_to_base_link.header.stamp);

    // --- 以下保持你原来的“延迟补偿 update”思路：回滚->update->重放 IMU ---
    if (g_imu_hist.empty())
    {
      kf_.update(rpy_meas);
    }
    else if (t_meas >= g_imu_hist.back().stamp)
    {
      // 观测时间在最新 IMU 之后（时间源不一致时可能出现）：直接在当前更新
      kf_.update(rpy_meas);
      g_imu_hist.back().kf = kf_;
    }
    else
    {
      // 找到历史中 stamp <= t_meas 的最后一个条目（回滚到该时刻）
      int idx = -1;
      for (int i = static_cast<int>(g_imu_hist.size()) - 1; i >= 0; --i)
      {
        if (g_imu_hist[static_cast<size_t>(i)].stamp <= t_meas)
        {
          idx = i;
          break;
        }
      }

      // 太旧：观测时间早于缓存窗口，丢弃（否则会强行拉回很久以前的姿态）
      if (idx >= 0)
      {
        // 1) 回滚
        kf_ = g_imu_hist[static_cast<size_t>(idx)].kf;

        // 2) 在“正确的时间点”做更新
        kf_.update(rpy_meas);
        g_imu_hist[static_cast<size_t>(idx)].kf = kf_;

        // 3) 重新前推到当前
        for (size_t j = static_cast<size_t>(idx) + 1; j < g_imu_hist.size(); ++j)
        {
          kf_.predict(g_imu_hist[j].gyro, g_imu_hist[j].dt);
          g_imu_hist[j].kf = kf_;
        }
      }
    }
  }

  publishTF(current_time);
}

void RPYKFNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(g_kf_mutex);

  // 兼容保留：当前版本已改为 TF lookupTransform，不再订阅 /odom，
  // 因此该回调默认不会被触发。

  // 1. 提取位置
  position_xyz_.x() = msg->pose.pose.position.x;
  position_xyz_.y() = msg->pose.pose.position.y;
  position_xyz_.z() = msg->pose.pose.position.z;
  has_odom_ = true;

  // 2. 提取姿态（用于 KF 更新）
  tf2::Quaternion q(
    msg->pose.pose.orientation.x,
    msg->pose.pose.orientation.y,
    msg->pose.pose.orientation.z,
    msg->pose.pose.orientation.w
  );

  double r, p, y;
  tf2::Matrix3x3(q).getRPY(r, p, y);

  const Eigen::Vector3d rpy_meas(r, p, y);
  const rclcpp::Time t_meas(msg->header.stamp);

  // 若没有 IMU 历史，就只能直接更新（可能仍有轻微滞后，但不会崩）
  if (g_imu_hist.empty())
  {
    kf_.update(rpy_meas);
    return;
  }

  // 若观测时间戳odometry_path在最新 IMU 之后（时间源不一致时可能出现），直接在当前更新
  if (t_meas >= g_imu_hist.back().stamp)
  {
    kf_.update(rpy_meas);
    g_imu_hist.back().kf = kf_;
    return;
  }

  // 找到历史中 stamp <= t_meas 的最后一个条目（回滚到该时刻）
  int idx = -1;
  for (int i = static_cast<int>(g_imu_hist.size()) - 1; i >= 0; --i)
  {
    if (g_imu_hist[static_cast<size_t>(i)].stamp <= t_meas)
    {
      idx = i;
      break;
    }
  }

  // 太旧：观测时间早于缓存窗口，丢弃（否则会强行拉回很久以前的姿态）
  if (idx < 0)
  {
    return;
  }

  // 1) 回滚
  kf_ = g_imu_hist[static_cast<size_t>(idx)].kf;

  // 2) 在“正确的时间点”做更新
  kf_.update(rpy_meas);
  g_imu_hist[static_cast<size_t>(idx)].kf = kf_;

  // 3) 重新前推到当前
  for (size_t j = static_cast<size_t>(idx) + 1; j < g_imu_hist.size(); ++j)
  {
    kf_.predict(g_imu_hist[j].gyro, g_imu_hist[j].dt);
    g_imu_hist[j].kf = kf_;
  }
}

void RPYKFNode::publishTF(const rclcpp::Time& stamp)
{
  if (!has_odom_) return;

  Eigen::Vector3d rpy = kf_.getRPY();
  tf2::Quaternion q;
  q.setRPY(rpy.x(), rpy.y(), rpy.z());

  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = stamp;
  tf.header.frame_id = odom_frame_id;
  tf.child_frame_id = "base_link_kf";

  // ===== XYZ 来自里程计 =====
  tf.transform.translation.x = position_xyz_.x();
  tf.transform.translation.y = position_xyz_.y();
  tf.transform.translation.z = position_xyz_.z();

  // ===== 姿态来自 KF =====
  tf.transform.rotation.x = q.x();
  tf.transform.rotation.y = q.y();
  tf.transform.rotation.z = q.z();
  tf.transform.rotation.w = q.w();

  tf_broadcaster_->sendTransform(tf);
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RPYKFNode>());
  rclcpp::shutdown();
  return 0;
}