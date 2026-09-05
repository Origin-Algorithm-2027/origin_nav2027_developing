#ifndef SMALL_GICP_LOCALIZATION__SMALL_GICP_LOCALIZATION_HPP_
#define SMALL_GICP_LOCALIZATION__SMALL_GICP_LOCALIZATION_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <small_gicp/ann/kdtree_omp.hpp>
#include <small_gicp/pcl/pcl_point.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <atomic>
#include <array>
#include <cstddef>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

class QSharedMemory;

namespace small_gicp_localization
{

class SmallGicpLocalization : public rclcpp::Node
{
public:
  explicit SmallGicpLocalization(const rclcpp::NodeOptions & options);
  ~SmallGicpLocalization() override;

private:
  using InputCloud = pcl::PointCloud<pcl::PointXYZI>;
  using CovCloud = pcl::PointCloud<pcl::PointCovariance>;
  using CovTree = small_gicp::KdTree<CovCloud>;

  struct Parameters
  {
    int num_threads{4};
    int num_neighbors{20};
    int accumulation_frames{1};
    int min_source_points{100};
    int min_target_points{500};
    int coarse_max_iterations{20};
    int fine_max_iterations{15};
    int final_refine_iterations{3};
    int coarse_every_n{10};
    int yaw_search_top_k{3};
    int yaw_search_max_iterations{8};
    int max_raw_source_points{0};

    double map_coarse_leaf_size{0.50};
    double map_fine_leaf_size{0.20};
    double source_coarse_leaf_size{0.50};
    double source_fine_leaf_size{0.20};
    double coarse_max_correspondence_distance{2.0};
    double fine_max_correspondence_distance{0.50};
    double rotation_epsilon_deg{0.05};
    double translation_epsilon{5e-4};
    double robust_kernel_width{1.0};
    double min_scan_range{0.50};
    double max_scan_range{50.0};
    double scan_min_z{-2.0};
    double scan_max_z{3.0};
    double map_min_z{-2.0};
    double map_max_z{3.0};
    double local_map_radius{25.0};
    double local_map_z_half_extent{5.0};
    double local_map_recenter_distance{5.0};
    double min_inlier_ratio{0.25};
    double max_fitness_rmse{0.30};
    double max_tracking_translation_correction{2.0};
    double max_tracking_rotation_correction_deg{30.0};
    double max_initial_translation_correction{10.0};
    double max_initial_rotation_correction_deg{180.0};
    double max_hessian_condition{0.0};
    double yaw_search_range_deg{30.0};
    double yaw_search_step_deg{10.0};
    double localization_frequency{5.0};
    double publish_frequency{30.0};
    double tf_timeout{0.10};

    bool use_4dof{true};
    bool require_convergence{false};
    bool publish_before_first_match{false};
    bool publish_aligned_cloud{false};
    bool enable_tf_modify{true};

    std::string map_frame{"map"};
    std::string odom_frame{"odom"};
    std::string base_link_frame{"base_link"};
    std::string pcd_file;
    std::string cloud_registered_topic{"cloud_registered"};
    std::string localization_pose_topic{"localization_pose"};
    std::string aligned_cloud_topic{"gicp_aligned_cloud"};
    std::string modify_shared_memory_key{"direction"};
    std::array<double, 3> initial_tf_modify{{0.0, 0.0, 0.0}};
  };

  struct MapLevel
  {
    double leaf_size{0.0};
    std::shared_ptr<CovCloud> full_cloud;
    std::shared_ptr<CovTree> full_tree;
    std::shared_ptr<CovCloud> active_cloud;
    std::shared_ptr<CovTree> active_tree;
  };

  struct ScanFrame
  {
    std::shared_ptr<InputCloud> cloud_odom;
    Eigen::Isometry3d odom_T_base{Eigen::Isometry3d::Identity()};
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
  };

  struct MatchQuality
  {
    bool valid{false};
    double rmse{std::numeric_limits<double>::infinity()};
    double inlier_ratio{0.0};
    std::size_t num_inliers{0};
  };

  struct StageResult
  {
    Eigen::Isometry3d transform{Eigen::Isometry3d::Identity()};
    Eigen::Matrix<double, 6, 6> hessian{Eigen::Matrix<double, 6, 6>::Zero()};
    bool finite{false};
    bool converged{false};
    std::size_t iterations{0};
  };

  Parameters params_;
  MapLevel coarse_map_;
  MapLevel fine_map_;
  Eigen::Vector3d local_map_center_{Eigen::Vector3d::Zero()};
  bool local_map_valid_{false};
  std::atomic<bool> map_ready_{false};

  std::deque<ScanFrame> scan_buffer_;
  std::mutex scan_mutex_;
  bool new_scan_available_{false};

  std::mutex state_mutex_;
  Eigen::Isometry3d map_T_odom_{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d manual_map_T_base_{Eigen::Isometry3d::Identity()};
  bool manual_seed_pending_{false};
  bool tracking_valid_{false};
  bool transform_available_{false};
  bool modify_reference_valid_{false};
  std::array<double, 3> modify_reference_{{0.0, 0.0, 0.0}};
  std::size_t registration_request_generation_{1};
  std::size_t processed_registration_generation_{0};
  std::size_t registration_cycle_{0};
  std::size_t consecutive_failures_{0};

  std::mutex registration_mutex_;
  std::mutex modify_mutex_;
  std::unique_ptr<QSharedMemory> modify_shared_memory_;
  std::array<double, 3> last_modify_values_{{0.0, 0.0, 0.0}};

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr aligned_cloud_pub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::TimerBase::SharedPtr localization_timer_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  void declareAndLoadParameters();
  void validateParameters();
  bool loadPcdFile(const std::string & pcd_file);
  bool buildMapLevel(const InputCloud & input, double leaf_size, MapLevel & output);
  bool updateLocalMaps(const Eigen::Vector3d & center);
  bool cropMapLevel(MapLevel & level, const Eigen::Vector3d & center);

  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg);
  void initialPoseCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr & msg);
  void publishTransform();
  void performLocalization();

  bool initializeTfModifier();
  std::array<double, 3> readTfModifyValues();
  bool writeTfModifyValues(const std::array<double, 3> & values);
  bool writeTfModifyValuesLocked(const std::array<double, 3> & values);
  Eigen::Isometry3d transformFromModifyValues(const std::array<double, 3> & values) const;
  Eigen::Isometry3d applyTfModify(
    const Eigen::Isometry3d & base,
    const std::array<double, 3> & values,
    const std::array<double, 3> & reference) const;

  bool lookupTransform(
    const std::string & target_frame, const std::string & source_frame,
    const rclcpp::Time & stamp, Eigen::Isometry3d & transform) const;
  std::shared_ptr<InputCloud> assembleSourceCloud(const std::vector<ScanFrame> & frames) const;
  std::shared_ptr<CovCloud> preprocessSource(const InputCloud & cloud, double leaf_size) const;

  StageResult runRegistration(
    const MapLevel & target, const std::shared_ptr<CovCloud> & source,
    const Eigen::Isometry3d & initial_guess, double max_correspondence_distance,
    int max_iterations) const;
  StageResult runCoarseRegistration(
    const std::shared_ptr<CovCloud> & source, const Eigen::Isometry3d & initial_guess,
    bool enable_yaw_search) const;
  MatchQuality evaluateAlignment(
    const MapLevel & target, const std::shared_ptr<CovCloud> & source,
    const Eigen::Isometry3d & transform, double max_correspondence_distance) const;
  Eigen::Isometry3d projectTo4DoF(const Eigen::Isometry3d & pose) const;
  double hessianCondition(const Eigen::Matrix<double, 6, 6> & hessian) const;
  bool passesQualityGates(
    const MatchQuality & quality, const StageResult & result,
    const Eigen::Isometry3d & initial_guess, bool was_tracking,
    std::string & rejection_reason) const;

  void publishPose(
    const Eigen::Isometry3d & map_T_base, const rclcpp::Time & stamp,
    const MatchQuality & quality);
  void publishAlignedCloud(
    const std::shared_ptr<CovCloud> & source, const Eigen::Isometry3d & map_T_base,
    const rclcpp::Time & stamp);
};

}  // namespace small_gicp_localization

#endif  // SMALL_GICP_LOCALIZATION__SMALL_GICP_LOCALIZATION_HPP_
