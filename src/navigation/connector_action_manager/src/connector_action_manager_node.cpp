#include "connector_action_manager/connector_action_manager_node.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <utility>
#include <cmath>

#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"

using namespace std::chrono_literals;  // NOLINT

namespace connector_action_manager
{

namespace
{

constexpr int8_t HEAD_RESULT_PENDING = 0;
constexpr int8_t HEAD_RESULT_DOWN_DONE = 1;
constexpr int8_t HEAD_RESULT_UP_DONE = 2;
constexpr int8_t HEAD_RESULT_FAILED = -1;

}  // namespace

ConnectorActionManagerNode::ConnectorActionManagerNode()
: Node("connector_action_manager")
{
  this->declare_parameter("map_frame_id", map_frame_id_);
  this->declare_parameter("robot_base_frame_id", robot_base_frame_id_);
  this->declare_parameter("gimbal_region_cmd_topic", gimbal_region_cmd_topic_);
  this->declare_parameter("chassis_alignment_enabled", chassis_alignment_enabled_);
  this->declare_parameter("publish_default_chassis_cmd", publish_default_chassis_cmd_);
  this->declare_parameter("alignment_stop_spin_duration", alignment_stop_spin_duration_);

  this->get_parameter("map_frame_id", map_frame_id_);
  this->get_parameter("robot_base_frame_id", robot_base_frame_id_);
  this->get_parameter("gimbal_region_cmd_topic", gimbal_region_cmd_topic_);
  this->get_parameter("chassis_alignment_enabled", chassis_alignment_enabled_);
  this->get_parameter("publish_default_chassis_cmd", publish_default_chassis_cmd_);
  this->get_parameter("alignment_stop_spin_duration", alignment_stop_spin_duration_);

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

  service_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  subscriber_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  timer_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  head_down_cmd_pub_ = this->create_publisher<std_msgs::msg::Bool>("/serial/head_down_cmd", 10);
  holding_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/connector_action_manager/holding_pose", 10);
  gimbal_region_cmd_pub_ = this->create_publisher<rm_interfaces::msg::GimbalRegionCmd>(
    gimbal_region_cmd_topic_, 10);

  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = subscriber_group_;
  head_state_sub_ = this->create_subscription<referee_msg::msg::Referee>(
    "/Referee",
    10,
    std::bind(&ConnectorActionManagerNode::headStateCallback, this, std::placeholders::_1),
    sub_options);

  holding_pose_timer_ = this->create_wall_timer(
    100ms,
    std::bind(&ConnectorActionManagerNode::holdingPoseTimerCallback, this),
    timer_group_);
  up_monitor_timer_ = this->create_wall_timer(
    500ms,
    std::bind(&ConnectorActionManagerNode::upMonitorTimerCallback, this),
    timer_group_);

  execute_service_ = this->create_service<ExecuteConnectorAction>(
    "/connector_action_manager/execute",
    std::bind(
      &ConnectorActionManagerNode::handleExecute,
      this,
      std::placeholders::_1,
      std::placeholders::_2),
    rmw_qos_profile_services_default,
    service_group_);

  RCLCPP_INFO(this->get_logger(), "connector_action_manager is ready");
}
// 根据不同 phase 调用不同处理函数，最后返回执行结果和新的状态
void ConnectorActionManagerNode::handleExecute(
  const std::shared_ptr<ExecuteConnectorAction::Request> request,
  std::shared_ptr<ExecuteConnectorAction::Response> response)
{
  const std::string & phase = request->phase;

  // These phases are global head commands, not connector transactions. They are
  // intentionally accepted even when connector_id/action_type are empty. This is
  // used by the BT normal-navigation branch to explicitly publish down=false and
  // clear any previous down-hold after an aborted connector transaction.
  if (phase == "force_up") {
    executeForceHeadCommand(false, response);
    return;
  }

  if (phase == "force_down") {
    executeForceHeadCommand(true, response);
    return;
  }

  if (request->connector_id.empty()) {
    response->success = false;
    response->message = "connector_id is empty";
    response->new_state = stateToString(HeadTraversalState::FAILED);
    return;
  }

  if (request->action_type != "down") {
    response->success = false;
    response->message = "Unsupported action_type: " + request->action_type;
    response->new_state = stateToString(HeadTraversalState::FAILED);
    RCLCPP_WARN(this->get_logger(), "%s", response->message.c_str());
    return;
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Execute request: phase='%s', connector='%s', session='%s', action='%s', policy='%s', timeout=%.2f",
    request->phase.c_str(),
    request->connector_id.c_str(),
    request->session_id.c_str(),
    request->action_type.c_str(),
    request->cancel_policy.c_str(),
    request->timeout);

  if (phase == "begin") {
    executeBegin(request, response);
    return;
  }

  if (phase == "align_start") {
    executeAlignStart(request, response);
    return;
  }

  if (phase == "pre") {
    executePre(request, response);
    return;
  }

  if (phase == "passed") {
    executePassed(request, response);
    return;
  }

  if (phase == "abort") {
    executeAbort(request, response);
    return;
  }

  if (phase == "end") {
    executeEnd(request, response);
    return;
  }

  response->success = false;
  response->message = "Unsupported phase: " + phase;
  response->new_state = stateToString(HeadTraversalState::FAILED);
}

bool ConnectorActionManagerNode::executeBegin(
  const std::shared_ptr<ExecuteConnectorAction::Request> request,
  std::shared_ptr<ExecuteConnectorAction::Response> response)
{
  std::lock_guard<std::mutex> lock(mutex_);

  active_session_id_ = request->session_id.empty() ? request->connector_id : request->session_id;
  active_connector_id_ = request->connector_id;
  active_holding_pose_ = request->wait_pose;
  publish_holding_pose_ = false;
  // Do not clear hold_head_down_after_abort_ here. If this begin belongs to a
  // new reverse traversal immediately after a preempt-at-exit abort, the safest
  // behavior is to keep publishing down=true until executePre() takes ownership.
  state_ = HeadTraversalState::REGISTERED;

  response->success = true;
  response->message = "Connector traversal session registered.";
  response->new_state = stateToString(state_);
  return true;
}

bool ConnectorActionManagerNode::executeAlignStart(
  const std::shared_ptr<ExecuteConnectorAction::Request> request,
  std::shared_ptr<ExecuteConnectorAction::Response> response)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    active_session_id_ = request->session_id.empty() ? request->connector_id : request->session_id;
    active_connector_id_ = request->connector_id;
    startChassisAlignmentLocked(request->wait_pose, request->exit_pose);
  }

  response->success = true;
  response->message = "Chassis alignment started for connector traversal.";
  response->new_state = stateToString(state_);
  return true;
}

bool ConnectorActionManagerNode::executePre(
  const std::shared_ptr<ExecuteConnectorAction::Request> request,
  std::shared_ptr<ExecuteConnectorAction::Response> response)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    active_session_id_ = request->session_id.empty() ? request->connector_id : request->session_id;
    active_connector_id_ = request->connector_id;
    active_holding_pose_ = request->wait_pose;
    hold_head_down_after_abort_ = false;
    if (!chassis_alignment_active_) {
      startChassisAlignmentLocked(request->wait_pose, request->exit_pose);
    }

    if (state_ != HeadTraversalState::WAITING_FOR_DOWN && state_ != HeadTraversalState::DOWN_DONE) {
      publish_holding_pose_ = true;
      state_ = HeadTraversalState::WAITING_FOR_DOWN;
    }
  }

  std_msgs::msg::Bool down_cmd;
  down_cmd.data = true;
  head_down_cmd_pub_->publish(down_cmd);

  response->success = true;
  response->message = "Robot head down request started.";
  response->new_state = stateToString(HeadTraversalState::WAITING_FOR_DOWN);
  return true;
}

bool ConnectorActionManagerNode::executePassed(
  const std::shared_ptr<ExecuteConnectorAction::Request> request,
  std::shared_ptr<ExecuteConnectorAction::Response> response)
{
  HeadTraversalState new_state;
  {
    std::lock_guard<std::mutex> lock(mutex_);

    active_session_id_ = request->session_id.empty() ? request->connector_id : request->session_id;
    active_connector_id_ = request->connector_id;
    publish_holding_pose_ = false;
    hold_head_down_after_abort_ = false;
    stopChassisAlignmentLocked();
    if (state_ != HeadTraversalState::WAITING_FOR_UP && state_ != HeadTraversalState::UP_DONE) {
      state_ = HeadTraversalState::WAITING_FOR_UP;
      passed_time_ = this->now();
      up_monitor_timeout_ = request->timeout > 0.0 ? request->timeout : 30.0;
    }
    new_state = state_;
  }

  // Through the connector: actively request head-up. The old version only switched
  // to WAITING_FOR_UP, so UP_DONE could be waited forever if the lower controller
  // requires an explicit command.
  publishHeadDownCommand(false);

  response->success = true;
  response->message = "Connector passed. Robot head up request started.";
  response->new_state = stateToString(new_state);
  return true;
}

bool ConnectorActionManagerNode::executeAbort(
  const std::shared_ptr<ExecuteConnectorAction::Request> request,
  std::shared_ptr<ExecuteConnectorAction::Response> response)
{
  const std::string session_id = request->session_id.empty() ? request->connector_id : request->session_id;
  const std::string cancel_policy = request->cancel_policy.empty() ? "up_if_safe" : request->cancel_policy;

  {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!active_session_id_.empty() && !session_id.empty() && active_session_id_ != session_id) {
      response->success = true;
      response->message = "Abort ignored because the active session is already different.";
      response->new_state = stateToString(state_);
      return true;
    }

    state_ = HeadTraversalState::ABORTING;
    publish_holding_pose_ = false;
    hold_head_down_after_abort_ = (cancel_policy == "down_if_safe");
    stopChassisAlignmentLocked();
    active_holding_pose_ = geometry_msgs::msg::PoseStamped();
    active_connector_id_.clear();
    active_session_id_.clear();
  }

  applyCancelPolicy(cancel_policy);

  response->success = true;
  response->message = "Connector traversal abort acknowledged. Active head session stopped immediately.";
  response->new_state = stateToString(HeadTraversalState::ABORTING);
  return true;
}

bool ConnectorActionManagerNode::executeEnd(
  const std::shared_ptr<ExecuteConnectorAction::Request> request,
  std::shared_ptr<ExecuteConnectorAction::Response> response)
{
  (void)request;

  std::lock_guard<std::mutex> lock(mutex_);
  resetSessionState();
  response->success = true;
  response->message = "Connector traversal session ended.";
  response->new_state = stateToString(state_);
  return true;
}

bool ConnectorActionManagerNode::executeForceHeadCommand(
  bool down,
  std::shared_ptr<ExecuteConnectorAction::Response> response)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (down) {
      state_ = HeadTraversalState::ABORTING;
      publish_holding_pose_ = false;
      hold_head_down_after_abort_ = true;
      stopChassisAlignmentLocked();
      active_holding_pose_ = geometry_msgs::msg::PoseStamped();
      active_connector_id_.clear();
      active_session_id_.clear();
    } else {
      resetSessionState();
    }
  }

  publishHeadDownCommand(down);

  response->success = true;
  response->message = down ?
    "Forced head command: down=true." :
    "Forced head command: down=false and connector hold cleared.";
  response->new_state = down ?
    stateToString(HeadTraversalState::ABORTING) :
    stateToString(HeadTraversalState::IDLE);
  return true;
}

void ConnectorActionManagerNode::holdingPoseTimerCallback()
{
  bool should_publish_holding_pose = false;
  geometry_msgs::msg::PoseStamped pose;

  {
    std::lock_guard<std::mutex> lock(mutex_);

    // The head-down flag is continuously published in every state. This makes the
    // command edge deterministic: normal navigation and finished sessions publish
    // false, while lowering/crossing/aborted-hold publish true.
    std_msgs::msg::Bool head_cmd;
    head_cmd.data =
      hold_head_down_after_abort_ ||
      state_ == HeadTraversalState::WAITING_FOR_DOWN ||
      state_ == HeadTraversalState::DOWN_DONE;
    head_down_cmd_pub_->publish(head_cmd);

    should_publish_holding_pose = publish_holding_pose_;
    if (should_publish_holding_pose) {
      pose = active_holding_pose_;
      pose.header.stamp = this->now();
    }
  }

  // This is intentionally outside the mutex.  Chassis alignment must be a
  // continuous timer-driven command from wait_pose until exit_pose/passed, not
  // a one-shot command at the pre/passed service calls.
  publishChassisAlignmentCommand();

  if (should_publish_holding_pose) {
    holding_pose_pub_->publish(pose);
  }
}

void ConnectorActionManagerNode::upMonitorTimerCallback()
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (state_ != HeadTraversalState::WAITING_FOR_UP) {
    return;
  }

  std_msgs::msg::Bool up_cmd;
  up_cmd.data = false;
  head_down_cmd_pub_->publish(up_cmd);

  const double elapsed = (this->now() - passed_time_).seconds();
  if (elapsed > up_monitor_timeout_) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      2000,
      "Connector '%s' has not reported robot head up done after %.2f seconds.",
      active_connector_id_.c_str(),
      elapsed);
  }
}

void ConnectorActionManagerNode::headStateCallback(const referee_msg::msg::Referee::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (msg->head_status == HEAD_RESULT_UP_DONE && !active_connector_id_.empty()) {
    if (state_ == HeadTraversalState::WAITING_FOR_UP) {
      state_ = HeadTraversalState::UP_DONE;
    }
  } else if (msg->head_status == HEAD_RESULT_DOWN_DONE && !active_connector_id_.empty()) {
    if (state_ == HeadTraversalState::WAITING_FOR_DOWN) {
      state_ = HeadTraversalState::DOWN_DONE;
      publish_holding_pose_ = false;
    }
  } else if (msg->head_status == HEAD_RESULT_FAILED) {
    state_ = HeadTraversalState::FAILED;
    publish_holding_pose_ = false;
  }
}

void ConnectorActionManagerNode::resetSessionState()
{
  active_session_id_.clear();
  active_connector_id_.clear();
  publish_holding_pose_ = false;
  hold_head_down_after_abort_ = false;
  stopChassisAlignmentLocked();
  state_ = HeadTraversalState::IDLE;
}

void ConnectorActionManagerNode::publishHeadDownCommand(bool down)
{
  std_msgs::msg::Bool cmd;
  cmd.data = down;
  head_down_cmd_pub_->publish(cmd);
  RCLCPP_INFO(this->get_logger(), "Published head command: down=%d", down);
}

void ConnectorActionManagerNode::applyCancelPolicy(const std::string & cancel_policy)
{
  if (cancel_policy == "down_if_safe") {
    publishHeadDownCommand(true);
    RCLCPP_WARN(this->get_logger(), "Abort policy down_if_safe: keeping/requesting head down.");
    return;
  }

  // Default to head-up on abort/preemption. This prevents the robot from being
  // preempted into ordinary final-goal navigation while the head is still down.
  publishHeadDownCommand(false);
  RCLCPP_WARN(
    this->get_logger(),
    "Abort policy '%s': requesting head up.",
    cancel_policy.c_str());
}

void ConnectorActionManagerNode::startChassisAlignmentLocked(
  const geometry_msgs::msg::PoseStamped & wait_pose,
  const geometry_msgs::msg::PoseStamped & exit_pose)
{
  if (!chassis_alignment_enabled_) {
    chassis_alignment_active_ = false;
    return;
  }

  const double dx = exit_pose.pose.position.x - wait_pose.pose.position.x;
  const double dy = exit_pose.pose.position.y - wait_pose.pose.position.y;
  const double norm = std::hypot(dx, dy);
  if (norm <= 1e-6) {
    chassis_alignment_active_ = false;
    RCLCPP_WARN(
      this->get_logger(),
      "Chassis alignment disabled because wait_pose and exit_pose are too close.");
    return;
  }

  chassis_alignment_direction_x_ = dx / norm;
  chassis_alignment_direction_y_ = dy / norm;
  chassis_alignment_started_time_ = this->now();
  chassis_alignment_active_ = true;

  RCLCPP_INFO(
    this->get_logger(),
    "Chassis alignment active from wait_pose to exit_pose: direction=(%.3f, %.3f), stop_spin_duration=%.2f s",
    chassis_alignment_direction_x_,
    chassis_alignment_direction_y_,
    alignment_stop_spin_duration_);
}

void ConnectorActionManagerNode::stopChassisAlignmentLocked()
{
  chassis_alignment_active_ = false;
  chassis_alignment_direction_x_ = 0.0;
  chassis_alignment_direction_y_ = 0.0;
}

void ConnectorActionManagerNode::publishChassisAlignmentCommand()
{
  if (!gimbal_region_cmd_pub_) {
    return;
  }

  bool active = false;
  rclcpp::Time started_time;
  double direction_x = 0.0;
  double direction_y = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    active = chassis_alignment_enabled_ && chassis_alignment_active_;
    started_time = chassis_alignment_started_time_;
    direction_x = chassis_alignment_direction_x_;
    direction_y = chassis_alignment_direction_y_;
  }

  rm_interfaces::msg::GimbalRegionCmd cmd;

  if (!active) {
    if (!publish_default_chassis_cmd_) {
      return;
    }
    cmd.chassis_mode = 2;
    cmd.pass_special_region = 0;
    cmd.pass_region_angle = 0.0;
    gimbal_region_cmd_pub_->publish(cmd);
    return;
  }

  cmd.chassis_mode = 1;
  cmd.pass_special_region = 1;

  const double elapsed = (this->now() - started_time).seconds();
  if (elapsed < alignment_stop_spin_duration_) {
    // 与旧 region_behavior 保持语义一致：500.0 表示先停止小陀螺，等待底盘进入可对齐状态。
    cmd.pass_region_angle = 500.0;
  } else {
    cmd.pass_region_angle = computeRelativeAlignmentAngleDeg(direction_x, direction_y);
  }

  gimbal_region_cmd_pub_->publish(cmd);
}

double ConnectorActionManagerNode::computeRelativeAlignmentAngleDeg(
  double direction_x,
  double direction_y)
{
  try {
    const auto tf = tf_buffer_->lookupTransform(
      map_frame_id_, robot_base_frame_id_, tf2::TimePointZero);

    tf2::Quaternion q(
      tf.transform.rotation.x,
      tf.transform.rotation.y,
      tf.transform.rotation.z,
      tf.transform.rotation.w);
    double roll = 0.0;
    double pitch = 0.0;
    double robot_yaw = 0.0;
    tf2::Matrix3x3(q).getRPY(roll, pitch, robot_yaw);

    const double dir_yaw = std::atan2(direction_y, direction_x);
    double angle = dir_yaw - robot_yaw;
    angle = std::fmod(angle + M_PI, 2.0 * M_PI);
    if (angle < 0.0) {
      angle += 2.0 * M_PI;
    }
    angle -= M_PI;
    return angle * 180.0 / M_PI;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "Failed to compute chassis alignment angle from %s to %s: %s",
      map_frame_id_.c_str(),
      robot_base_frame_id_.c_str(),
      ex.what());
  }

  return 0.0;
}

std::string ConnectorActionManagerNode::stateToString(HeadTraversalState state) const
{
  switch (state) {
    case HeadTraversalState::IDLE:
      return "IDLE";
    case HeadTraversalState::REGISTERED:
      return "REGISTERED";
    case HeadTraversalState::WAITING_FOR_DOWN:
      return "WAITING_FOR_DOWN";
    case HeadTraversalState::DOWN_DONE:
      return "DOWN_DONE";
    case HeadTraversalState::WAITING_FOR_UP:
      return "WAITING_FOR_UP";
    case HeadTraversalState::UP_DONE:
      return "UP_DONE";
    case HeadTraversalState::FAILED:
      return "FAILED";
    case HeadTraversalState::ABORTING:
      return "ABORTING";
  }

  return "UNKNOWN";
}

}  // namespace connector_action_manager

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<connector_action_manager::ConnectorActionManagerNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4U);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
