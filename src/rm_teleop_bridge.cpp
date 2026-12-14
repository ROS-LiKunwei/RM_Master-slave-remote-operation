#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "moveit/collision_detection/collision_common.h"
#include "moveit/planning_scene/planning_scene.h"
#include "moveit/robot_model/robot_model.h"
#include "moveit/robot_state/robot_state.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rm_master_slave_teleop/teleop_core.hpp"
#include "rm_ros_interfaces/msg/jointenflag.hpp"
#include "rm_ros_interfaces/msg/jointerrorcode.hpp"
#include "rm_ros_interfaces/msg/jointpos.hpp"
#include "rm_ros_interfaces/msg/rmerr.hpp"
#include "rm_ros_interfaces/msg/sixforce.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "srdfdom/model.h"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "urdf_parser/urdf_parser.h"

namespace rm_master_slave_teleop
{

class TeleopBridge final : public rclcpp::Node
{
public:
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using GoalHandle = rclcpp_action::ClientGoalHandle<FollowJointTrajectory>;
  using SetBool = std_srvs::srv::SetBool;

  TeleopBridge()
  : Node("rm_teleop_bridge")
  {
    const auto name_values = declare_parameter<std::vector<std::string>>(
      "joint_names", {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"});
    if (name_values.size() != kJointCount) {
      throw std::runtime_error("joint_names must contain exactly six names");
    }
    std::copy(name_values.begin(), name_values.end(), joint_names_.begin());

    limits_.lower = array_parameter(
      "lower_limits", {-3.106, -2.2689, -2.356, -3.106, -2.234, -6.28});
    limits_.upper = array_parameter(
      "upper_limits", {3.106, 2.2689, 2.356, 3.106, 2.234, 6.28});
    limits_.max_velocity = array_parameter(
      "max_velocity", {0.20, 0.20, 0.20, 0.25, 0.25, 0.30});
    limits_.max_acceleration = array_parameter(
      "max_acceleration", {0.40, 0.40, 0.40, 0.50, 0.50, 0.60});
    validate_limits();

    output_mode_ = declare_parameter<std::string>("output_mode", "dry_run");
    if (output_mode_ != "dry_run" && output_mode_ != "trajectory_action" &&
      output_mode_ != "canfd_stream")
    {
      throw std::runtime_error(
              "output_mode must be dry_run, trajectory_action, or canfd_stream");
    }
    allow_hardware_output_ = declare_parameter<bool>("allow_hardware_output", false);
    action_name_ = declare_parameter<std::string>(
      "action_name", "/rm_group_controller/follow_joint_trajectory");
    canfd_topic_ = declare_parameter<std::string>(
      "canfd_topic", "/rm_driver/movej_canfd_cmd");
    stop_topic_ = declare_parameter<std::string>("stop_topic", "/rm_driver/move_stop_cmd");
    feedback_topic_ = declare_parameter<std::string>("feedback_topic", "/joint_states");
    target_topic_ = declare_parameter<std::string>(
      "target_topic", "/rm_teleop/master/target");
    control_rate_hz_ = declare_parameter<double>("control_rate", 50.0);
    feedback_timeout_s_ = declare_parameter<double>("feedback_timeout", 0.10);
    target_timeout_s_ = declare_parameter<double>("target_timeout", 0.20);
    joint_limit_margin_ = declare_parameter<double>("joint_limit_margin", 0.03);
    max_tracking_error_ = declare_parameter<double>("max_tracking_error", 0.20);
    goal_tolerance_ = declare_parameter<double>("goal_tolerance", 0.03);
    goal_settle_timeout_s_ = declare_parameter<double>("goal_settle_timeout", 3.0);
    trajectory_sample_period_s_ = declare_parameter<double>("trajectory_sample_period", 0.02);
    minimum_trajectory_duration_s_ =
      declare_parameter<double>("minimum_trajectory_duration", 0.50);
    velocity_filter_alpha_ = declare_parameter<double>("velocity_filter_alpha", 0.20);
    canfd_follow_ = declare_parameter<bool>("canfd_follow", false);
    require_enable_feedback_ = declare_parameter<bool>("require_enable_feedback", true);
    require_error_feedback_ = declare_parameter<bool>("require_error_feedback", true);
    enable_force_guard_ = declare_parameter<bool>("enable_force_guard", false);
    max_force_n_ = declare_parameter<double>("max_force", 25.0);
    max_torque_nm_ = declare_parameter<double>("max_torque", 5.0);
    if (control_rate_hz_ <= 0.0 || feedback_timeout_s_ <= 0.0 || target_timeout_s_ <= 0.0 ||
      joint_limit_margin_ < 0.0 || max_tracking_error_ <= 0.0 || goal_tolerance_ <= 0.0 ||
      trajectory_sample_period_s_ <= 0.0 || minimum_trajectory_duration_s_ <= 0.0 ||
      velocity_filter_alpha_ <= 0.0 || velocity_filter_alpha_ > 1.0)
    {
      throw std::runtime_error("invalid teleoperation safety parameter");
    }

    initialize_collision_model();

    debug_trajectory_publisher_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "/rm_teleop/debug_trajectory", rclcpp::QoS(1).reliable());
    debug_command_publisher_ = create_publisher<sensor_msgs::msg::JointState>(
      "/rm_teleop/debug_joint_command", rclcpp::QoS(1).reliable());
    status_publisher_ = create_publisher<std_msgs::msg::String>(
      "/rm_teleop/status", rclcpp::QoS(1).reliable().transient_local());
    enabled_publisher_ = create_publisher<std_msgs::msg::Bool>(
      "/rm_teleop/hardware_enabled", rclcpp::QoS(1).reliable().transient_local());

    // Creating these ROS interfaces is harmless. No hardware command is published unless both
    // allow_hardware_output=true and the enable service has succeeded.
    canfd_publisher_ = create_publisher<rm_ros_interfaces::msg::Jointpos>(
      canfd_topic_, rclcpp::QoS(1).reliable());
    stop_publisher_ = create_publisher<std_msgs::msg::Empty>(
      stop_topic_, rclcpp::QoS(1).reliable());
    action_client_ = rclcpp_action::create_client<FollowJointTrajectory>(this, action_name_);

    feedback_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      feedback_topic_, rclcpp::QoS(20).reliable(),
      std::bind(&TeleopBridge::on_feedback, this, std::placeholders::_1));
    target_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      target_topic_, rclcpp::QoS(1).reliable(),
      std::bind(&TeleopBridge::on_target, this, std::placeholders::_1));
    joint_error_subscription_ = create_subscription<rm_ros_interfaces::msg::Jointerrorcode>(
      "/rm_driver/udp_joint_error_code", rclcpp::QoS(10),
      std::bind(&TeleopBridge::on_joint_error, this, std::placeholders::_1));
    rm_error_subscription_ = create_subscription<rm_ros_interfaces::msg::Rmerr>(
      "/rm_driver/udp_rm_err", rclcpp::QoS(10),
      std::bind(&TeleopBridge::on_rm_error, this, std::placeholders::_1));
    enable_subscription_ = create_subscription<rm_ros_interfaces::msg::Jointenflag>(
      "/rm_driver/udp_joint_en_flag", rclcpp::QoS(10),
      std::bind(&TeleopBridge::on_joint_enable, this, std::placeholders::_1));
    force_subscription_ = create_subscription<rm_ros_interfaces::msg::Sixforce>(
      "/rm_driver/udp_six_force", rclcpp::SensorDataQoS(),
      std::bind(&TeleopBridge::on_force, this, std::placeholders::_1));

    enable_service_ = create_service<SetBool>(
      "/rm_teleop/set_hardware_enabled",
      std::bind(&TeleopBridge::set_hardware_enabled, this, std::placeholders::_1,
      std::placeholders::_2));

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / control_rate_hz_),
      std::bind(&TeleopBridge::update, this));
    publish_enabled();
    publish_status(
      "ready; output_mode=" + output_mode_ + "; hardware output locked");
    RCLCPP_WARN(
      get_logger(),
      "Teleop bridge starts fail-closed: mode=%s allow_hardware_output=%s. No motion command sent.",
      output_mode_.c_str(), allow_hardware_output_ ? "true" : "false");
  }

private:
  JointVector array_parameter(
    const std::string & name, const std::vector<double> & defaults)
  {
    const auto values = declare_parameter<std::vector<double>>(name, defaults);
    if (values.size() != kJointCount) {
      throw std::runtime_error(name + " must contain six values");
    }
    JointVector result{};
    std::copy(values.begin(), values.end(), result.begin());
    return result;
  }

  void validate_limits() const
  {
    for (std::size_t i = 0; i < kJointCount; ++i) {
      if (!std::isfinite(limits_.lower[i]) || !std::isfinite(limits_.upper[i]) ||
        limits_.lower[i] >= limits_.upper[i] || limits_.max_velocity[i] <= 0.0 ||
        limits_.max_acceleration[i] <= 0.0)
      {
        throw std::runtime_error("invalid joint limits at index " + std::to_string(i));
      }
    }
  }

  void initialize_collision_model()
  {
    const auto description = declare_parameter<std::string>("robot_description", "");
    const auto semantic = declare_parameter<std::string>("robot_description_semantic", "");
    if (description.empty() || semantic.empty()) {
      throw std::runtime_error("robot_description and robot_description_semantic are required");
    }
    const auto urdf_model = urdf::parseURDF(description);
    auto srdf_model = std::make_shared<srdf::Model>();
    if (!urdf_model || !srdf_model->initString(*urdf_model, semantic)) {
      throw std::runtime_error("failed to parse RM65 URDF/SRDF");
    }
    robot_model_ = std::make_shared<moveit::core::RobotModel>(urdf_model, srdf_model);
    joint_model_group_ = robot_model_->getJointModelGroup("rm_group");
    if (!joint_model_group_ || joint_model_group_->getVariableCount() != kJointCount) {
      throw std::runtime_error("SRDF group rm_group must contain six variables");
    }
    collision_scene_ = std::make_shared<planning_scene::PlanningScene>(robot_model_);
    collision_state_ = std::make_unique<moveit::core::RobotState>(robot_model_);
    collision_state_->setToDefaultValues();
  }

  bool collision_free(const JointVector & position)
  {
    std::vector<double> values(position.begin(), position.end());
    collision_state_->setJointGroupPositions(joint_model_group_, values);
    collision_state_->update();
    collision_detection::CollisionRequest request;
    request.contacts = true;
    request.max_contacts = 1;
    collision_detection::CollisionResult result;
    collision_scene_->checkSelfCollision(request, result, *collision_state_);
    if (!result.collision) {
      return true;
    }
    if (!result.contacts.empty()) {
      const auto & pair = result.contacts.begin()->first;
      last_block_reason_ = "self collision: " + pair.first + " <-> " + pair.second;
    } else {
      last_block_reason_ = "self collision";
    }
    return false;
  }

  bool trajectory_collision_free(const trajectory_msgs::msg::JointTrajectory & trajectory)
  {
    for (const auto & point : trajectory.points) {
      if (point.positions.size() != kJointCount) {
        last_block_reason_ = "trajectory point has wrong size";
        return false;
      }
      JointVector position{};
      std::copy(point.positions.begin(), point.positions.end(), position.begin());
      if (!collision_free(position)) {
        return false;
      }
    }
    return true;
  }

  void on_feedback(const sensor_msgs::msg::JointState::SharedPtr message)
  {
    JointVector position{};
    if (!decode_joint_state(*message, joint_names_, position)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Rejected malformed joint feedback");
      return;
    }
    const auto stamp = now();
    if (have_feedback_) {
      const double dt = (stamp - last_feedback_time_).seconds();
      if (dt > 1e-4 && dt < 0.5) {
        for (std::size_t i = 0; i < kJointCount; ++i) {
          const double raw = (position[i] - measured_position_[i]) / dt;
          measured_velocity_[i] = velocity_filter_alpha_ * raw +
            (1.0 - velocity_filter_alpha_) * measured_velocity_[i];
        }
      }
    }
    measured_position_ = position;
    last_feedback_time_ = stamp;
    have_feedback_ = true;
    if (!stream_state_.initialized) {
      stream_state_.position = measured_position_;
      stream_state_.velocity.fill(0.0);
      stream_state_.initialized = true;
    }
  }

  void on_target(const sensor_msgs::msg::JointState::SharedPtr message)
  {
    JointVector position{};
    if (!decode_joint_state(*message, joint_names_, position) ||
      !finite_and_within_limits(position, limits_, joint_limit_margin_))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "Rejected malformed or out-of-limit master target");
      return;
    }
    if (!collision_free(position)) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 1000, "Rejected master target: %s", last_block_reason_.c_str());
      if (hardware_enabled_) {
        trip("unsafe master target: " + last_block_reason_);
      }
      return;
    }
    const bool changed = !have_target_ || max_abs_error(position, target_position_) > 1e-8;
    target_position_ = position;
    last_target_time_ = now();
    have_target_ = true;
    if (changed) {
      target_sequence_++;
    }
  }

  void on_joint_error(const rm_ros_interfaces::msg::Jointerrorcode::SharedPtr message)
  {
    have_joint_error_feedback_ = true;
    joint_error_ok_ = message->joint_error.size() >= kJointCount &&
      std::all_of(message->joint_error.begin(), message->joint_error.end(),
      [](std::uint16_t value) {return value == 0;});
    if (!joint_error_ok_ && hardware_enabled_) {
      trip("joint error reported by controller");
    }
  }

  void on_rm_error(const rm_ros_interfaces::msg::Rmerr::SharedPtr message)
  {
    have_rm_error_feedback_ = true;
    rm_error_ok_ = message->err_len == 0 ||
      std::all_of(message->err.begin(), message->err.end(),
      [](std::int32_t value) {return value == 0;});
    if (!rm_error_ok_ && hardware_enabled_) {
      trip("robot error reported by controller");
    }
  }

  void on_joint_enable(const rm_ros_interfaces::msg::Jointenflag::SharedPtr message)
  {
    have_enable_feedback_ = true;
    joint_enable_ok_ = message->joint_en_flag.size() >= kJointCount &&
      std::all_of(message->joint_en_flag.begin(), message->joint_en_flag.begin() + kJointCount,
      [](bool value) {return value;});
    if (!joint_enable_ok_ && hardware_enabled_) {
      trip("one or more joints are not enabled");
    }
  }

  void on_force(const rm_ros_interfaces::msg::Sixforce::SharedPtr message)
  {
    if (!enable_force_guard_) {
      return;
    }
    const double force = std::sqrt(
      message->force_fx * message->force_fx + message->force_fy * message->force_fy +
      message->force_fz * message->force_fz);
    const double torque = std::sqrt(
      message->force_mx * message->force_mx + message->force_my * message->force_my +
      message->force_mz * message->force_mz);
    if ((force > max_force_n_ || torque > max_torque_nm_) && hardware_enabled_) {
      trip("six-axis force guard threshold exceeded");
    }
  }

  bool feedback_fresh() const
  {
    return have_feedback_ && (now() - last_feedback_time_).seconds() <= feedback_timeout_s_;
  }

  bool target_fresh() const
  {
    return have_target_ && (now() - last_target_time_).seconds() <= target_timeout_s_;
  }

  bool safety_ready(std::string & reason) const
  {
    if (!feedback_fresh()) {
      reason = "joint feedback is missing or stale";
      return false;
    }
    if (!target_fresh()) {
      reason = "master target is missing or stale";
      return false;
    }
    if (require_enable_feedback_ && (!have_enable_feedback_ || !joint_enable_ok_)) {
      reason = "joint enable feedback is missing or not all enabled";
      return false;
    }
    if (require_error_feedback_ &&
      (!have_joint_error_feedback_ || !have_rm_error_feedback_ || !joint_error_ok_ || !rm_error_ok_))
    {
      reason = "controller error feedback is missing or reports a fault";
      return false;
    }
    if (!finite_and_within_limits(measured_position_, limits_)) {
      reason = "measured position is outside configured limits";
      return false;
    }
    return true;
  }

  void set_hardware_enabled(
    const std::shared_ptr<SetBool::Request> request,
    std::shared_ptr<SetBool::Response> response)
  {
    if (!request->data) {
      const bool was_enabled = hardware_enabled_;
      hardware_enabled_ = false;
      cancel_and_stop(was_enabled);
      publish_enabled();
      publish_status("hardware output disabled by service");
      response->success = true;
      response->message = "hardware output disabled; stop requested if it had been active";
      return;
    }
    if (output_mode_ == "dry_run") {
      response->success = false;
      response->message = "dry_run can never enable hardware output";
      return;
    }
    if (!allow_hardware_output_) {
      response->success = false;
      response->message = "launch parameter allow_hardware_output is false";
      return;
    }
    std::string reason;
    if (!safety_ready(reason)) {
      response->success = false;
      response->message = "cannot enable: " + reason;
      return;
    }
    if (output_mode_ == "trajectory_action" && !action_client_->wait_for_action_server(
        std::chrono::seconds(0)))
    {
      response->success = false;
      response->message = "FollowJointTrajectory action server is unavailable";
      return;
    }
    if (output_mode_ == "canfd_stream" && canfd_publisher_->get_subscription_count() == 0) {
      response->success = false;
      response->message = "movej_canfd_cmd has no subscriber";
      return;
    }
    stream_state_.position = measured_position_;
    stream_state_.velocity.fill(0.0);
    stream_state_.initialized = true;
    hardware_enabled_ = true;
    last_sent_target_sequence_ = 0;
    publish_enabled();
    publish_status("hardware output enabled in " + output_mode_ + " mode");
    response->success = true;
    response->message = "hardware output enabled; live target tracking is now active";
  }

  void update()
  {
    if (output_mode_ == "dry_run") {
      update_dry_run();
      return;
    }
    if (!hardware_enabled_) {
      return;
    }
    std::string reason;
    if (!safety_ready(reason)) {
      trip(reason);
      return;
    }
    if (output_mode_ == "trajectory_action") {
      update_action();
    } else {
      update_canfd();
    }
  }

  trajectory_msgs::msg::JointTrajectory build_trajectory(
    const JointVector & start, const JointVector & goal)
  {
    auto trajectory = make_smooth_trajectory(
      joint_names_, start, goal, limits_, trajectory_sample_period_s_,
      minimum_trajectory_duration_s_);
    trajectory.header.stamp = now();
    trajectory.header.frame_id = "rm_master_slave_teleop";
    return trajectory;
  }

  void update_dry_run()
  {
    if (!feedback_fresh() || !have_target_ || target_sequence_ == last_debug_target_sequence_) {
      return;
    }
    try {
      auto trajectory = build_trajectory(measured_position_, target_position_);
      if (!trajectory_collision_free(trajectory)) {
        publish_status("dry-run trajectory blocked: " + last_block_reason_);
        last_debug_target_sequence_ = target_sequence_;
        return;
      }
      debug_trajectory_publisher_->publish(trajectory);
      last_debug_target_sequence_ = target_sequence_;
      publish_status("dry-run trajectory generated; no hardware command sent");
    } catch (const std::exception & error) {
      publish_status(std::string("dry-run trajectory rejected: ") + error.what());
      last_debug_target_sequence_ = target_sequence_;
    }
  }

  void update_action()
  {
    if (action_active_) {
      return;
    }
    if (waiting_for_settle_) {
      if (max_abs_error(measured_position_, last_goal_position_) <= goal_tolerance_) {
        waiting_for_settle_ = false;
      } else if ((now() - action_result_time_).seconds() > goal_settle_timeout_s_) {
        trip("trajectory action finished sending but feedback did not settle");
      } else {
        return;
      }
    }
    if (target_sequence_ == last_sent_target_sequence_ ||
      max_abs_error(measured_position_, target_position_) <= goal_tolerance_)
    {
      return;
    }
    auto trajectory = build_trajectory(measured_position_, target_position_);
    if (!trajectory_collision_free(trajectory)) {
      trip("trajectory collision check failed: " + last_block_reason_);
      return;
    }
    debug_trajectory_publisher_->publish(trajectory);
    FollowJointTrajectory::Goal goal;
    goal.trajectory = trajectory;
    rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions options;
    options.goal_response_callback = [this](GoalHandle::SharedPtr handle) {
        if (!handle) {
          action_active_ = false;
          trip("FollowJointTrajectory goal was rejected");
          return;
        }
        active_goal_ = handle;
      };
    options.result_callback = [this](const GoalHandle::WrappedResult & result) {
        action_active_ = false;
        active_goal_.reset();
        if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
          trip("FollowJointTrajectory did not succeed");
          return;
        }
        action_result_time_ = now();
        waiting_for_settle_ = true;
      };
    action_active_ = true;
    last_goal_position_ = target_position_;
    last_sent_target_sequence_ = target_sequence_;
    action_client_->async_send_goal(goal, options);
    publish_status("FollowJointTrajectory goal sent");
  }

  void update_canfd()
  {
    if (max_abs_error(measured_position_, stream_state_.position) > max_tracking_error_) {
      trip("CANFD tracking error exceeded limit");
      return;
    }
    const double dt = 1.0 / control_rate_hz_;
    const auto next = stream_step(target_position_, limits_, dt, stream_state_);
    if (!finite_and_within_limits(next, limits_, joint_limit_margin_) || !collision_free(next)) {
      trip("CANFD setpoint blocked: " + last_block_reason_);
      return;
    }
    publish_debug_command(next);
    rm_ros_interfaces::msg::Jointpos command;
    command.joint.assign(next.begin(), next.end());
    command.follow = canfd_follow_;
    command.expand = 0.0f;
    command.dof = 6;
    canfd_publisher_->publish(command);
  }

  void publish_debug_command(const JointVector & position)
  {
    sensor_msgs::msg::JointState message;
    message.header.stamp = now();
    message.name.assign(joint_names_.begin(), joint_names_.end());
    message.position.assign(position.begin(), position.end());
    message.velocity.assign(stream_state_.velocity.begin(), stream_state_.velocity.end());
    debug_command_publisher_->publish(message);
  }

  void trip(const std::string & reason)
  {
    if (!hardware_enabled_) {
      publish_status("blocked: " + reason);
      return;
    }
    hardware_enabled_ = false;
    cancel_and_stop(true);
    publish_enabled();
    publish_status("SAFETY TRIP: " + reason);
    RCLCPP_ERROR(get_logger(), "SAFETY TRIP: %s", reason.c_str());
  }

  void cancel_and_stop(bool request_hardware_stop)
  {
    if (active_goal_) {
      action_client_->async_cancel_goal(active_goal_);
      active_goal_.reset();
    }
    action_active_ = false;
    waiting_for_settle_ = false;
    if (request_hardware_stop && output_mode_ != "dry_run") {
      stop_publisher_->publish(std_msgs::msg::Empty{});
    }
  }

  void publish_status(const std::string & text)
  {
    std_msgs::msg::String message;
    message.data = text;
    status_publisher_->publish(message);
  }

  void publish_enabled()
  {
    std_msgs::msg::Bool message;
    message.data = hardware_enabled_;
    enabled_publisher_->publish(message);
  }

  JointNames joint_names_{};
  Limits limits_{};
  std::string output_mode_;
  std::string action_name_;
  std::string canfd_topic_;
  std::string stop_topic_;
  std::string feedback_topic_;
  std::string target_topic_;
  bool allow_hardware_output_{false};
  bool hardware_enabled_{false};
  bool canfd_follow_{false};
  bool require_enable_feedback_{true};
  bool require_error_feedback_{true};
  bool enable_force_guard_{false};
  double control_rate_hz_{50.0};
  double feedback_timeout_s_{0.1};
  double target_timeout_s_{0.2};
  double joint_limit_margin_{0.03};
  double max_tracking_error_{0.2};
  double goal_tolerance_{0.03};
  double goal_settle_timeout_s_{3.0};
  double trajectory_sample_period_s_{0.02};
  double minimum_trajectory_duration_s_{0.5};
  double velocity_filter_alpha_{0.2};
  double max_force_n_{25.0};
  double max_torque_nm_{5.0};

  JointVector measured_position_{};
  JointVector measured_velocity_{};
  JointVector target_position_{};
  JointVector last_goal_position_{};
  StreamState stream_state_{};
  bool have_feedback_{false};
  bool have_target_{false};
  bool have_joint_error_feedback_{false};
  bool have_rm_error_feedback_{false};
  bool have_enable_feedback_{false};
  bool joint_error_ok_{false};
  bool rm_error_ok_{false};
  bool joint_enable_ok_{false};
  bool action_active_{false};
  bool waiting_for_settle_{false};
  std::uint64_t target_sequence_{0};
  std::uint64_t last_sent_target_sequence_{0};
  std::uint64_t last_debug_target_sequence_{0};
  rclcpp::Time last_feedback_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_target_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time action_result_time_{0, 0, RCL_ROS_TIME};
  std::string last_block_reason_;

  moveit::core::RobotModelPtr robot_model_;
  const moveit::core::JointModelGroup * joint_model_group_{nullptr};
  planning_scene::PlanningScenePtr collision_scene_;
  std::unique_ptr<moveit::core::RobotState> collision_state_;

  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr action_client_;
  GoalHandle::SharedPtr active_goal_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Jointpos>::SharedPtr canfd_publisher_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr stop_publisher_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr
    debug_trajectory_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr debug_command_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enabled_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr feedback_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr target_subscription_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Jointerrorcode>::SharedPtr
    joint_error_subscription_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Rmerr>::SharedPtr rm_error_subscription_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Jointenflag>::SharedPtr enable_subscription_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Sixforce>::SharedPtr force_subscription_;
  rclcpp::Service<SetBool>::SharedPtr enable_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rm_master_slave_teleop

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<rm_master_slave_teleop::TeleopBridge>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("rm_teleop_bridge"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
