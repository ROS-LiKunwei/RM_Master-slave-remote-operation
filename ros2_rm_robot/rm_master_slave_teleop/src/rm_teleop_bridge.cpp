// RM65 主从遥操作安全桥接节点。
//
// 数据流：RViz 主臂目标 + 真实从臂反馈 -> 限位/超时/碰撞/控制器状态检查
//          -> dry_run 调试轨迹、FollowJointTrajectory 或 CANFD 流式指令。
//
// 节点采用 fail-closed 策略：启动时硬件输出必定为锁定状态。非 dry_run 模式还必须
// 同时满足 launch 许可 allow_hardware_output=true、运行时服务使能和全部安全条件。

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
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
#include "rm_ros_interfaces/msg/canfd_publish_timing.hpp"
#include "rm_ros_interfaces/msg/jointenflag.hpp"
#include "rm_ros_interfaces/msg/jointerrorcode.hpp"
#include "rm_ros_interfaces/msg/jointpos.hpp"
#include "rm_ros_interfaces/msg/rmerr.hpp"
#include "rm_ros_interfaces/msg/sixforce.hpp"
#include "rm_ruckig_otg/abg_predictor.hpp"
#include "rm_ruckig_otg/online_trajectory.hpp"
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

// 桥接器负责 ROS 通信及安全门控，CANFD 参考由 rm_ruckig_otg 生成。
class TeleopBridge final : public rclcpp::Node
{
public:
  // 为较长的 ROS Action/服务类型建立别名，便于后续声明客户端与回调。
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using GoalHandle = rclcpp_action::ClientGoalHandle<FollowJointTrajectory>;
  using SetBool = std_srvs::srv::SetBool;

  TeleopBridge()
  : Node("rm_teleop_bridge")
  {
    // 所有关节数组都使用固定的六轴顺序；JointState 输入会按名称重排到该顺序。
    const auto name_values = declare_parameter<std::vector<std::string>>(
      "joint_names", {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"});
    if (name_values.size() != kJointCount) {
      throw std::runtime_error("joint_names must contain exactly six names");
    }
    std::copy(name_values.begin(), name_values.end(), joint_names_.begin());

    // 位置上下限以及遥操作使用的速度、加速度限制。默认值也可由 YAML 覆盖。
    limits_.lower = array_parameter(
      "lower_limits", {-3.106, -2.2689, -2.356, -3.106, -2.234, -6.28});
    limits_.upper = array_parameter(
      "upper_limits", {3.106, 2.2689, 2.356, 3.106, 2.234, 6.28});
    limits_.max_velocity = array_parameter(
      "max_velocity", {0.20, 0.20, 0.20, 0.25, 0.25, 0.30});
    limits_.max_acceleration = array_parameter(
      "max_acceleration", {0.40, 0.40, 0.40, 0.50, 0.50, 0.60});
    validate_limits();

    // 三种输出后端：只计算不输出、轨迹 Action、CANFD 周期流式指令。
    output_mode_ = declare_parameter<std::string>("output_mode", "dry_run");
    if (output_mode_ != "dry_run" && output_mode_ != "trajectory_action" &&
      output_mode_ != "canfd_stream")
    {
      throw std::runtime_error(
              "output_mode must be dry_run, trajectory_action, or canfd_stream");
    }
    // 第一层硬件互锁。即使为 true，hardware_enabled_ 启动时仍是 false，
    // 必须再显式调用 /rm_teleop/set_hardware_enabled 才可能解锁。
    allow_hardware_output_ = declare_parameter<bool>("allow_hardware_output", false);

    // 后端端点、控制周期及所有运行时安全阈值。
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
    // trajectory_action 收到 Action 成功结果后，等待实测关节位置进入目标容差的时限（秒）。
    goal_settle_timeout_s_ = declare_parameter<double>("goal_settle_timeout", 3.0);
    trajectory_sample_period_s_ = declare_parameter<double>("trajectory_sample_period", 0.02);
    minimum_trajectory_duration_s_ =
      declare_parameter<double>("minimum_trajectory_duration", 0.50);
    velocity_filter_alpha_ = declare_parameter<double>("velocity_filter_alpha", 0.20);
    canfd_follow_ = declare_parameter<bool>("canfd_follow", false);
    const auto canfd_max_jerk = array_parameter(
      "canfd_max_jerk", {2.0, 2.0, 2.0, 2.5, 2.5, 3.0});
    const double canfd_collision_joint_step_rad =
      declare_parameter<double>("canfd_collision_joint_step_rad", 0.03);
    const bool canfd_abg_enabled = declare_parameter<bool>("canfd_abg_enabled", false);
    const double canfd_abg_horizon_s = declare_parameter<double>("canfd_abg_horizon_s", 0.04);
    const double canfd_abg_max_offset_rad =
      declare_parameter<double>("canfd_abg_max_offset_rad", 0.015);
    const double canfd_abg_max_age_s = declare_parameter<double>("canfd_abg_max_age_s", 0.06);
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

    // 先建立自碰撞模型。CANFD 的六轴数组须与 MoveIt 规划组顺序一致。
    initialize_collision_model();
    if (output_mode_ == "canfd_stream") {
      const auto & model_joint_names = joint_model_group_->getVariableNames();
      if (!std::equal(joint_names_.begin(), joint_names_.end(), model_joint_names.begin())) {
        throw std::runtime_error("CANFD joint_names must match the RM65 collision model order");
      }
      rm_ruckig_otg::Config config{
        limits_.lower, limits_.upper, limits_.max_velocity, limits_.max_acceleration,
        canfd_max_jerk, 1.0 / control_rate_hz_, canfd_collision_joint_step_rad};
      for (std::size_t i = 0; i < kJointCount; ++i) {
        config.lower[i] += joint_limit_margin_;
        config.upper[i] -= joint_limit_margin_;
      }
      canfd_otg_ = std::make_unique<rm_ruckig_otg::OnlineTrajectory>(config);
      if (canfd_abg_enabled) {
        canfd_abg_ = std::make_unique<rm_ruckig_otg::AbgPredictor>(
          limits_.max_velocity, limits_.max_acceleration,
          canfd_abg_horizon_s, canfd_abg_max_offset_rad, canfd_abg_max_age_s);
        RCLCPP_INFO(get_logger(), "CANFD ABG target prediction enabled (%.3f s horizon)",
          canfd_abg_horizon_s);
      }
      RCLCPP_INFO(get_logger(), "CANFD reference generator: Ruckig OTG at %.1f Hz", control_rate_hz_);
    }

    // 调试话题始终可用；transient_local 让后加入的观察者也能读到最近状态。
    debug_trajectory_publisher_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "/rm_teleop/debug_trajectory", rclcpp::QoS(1).reliable());
    debug_command_publisher_ = create_publisher<sensor_msgs::msg::JointState>(
      "/rm_teleop/debug_joint_command", rclcpp::QoS(1).reliable());
    reference_state_publisher_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "/rm_teleop/canfd_reference_state", rclcpp::SensorDataQoS());
    status_publisher_ = create_publisher<std_msgs::msg::String>(
      "/rm_teleop/status", rclcpp::QoS(1).reliable().transient_local());
    enabled_publisher_ = create_publisher<std_msgs::msg::Bool>(
      "/rm_teleop/hardware_enabled", rclcpp::QoS(1).reliable().transient_local());

    // 创建硬件相关 ROS 接口本身不会发送运动指令；只有通过双重互锁和安全检查后，
    // update() 才会向 Action 或 CANFD 后端输出。
    canfd_publisher_ = create_publisher<rm_ros_interfaces::msg::Jointpos>(
      canfd_topic_, rclcpp::QoS(1).reliable());
    canfd_timing_publisher_ = create_publisher<rm_ros_interfaces::msg::CanfdPublishTiming>(
      "/rm_teleop/canfd_publish_timing", rclcpp::SensorDataQoS());
    stop_publisher_ = create_publisher<std_msgs::msg::Empty>(
      stop_topic_, rclcpp::QoS(1).reliable());
    action_client_ = rclcpp_action::create_client<FollowJointTrajectory>(this, action_name_);

    // 主数据输入：真实六轴反馈和 RViz 虚拟主臂目标。
    feedback_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      feedback_topic_, rclcpp::QoS(20).reliable(),
      std::bind(&TeleopBridge::on_feedback, this, std::placeholders::_1));
    target_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      target_topic_, rclcpp::QoS(1).reliable(),
      std::bind(&TeleopBridge::on_target, this, std::placeholders::_1));

    // 控制器健康输入：关节错误、系统错误、关节使能状态和可选六维力传感器。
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

    // 第二层硬件互锁：运行时服务。每次节点重启都会恢复为 hardware_enabled_=false。
    enable_service_ = create_service<SetBool>(
      "/rm_teleop/set_hardware_enabled",
      std::bind(&TeleopBridge::set_hardware_enabled, this, std::placeholders::_1,
      std::placeholders::_2));

    // 单一控制定时器按 control_rate_hz_ 驱动三种后端的状态机。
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
  // 读取必须正好包含六个元素的数组参数，并转为固定长度 JointVector。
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

  // 节点启动时一次性验证位置区间和速度/加速度上限的数值合法性。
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

  // 解析 URDF/SRDF，并取得 SRDF 中固定的 rm_group 六轴规划组。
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

  // 检查一个六轴位置的机器人自碰撞，并记录首个碰撞连杆对作为锁止原因。
  // 这里不包含环境障碍物；允许碰撞对由 SRDF 决定。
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

  // 对生成轨迹的每个离散采样点执行自碰撞检查，而不只检查终点。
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

  // 真实从臂反馈回调：解码六轴位置，并通过一阶低通滤波估算反馈速度。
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
  }

  // RViz 主臂目标回调：先检查消息、软件限位和自碰撞，再更新目标序号。
  void on_target(const sensor_msgs::msg::JointState::SharedPtr message)
  {
    JointVector position{};
    // 检查目标消息中的六轴关节名和位置，并拒绝缺失、重复或非有限值。
    // 目标必须位于配置的关节限位内，并保留 joint_limit_margin_（默认 0.03 rad）。
    if (!decode_joint_state(*message, joint_names_, position) ||
      !finite_and_within_limits(position, limits_, joint_limit_margin_))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "Rejected malformed or out-of-limit master target");
      if (canfd_abg_) {
        canfd_abg_->clear();
      }
      return;
    }
    // 这里只检查目标姿态。Ruckig 求解后会另外检查起点到目标之间的采样姿态。
    if (!collision_free(position)) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 1000, "Rejected master target: %s", last_block_reason_.c_str());
      if (hardware_enabled_) {
        trip("unsafe master target: " + last_block_reason_);
      }
      return;
    }
    const bool changed = !have_target_ || max_abs_error(position, target_position_) > 1e-8;
    const auto stamp = now();
    if (canfd_abg_) {
      const double dt = have_target_ ? (stamp - last_target_time_).seconds() : 0.0;
      canfd_abg_->observe(position, dt);
    }
    target_position_ = position;
    last_target_time_ = stamp;
    have_target_ = true;
    if (changed) {
      // 目标序号使 dry_run/Action 只处理真正变化过的新目标。
      target_sequence_++;
    }
  }

  // 以下三个控制器状态回调在硬件已使能时发现故障，会立即触发 trip()。
  void on_joint_error(const rm_ros_interfaces::msg::Jointerrorcode::SharedPtr message)
  {
    // 任一 joint_error != 0：活动状态下跳闸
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
    // udp_rm_err 报告非零错误：活动状态下跳闸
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
    // 任一关节未使能：活动状态下跳闸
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
    // 六维力保护默认关闭；启用后分别计算力和力矩三轴向量的模长，超阈值后跳闸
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

  // “新鲜”表示已经收到过数据，并且数据年龄未超过配置的超时阈值。
  bool feedback_fresh() const
  {
    return have_feedback_ && (now() - last_feedback_time_).seconds() <= feedback_timeout_s_;
  }

  bool target_fresh() const
  {
    return have_target_ && (now() - last_target_time_).seconds() <= target_timeout_s_;
  }

  // 汇总每个控制周期和服务解锁前都必须成立的安全前置条件。
  bool safety_ready(std::string & reason) const
  {
    // 1. 最近一次接受的反馈未超过 feedback_timeout 配置时限（默认 0.10 s）。
    if (!feedback_fresh()) {
      reason = "joint feedback is missing or stale";
      return false;
    }
    // 2. 最近一次接受的主臂目标未超过 target_timeout 配置时限（默认 0.20 s）。
    if (!target_fresh()) {
      reason = "master target is missing or stale";
      return false;
    }
    // 3. 若 require_enable_feedback 为 true，要求已收到反馈且六个关节全部使能。
    if (require_enable_feedback_ && (!have_enable_feedback_ || !joint_enable_ok_)) {
      reason = "joint enable feedback is missing or not all enabled";
      return false;
    }
    // 4. 若 require_error_feedback 为 true，要求已收到两类错误反馈且最近一次均无故障。
    if (require_error_feedback_ &&
      (!have_joint_error_feedback_ || !have_rm_error_feedback_ || !joint_error_ok_ || !rm_error_ok_))
    {
      reason = "controller error feedback is missing or reports a fault";
      return false;
    }
    // 5. 真实测量位置仍在配置关节限位内。
    if (!finite_and_within_limits(measured_position_, limits_)) {
      reason = "measured position is outside configured limits";
      return false;
    }
    return true;
  }

  // 运行时硬件互锁服务。启用时依次检查输出模式、启动许可、安全状态和后端可用性。
  void set_hardware_enabled(
    const std::shared_ptr<SetBool::Request> request,
    std::shared_ptr<SetBool::Response> response)
  {
    // 禁用请求直接撤销使能。如果此前已使能，则请求停止。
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
    // dry_run 永远拒绝解锁
    if (output_mode_ == "dry_run") {
      response->success = false;
      response->message = "dry_run can never enable hardware output";
      return;
    }
    // launch 参数 allow_hardware_output 为 false 时拒绝解锁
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
    // trajectory_action 要求已发现 FollowJointTrajectory Action server。
    if (output_mode_ == "trajectory_action" && !action_client_->wait_for_action_server(
        std::chrono::seconds(0)))
    {
      response->success = false;
      response->message = "FollowJointTrajectory action server is unavailable";
      return;
    }
    if (canfd_otg_) {
      if (!canfd_endpoint_ready(reason)) {
        response->success = false;
        response->message = "cannot enable: " + reason;
        return;
      }
      if (hardware_enabled_) {
        // 重复使能不重置正在跟踪的参考速度和加速度。
        response->success = true;
        response->message = "CANFD Ruckig output already enabled";
        return;
      }
      // 每次解锁以最新实测位置作为参考起点，参考速度和加速度清零，要求从臂静止。
      if (!finite_and_within_limits(measured_position_, limits_, joint_limit_margin_) ||
        !canfd_otg_->reset(measured_position_))
      {
        response->success = false;
        response->message = "cannot enable: measured position outside CANFD soft limits";
        return;
      }
      if (canfd_abg_) {
        canfd_abg_->clear();
      }
      canfd_reference_steps_ = 0;
    }
    hardware_enabled_ = true;
    last_sent_target_sequence_ = 0;
    publish_enabled();
    publish_status("hardware output enabled in " + output_mode_ + " mode");
    response->success = true;
    response->message = "hardware output enabled; live target tracking is now active";
  }

  // 控制定时器总入口。dry_run 不依赖硬件使能；两个真机后端只有在运行时解锁后执行。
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

  // 调用 teleop_core 生成满足速度/加速度限制的平滑六轴轨迹，并加当前时间戳。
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

  // 离线后端：每个新目标只生成、碰撞检查并发布调试轨迹，绝不输出硬件命令。
  void update_dry_run()
  {
    // 真实反馈新鲜 & 至少收到一个主臂目标 & 目标序列相对上次调试输出有变化
    if (!feedback_fresh() || !have_target_ || target_sequence_ == last_debug_target_sequence_) {
      return;
    }
    try {
      // 从当前真实位置到最新目标生成完整平滑轨迹
      auto trajectory = build_trajectory(measured_position_, target_position_);
      // 逐点做自碰撞检查
      if (!trajectory_collision_free(trajectory)) {
        publish_status("dry-run trajectory blocked: " + last_block_reason_);
        last_debug_target_sequence_ = target_sequence_;
        return;
      }
      // 发布调试轨迹 /rm_teleop/debug_trajectory
      debug_trajectory_publisher_->publish(trajectory);
      last_debug_target_sequence_ = target_sequence_;
      publish_status("dry-run trajectory generated; no hardware command sent");
    } catch (const std::exception & error) {
      publish_status(std::string("dry-run trajectory rejected: ") + error.what());
      last_debug_target_sequence_ = target_sequence_;
    }
  }

  // Action 后端采用串行目标策略：上一个目标未结束/未收敛时不发送新 Goal。
  void update_action()
  {
    if (action_active_) {
      return;
    }
    if (waiting_for_settle_) {
      // Action 返回成功只表示控制器完成处理；还需等待真实反馈进入目标容差。
      if (max_abs_error(measured_position_, last_goal_position_) <= goal_tolerance_) {
        waiting_for_settle_ = false;
      } else if ((now() - action_result_time_).seconds() > goal_settle_timeout_s_) {
        // Action 成功后超过配置时限（默认 3.0 s）仍未进入位置容差则跳闸。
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
    // 到位后，如果存在更新的主臂目标，再生成下一条完整轨迹
    auto trajectory = build_trajectory(measured_position_, target_position_);
    // 整条轨迹逐点通过自碰撞检查后才发送
    if (!trajectory_collision_free(trajectory)) {
      trip("trajectory collision check failed: " + last_block_reason_);
      return;
    }
    debug_trajectory_publisher_->publish(trajectory);
    FollowJointTrajectory::Goal goal;
    goal.trajectory = trajectory;
    rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions options;
    options.goal_response_callback = [this](GoalHandle::SharedPtr handle) {
        // Action server 拒绝 Goal 时立即撤销硬件使能。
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
        // 成功结果后进入反馈收敛阶段，而不是立刻发送下一个目标。
        action_result_time_ = now();
        waiting_for_settle_ = true;
      };
    action_active_ = true;
    last_goal_position_ = target_position_;
    last_sent_target_sequence_ = target_sequence_;
    action_client_->async_send_goal(goal, options);
    publish_status("FollowJointTrajectory goal sent");
  }

  bool canfd_endpoint_ready(std::string & reason)
  {
    if (count_publishers(canfd_publisher_->get_topic_name()) != 1) {
      reason = "CANFD command topic requires exactly one publisher";
      return false;
    }
    if (canfd_publisher_->get_subscription_count() != 1) {
      reason = "CANFD command topic requires exactly one matched subscriber";
      return false;
    }
    return true;
  }

  // 目标变化时在线重规划，检查通过后每个 CANFD 周期只发送一个参考点。
  void update_canfd()
  {
    std::string reason;
    if (!canfd_endpoint_ready(reason)) {
      trip(reason);
      return;
    }
    // 生成新参考前比较实测位置与上一周期参考。任一关节的绝对误差超过
    // max_tracking_error_（默认 0.20 rad）即跳闸。
    if (max_abs_error(measured_position_, canfd_otg_->state().position) > max_tracking_error_) {
      trip("CANFD tracking error exceeded limit");
      return;
    }
    // OTG 通过回调复用桥接器的软限位和 MoveIt 模型。清空上一次拒绝原因。
    last_block_reason_.clear();
    const auto position_check = [this](const JointVector & position) {
        if (!finite_and_within_limits(position, limits_, joint_limit_margin_)) {
          last_block_reason_ = "position outside CANFD soft limits";
          return false;
        }
        return collision_free(position);
      };
    auto candidate = target_position_;
    if (canfd_abg_) {
      candidate = canfd_abg_->goal((now() - last_target_time_).seconds()).value_or(target_position_);
    }
    auto next = canfd_otg_->step(candidate, position_check, reason);
    if (!next && candidate != target_position_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "ABG prediction rejected: %s; using raw target",
        reason.c_str());
      canfd_abg_->clear();
      last_block_reason_.clear();
      next = canfd_otg_->step(target_position_, position_check, reason);
    }
    if (!next) {
      if (!last_block_reason_.empty()) {
        reason += ": " + last_block_reason_;
      }
      trip(reason);
      return;
    }
    // 预检可能耗时。发送前重新确认接收超时和 CANFD 端点状态。
    if (!safety_ready(reason) || !canfd_endpoint_ready(reason)) {
      trip(reason);
      return;
    }
    // 调试话题提供参考位置和速度，CANFD 驱动只收到六轴位置和驱动选项。
    publish_debug_command(*next);
    rm_ros_interfaces::msg::Jointpos command;
    command.joint.assign(next->position.begin(), next->position.end());
    command.follow = canfd_follow_;
    command.expand = 0.0f;
    command.dof = 6;
    publish_canfd_command(command);
    ++canfd_reference_steps_;
    if (reference_state_publisher_->get_subscription_count() > 0) {
      publish_reference_state(*next);
    }
  }

  void publish_canfd_command(const rm_ros_interfaces::msg::Jointpos & command)
  {
    if (canfd_timing_publisher_->get_subscription_count() == 0) {
      canfd_publisher_->publish(command);
      return;
    }
    using namespace std::chrono;
    rm_ros_interfaces::msg::CanfdPublishTiming timing;
    timing.sequence = ++canfd_timing_sequence_;
    timing.publish_begin_steady_ns = duration_cast<nanoseconds>(
      steady_clock::now().time_since_epoch()).count();
    timing.publish_begin_system_ns = duration_cast<nanoseconds>(
      system_clock::now().time_since_epoch()).count();
    canfd_publisher_->publish(command);
    timing.publish_end_system_ns = duration_cast<nanoseconds>(
      system_clock::now().time_since_epoch()).count();
    timing.publish_end_steady_ns = duration_cast<nanoseconds>(
      steady_clock::now().time_since_epoch()).count();
    canfd_timing_publisher_->publish(timing);
  }

  // 单点轨迹消息保留 Ruckig 的 q/v/a。名义时间按步数累计，便于离线检测丢帧并计算 jerk。
  void publish_reference_state(const rm_ruckig_otg::State & state)
  {
    trajectory_msgs::msg::JointTrajectory message;
    message.header.stamp = now();
    message.joint_names.assign(joint_names_.begin(), joint_names_.end());
    auto & point = message.points.emplace_back();
    point.positions.assign(state.position.begin(), state.position.end());
    point.velocities.assign(state.velocity.begin(), state.velocity.end());
    point.accelerations.assign(state.acceleration.begin(), state.acceleration.end());
    point.time_from_start = rclcpp::Duration::from_seconds(
      static_cast<double>(canfd_reference_steps_) / control_rate_hz_);
    reference_state_publisher_->publish(message);
  }

  // 镜像发布实际生成的 CANFD 参考，便于只读观测和离线分析。
  void publish_debug_command(const rm_ruckig_otg::State & state)
  {
    sensor_msgs::msg::JointState message;
    message.header.stamp = now();
    message.name.assign(joint_names_.begin(), joint_names_.end());
    message.position.assign(state.position.begin(), state.position.end());
    message.velocity.assign(state.velocity.begin(), state.velocity.end());
    debug_command_publisher_->publish(message);
  }

  // 统一安全跳闸入口：撤销运行时使能、取消活动 Action、请求硬件停止并发布原因。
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

  // 清理 OTG 和 Action 状态。调用方要求停止且不是 dry_run 时才发布 stop 请求。
  void cancel_and_stop(bool request_hardware_stop)
  {
    if (canfd_otg_) {
      canfd_otg_->clear();
    }
    if (canfd_abg_) {
      canfd_abg_->clear();
    }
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

  // 状态和硬件使能话题都使用 transient_local QoS，保存最近一次发布值。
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

  // --------------------------- 配置参数 ---------------------------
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

  // ---------------------- 反馈、目标与状态机状态 -------------------
  JointVector measured_position_{};
  JointVector measured_velocity_{};
  JointVector target_position_{};
  JointVector last_goal_position_{};
  std::unique_ptr<rm_ruckig_otg::OnlineTrajectory> canfd_otg_;
  std::unique_ptr<rm_ruckig_otg::AbgPredictor> canfd_abg_;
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

  // -------------------------- MoveIt 模型 -------------------------
  moveit::core::RobotModelPtr robot_model_;
  const moveit::core::JointModelGroup * joint_model_group_{nullptr};
  planning_scene::PlanningScenePtr collision_scene_;
  std::unique_ptr<moveit::core::RobotState> collision_state_;

  // ------------------------- ROS 通信对象 -------------------------
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr action_client_;
  GoalHandle::SharedPtr active_goal_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Jointpos>::SharedPtr canfd_publisher_;
  rclcpp::Publisher<rm_ros_interfaces::msg::CanfdPublishTiming>::SharedPtr canfd_timing_publisher_;
  std::uint64_t canfd_timing_sequence_{0};
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr stop_publisher_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr
    debug_trajectory_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr debug_command_publisher_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr reference_state_publisher_;
  std::uint64_t canfd_reference_steps_{0};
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

// ROS 2 进程入口：单线程 spin 顺序执行订阅、服务、Action 和定时器回调。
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
