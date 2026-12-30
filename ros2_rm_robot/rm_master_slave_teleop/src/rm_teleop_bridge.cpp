// RM65 主从遥操作安全桥接节点。
//
// 数据流：RViz 主臂目标 + 真实从臂反馈 -> 限位/超时/碰撞/控制器状态检查
//          -> dry_run 调试轨迹、FollowJointTrajectory 或 CANFD 流式指令。
//
// 节点采用 fail-closed 策略：启动时硬件输出必定为锁定状态。非 dry_run 模式还必须
// 同时满足 launch 许可 allow_hardware_output=true、运行时服务使能和全部安全条件。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "moveit/collision_detection/collision_common.h"
#include "moveit/planning_scene/planning_scene.h"
#include "moveit/robot_model/robot_model.h"
#include "moveit/robot_state/robot_state.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rm_master_slave_teleop/contact_force_limit.hpp"
#include "rm_contact_admittance/controller.hpp"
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
    if (declare_parameter<bool>("require_physical_master_ready", false)) {
      physical_master_subscription_ = create_subscription<std_msgs::msg::Bool>(
        "/rm_teleop/physical_master/ready", rclcpp::QoS(1).reliable().transient_local(),
        [this](const std_msgs::msg::Bool & message) {
          physical_master_ready_ = message.data;
          last_physical_master_ready_ = std::chrono::steady_clock::now();
          if (!physical_master_ready_ && hardware_enabled_) {
            trip("physical master lost alignment, feedback or collision clearance");
          }
        });
    }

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
      trajectory_sample_period_s_ <= 0.0 || minimum_trajectory_duration_s_ <= 0.0)
    {
      throw std::runtime_error("invalid teleoperation safety parameter");
    }

    // 先建立自碰撞模型。CANFD 的六轴数组须与 MoveIt 规划组顺序一致。
    initialize_collision_model();
    initialize_contact_force_limit();
    if (output_mode_ == "canfd_stream") {
      const auto & model_joint_names = joint_model_group_->getVariableNames();
      if (!std::equal(joint_names_.begin(), joint_names_.end(), model_joint_names.begin())) {
        throw std::runtime_error("CANFD joint_names must match the collision model order");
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
      throw std::runtime_error("failed to parse teleoperation URDF/SRDF");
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

  // 真实从臂反馈回调：解码六轴位置，记录最新有效反馈的接收时间。
  void on_feedback(const sensor_msgs::msg::JointState::SharedPtr message)
  {
    JointVector position{};
    if (!decode_joint_state(*message, joint_names_, position)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Rejected malformed joint feedback");
      return;
    }
    measured_position_ = position;
    last_feedback_time_ = now();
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

  // 关节、测力与保护状态分别发布。不能用新的关节角证明错误码仍然有效。
  // 控制周期之外，恢复首帧也要检查间隔，防止一次长等待被新帧覆盖。
  using Receipt = std::optional<std::chrono::steady_clock::time_point>;

  bool status_fresh(const Receipt & last, std::chrono::steady_clock::time_point current) const
  {
    return last && current - *last <= std::chrono::duration<double>(feedback_timeout_s_);
  }

  void record_status(Receipt & last, bool required, const char * timeout)
  {
    const auto current = std::chrono::steady_clock::now();
    if (hardware_enabled_ && required && !status_fresh(last, current)) {
      trip(timeout);
    }
    last = current;
  }

  void on_joint_error(const rm_ros_interfaces::msg::Jointerrorcode::SharedPtr message)
  {
    // 任一 joint_error != 0：活动状态下跳闸
    record_status(joint_error_time_, require_error_feedback_, "joint error feedback timed out");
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
    record_status(rm_error_time_, require_error_feedback_, "robot error feedback timed out");
    rm_error_ok_ = message->err_len == message->err.size() &&
      std::all_of(message->err.begin(), message->err.end(),
      [](std::int32_t value) {return value == 0;});
    if (!rm_error_ok_ && hardware_enabled_) {
      trip("robot error reported by controller");
    }
  }

  void on_joint_enable(const rm_ros_interfaces::msg::Jointenflag::SharedPtr message)
  {
    // 任一关节未使能：活动状态下跳闸
    record_status(joint_enable_time_, require_enable_feedback_, "joint enable feedback timed out");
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

  void initialize_contact_force_limit()
  {
    if (!declare_parameter<bool>("canfd_contact_force_limit_enabled", false) || output_mode_ != "canfd_stream") {
      return;
    }
    contact_warning_n_ = declare_parameter<double>("canfd_contact_warning_n", 0.0);
    contact_limit_n_ = declare_parameter<double>("canfd_contact_limit_n", 0.0);
    contact_stop_n_ = declare_parameter<double>("canfd_contact_stop_n", 0.0);
    contact_stop_torque_nm_ = declare_parameter<double>("canfd_contact_stop_torque_nm", 0.0);
    contact_enter_n_ = declare_parameter<double>("canfd_contact_enter_n", 10.0);
    contact_exit_n_ = declare_parameter<double>("canfd_contact_exit_n", 1.0);
    contact_braking_distance_m_ = declare_parameter<double>("canfd_contact_braking_distance_m", 0.0);
    contact_braking_time_s_ = declare_parameter<double>("canfd_contact_braking_time_s", 0.0);
    contact_retreat_measured_tolerance_m_ = declare_parameter<double>(
      "canfd_contact_retreat_measured_tolerance_m", contact_retreat_numeric_tolerance_m);
    contact_retreat_max_steps_ = declare_parameter<int>("canfd_contact_retreat_max_steps", 1);
    if (declare_parameter<bool>("canfd_contact_admittance_enabled", false)) {
      contact_admittance_release_n_ = declare_parameter<double>(
        "canfd_contact_admittance_release_n", contact_limit_n_);
      contact_admittance_desired_force_n_ = declare_parameter<double>(
        "canfd_contact_admittance_desired_force_n", contact_admittance_release_n_);
      contact_admittance_parameters_ = rm_contact_admittance::Parameters{
        declare_parameter<double>("canfd_contact_admittance_mass_kg", 0.0),
        declare_parameter<double>("canfd_contact_admittance_damping_n_s_m", 0.0),
        declare_parameter<double>("canfd_contact_admittance_stiffness_n_m", 0.0),
        declare_parameter<double>("canfd_contact_admittance_max_velocity_m_s", 0.0),
        declare_parameter<double>("canfd_contact_admittance_max_acceleration_m_s2", 0.0),
        declare_parameter<double>("canfd_contact_admittance_max_travel_m", 0.20),
        declare_parameter<double>("canfd_contact_admittance_max_approach_m", 0.01)};
      const auto & admittance = *contact_admittance_parameters_;
      if (!rm_contact_admittance::valid(admittance) ||
        !(contact_exit_n_ <= contact_admittance_release_n_ &&
        contact_admittance_release_n_ <= contact_limit_n_) ||
        !(0.0 < contact_admittance_desired_force_n_ &&
        contact_admittance_desired_force_n_ <= contact_admittance_release_n_) ||
        admittance.max_retreat_m > 0.20 || admittance.max_approach_m > 0.01)
      {
        throw std::runtime_error("invalid CANFD contact admittance parameters");
      }
    }
    contact_retreat_joint_limit_rad_ =
      declare_parameter<double>("canfd_contact_retreat_joint_limit_rad", 0.03);
    const auto offset = declare_parameter<std::vector<double>>(
      "canfd_contact_tcp_offset_m", std::vector<double>{});
    contact_tip_ = joint_model_group_->isChain() ?
      joint_model_group_->getLinkModels().back() : nullptr;
    if (!contact_tip_ ||
      robot_model_->getModelFrame() != "base_link" || offset.size() != 3 ||
      !(contact_retreat_joint_limit_rad_ > 0.0 && contact_retreat_joint_limit_rad_ <= 0.05) ||
      !std::isfinite(contact_braking_distance_m_) || contact_braking_distance_m_ < 0.0 ||
      !std::isfinite(contact_braking_time_s_) || contact_braking_time_s_ < 0.0 ||
      !std::isfinite(contact_retreat_measured_tolerance_m_) ||
      contact_retreat_measured_tolerance_m_ < 0.0 ||
      contact_retreat_max_steps_ < 1 ||
      ((contact_braking_distance_m_ == 0.0) != (contact_braking_time_s_ == 0.0)) ||
      !std::all_of(offset.begin(), offset.end(), [](double x) {return std::isfinite(x);}) ||
      !(0.0 < contact_exit_n_ && contact_exit_n_ < contact_enter_n_ &&
      contact_enter_n_ <= contact_warning_n_ && contact_warning_n_ < contact_limit_n_ &&
      contact_limit_n_ < contact_stop_n_ && contact_stop_n_ <= 200.0 &&
      0.0 < contact_stop_torque_nm_ && contact_stop_torque_nm_ <= 7.0))
    {
      throw std::runtime_error("invalid CANFD contact limits, model frame or TCP offset");
    }
    contact_tcp_offset_ = Eigen::Vector3d(offset[0], offset[1], offset[2]);
    contact_wrench_subscription_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
      "/rm_contact_force/filtered_wrench", rclcpp::SensorDataQoS(),
      std::bind(&TeleopBridge::on_contact_wrench, this, std::placeholders::_1));
    contact_status_subscription_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/rm_contact_force/status", rclcpp::SensorDataQoS(),
      std::bind(&TeleopBridge::on_contact_status, this, std::placeholders::_1));
  }

  void on_contact_status(const diagnostic_msgs::msg::DiagnosticArray::SharedPtr message)
  {
    // 每次收到新消息先撤销就绪状态。数组为空或缺少匹配项时，保持 false。
    contact_payload_ready_ = false;
    // 保存诊断消息的发布时间，供 safety_ready() 检查状态是否过期。
    contact_status_stamp_ = rclcpp::Time(message->header.stamp, get_clock()->get_clock_type());
    for (const auto & status : message->status) {
      // 诊断头声明补偿输出坐标系。hardware_id 标识传感器，可能与末端连杆不同。
      // 兼容未填写诊断头的旧发布者。
      const auto & frame = message->header.frame_id.empty() ? status.hardware_id :
        message->header.frame_id;
      if (status.name != "RM contact force controller" || frame != contact_tip_->getName()) {
        continue;
      }
      const auto validated = std::find_if(status.values.begin(), status.values.end(), [](const auto & value) {
          return value.key == "compensation_validated";
        });
      const bool ready = validated != status.values.end() ? validated->value == "True" :
        std::any_of(status.values.begin(), status.values.end(), [](const auto & value) {
          return value.key == "payload_identified" && value.value == "True";
        });
      // 训练和验证采样的状态文本都以 "collecting " 开头。rfind(..., 0) 只检查开头。
      const bool collecting = std::any_of(status.values.begin(), status.values.end(), [](const auto & value) {
          return value.key == "payload_status" && value.value.rfind("collecting ", 0) == 0;
        });
      // 诊断为 OK、已应用通过验证的补偿、当前未采样才置为就绪。
      // 测力本身是否有效、新鲜，仍由 safety_ready() 另行检查。
      contact_payload_ready_ = status.level == status.OK && ready && !collecting;
      return;
    }
  }

  void on_contact_wrench(const geometry_msgs::msg::WrenchStamped::SharedPtr message)
  {
    // 输入是力控节点已补偿、扣偏和滤波后的六维力。当前配置下，力和力矩均以规划组的末端连杆坐标系表达。
    // 给消息时间戳指定桥所用的时钟类型，便于与 now() 和上一帧时间比较。
    const rclcpp::Time stamp(message->header.stamp, get_clock()->get_clock_type());
    const Eigen::Vector3d force(message->wrench.force.x, message->wrench.force.y, message->wrench.force.z);
    const Eigen::Vector3d torque(
      message->wrench.torque.x, message->wrench.torque.y, message->wrench.torque.z);
    // 先检查坐标系、数值和测力时效，再确认从臂反馈可用于计算姿态。
    // 任一项失败就标记测力无效，后续控制周期会通过 safety_ready() 处理。
    if (message->header.frame_id != contact_tip_->getName() || !force.allFinite() ||
      !torque.allFinite() || !contact_fresh(stamp) || !feedback_fresh())
    {
      contact_wrench_valid_ = false;
      return;
    }
    if (stamp <= contact_wrench_stamp_) {
      // 重复或乱序帧无法刷新反馈时间，也无法推进接触确认计时。
      return;
    }
    // 覆盖缓存前先看上一帧是否有效且仍在时效内。首帧、无效帧之后或超时恢复时重新计时。
    const bool continuous = contact_wrench_valid_ && contact_fresh(contact_wrench_stamp_);
    contact_wrench_stamp_ = stamp;
    contact_wrench_valid_ = true;
    // 用从臂实测姿态把反力方向旋转到固定基座系。TCP 偏移只影响运动映射。
    const auto pose = contact_tcp_pose(
      *collision_state_, joint_model_group_, contact_tip_, contact_tcp_offset_, measured_position_);
    // linear() 取位姿的旋转部分。旋转改变反力的坐标分量，但保留合力大小。
    contact_force_base_ = pose.linear() * force;
    // 停止门限只比较末端连杆原点处的力矩模长，无需旋转力矩或换算参考点。
    contact_torque_norm_ = torque.norm();
    if (!continuous) {
      // 反馈中断后重新积累连续样本，避免把断流时间计入接触或释放确认。
      contact_confirmed_ = false;
      contact_transition_start_.reset();
      contact_below_exit_since_.reset();
    }
    const double force_n = contact_force_base_.norm();
    latch_contact_motion(force_n, stamp);
    // 未确认接触时，合力达到进入门限才开始确认。已有接触时，合力降到退出门限才开始释放。
    // 确认状态用于观测，限力使用前面已写入缓存的反力向量，不等待确认计时结束。
    const bool transitioning = contact_confirmed_ ? force_n <= contact_exit_n_ : force_n >= contact_enter_n_;
    if (!transitioning) {
      // 条件一旦中断，丢弃本轮起点。下一次满足条件时从头计时。
      contact_transition_start_.reset();
      return;
    }
    if (!contact_transition_start_) {
      // 只记第一帧满足条件的时间，后续连续合格帧用它计算已经维持了多久。
      contact_transition_start_ = stamp;
    }
    // 进入接触需要持续 100 ms，释放只需 40 ms。翻转状态后清空计时，为下一次切换做准备。
    if ((stamp - *contact_transition_start_).seconds() >= (contact_confirmed_ ? 0.04 : 0.10)) {
      contact_confirmed_ = !contact_confirmed_;
      contact_transition_start_.reset();
      RCLCPP_INFO(get_logger(), "CANFD contact %s (%.2f N)", contact_confirmed_ ? "confirmed" : "released", force_n);
    }
  }

  void latch_contact_motion(double force_n, const rclcpp::Time & stamp)
  {
    if (!hardware_enabled_) {
      return;
    }
    if (force_n >= contact_warning_n_) {
      contact_limiting_ = true;
      contact_limit_direction_ = contact_force_base_ / force_n;
    }
    if (!contact_admittance_parameters_ &&
      force_n >= contact_limit_n_ && !contact_retreat_direction_)
    {
      // 记住最先跨过调节上限的方向，下一次控制前合力回落也会触发退让。
      contact_retreat_direction_ = contact_limit_direction_;
    }
    if (force_n > contact_exit_n_) {
      contact_below_exit_since_.reset();
    } else if (!contact_below_exit_since_) {
      contact_below_exit_since_ = stamp;
    }
  }

  bool contact_fresh(const rclcpp::Time & stamp) const
  {
    const double age = (now() - stamp).seconds();
    return stamp.nanoseconds() != 0 && age >= 0.0 && age <= 0.10;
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
    if (physical_master_subscription_ &&
      (!physical_master_ready_ || physical_master_subscription_->get_publisher_count() != 1 ||
      std::chrono::steady_clock::now() - last_physical_master_ready_ >
      std::chrono::duration<double>(target_timeout_s_)))
    {
      reason = "physical master readiness is missing, false or stale";
      return false;
    }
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
    const auto current = std::chrono::steady_clock::now();
    if (require_enable_feedback_ && (!status_fresh(joint_enable_time_, current) || !joint_enable_ok_)) {
      reason = "joint enable feedback is missing, stale or not all enabled";
      return false;
    }
    // 4. 若 require_error_feedback 为 true，要求已收到两类错误反馈且最近一次均无故障。
    if (require_error_feedback_ &&
      (!status_fresh(joint_error_time_, current) || !status_fresh(rm_error_time_, current) ||
      !joint_error_ok_ || !rm_error_ok_))
    {
      reason = "controller error feedback is missing, stale or reports a fault";
      return false;
    }
    // 5. 真实测量位置仍在配置关节限位内。
    if (!finite_and_within_limits(measured_position_, limits_)) {
      reason = "measured position is outside configured limits";
      return false;
    }
    if (contact_tip_) {
      if (!contact_payload_ready_ || !contact_wrench_valid_ ||
        !contact_fresh(contact_status_stamp_) || !contact_fresh(contact_wrench_stamp_))
      {
        reason = "validated compensated wrench feedback missing, stale or invalid";
        return false;
      }
      if (contact_force_base_.norm() >= contact_stop_n_ || contact_torque_norm_ >= contact_stop_torque_nm_) {
        reason = "contact force or torque stop limit exceeded";
        return false;
      }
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

  Eigen::Vector3d contact_position(const JointVector & joints)
  {
    return contact_tcp_pose(
      *collision_state_, joint_model_group_, contact_tip_, contact_tcp_offset_, joints).translation();
  }

  bool prepare_contact_retreat(const JointVector & reference)
  {
    const auto & direction = *contact_retreat_direction_;
    const bool above_limit = contact_force_base_.norm() >= contact_limit_n_;
    if (above_limit && contact_force_base_.dot(direction) <= 0.0) {
      trip("CANFD contact force direction changed during retreat");
      return false;
    }
    constexpr double step_m = 0.001;
    if (!contact_retreat_goal_) {
      // 锁定首段卸载方向和原点。主臂和 ABG 不得覆盖退让目标。
      contact_retreat_goal_ = contact_retreat_goal(
        *collision_state_, joint_model_group_, contact_tip_, contact_tcp_offset_,
        reference, step_m * direction, contact_retreat_joint_limit_rad_);
      if (!contact_retreat_goal_) {
        trip("CANFD contact retreat goal could not be mapped to joint space");
        return false;
      }
      contact_retreat_origin_ = contact_position(reference);
      contact_retreat_measured_origin_ = contact_position(measured_position_);
      contact_retreat_start_ = std::chrono::steady_clock::now();
      contact_retreat_step_start_ = contact_retreat_start_;
      contact_retreat_steps_ = 1;
      RCLCPP_INFO(get_logger(), "CANFD contact retreat started");
      return true;
    }

    if (contact_retreat_max_steps_ == 1 || !above_limit) {
      return true;
    }
    // 下一段开始前，参考和实测都必须先到达当前退让目标附近。
    const bool reference_arrived = max_abs_error(reference, *contact_retreat_goal_) <= 1e-8;
    constexpr double measured_goal_tolerance_m = 0.0001;
    const bool feedback_arrived = (contact_position(measured_position_) -
      contact_position(*contact_retreat_goal_)).norm() <= measured_goal_tolerance_m;
    const auto now_steady = std::chrono::steady_clock::now();
    if (!reference_arrived || !feedback_arrived) {
      if (std::chrono::duration<double>(now_steady - contact_retreat_step_start_).count() >
        goal_settle_timeout_s_)
      {
        trip("CANFD contact retreat did not reach its step target");
        return false;
      }
      return true;
    }
    if (contact_retreat_steps_ >= contact_retreat_max_steps_) {
      trip("CANFD contact retreat travel limit reached while force remains high");
      return false;
    }
    auto next_goal = contact_retreat_goal(
      *collision_state_, joint_model_group_, contact_tip_, contact_tcp_offset_,
      reference, step_m * direction, contact_retreat_joint_limit_rad_);
    if (!next_goal) {
      trip("CANFD contact retreat goal could not be mapped to joint space");
      return false;
    }
    contact_retreat_goal_ = next_goal;
    contact_retreat_step_start_ = now_steady;
    ++contact_retreat_steps_;
    RCLCPP_INFO(get_logger(), "CANFD contact retreat continued (step %d)", contact_retreat_steps_);
    return true;
  }

  bool check_contact_retreat(const JointVector & reference, const JointVector & next)
  {
    const auto & direction = *contact_retreat_direction_;
    const double before = (contact_position(reference) - contact_retreat_origin_).dot(direction);
    const double after = (contact_position(next) - contact_retreat_origin_).dot(direction);
    const double measured =
      (contact_position(measured_position_) - contact_retreat_measured_origin_).dot(direction);
    constexpr double tolerance_m = contact_retreat_numeric_tolerance_m;
    if (contact_admittance_parameters_) {
      const double travel_limit = contact_admittance_parameters_->max_retreat_m -
        (contact_admittance_used_m_ - contact_admittance_.position());
      if (after > travel_limit + tolerance_m ||
        measured > travel_limit + contact_retreat_measured_tolerance_m_)
      {
        trip("CANFD contact admittance exceeded its travel limit");
        return false;
      }
    }
    const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - contact_retreat_start_).count();
    // Ruckig 先消化上一拍的速度与加速度。参考和实测都要留在制动位移预算内。
    if (contact_retreat_exceeds_braking_distance(
        after, measured, contact_braking_distance_m_, contact_retreat_measured_tolerance_m_) ||
      (!contact_retreat_reversing_ && contact_braking_time_s_ > 0.0 && elapsed > contact_braking_time_s_) ||
      (!contact_retreat_reversing_ && contact_braking_time_s_ == 0.0 && after < before - tolerance_m) ||
      (contact_retreat_reversing_ && after < contact_retreat_furthest_m_ - tolerance_m))
    {
      trip("CANFD contact retreat exceeded braking bounds or resumed pushing");
      return false;
    }
    if (!contact_retreat_reversing_ && after > before + tolerance_m) {
      contact_retreat_reversing_ = true;
      contact_retreat_furthest_m_ = after;
    }
    if (contact_retreat_reversing_) {
      contact_retreat_furthest_m_ = std::max(contact_retreat_furthest_m_, after);
    }
    return true;
  }

  bool prepare_contact_admittance(const JointVector & reference)
  {
    const double force_n = contact_force_base_.norm();
    if (!contact_travel_direction_ && force_n >= contact_warning_n_) {
      contact_travel_direction_ = contact_force_base_ / force_n;
      contact_travel_reference_origin_ = contact_position(reference);
      contact_travel_measured_origin_ = contact_position(measured_position_);
    }
    if (!contact_retreat_direction_ && force_n <= contact_limit_n_) {
      return true;
    }
    if (contact_retreat_direction_ && force_n < contact_admittance_release_n_) {
      contact_retreat_direction_.reset();
      contact_retreat_goal_.reset();
      if (canfd_abg_) {
        canfd_abg_->clear();
      }
      RCLCPP_INFO(get_logger(), "CANFD contact admittance ended; Ruckig tracking resumed");
      return true;
    }
    const auto now_steady = std::chrono::steady_clock::now();
    if (!contact_retreat_direction_) {
      contact_retreat_direction_ = contact_force_base_ / force_n;
      contact_retreat_origin_ = contact_position(reference);
      contact_retreat_measured_origin_ = contact_position(measured_position_);
      contact_retreat_start_ = now_steady;
      contact_retreat_reversing_ = false;
      contact_retreat_furthest_m_ = 0.0;
      contact_admittance_.reset();
      contact_admittance_progress_m_ = 0.0;
      contact_admittance_progress_time_ = now_steady;
      RCLCPP_INFO(get_logger(), "CANFD contact retreat started (admittance)");
    }
    const auto & direction = *contact_retreat_direction_;
    const double force_error_n = force_n - contact_admittance_desired_force_n_;
    const bool above_target = force_error_n > 0.0;
    if (above_target && contact_force_base_.dot(direction) <= 0.0) {
      trip("CANFD contact force direction changed during retreat");
      return false;
    }
    const double measured =
      (contact_position(measured_position_) - contact_retreat_measured_origin_).dot(direction);
    const double planned = (contact_position(reference) - contact_retreat_origin_).dot(direction);
    const auto & parameters = *contact_admittance_parameters_;
    // Leave room for servo tracking and the commanded stop within the hard envelope.
    const double retreat_margin_m = std::min(0.0005, 0.05 * parameters.max_retreat_m);
    const double remaining = std::max(
      0.0, parameters.max_retreat_m - retreat_margin_m - contact_admittance_used_m_);
    constexpr double progress_resolution_m = 0.00005;
    // At or below the desired force, only positive force error can demand progress.
    if (!above_target || measured >= contact_admittance_progress_m_ + progress_resolution_m) {
      contact_admittance_progress_m_ = measured;
      contact_admittance_progress_time_ = now_steady;
    }
    if (above_target && remaining <= contact_retreat_numeric_tolerance_m &&
      measured + progress_resolution_m >= contact_admittance_.position())
    {
      trip("CANFD contact admittance travel limit reached while force remains high");
      return false;
    }
    if (above_target &&
      std::chrono::duration<double>(now_steady - contact_admittance_progress_time_).count() >
      goal_settle_timeout_s_)
    {
      trip("CANFD contact admittance made no measured retreat progress");
      return false;
    }
    contact_admittance_used_m_ += contact_admittance_.step(
      parameters, force_error_n, measured, 1.0 / control_rate_hz_, remaining);
    contact_retreat_goal_ = contact_retreat_goal(
      *collision_state_, joint_model_group_, contact_tip_, contact_tcp_offset_, reference,
      std::max(0.0, contact_admittance_.position() - planned) * direction,
      contact_retreat_joint_limit_rad_);
    if (!contact_retreat_goal_) {
      trip("CANFD contact admittance goal could not be mapped to joint space");
      return false;
    }
    return true;
  }

  bool check_contact_travel(const JointVector & next)
  {
    if (!contact_travel_direction_) {
      return true;
    }
    const auto & direction = *contact_travel_direction_;
    const double reference = (contact_position(next) - contact_travel_reference_origin_).dot(direction);
    const double measured =
      (contact_position(measured_position_) - contact_travel_measured_origin_).dot(direction);
    const auto limit = rm_contact_admittance::travel_limit(
      *contact_admittance_parameters_, reference, measured, contact_retreat_numeric_tolerance_m,
      contact_retreat_measured_tolerance_m_);
    if (limit == rm_contact_admittance::TravelLimit::none) {
      return true;
    }
    trip(limit == rm_contact_admittance::TravelLimit::approach ?
      "CANFD contact admittance approach travel limit reached" :
      "CANFD contact admittance retreat travel limit reached");
    return false;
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
    // 限力以 Ruckig 上一拍参考为运动起点。反力方向已在测力回调中用实测姿态计算。
    const JointVector reference = canfd_otg_->state().position;
    if (contact_tip_ && !contact_limiting_) {
      // 刚使能时可能还没收到新测力帧，先使用已有的有效测力。
      latch_contact_motion(contact_force_base_.norm(), contact_wrench_stamp_);
    }
    if (contact_admittance_parameters_) {
      const bool was_retreating = contact_retreat_direction_.has_value();
      if (!prepare_contact_admittance(reference)) {
        return;
      }
      if (was_retreating && !contact_retreat_direction_) {
        candidate = target_position_;
      }
    } else if (contact_retreat_direction_ && !prepare_contact_retreat(reference)) {
      return;
    }
    if (contact_limiting_ && contact_below_exit_since_ &&
      (contact_wrench_stamp_ - *contact_below_exit_since_).seconds() >= 0.04)
    {
      // 卸载完成且原始主臂目标已退出压入侧，才恢复跟随，避免追赶旧目标造成二次接触。
      if (!contact_retreat_goal_ ||
        (max_abs_error(reference, *contact_retreat_goal_) <= 1e-8 &&
        (contact_position(target_position_) - contact_position(reference)).dot(
          *contact_retreat_direction_) > 1e-6))
      {
        reset_contact_motion();
        candidate = target_position_;
        if (canfd_abg_) {
          canfd_abg_->clear();
        }
      }
    }
    double approach_remaining_m = 0.0;
    if (contact_travel_direction_) {
      const auto & direction = *contact_travel_direction_;
      const double travel = (contact_position(reference) - contact_travel_reference_origin_).dot(direction);
      const double bound = contact_admittance_parameters_->max_approach_m;
      const double stopping_margin_m = std::min(0.0002, 0.02 * bound);
      approach_remaining_m = std::max(0.0, bound - stopping_margin_m + travel);
      if (!contact_retreat_goal_ && approach_remaining_m <= contact_retreat_numeric_tolerance_m &&
        (contact_position(candidate) - contact_position(reference)).dot(direction) <
        -contact_retreat_numeric_tolerance_m &&
        max_abs_error(canfd_otg_->state().velocity, JointVector{}) <= 1e-4)
      {
        trip("CANFD contact admittance approach travel limit reached");
        return;
      }
    }
    const auto step = [&](const JointVector & goal) -> std::optional<rm_ruckig_otg::State> {
        if (contact_retreat_goal_) {
          return canfd_otg_->step(*contact_retreat_goal_, position_check, reason);
        }
        if (!contact_limiting_) {
          return canfd_otg_->step(goal, position_check, reason);
        }
        // 低于预警值后仍限制压入，直到连续确认脱离。低力时沿用最近可靠的反力方向。
        const double force_n = std::max(contact_force_base_.norm(), contact_warning_n_);
        const auto limited = limit_contact_goal(
          *collision_state_, joint_model_group_, contact_tip_, contact_tcp_offset_, reference, goal,
          force_n * contact_limit_direction_, contact_warning_n_, contact_limit_n_, 1.0 / control_rate_hz_,
          contact_travel_direction_ ? &*contact_travel_direction_ : nullptr, approach_remaining_m);
        if (!limited) {
          reason = "contact force goal could not be mapped to joint space";
          return std::nullopt;
        }
        return canfd_otg_->step(*limited, position_check, reason);
      };
    auto next = step(candidate);
    if (!next && !contact_retreat_goal_ && candidate != target_position_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "ABG prediction rejected: %s; using raw target",
        reason.c_str());
      canfd_abg_->clear();
      last_block_reason_.clear();
      // ABG 回退只替换主臂候选，原始目标也经过同一个限力入口。
      next = step(target_position_);
    }
    if (!next) {
      if (!last_block_reason_.empty()) {
        reason += ": " + last_block_reason_;
      }
      trip(reason);
      return;
    }
    if (!check_contact_travel(next->position) ||
      (contact_retreat_goal_ && !check_contact_retreat(reference, next->position)))
    {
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
    reset_contact_motion();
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

  void reset_contact_motion()
  {
    contact_limiting_ = false;
    contact_below_exit_since_.reset();
    contact_retreat_direction_.reset();
    contact_retreat_goal_.reset();
    contact_retreat_steps_ = 0;
    contact_retreat_reversing_ = false;
    contact_retreat_furthest_m_ = 0.0;
    contact_admittance_used_m_ = 0.0;
    contact_travel_direction_.reset();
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
  bool physical_master_ready_{false};
  std::chrono::steady_clock::time_point last_physical_master_ready_{};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr physical_master_subscription_;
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
  double max_force_n_{25.0};
  double max_torque_nm_{5.0};

  // ---------------------- 反馈、目标与状态机状态 -------------------
  JointVector measured_position_{};
  JointVector target_position_{};
  JointVector last_goal_position_{};
  std::unique_ptr<rm_ruckig_otg::OnlineTrajectory> canfd_otg_;
  std::unique_ptr<rm_ruckig_otg::AbgPredictor> canfd_abg_;
  bool have_feedback_{false};
  bool have_target_{false};
  Receipt joint_error_time_;
  Receipt rm_error_time_;
  Receipt joint_enable_time_;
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

  const moveit::core::LinkModel * contact_tip_{nullptr};
  Eigen::Vector3d contact_tcp_offset_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d contact_force_base_{Eigen::Vector3d::Zero()};
  double contact_warning_n_{0.0}, contact_limit_n_{0.0}, contact_stop_n_{0.0};
  double contact_stop_torque_nm_{0.0}, contact_torque_norm_{0.0};
  double contact_enter_n_{0.0}, contact_exit_n_{0.0};
  bool contact_payload_ready_{false}, contact_wrench_valid_{false}, contact_confirmed_{false};
  rclcpp::Time contact_wrench_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time contact_status_stamp_{0, 0, RCL_ROS_TIME};
  std::optional<rclcpp::Time> contact_transition_start_;
  bool contact_limiting_{false}, contact_retreat_reversing_{false};
  double contact_braking_distance_m_{0.0}, contact_braking_time_s_{0.0};
  double contact_retreat_measured_tolerance_m_{contact_retreat_numeric_tolerance_m};
  int contact_retreat_max_steps_{1}, contact_retreat_steps_{0};
  double contact_retreat_joint_limit_rad_{0.03};
  double contact_retreat_furthest_m_{0.0};
  std::optional<rm_contact_admittance::Parameters> contact_admittance_parameters_;
  double contact_admittance_release_n_{0.0};
  double contact_admittance_desired_force_n_{0.0};
  rm_contact_admittance::Controller contact_admittance_;
  double contact_admittance_used_m_{0.0};
  std::optional<Eigen::Vector3d> contact_travel_direction_;
  Eigen::Vector3d contact_travel_reference_origin_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d contact_travel_measured_origin_{Eigen::Vector3d::Zero()};
  double contact_admittance_progress_m_{0.0};
  std::chrono::steady_clock::time_point contact_admittance_progress_time_;
  Eigen::Vector3d contact_limit_direction_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d contact_retreat_origin_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d contact_retreat_measured_origin_{Eigen::Vector3d::Zero()};
  std::optional<Eigen::Vector3d> contact_retreat_direction_;
  std::optional<JointVector> contact_retreat_goal_;
  std::optional<rclcpp::Time> contact_below_exit_since_;
  std::chrono::steady_clock::time_point contact_retreat_start_;
  std::chrono::steady_clock::time_point contact_retreat_step_start_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr contact_wrench_subscription_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr contact_status_subscription_;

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
