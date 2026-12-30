#include "gravity_compensation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"

void GravityCompensationController::configure(
  const std::vector<std::string> & joint_names, bool supports_feedforward_torque,
  const std::vector<double> & motor_torque_limits)
{
  // 只在启动时读取，避免控制期间改变模型零位、方向或力矩上限。
  const auto startup_only = rcl_interfaces::msg::ParameterDescriptor().set__read_only(true);
  const bool enabled = node_.declare_parameter("gravity_compensation_enabled", false, startup_only);
  GravityConfig config{
    node_.declare_parameter("gravity_urdf", std::string{}, startup_only),
    node_.declare_parameter("gravity_in_base_m_s2",
      std::vector<double>{0.0, 0.0, -9.80665}, startup_only),
    node_.declare_parameter("gravity_model_joint_directions", std::vector<int64_t>{}, startup_only),
    node_.declare_parameter("gravity_model_joint_offsets_rad", std::vector<double>{}, startup_only),
    node_.declare_parameter("gravity_torque_limits_nm", std::vector<double>{}, startup_only),
    node_.declare_parameter("gravity_scale", 1.0, startup_only),
    node_.declare_parameter("gravity_joint_scales",
      std::vector<double>(joint_names.size(), 1.0), startup_only)
  };
  ramp_s_ = node_.declare_parameter("gravity_ramp_s", 0.75, startup_only);
  feedback_timeout_ = std::chrono::milliseconds(
    node_.declare_parameter("gravity_feedback_timeout_ms", int64_t{50}, startup_only));
  feedback_.resize(joint_names.size());// 每个关节的反馈时间及故障状态
  positions_.resize(joint_names.size());// 每个关节的最新 ROS 位置
  torque_.resize(joint_names.size());// 每个关节的重力补偿力矩
  if (feedback_timeout_.count() <= 0 || joint_names.empty()) {
    throw std::invalid_argument("invalid master feedback watchdog configuration");
  }
  if (!enabled) {
    return;
  }
  if (!supports_feedforward_torque || !std::isfinite(ramp_s_) || ramp_s_ < 0.0 ||
    motor_torque_limits.size() != joint_names.size() ||
    config.torque_limits_nm.size() != joint_names.size())
  {
    throw std::invalid_argument("gravity compensation requires operation control and valid timing and limits");
  }
  for (std::size_t i = 0; i < motor_torque_limits.size(); ++i) {
    if (config.torque_limits_nm[i] > motor_torque_limits[i]) {
      throw std::invalid_argument("gravity torque limit exceeds motor command range");
    }
  }

  model_ = std::make_unique<GravityCompensation>(std::move(config), joint_names);
}

bool GravityCompensationController::active() const
{
  return configured() && teleoperation_enabled_;
}

bool GravityCompensationController::feedback_fresh(Clock::time_point now) const
{
  // 各轴独立计时。缺少任一关节角就不能用整组姿态计算重力力矩。
  return std::all_of(feedback_.begin(), feedback_.end(), [this, now](const Feedback & joint) {
    return joint.received != Clock::time_point{} &&
      now - joint.received <= feedback_timeout_ && !joint.fault;
  });
}

bool GravityCompensationController::has_usable_feedback() const
{
  const auto now = Clock::now();
  return !fault_latched_ && now - last_update_ <= feedback_timeout_ && feedback_fresh(now);
}

std::optional<GravityCompensationController::PositionMode>
GravityCompensationController::set_teleoperation(bool enabled)
{
  // 即使拒绝切换，也要记录按钮仍被按住，防止按住时复位。
  button_pressed_ = enabled;
  if (teleoperation_enabled_ == enabled) {
    return std::nullopt;
  }
  const auto now = Clock::now();
  const bool ready = has_usable_feedback();
  if (enabled && !ready) {
    RCLCPP_WARN(node_.get_logger(),
      "Cannot enter gravity-compensated teleoperation without fresh, fault-free feedback");
    return std::nullopt;
  }

  teleoperation_enabled_ = enabled;
  started_ = now;
  clear_torque();

  // 退出时使用实测姿态保持。反馈无效时，驱动等待新的位置命令再恢复增益。
  const bool restore_gains = !enabled && ready;
  return PositionMode{restore_gains, restore_gains};
}

void GravityCompensationController::on_feedback(
  std::size_t joint_index, double ros_position, bool fault, bool running)
{
  const auto now = Clock::now();
  auto & joint = feedback_[joint_index];
  // 即使发送线程曾被阻塞，也不能让迟到的新帧覆盖已发生的断流。
  if (feedback_established_ && now - joint.received > feedback_timeout_) {
    latch_fault("CAN joint feedback gap");
  }
  positions_[joint_index] = ros_position;
  // 允许上电时从 Reset 进入 Run。首组有效反馈之后退出 Run 必须人工处理。
  joint = {now, fault || !running || !std::isfinite(ros_position)};
  if (joint.fault && (running || fault || feedback_established_)) {
    on_motor_fault();
  }
  feedback_established_ = feedback_established_ || feedback_fresh(now);
}

void GravityCompensationController::on_send_failure()
{
  latch_fault("CAN command could not be sent");
}

bool GravityCompensationController::reset_fault(std::string & message)
{
  const auto now = Clock::now();
  if (!fault_latched_) {
    message = "no master fault latched";
  } else if (button_pressed_ || teleoperation_enabled_) {
    message = "release master button before reset";
  } else if (now - last_update_ > feedback_timeout_ || !feedback_fresh(now) || healthy_since_ == Clock::time_point{} ||
             now - healthy_since_ < std::chrono::milliseconds(500)) {
    message = "require 500 ms of healthy CAN feedback and command transmission";
  } else {
    fault_latched_ = false;
    message = "master fault reset; no motion requested";
    return true;
  }
  return false;
}

void GravityCompensationController::update()
{
  const auto now = Clock::now();
  if (feedback_established_ && last_update_ != Clock::time_point{} &&
      now - last_update_ > feedback_timeout_) {
    latch_fault("master control loop stalled");
  }
  last_update_ = now;
  // 对齐和关闭重力补偿时也监视反馈。上电未收齐首组反馈时禁止跟踪。
  if (!feedback_fresh(now)) {
    if (feedback_established_) {
      latch_fault("CAN feedback stale or motor fault");
    }
    return;
  }
  if (fault_latched_ && healthy_since_ == Clock::time_point{}) {
    healthy_since_ = now;
  }
  if (!active() || fault_latched_) {
    return;
  }

  const auto elapsed = std::chrono::duration<double>(now - started_).count();
  const double ramp = ramp_s_ == 0.0 ? 1.0 : std::min(elapsed / ramp_s_, 1.0);
  if (!model_->compute(positions_, ramp, torque_)) {
    latch_fault("non-finite model state or torque");
  }
}

double GravityCompensationController::motor_torque(
  std::size_t joint_index, int64_t motor_direction) const
{
  // 动力学模块输出 ROS 关节力矩，最后才将其换算到电机方向。
  return configured() ? motor_direction * torque_[joint_index] : 0.0;
}

void GravityCompensationController::clear_torque()
{
  std::fill(torque_.begin(), torque_.end(), 0.0);
}

void GravityCompensationController::latch_fault(const char * reason)
{
  if (!fault_latched_) {
    RCLCPP_ERROR(node_.get_logger(),
      "Master interlock: %s. Support arm, release button and call /master/reset_fault.", reason);
  }
  healthy_since_ = {};  // 重复故障也要重新计时。
  fault_latched_ = true;
  clear_torque();
}
