#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

// 各轴参数均按驱动 YAML 的 joint_names 排列，构造时再按名称映射到 Pinocchio。
struct GravityConfig {
  std::string urdf;
  std::vector<double> gravity_in_base;  // URDF 根坐标系中的重力加速度 [gx, gy, gz]，m/s²。
  std::vector<int64_t> model_directions;  // ROS 关节正向到 URDF 关节正向的符号，±1。
  std::vector<double> model_offsets_rad;  // ROS 读数为零时对应的 URDF 关节角，rad。
  std::vector<double> torque_limits_nm;  // 各轴前馈力矩的绝对值上限，N·m。
  double scale;
  std::vector<double> joint_scales{};  // 按 joint_names 顺序，旧配置默认各轴为 1。
};

class GravityCompensation {
public:
  GravityCompensation(
    GravityConfig config, const std::vector<std::string> & joint_names);
  ~GravityCompensation();

  // 输入实测 ROS 关节角 [N]、渐入系数 ramp ∈ [0, 1]。
  // 写入预分配的 ROS 关节前馈力矩 [N]，驱动随后负责换算到电机方向。
  // 失败返回 false，调用方应撤销补偿，避免继续发送上一周期的力矩。
  bool compute(
    const std::vector<double> & positions, double ramp,
    std::vector<double> & torque_nm);

private:
  struct Model;
  std::unique_ptr<Model> model_;
};

namespace rclcpp { class Node; }

// 复用驱动的互斥锁。初始化后，所有接口均由驱动在持有同一把锁时调用。
class GravityCompensationController {
public:
  struct PositionMode {
    bool restore_gains;
    bool hold_measured_pose;
  };

  explicit GravityCompensationController(rclcpp::Node & node) : node_(node) {}

  // 初始化重力补偿配置
  void configure(
    const std::vector<std::string> & joint_names, bool supports_feedforward_torque,
    const std::vector<double> & motor_torque_limits);
  bool configured() const { return static_cast<bool>(model_); }
  bool teleoperation_enabled() const { return teleoperation_enabled_; }
  // 对外提供反馈可用状态查询
  bool has_usable_feedback() const;
  bool fault_latched() const { return fault_latched_; }
  void on_motor_fault() { latch_fault("motor fault reported by CAN"); }
  bool reset_fault(std::string & message);
  // 进入或退出遥操作模式
  std::optional<PositionMode> set_teleoperation(bool enabled);
  // 接收 CAN 关节反馈。每个 CAN 反馈帧调用一次。角度已转换到 ROS 方向，索引按 joint_names 排列。
  void on_feedback(std::size_t joint_index, double ros_position, bool fault, bool running = true);
  // 处理 CAN 命令发送失败。每个发送失败调用一次。
  void on_send_failure();
  // 更新重力补偿力矩。每个发送周期先计算一次，再逐轴读取电机方向的力矩。所有接口共用驱动锁。
  void update();
  // 获取电机侧重力补偿补偿力矩。索引按 joint_names 排列。
  double motor_torque(std::size_t joint_index, int64_t motor_direction) const;

private:
  using Clock = std::chrono::steady_clock;
  struct Feedback {
    Clock::time_point received{};
    bool fault{false};
  };

  // 判断是否处于重力补偿遥操作模式
  bool active() const;
  // 检查所有关节反馈是否有效，即无故障且未超时。
  bool feedback_fresh(Clock::time_point now) const;
  // 锁存故障，停止重力补偿计算
  void latch_fault(const char * reason);
  // 清除全部补偿力矩。用于退出遥操作模式时，驱动等待新的位置命令再恢复增益。
  void clear_torque();

  rclcpp::Node & node_;
  std::unique_ptr<GravityCompensation> model_;
  std::vector<Feedback> feedback_;
  std::vector<double> positions_, torque_;
  Clock::time_point started_;
  std::chrono::milliseconds feedback_timeout_{50};
  double ramp_s_{0.75};
  bool teleoperation_enabled_{false};
  bool fault_latched_{false};
  bool button_pressed_{false};
  bool feedback_established_{false};
  Clock::time_point healthy_since_{}, last_update_{};
};
