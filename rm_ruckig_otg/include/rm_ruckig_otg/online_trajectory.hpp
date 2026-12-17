/*
 * @brief 在线轨迹生成库。
 * @details 该库负责根据目标位置、速度、加速度和 jerk 生成在线轨迹。
 * 它支持六轴机器人，每个轴的运动限制（下限、上限、最大速度、最大加速度、最大 jerk）在构造函数中配置。
*/
#pragma once

#include <array>
#include <cstddef>
#include <functional>
#include <optional>
#include <string>

#include <ruckig/ruckig.hpp>

namespace rm_ruckig_otg
{

inline constexpr std::size_t kAxes = 6;
using JointVector = std::array<double, kAxes>;

struct Config
{
  // 各数组均按同一六轴顺序排列。位置为 rad，后三项上限分别为 rad/s、rad/s²、rad/s³。
  JointVector lower;
  JointVector upper;
  JointVector max_velocity;
  JointVector max_acceleration;
  JointVector max_jerk;
  double cycle_s;
  // 根据全轴最高速度换算预检采样间隔，与控制周期独立。
  double collision_joint_step_rad;
};

struct State
{
  // OTG 参考状态，也是下一次重规划的起点。实测反馈由调用者另行维护。
  JointVector position{};
  JointVector velocity{};
  JointVector acceleration{};
};

// 纯轨迹生成库。ROS 通信、实测反馈和安全跳闸由调用者负责。
class OnlineTrajectory
{
public:
  using PositionCheck = std::function<bool(const JointVector &)>;

  explicit OnlineTrajectory(const Config & config);
  void clear();
  bool reset(const JointVector & measured_position);
  const State & state() const {return state_;}

  // 目标变化时从上次接受的参考状态重规划。预检或单点校验失败返回 nullopt，
  // 并通过 reason 报告原因，不推进参考状态。调用方负责拦截硬件输出。
  std::optional<State> step(
    const JointVector & goal, const PositionCheck & collision_free, std::string & reason);

private:
  bool within_limits(const JointVector & position) const;
  bool accept_goal(
    const JointVector & goal, const PositionCheck & collision_free, std::string & reason);

  Config config_;
  ruckig::Ruckig<kAxes> solver_;
  // 已通过预检的候选轨迹，后续周期直接从它采样。
  ruckig::Trajectory<kAxes> trajectory_;
  State state_;
  // 缓存当前轨迹的目标。重复心跳不会重启轨迹时间。
  std::optional<JointVector> goal_;
  // 当前轨迹的局部采样时间，单位为秒。
  double time_s_{0.0};
  bool initialized_{false};
};

}  // namespace rm_ruckig_otg
