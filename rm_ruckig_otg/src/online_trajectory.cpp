#include "rm_ruckig_otg/online_trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace rm_ruckig_otg
{
namespace
{
// 分开处理浮点边界误差、目标变化判定和预检采样数量上限。
constexpr double kNumericTolerance = 1e-9;
constexpr double kGoalTolerance = 1e-8;
constexpr std::size_t kMaxCollisionIntervals = 1024;

bool positive(double value)
{
  return std::isfinite(value) && value > 0.0;
}
}  // namespace

OnlineTrajectory::OnlineTrajectory(const Config & config)
: config_(config), solver_(config.cycle_s)
{
  if (!positive(config_.cycle_s) || !positive(config_.collision_joint_step_rad)) {
    throw std::invalid_argument("Ruckig cycle and collision sampling step must be finite and positive");
  }
  for (std::size_t i = 0; i < kAxes; ++i) {
    if (!std::isfinite(config_.lower[i]) || !std::isfinite(config_.upper[i]) ||
      config_.lower[i] >= config_.upper[i] || !positive(config_.max_velocity[i]) ||
      !positive(config_.max_acceleration[i]) || !positive(config_.max_jerk[i]))
    {
      throw std::invalid_argument("invalid Ruckig joint limits at index " + std::to_string(i));
    }
  }
}

void OnlineTrajectory::clear()
{
  // 保留对象本身，令缓存轨迹失效；再次输出前必须先 reset()。
  initialized_ = false;
  goal_.reset();
  time_s_ = 0.0;
}

bool OnlineTrajectory::reset(const JointVector & measured_position)
{
  clear();
  if (!within_limits(measured_position)) {
    return false;
  }
  // 以静止从臂的实测姿态为参考起点，参考速度和加速度初始化为零。
  state_ = State{measured_position, {}, {}};
  initialized_ = true;
  return true;
}

bool OnlineTrajectory::within_limits(const JointVector & position) const
{
  for (std::size_t i = 0; i < kAxes; ++i) {
    if (!std::isfinite(position[i]) || position[i] < config_.lower[i] - kNumericTolerance ||
      position[i] > config_.upper[i] + kNumericTolerance)
    {
      return false;
    }
  }
  return true;
}

bool OnlineTrajectory::accept_goal(
  const JointVector & goal, const PositionCheck & collision_free, std::string & reason)
{
  ruckig::InputParameter<kAxes> input;
  // 运动中换目标时连同速度、加速度一起衔接，避免从静止重新起步。
  input.current_position = state_.position;
  input.current_velocity = state_.velocity;
  input.current_acceleration = state_.acceleration;
  input.target_position = goal;
  // RViz 只给位置目标，按该目标停止作为边界条件。
  input.target_velocity.fill(0.0);
  input.target_acceleration.fill(0.0);
  input.max_velocity = config_.max_velocity;
  input.max_acceleration = config_.max_acceleration;
  input.max_jerk = config_.max_jerk;
  input.synchronization = ruckig::Synchronization::Time;  // 各运动轴共用同一个终止时刻。

  // 移植 min_snap 的求解和预检思路。求解器生成可按时间采样的候选轨迹；
  // 通过预检后直接采样同一条轨迹，无需用 update() 再求解一次。
  ruckig::Trajectory<kAxes> candidate;
  const auto result = solver_.calculate(input, candidate);
  if (result != ruckig::Result::Working) {
    reason = "Ruckig solve failed (result " + std::to_string(static_cast<int>(result)) + ")";
    return false;
  }
  // 换向制动时中途位置可能越过终点，所以检查各轴整条轨迹的位置极值。
  const auto extrema = candidate.get_position_extrema();
  JointVector minimum{};
  JointVector maximum{};
  for (std::size_t i = 0; i < kAxes; ++i) {
    minimum[i] = extrema[i].min;
    maximum[i] = extrema[i].max;
  }
  if (!within_limits(minimum) || !within_limits(maximum)) {
    reason = "Ruckig trajectory position extrema outside soft limits";
    return false;
  }

  const double duration = candidate.get_duration();
  const double max_speed = *std::max_element(
    config_.max_velocity.begin(), config_.max_velocity.end());
  // 由 |Δq| ≤ v_max × Δt 反推采样间隔。包含两个端点，碰撞仍是离散检查。
  const double intervals = std::ceil(duration * max_speed / config_.collision_joint_step_rad);
  if (!std::isfinite(intervals) || duration < 0.0 || intervals > kMaxCollisionIntervals) {
    reason = "Ruckig trajectory exceeds collision preview sampling budget";
    return false;
  }
  const auto count = static_cast<std::size_t>(std::max(1.0, intervals));
  State sample;
  for (std::size_t i = 0; i <= count; ++i) {
    candidate.at_time(duration * i / count, sample.position, sample.velocity, sample.acceleration);
    if (!within_limits(sample.position) || !collision_free(sample.position)) {
      reason = "Ruckig trajectory preview rejected at sample " + std::to_string(i);
      return false;
    }
  }
  // 全部采样通过后才替换当前轨迹；预检期间最后接受的参考状态不变。
  trajectory_ = std::move(candidate);
  goal_ = goal;
  time_s_ = 0.0;
  return true;
}

/*
  接收当前的六轴目标，算出下一个控制周期的参考状态。
  目标变化时，它先重新规划；目标没变时，它沿用已通过检查的轨迹，只取下一个点。
*/
std::optional<State> OnlineTrajectory::step(
  const JointVector & goal, const PositionCheck & collision_free, std::string & reason)
{
  reason.clear();
  // 检查OTG是否初始化，以及目标是否超出软限制。
  if (!initialized_ || !within_limits(goal)) {
    reason = "Ruckig state not initialized or goal outside soft limits";
    return std::nullopt;
  }
  // 比较最新目标goal与当前轨迹的缓存目标goal_，判断是否需要重新规划。
  if (!goal_ || !std::equal(goal.begin(), goal.end(), goal_->begin(),
      [](double a, double b) {return std::abs(a - b) <= kGoalTolerance;}))
  {
    if (!accept_goal(goal, collision_free, reason)) {
      return std::nullopt;
    }
  }
  // 每次只推进一个控制周期，到达轨迹终点后继续取终点状态。到达轨迹末尾后，继续取终点状态。
  const double next_time = std::min(time_s_ + config_.cycle_s, trajectory_.get_duration());
  State next;
  trajectory_.at_time(next_time, next.position, next.velocity, next.acceleration);
  // 检查新点的速度、加速度、位置和自碰撞。都通过才更新 state_ 和 time_s_，并返回 next。
  // 失败时，参考状态不会推进，桥接器收到空值后会走跳闸分支。
  for (std::size_t i = 0; i < kAxes; ++i) {
    if (!std::isfinite(next.velocity[i]) || !std::isfinite(next.acceleration[i]) ||
      std::abs(next.velocity[i]) > config_.max_velocity[i] + kNumericTolerance ||
      std::abs(next.acceleration[i]) > config_.max_acceleration[i] + kNumericTolerance)
    {
      reason = "Ruckig output velocity or acceleration outside limits";
      return std::nullopt;
    }
  }
  if (!within_limits(next.position) || !collision_free(next.position)) {
    reason = "Ruckig output setpoint rejected";
    // 若调用方稍后重试，必须从最后一个已接受状态重新求解。
    goal_.reset();
    return std::nullopt;
  }
  // 只有通过单点检查的状态才进入下一周期的参考缓存。
  state_ = next;
  time_s_ = next_time;
  return next;
}

}  // namespace rm_ruckig_otg
