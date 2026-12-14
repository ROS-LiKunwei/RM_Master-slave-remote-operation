#include "rm_master_slave_teleop/teleop_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "builtin_interfaces/msg/duration.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

namespace rm_master_slave_teleop
{
namespace
{

builtin_interfaces::msg::Duration duration_from_seconds(double seconds)
{
  builtin_interfaces::msg::Duration result;
  const auto whole = std::floor(seconds);
  result.sec = static_cast<std::int32_t>(whole);
  result.nanosec = static_cast<std::uint32_t>(std::llround((seconds - whole) * 1e9));
  if (result.nanosec >= 1000000000u) {
    ++result.sec;
    result.nanosec -= 1000000000u;
  }
  return result;
}

double clamp(double value, double lower, double upper)
{
  return std::max(lower, std::min(value, upper));
}

}  // namespace

bool decode_joint_state(
  const sensor_msgs::msg::JointState & message,
  const JointNames & expected_names,
  JointVector & position,
  JointVector * velocity)
{
  if (message.name.size() != message.position.size()) {
    return false;
  }
  std::array<bool, kJointCount> seen{};
  if (velocity) {
    velocity->fill(0.0);
  }
  for (std::size_t source = 0; source < message.name.size(); ++source) {
    const auto found = std::find(expected_names.begin(), expected_names.end(), message.name[source]);
    if (found == expected_names.end()) {
      continue;
    }
    const auto index = static_cast<std::size_t>(std::distance(expected_names.begin(), found));
    if (seen[index] || !std::isfinite(message.position[source])) {
      return false;
    }
    position[index] = message.position[source];
    if (velocity && source < message.velocity.size() && std::isfinite(message.velocity[source])) {
      (*velocity)[index] = message.velocity[source];
    }
    seen[index] = true;
  }
  return std::all_of(seen.begin(), seen.end(), [](bool value) {return value;});
}

bool finite_and_within_limits(
  const JointVector & values, const Limits & limits, double margin)
{
  for (std::size_t i = 0; i < kJointCount; ++i) {
    if (!std::isfinite(values[i]) || values[i] < limits.lower[i] + margin ||
      values[i] > limits.upper[i] - margin)
    {
      return false;
    }
  }
  return true;
}

double required_duration(
  const JointVector & start, const JointVector & goal, const Limits & limits,
  double minimum_duration)
{
  double duration = std::max(0.1, minimum_duration);
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const double distance = std::abs(goal[i] - start[i]);
    if (limits.max_velocity[i] <= 0.0 || limits.max_acceleration[i] <= 0.0) {
      throw std::invalid_argument("velocity and acceleration limits must be positive");
    }
    // Cubic smoothstep peaks at 1.5*d/T and 6*d/T^2.
    duration = std::max(duration, 1.5 * distance / limits.max_velocity[i]);
    duration = std::max(duration, std::sqrt(6.0 * distance / limits.max_acceleration[i]));
  }
  return duration;
}

trajectory_msgs::msg::JointTrajectory make_smooth_trajectory(
  const JointNames & names, const JointVector & start, const JointVector & goal,
  const Limits & limits, double sample_period, double minimum_duration)
{
  if (sample_period <= 0.0) {
    throw std::invalid_argument("sample_period must be positive");
  }
  if (!finite_and_within_limits(start, limits) || !finite_and_within_limits(goal, limits)) {
    throw std::invalid_argument("trajectory endpoint is outside joint limits");
  }
  trajectory_msgs::msg::JointTrajectory result;
  result.joint_names.assign(names.begin(), names.end());
  const double duration = required_duration(start, goal, limits, minimum_duration);
  const auto intervals = static_cast<std::size_t>(
    std::max(3.0, std::ceil(duration / sample_period)));
  result.points.reserve(intervals + 1);
  for (std::size_t sample = 0; sample <= intervals; ++sample) {
    const double time = duration * static_cast<double>(sample) / static_cast<double>(intervals);
    const double u = time / duration;
    const double blend = 3.0 * u * u - 2.0 * u * u * u;
    const double blend_velocity = (6.0 * u - 6.0 * u * u) / duration;
    const double blend_acceleration = (6.0 - 12.0 * u) / (duration * duration);
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.resize(kJointCount);
    point.velocities.resize(kJointCount);
    point.accelerations.resize(kJointCount);
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const double delta = goal[i] - start[i];
      point.positions[i] = start[i] + blend * delta;
      point.velocities[i] = blend_velocity * delta;
      point.accelerations[i] = blend_acceleration * delta;
    }
    point.time_from_start = duration_from_seconds(time);
    result.points.push_back(std::move(point));
  }
  return result;
}

JointVector stream_step(
  const JointVector & target, const Limits & limits, double dt, StreamState & state)
{
  if (!state.initialized || dt <= 0.0) {
    throw std::invalid_argument("stream state must be initialized and dt must be positive");
  }
  JointVector next = state.position;
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const double error = target[i] - state.position[i];
    const double desired_velocity = clamp(error / dt, -limits.max_velocity[i], limits.max_velocity[i]);
    const double velocity_delta = clamp(
      desired_velocity - state.velocity[i],
      -limits.max_acceleration[i] * dt,
      limits.max_acceleration[i] * dt);
    state.velocity[i] += velocity_delta;
    double step = state.velocity[i] * dt;
    if (std::abs(step) > std::abs(error)) {
      step = error;
      state.velocity[i] = 0.0;
    }
    next[i] = clamp(state.position[i] + step, limits.lower[i], limits.upper[i]);
  }
  state.position = next;
  return next;
}

double max_abs_error(const JointVector & lhs, const JointVector & rhs)
{
  double result = 0.0;
  for (std::size_t i = 0; i < kJointCount; ++i) {
    result = std::max(result, std::abs(lhs[i] - rhs[i]));
  }
  return result;
}

}  // namespace rm_master_slave_teleop
