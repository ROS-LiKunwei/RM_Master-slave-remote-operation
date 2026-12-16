#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "sensor_msgs/msg/joint_state.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace rm_master_slave_teleop
{

constexpr std::size_t kJointCount = 6;
using JointVector = std::array<double, kJointCount>;
using JointNames = std::array<std::string, kJointCount>;

struct Limits
{
  JointVector lower{};
  JointVector upper{};
  JointVector max_velocity{};
  JointVector max_acceleration{};
};

struct StreamState
{
  JointVector position{};
  JointVector velocity{};
  bool initialized{false};
};

bool decode_joint_state(
  const sensor_msgs::msg::JointState & message,
  const JointNames & expected_names,
  JointVector & position,
  JointVector * velocity = nullptr);

bool finite_and_within_limits(
  const JointVector & values, const Limits & limits, double margin = 0.0);

double required_duration(
  const JointVector & start, const JointVector & goal, const Limits & limits,
  double minimum_duration);

trajectory_msgs::msg::JointTrajectory make_smooth_trajectory(
  const JointNames & names, const JointVector & start, const JointVector & goal,
  const Limits & limits, double sample_period, double minimum_duration);

JointVector stream_step(
  const JointVector & target, const Limits & limits, double dt, StreamState & state);

double max_abs_error(const JointVector & lhs, const JointVector & rhs);

}  // namespace rm_master_slave_teleop
