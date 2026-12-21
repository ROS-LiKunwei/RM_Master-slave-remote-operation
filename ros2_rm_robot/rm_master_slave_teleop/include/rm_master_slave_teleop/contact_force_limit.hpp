#pragma once

#include <Eigen/Geometry>
#include <optional>
#include <moveit/robot_state/robot_state.h>

#include "rm_master_slave_teleop/teleop_core.hpp"

namespace rm_master_slave_teleop
{

// 反力方向为卸载方向。预警阶段只约束会加压的位移。
Eigen::Vector3d limit_contact_displacement(
  const Eigen::Vector3d & displacement, const Eigen::Vector3d & unloading_direction,
  double force_n, double warning_n, double limit_n, double approach_step_m);

Eigen::Isometry3d contact_tcp_pose(
  moveit::core::RobotState & state, const moveit::core::JointModelGroup * group,
  const moveit::core::LinkModel * tip, const Eigen::Vector3d & tcp_offset,
  const JointVector & joints);

std::optional<JointVector> limit_contact_goal(
  moveit::core::RobotState & state, const moveit::core::JointModelGroup * group,
  const moveit::core::LinkModel * tip, const Eigen::Vector3d & tcp_offset,
  const JointVector & reference, const JointVector & target, const Eigen::Vector3d & force,
  double warning_n, double limit_n, double step_s);

// 沿固定反力方向生成一次卸载目标，保持起始 TCP 姿态。
std::optional<JointVector> contact_retreat_goal(
  moveit::core::RobotState & state, const moveit::core::JointModelGroup * group,
  const moveit::core::LinkModel * tip, const Eigen::Vector3d & tcp_offset,
  const JointVector & reference, const Eigen::Vector3d & displacement);

}  // namespace rm_master_slave_teleop
