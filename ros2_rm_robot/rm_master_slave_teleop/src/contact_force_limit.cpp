#include "rm_master_slave_teleop/contact_force_limit.hpp"

#include <Eigen/Cholesky>
#include <algorithm>

namespace rm_master_slave_teleop
{
namespace
{
constexpr double max_local_joint_step = 0.015;
}

Eigen::Vector3d limit_contact_displacement(
  const Eigen::Vector3d & displacement, const Eigen::Vector3d & unloading_direction,
  double force_n, double warning_n, double limit_n, double approach_step_m)
{
  // 位移和反力方向都在 base_link 中。反力指向卸载侧，负投影表示继续加压。
  const double along = displacement.dot(unloading_direction);
  // 从预警值到调节上限，允许的压入量线性减小到零。
  const double remaining = std::clamp((limit_n - force_n) / (limit_n - warning_n), 0.0, 1.0);
  const double allowed = along < 0.0 ? std::max(along, -approach_step_m) * remaining : along;
  // 仅替换沿反力方向的投影，垂直于反力的位移分量保持原值。
  return displacement + (allowed - along) * unloading_direction;
}

Eigen::Isometry3d contact_tcp_pose(
  moveit::core::RobotState & state, const moveit::core::JointModelGroup * group,
  const moveit::core::LinkModel * tip, const Eigen::Vector3d & tcp_offset,
  const JointVector & joints)
{
  state.setJointGroupPositions(group, joints.data());
  state.update();
  Eigen::Isometry3d pose = state.getGlobalLinkTransform(tip);
  // tcp_offset 以 Link6 表达，右乘平移会随 Link6 姿态旋转到 base_link。
  pose.translate(tcp_offset);
  return pose;
}

static std::optional<JointVector> solve_contact_pose(
  moveit::core::RobotState & state, const moveit::core::JointModelGroup * group,
  const moveit::core::LinkModel * tip, const Eigen::Vector3d & tcp_offset,
  const JointVector & reference, JointVector joints, const Eigen::Isometry3d & goal,
  double max_joint_displacement)
{
  using Vector6 = Eigen::Matrix<double, 6, 1>;
  using Matrix6 = Eigen::Matrix<double, 6, 6>;
  for (int attempt = 0; attempt < 8; ++attempt) {
    const auto pose = contact_tcp_pose(state, group, tip, tcp_offset, joints);
    // R_goal * R_current^T 给出把当前姿态转到目标姿态的相对旋转，以基座坐标轴表达。
    // 将相对旋转转成旋转轴乘角度，拼在三维位置误差之后，形成 6×1 误差向量。
    const Eigen::AngleAxisd rotation(goal.linear() * pose.linear().transpose());
    Vector6 error;
    error << goal.translation() - pose.translation(), rotation.axis() * rotation.angle();
    // 平移误差不超过 1 µm 且姿态误差不超过 1e-5 rad 时，当前关节角就是可用候选。
    if (error.head<3>().norm() <= 1e-6 && error.tail<3>().norm() <= 1e-5) {
      return joints;
    }
    // 雅可比在当前 joints 对应的状态上计算，参考点取 tcp_offset 指定的 TCP。
    Eigen::MatrixXd jacobian;
    if (!state.getJacobian(group, tip, tcp_offset, jacobian)) {
      break;
    }
    // 阻尼最小二乘先求解 (J·J^T + 1e-8·I)·x = error，再用 J^T·x 得到六关节增量。
    // 阻尼减弱奇异附近的小误差放大。下一次迭代用更新后的关节角重新算位姿和误差。
    const Vector6 correction = jacobian.transpose() *
      (jacobian * jacobian.transpose() + 1e-8 * Matrix6::Identity()).ldlt().solve(error);
    if (!correction.allFinite()) {
      break;
    }
    for (std::size_t i = 0; i < joints.size(); ++i) {
      joints[i] += correction[i];
    }
    if (max_abs_error(joints, reference) > max_joint_displacement) {
      // 超出相对上一拍参考的位置预算时放弃本次局部逆解。
      break;
    }
  }
  // 迭代未收敛、取不到雅可比、增量非有限或离开局部范围时，由桥处理空结果。
  return std::nullopt;
}

std::optional<JointVector> limit_contact_goal(
  moveit::core::RobotState & state, const moveit::core::JointModelGroup * group,
  const moveit::core::LinkModel * tip, const Eigen::Vector3d & tcp_offset,
  const JointVector & reference, const JointVector & target, const Eigen::Vector3d & force,
  double warning_n, double limit_n, double step_s,
  const Eigen::Vector3d * travel_direction, double approach_remaining_m)
{
  const double force_n = force.norm();
  const double ratio = max_local_joint_step /
    std::max(max_local_joint_step, max_abs_error(reference, target));
  JointVector joints = reference;
  for (std::size_t i = 0; i < joints.size(); ++i) {
    joints[i] += ratio * (target[i] - reference[i]);
  }
  // 局部候选给出主臂的切向和旋转意图，只调整沿反力方向的平移投影。
  const Eigen::Vector3d origin = contact_tcp_pose(state, group, tip, tcp_offset, reference).translation();
  Eigen::Isometry3d goal = contact_tcp_pose(state, group, tip, tcp_offset, joints);
  goal.translation() = origin + limit_contact_displacement(
    goal.translation() - origin, force / force_n, force_n, warning_n, limit_n, 0.002 * step_s);
  if (travel_direction) {
    const double approach = (goal.translation() - origin).dot(*travel_direction);
    goal.translation() += std::max(0.0, -approach_remaining_m - approach) * *travel_direction;
  }
  return solve_contact_pose(state, group, tip, tcp_offset, reference, joints, goal,
    2.0 * max_local_joint_step);
}

bool contact_retreat_exceeds_braking_distance(
  double reference_displacement_m, double measured_displacement_m, double braking_distance_m,
  double measured_tolerance_m)
{
  return reference_displacement_m < -braking_distance_m - contact_retreat_numeric_tolerance_m ||
         measured_displacement_m < -braking_distance_m - measured_tolerance_m;
}

std::optional<JointVector> contact_retreat_goal(
  moveit::core::RobotState & state, const moveit::core::JointModelGroup * group,
  const moveit::core::LinkModel * tip, const Eigen::Vector3d & tcp_offset,
  const JointVector & reference, const Eigen::Vector3d & displacement,
  double max_joint_displacement)
{
  Eigen::Isometry3d goal = contact_tcp_pose(state, group, tip, tcp_offset, reference);
  goal.translation() += displacement;
  return solve_contact_pose(state, group, tip, tcp_offset, reference, reference, goal,
    max_joint_displacement);
}

}  // namespace rm_master_slave_teleop
