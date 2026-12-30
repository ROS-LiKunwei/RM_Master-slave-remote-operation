#include "gravity_compensation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <unordered_set>

#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>

struct GravityCompensation::Model {
  GravityConfig config;
  // Model 存放从 URDF 读取的固定基座关节树和惯性参数。
  // Data 是每次动力学运算的工作区，和 q 一起在初始化时分配。
  pinocchio::Model robot;
  std::unique_ptr<pinocchio::Data> data;
  Eigen::VectorXd q;
  // q 索引用于写入位置，v 索引用于读取广义力矩，两者独立按关节名查找。
  std::vector<int> q_indices, v_indices;
};

GravityCompensation::GravityCompensation(
  GravityConfig config, const std::vector<std::string> & joint_names)
: model_(std::make_unique<Model>())
{
  const auto count = joint_names.size();
  if (config.urdf.empty() || count == 0 || config.gravity_in_base.size() != 3 ||
    config.model_directions.size() != count || config.model_offsets_rad.size() != count ||
    config.torque_limits_nm.size() != count ||
    !std::isfinite(config.scale) || config.scale <= 0.0 || config.scale > 1.0)
  {
    throw std::invalid_argument("gravity compensation requires a URDF, a base gravity vector, "
      "per-axis calibration and torque limits, and a scale in (0, 1]");
  }

  if (config.joint_scales.empty()) {
    config.joint_scales.assign(count, 1.0);
  }
  if (config.joint_scales.size() != count ||
    !std::all_of(config.joint_scales.begin(), config.joint_scales.end(),
      [](double s) { return std::isfinite(s) && s > 0.0 && s <= 1.0; }))
  {
    throw std::invalid_argument("gravity_joint_scales requires one scale in (0, 1] per joint");
  }

  auto & model = *model_;
  // 这里使用固定基座模型，只读取动力学所需的质量、质心和关节变换。
  pinocchio::urdf::buildModel(config.urdf, model.robot);
  const Eigen::Vector3d g(
    config.gravity_in_base[0], config.gravity_in_base[1], config.gravity_in_base[2]);
  if (!g.allFinite() || std::abs(g.norm() - 9.80665) > 0.2) {
    throw std::invalid_argument("gravity_in_base_m_s2 must have the magnitude of gravity");
  }
  if (model.robot.nq != static_cast<int>(count) || model.robot.nv != static_cast<int>(count)) {
    throw std::invalid_argument("gravity URDF must have exactly the controlled scalar joints");
  }

  // 驱动按电机配置排列数组，Pinocchio 按模型遍历顺序排列。
  // 从名称建立一一对应关系，避免 URDF 中的顺序变化把力矩发给另一轴。
  std::unordered_set<pinocchio::JointIndex> seen;
  for (std::size_t index = 0; index < count; ++index) {
    if (!model.robot.existJointName(joint_names[index])) {
      throw std::invalid_argument("gravity URDF is missing joint " + joint_names[index]);
    }
    const auto id = model.robot.getJointId(joint_names[index]);
    const auto & joint = model.robot.joints[id];
    if (joint.nq() != 1 || joint.nv() != 1 || !seen.insert(id).second ||
      (config.model_directions[index] != -1 && config.model_directions[index] != 1) ||
      !std::isfinite(config.model_offsets_rad[index]) ||
      !std::isfinite(config.torque_limits_nm[index]) || config.torque_limits_nm[index] <= 0.0)
    {
      throw std::invalid_argument("invalid gravity compensation calibration for " +
        joint_names[index]);
    }
    model.q_indices.push_back(joint.idx_q());
    model.v_indices.push_back(joint.idx_v());
  }

  // 索引 0 是 Pinocchio 的 universe。每个活动关节对应的惯性必须有有效质量和质心。
  for (pinocchio::JointIndex id = 1; id < model.robot.njoints; ++id) {
    const auto & inertia = model.robot.inertias[id];
    if (!std::isfinite(inertia.mass()) || inertia.mass() <= 0.0 ||
      !inertia.lever().allFinite())
    {
      throw std::invalid_argument("missing or invalid inertial data for " + model.robot.names[id]);
    }
  }

  // g 用 URDF 根坐标系表达。基座倾斜时，通过现场 YAML 更新其三个分量。
  model.robot.gravity.linear() = g;
  model.robot.gravity.angular().setZero();
  model.data = std::make_unique<pinocchio::Data>(model.robot);
  model.q.setZero(model.robot.nq);
  model.config = std::move(config);
}

GravityCompensation::~GravityCompensation() = default;

bool GravityCompensation::compute(
  const std::vector<double> & positions, double ramp, std::vector<double> & torque_nm)
{
  auto & model = *model_;
  const auto count = model.q_indices.size();
  if (positions.size() != count || torque_nm.size() != count ||
    !std::isfinite(ramp) || ramp < 0.0 || ramp > 1.0)
  {
    return false;
  }
  // 将 ROS 反馈换算到模型零位和正方向。positions 已经由驱动做过电机方向转换。
  for (std::size_t index = 0; index < count; ++index) {
    model.q[model.q_indices[index]] =
      model.config.model_directions[index] * positions[index] +
      model.config.model_offsets_rad[index];
  }
  if (!model.q.allFinite()) {
    return false;
  }

  // 固定基座逆动力学在速度和加速度为零时，所需力矩为 g(q)。
  // Pinocchio 返回的是静态抵消重力所需的力矩，直接使用其符号。
  const auto & tau = pinocchio::computeGeneralizedGravity(model.robot, *model.data, model.q);
  if (!tau.allFinite()) {
    return false;
  }
  // 由虚功相等，tau_ros = direction * tau_urdf。零位偏移只改变求解姿态，
  // 不参与力矩换向。先乘整体和逐轴补偿比例、逐轴限幅，再乘渐入系数。
  for (std::size_t index = 0; index < count; ++index) {
    const double limit = model.config.torque_limits_nm[index];
    const double value = model.config.model_directions[index] *
      tau[model.v_indices[index]] * model.config.scale * model.config.joint_scales[index];
    torque_nm[index] = ramp * std::clamp(value, -limit, limit);
  }
  return true;
}
