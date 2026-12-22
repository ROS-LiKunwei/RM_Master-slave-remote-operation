// Offline Cartesian validation planner for the six-axis teleoperation setup.
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Cholesky>
#include <moveit/planning_scene/planning_scene.h>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>

namespace
{
constexpr int kAxes = 6;
constexpr double kStep = 0.005;
constexpr int kLeg = 800;
constexpr int kHold = 100;
constexpr double kDistance = 0.10;
using Joints = Eigen::Matrix<double, kAxes, 1>;

std::string load(const char * filename)
{
  std::ifstream in(filename);
  if (!in) {
    throw std::runtime_error(std::string("Cannot open ") + filename);
  }
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

double minimum_snap(double u)
{
  // Unique degree-seven minimum-snap curve with zero v/a/jerk at both ends.
  return std::pow(u, 4) * (35.0 + u * (-84.0 + u * (70.0 - 20.0 * u)));
}

void solve_pose(
  moveit::core::RobotState & state, const moveit::core::JointModelGroup * group,
  const moveit::core::LinkModel * tip, const Eigen::Isometry3d & goal, Joints & q)
{
  for (int attempt = 0; attempt < 25; ++attempt) {
    state.setJointGroupPositions(group, q);
    state.update();
    const Eigen::Isometry3d current = state.getGlobalLinkTransform(tip);
    const Eigen::AngleAxisd rotation(goal.linear() * current.linear().transpose());
    Joints error;
    error << goal.translation() - current.translation(), rotation.axis() * rotation.angle();
    if (error.norm() < 1e-10) {
      return;
    }
    Eigen::MatrixXd jacobian;
    if (!state.getJacobian(group, tip, Eigen::Vector3d::Zero(), jacobian)) {
      break;
    }
    const Joints correction = jacobian.transpose() *
      (jacobian * jacobian.transpose() + 1e-8 * Eigen::Matrix<double, kAxes, kAxes>::Identity())
      .ldlt().solve(error);
    if (!correction.allFinite() || correction.norm() > 0.05) {
      break;
    }
    q += correction;
  }
  throw std::runtime_error("Cartesian inverse kinematics failed or left the local branch");
}

void plan(const char * urdf_file, const char * srdf_file, const Joints & start)
{
  const auto urdf = urdf::parseURDF(load(urdf_file));
  auto srdf = std::make_shared<srdf::Model>();
  if (!urdf || !srdf->initString(*urdf, load(srdf_file))) {
    throw std::runtime_error("Invalid robot model");
  }
  auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  auto group = model->getJointModelGroup("rm_group");
  const auto * tip = group && group->isChain() ? group->getLinkModels().back() : nullptr;
  const std::vector<std::string> joints{"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
  if (!group || !tip || model->getModelFrame() != "base_link" ||
    group->getVariableNames() != joints)
  {
    throw std::runtime_error("Expected a six-axis rm_group chain in base_link");
  }
  planning_scene::PlanningScene scene(model);
  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  state.setJointGroupPositions(group, start);
  state.update();
  const Eigen::Isometry3d origin = state.getGlobalLinkTransform(tip);
  std::vector<Joints> samples;
  samples.reserve(2 * kLeg + kHold + 1);
  std::vector<Eigen::Vector3d> positions;
  Joints q = start;
  for (int i = 0; i <= 2 * kLeg + kHold; ++i) {
    const double outward = std::min(i, kLeg) / static_cast<double>(kLeg);
    const double inward = std::max(0, i - kLeg - kHold) / static_cast<double>(kLeg);
    Eigen::Isometry3d goal = origin;
    goal.translation().x() -= kDistance * (minimum_snap(outward) - minimum_snap(inward));
    try {
      solve_pose(state, group, tip, goal, q);
      for (int axis = 0; axis < kAxes; ++axis) {
        const auto & bounds = model->getVariableBounds(joints[axis]);
        if (q[axis] < bounds.min_position_ + 0.03 || q[axis] > bounds.max_position_ - 0.03) {
          throw std::runtime_error("Joint soft limit");
        }
      }
      collision_detection::CollisionRequest request;
      collision_detection::CollisionResult result;
      request.contacts = true;
      request.max_contacts = 1;
      scene.checkSelfCollision(request, result, state);
      if (result.collision) {
        if (result.contacts.empty()) {
          throw std::runtime_error("Self collision");
        }
        const auto & pair = result.contacts.begin()->first;
        throw std::runtime_error("Self collision: " + pair.first + " / " + pair.second);
      }
    } catch (const std::exception & error) {
      throw std::runtime_error("t=" + std::to_string(i * kStep) + " s: " + error.what());
    }
    samples.push_back(q);
    positions.push_back(state.getGlobalLinkTransform(tip).translation());
  }

  double max_v = 0, max_a = 0, max_j = 0;
  for (std::size_t i = 1; i < samples.size(); ++i) {
    const Joints delta = samples[i] - samples[i - 1];
    max_v = std::max(max_v, delta.cwiseAbs().maxCoeff() / kStep);
    if (i >= 2) {
      const Joints previous = samples[i - 1] - samples[i - 2];
      max_a = std::max(max_a, (delta - previous).cwiseAbs().maxCoeff() / std::pow(kStep, 2));
      if (i >= 3) {
        const Joints older = samples[i - 2] - samples[i - 3];
        max_j = std::max(max_j,
          (delta - 2 * previous + older).cwiseAbs().maxCoeff() / std::pow(kStep, 3));
      }
    }
  }
  std::cerr << "Samples: " << samples.size() << ", joint peaks v/a/j: " <<
    max_v << " / " << max_a << " / " << max_j << '\n';
  if (max_v > 0.60 || max_a > 2.0 || max_j > 15.0) {
    throw std::runtime_error("Sampled joint motion exceeds the validation limits");
  }
  std::cout << "time_s,joint1,joint2,joint3,joint4,joint5,joint6,x_m,y_m,z_m\n";
  std::cout << std::setprecision(15);
  // Publish joint targets at the existing generator's 50 Hz cadence.
  for (std::size_t i = 0; i < samples.size(); i += 4) {
    std::cout << i * kStep;
    for (int k = 0; k < kAxes; ++k) {
      std::cout << ',' << samples[i][k];
    }
    for (int k = 0; k < 3; ++k) {
      std::cout << ',' << positions[i][k];
    }
    std::cout << '\n';
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 9) {
    std::cerr << "Usage: plan_cartesian_validation MODEL.urdf MODEL.srdf Q1 Q2 Q3 Q4 Q5 Q6\n";
    return 2;
  }
  try {
    Joints start;
    for (int i = 0; i < kAxes; ++i) {
      std::size_t used = 0;
      const std::string value(argv[3 + i]);
      start[i] = std::stod(value, &used);
      if (used != value.size() || !std::isfinite(start[i])) {
        throw std::runtime_error("Invalid start angle");
      }
    }
    plan(argv[1], argv[2], start);
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
