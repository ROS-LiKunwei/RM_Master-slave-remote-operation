#include <gtest/gtest.h>

#include <cmath>

#include "rm_master_slave_teleop/teleop_core.hpp"

namespace teleop = rm_master_slave_teleop;

namespace
{

teleop::JointNames names()
{
  return {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
}

teleop::Limits limits()
{
  teleop::Limits value;
  value.lower.fill(-2.0);
  value.upper.fill(2.0);
  value.max_velocity.fill(0.2);
  value.max_acceleration.fill(0.4);
  return value;
}

}  // namespace

TEST(TeleopCore, ReordersJointStateByName)
{
  sensor_msgs::msg::JointState message;
  message.name = {"joint6", "joint1", "joint4", "joint3", "joint2", "joint5"};
  message.position = {6.0, 1.0, 4.0, 3.0, 2.0, 5.0};
  teleop::JointVector position{};
  ASSERT_TRUE(teleop::decode_joint_state(message, names(), position));
  for (std::size_t i = 0; i < teleop::kJointCount; ++i) {
    EXPECT_DOUBLE_EQ(position[i], static_cast<double>(i + 1));
  }
}

TEST(TeleopCore, RejectsMissingOrDuplicateJoint)
{
  sensor_msgs::msg::JointState message;
  message.name = {"joint1", "joint1", "joint3", "joint4", "joint5", "joint6"};
  message.position.assign(6, 0.0);
  teleop::JointVector position{};
  EXPECT_FALSE(teleop::decode_joint_state(message, names(), position));
}

TEST(TeleopCore, SmoothTrajectoryHasBoundedEndpointsAndFourOrMorePoints)
{
  teleop::JointVector start{};
  teleop::JointVector goal{};
  goal[0] = 0.3;
  goal[5] = -0.2;
  const auto trajectory = teleop::make_smooth_trajectory(
    names(), start, goal, limits(), 0.02, 0.2);
  ASSERT_GE(trajectory.points.size(), 4u);
  EXPECT_DOUBLE_EQ(trajectory.points.front().positions[0], 0.0);
  EXPECT_NEAR(trajectory.points.back().positions[0], 0.3, 1e-12);
  EXPECT_NEAR(trajectory.points.back().positions[5], -0.2, 1e-12);
  double previous = -1.0;
  for (const auto & point : trajectory.points) {
    const double time = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9;
    EXPECT_GT(time, previous);
    previous = time;
    EXPECT_LE(std::abs(point.velocities[0]), 0.2 + 1e-9);
    EXPECT_LE(std::abs(point.accelerations[0]), 0.4 + 1e-9);
  }
}

TEST(TeleopCore, StreamStepHonorsVelocityAndAcceleration)
{
  teleop::StreamState state;
  state.initialized = true;
  state.position.fill(0.0);
  state.velocity.fill(0.0);
  teleop::JointVector target{};
  target.fill(1.0);
  const auto first = teleop::stream_step(target, limits(), 0.02, state);
  EXPECT_NEAR(state.velocity[0], 0.008, 1e-12);
  EXPECT_NEAR(first[0], 0.00016, 1e-12);
  EXPECT_LE(first[0], 0.2 * 0.02);
}

TEST(TeleopCore, RejectsOutOfLimitGoal)
{
  teleop::JointVector start{};
  teleop::JointVector goal{};
  goal[2] = 3.0;
  EXPECT_THROW(
    teleop::make_smooth_trajectory(names(), start, goal, limits(), 0.02, 0.2),
    std::invalid_argument);
}
