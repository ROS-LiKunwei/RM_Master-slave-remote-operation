#include "rm_ruckig_otg/online_trajectory.hpp"
#include "rm_ruckig_otg/abg_predictor.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

namespace rm_ruckig_otg
{
namespace
{
constexpr double kCycle = 0.02;

Config config()
{
  Config settings{};
  settings.lower.fill(-1.0);
  settings.upper.fill(1.0);
  settings.max_velocity.fill(0.2);
  settings.max_acceleration.fill(0.4);
  settings.max_jerk.fill(2.0);
  settings.cycle_s = kCycle;
  settings.collision_joint_step_rad = 0.03;
  return settings;
}

bool accept(const JointVector &) {return true;}

TEST(AbgPredictor, BoundedLeadStopsAndDropsStalePrediction)
{
  const auto limits = config();
  AbgPredictor predictor(limits.max_velocity, limits.max_acceleration, 0.04, 0.003, 0.06);
  JointVector position{};
  EXPECT_FALSE(predictor.goal(0.0));
  predictor.observe(position, 0.0);
  for (int i = 0; i < 30; ++i) {
    position[0] += 0.002;
    position[1] -= 0.002;
    predictor.observe(position, kCycle);
  }
  const auto lead = predictor.goal(0.02);
  ASSERT_TRUE(lead);
  EXPECT_NEAR((*lead)[0] - position[0], 0.003, 1e-9);
  EXPECT_NEAR(position[1] - (*lead)[1], 0.003, 1e-9);
  EXPECT_DOUBLE_EQ((*lead)[2], position[2]);
  EXPECT_FALSE(predictor.goal(0.061));

  predictor.observe(position, kCycle);
  ASSERT_TRUE(predictor.goal(0.0));
  EXPECT_EQ(*predictor.goal(0.0), position);
  predictor.clear();
  EXPECT_FALSE(predictor.goal(0.0));
}

TEST(AbgPredictor, ReversalAndMissingSamplesReinitializePrediction)
{
  const auto limits = config();
  AbgPredictor predictor(limits.max_velocity, limits.max_acceleration, 0.04, 0.015, 0.06);
  JointVector position{};
  predictor.observe(position, 0.0);
  for (int i = 0; i < 10; ++i) {
    position[0] += 0.002;
    predictor.observe(position, kCycle);
  }
  position[0] -= 0.002;
  predictor.observe(position, kCycle);
  ASSERT_TRUE(predictor.goal(0.0));
  EXPECT_EQ(*predictor.goal(0.0), position);
  for (int i = 0; i < 10; ++i) {
    position[0] -= 0.002;
    predictor.observe(position, kCycle);
  }
  ASSERT_TRUE(predictor.goal(0.0));
  EXPECT_LT((*predictor.goal(0.0))[0], position[0]);
  position[0] -= 0.01;
  predictor.observe(position, 0.08);
  ASSERT_TRUE(predictor.goal(0.0));
  EXPECT_EQ(*predictor.goal(0.0), position);
}

TEST(OnlineTrajectory, SynchronizesArrivalForDifferentJointDisplacements)
{
  OnlineTrajectory otg(config());
  ASSERT_TRUE(otg.reset({}));
  const JointVector goal{0.40, -0.05, 0.12, -0.26, 0.31, -0.17};
  std::array<int, kAxes> arrival_cycle{};
  std::string reason;
  for (int cycle = 1; cycle <= 250; ++cycle) {
    const auto next = otg.step(goal, accept, reason);
    ASSERT_TRUE(next.has_value()) << reason;
    for (std::size_t i = 0; i < kAxes; ++i) {
      if (arrival_cycle[i] == 0 &&
        std::abs(next->position[i] - goal[i]) < 1e-9 &&
        std::abs(next->velocity[i]) < 1e-9 &&
        std::abs(next->acceleration[i]) < 1e-9)
      {
        arrival_cycle[i] = cycle;
      }
    }
  }
  ASSERT_GT(arrival_cycle[0], 0);
  for (std::size_t i = 1; i < kAxes; ++i) {
    EXPECT_EQ(arrival_cycle[i], arrival_cycle[0]) << "joint " << i + 1;
  }
}

TEST(OnlineTrajectory, TracksChangingTargetsWithThirdOrderLimitsAndSettles)
{
  const Config settings = config();
  OnlineTrajectory otg(settings);
  ASSERT_TRUE(otg.reset({}));
  JointVector goal{0.35, -0.15, 0.05, 0.05, 0.1, -0.2};
  std::string reason;
  for (int cycle = 0; cycle < 400; ++cycle) {
    if (cycle == 32) {
      goal[0] = -0.25;  // Reverse while the first axis is moving.
      goal[2] = 0.10;
    }
    const auto previous = otg.state();
    const auto next = otg.step(goal, accept, reason);
    ASSERT_TRUE(next.has_value()) << cycle << ": " << reason;
    for (std::size_t i = 0; i < kAxes; ++i) {
      EXPECT_LE(std::abs(next->velocity[i]), settings.max_velocity[i] + 1e-8);
      EXPECT_LE(std::abs(next->acceleration[i]), settings.max_acceleration[i] + 1e-8);
      EXPECT_LE(std::abs(next->acceleration[i] - previous.acceleration[i]),
        settings.max_jerk[i] * kCycle + 1e-8);
    }
  }
  for (std::size_t i = 0; i < kAxes; ++i) {
    EXPECT_NEAR(otg.state().position[i], goal[i], 1e-8);
    EXPECT_NEAR(otg.state().velocity[i], 0.0, 1e-8);
    EXPECT_NEAR(otg.state().acceleration[i], 0.0, 1e-8);
  }
}

TEST(OnlineTrajectory, RejectsUnsafePreviewWithoutAdvancing)
{
  OnlineTrajectory otg(config());
  ASSERT_TRUE(otg.reset({}));
  std::string reason;
  const JointVector goal{0.4};
  EXPECT_FALSE(otg.step(goal, [](const JointVector & q) {
    return !(q[0] > 0.1 && q[0] < 0.3);
  }, reason));
  EXPECT_NE(reason.find("preview rejected"), std::string::npos);
  EXPECT_DOUBLE_EQ(otg.state().position[0], 0.0);

  ASSERT_TRUE(otg.step(goal, accept, reason));
  const auto previous = otg.state();
  EXPECT_FALSE(otg.step(goal, [](const JointVector &) {return false;}, reason));
  EXPECT_NE(reason.find("output setpoint rejected"), std::string::npos);
  EXPECT_EQ(otg.state().position, previous.position);
  EXPECT_EQ(otg.state().velocity, previous.velocity);
}

TEST(OnlineTrajectory, HoldsAtRestAndRequiresResetAfterClear)
{
  OnlineTrajectory otg(config());
  const JointVector measured{0.2, 0.1};
  std::string reason;
  ASSERT_TRUE(otg.reset(measured));
  const auto hold = otg.step(measured, accept, reason);
  ASSERT_TRUE(hold.has_value()) << reason;
  EXPECT_EQ(hold->position, measured);
  EXPECT_EQ(hold->velocity, JointVector{});
  otg.clear();
  EXPECT_FALSE(otg.step(measured, accept, reason));
  EXPECT_FALSE(otg.reset({1.1}));
  ASSERT_TRUE(otg.reset(measured));
  EXPECT_FALSE(otg.step({-1.1}, accept, reason));
}

TEST(OnlineTrajectory, ValidatesParametersAndBoundsPreviewWork)
{
  Config settings = config();
  settings.max_jerk[5] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(OnlineTrajectory{settings}, std::invalid_argument);
  settings = config();
  settings.collision_joint_step_rad = 1e-8;
  OnlineTrajectory otg(settings);
  ASSERT_TRUE(otg.reset({}));
  std::string reason;
  EXPECT_FALSE(otg.step({0.2}, accept, reason));
  EXPECT_NE(reason.find("sampling budget"), std::string::npos);
}
}  // namespace
}  // namespace rm_ruckig_otg
