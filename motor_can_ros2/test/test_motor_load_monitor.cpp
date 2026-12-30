#include "motor_load_monitor.hpp"
#include <gtest/gtest.h>

namespace {
using namespace std::chrono_literals;
using Clock = MotorLoadMonitor::Clock;

TEST(MotorLoad, TimeWeightedRmsAndContinuousHold) {
  MotorLoadMonitor monitor;
  LoadThresholds limits;
  limits.window_s = 0.1;
  limits.hold_s = 0.05;
  const auto start = Clock::time_point{};
  auto sample = monitor.update(start, 64., 0., -5., limits);
  EXPECT_FALSE(sample.ready);
  sample = monitor.update(start + 50ms, 65., 0., -5., limits);
  EXPECT_TRUE(sample.hold_warning);
  EXPECT_EQ(sample.temperature_level, 1);
  monitor.update(start + 80ms, 65., 0.2, 0., limits);
  sample = monitor.update(start + 100ms, 66., 0., 0., limits);
  EXPECT_TRUE(sample.ready);
  EXPECT_TRUE(sample.rms_warning);
  EXPECT_NEAR(sample.rms_nm, std::sqrt(20.), 1e-8);
  EXPECT_NEAR(sample.rise_c_per_s, 20., 1e-8);
  EXPECT_FALSE(sample.hold_warning);
  sample = monitor.update(start + 140ms, 75., 0., 5., limits);
  EXPECT_NEAR(sample.rms_nm, std::sqrt(10.), 1e-8);
  EXPECT_FALSE(sample.rms_warning);
  EXPECT_EQ(sample.temperature_level, 2);
  sample = monitor.update(start + 250ms, 85., 0., 5., limits);
  EXPECT_EQ(sample.temperature_level, 3);
  EXPECT_FALSE(sample.ready);
  EXPECT_DOUBLE_EQ(sample.hold_s, 0.);
}

TEST(MotorLoad, RejectInvalidSettings) {
  LoadThresholds limits;
  limits.temperature_c = {75., 65., 85.};
  EXPECT_THROW(limits.validate(), std::invalid_argument);
  limits = LoadThresholds{};
  limits.window_s = 0.;
  EXPECT_THROW(limits.validate(), std::invalid_argument);
}
}  // namespace
