#include "gravity_compensation.hpp"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
#include <thread>
#include "rclcpp/rclcpp.hpp"

#include <gtest/gtest.h>
#include <unistd.h>

namespace {

class GravityTest : public testing::Test {
protected:
  void SetUp() override {
    char temp_path[] = "/tmp/motor_can_gravity_XXXXXX";
    const int fd = mkstemp(temp_path);
    ASSERT_GE(fd, 0);
    close(fd);
    path_ = temp_path;
    std::ofstream out(path_);
    out << R"(
<robot name="pendulum">
  <link name="base"/>
  <link name="arm">
    <inertial>
      <origin xyz="0.5 0 0"/>
      <mass value="2"/>
      <inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/>
    </inertial>
  </link>
  <joint name="pitch" type="revolute">
    <parent link="base"/>
    <child link="arm"/>
    <axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" velocity="3" effort="20"/>
  </joint>
</robot>)";
    ASSERT_TRUE(out.good());
  }

  void TearDown() override { if (!path_.empty()) unlink(path_.c_str()); }

  GravityConfig config() const {
    return {path_, {0.0, 0.0, -9.80665}, {1}, {0.0}, {20.0}, 1.0};
  }

  std::string path_;
};

TEST_F(GravityTest, MatchesAnalyticPendulumTorque) {
  GravityCompensation gravity(config(), {"pitch"});
  std::vector<double> torque(1);
  for (const double angle : {0.0, 0.4, -0.75, std::acos(-1.0) / 2.0}) {
    ASSERT_TRUE(gravity.compute({angle}, 1.0, torque));
    EXPECT_NEAR(torque[0], -2.0 * 0.5 * 9.80665 * std::cos(angle), 1e-10);
  }
}

TEST_F(GravityTest, AppliesJointDirectionOffsetScaleLimitAndRamp) {
  auto calibrated = config();
  calibrated.model_directions = {-1};
  calibrated.model_offsets_rad = {0.2};
  calibrated.scale = 0.5;
  calibrated.torque_limits_nm = {3.0};
  GravityCompensation gravity(calibrated, {"pitch"});
  std::vector<double> torque(1);
  ASSERT_TRUE(gravity.compute({0.2}, 0.0, torque));
  EXPECT_DOUBLE_EQ(torque[0], 0.0);
  ASSERT_TRUE(gravity.compute({0.2}, 0.5, torque));
  EXPECT_DOUBLE_EQ(torque[0], 1.5);
  ASSERT_TRUE(gravity.compute({1.5}, 1.0, torque));
  EXPECT_NEAR(torque[0], 0.5 * 9.80665 * std::cos(1.3), 1e-10);
}

TEST_F(GravityTest, ScalesBeforeClampingAndRejectsInvalidScales) {
  auto c = config();
  c.scale = 0.5;
  c.joint_scales = {0.8};
  c.torque_limits_nm = {4.0};
  GravityCompensation gravity(c, {"pitch"});
  std::vector<double> torque(1);
  ASSERT_TRUE(gravity.compute({0.0}, 0.5, torque));
  EXPECT_NEAR(torque[0], -9.80665 * 0.5 * 0.8 * 0.5, 1e-10);
  for (double s : {0.0, -0.1, 1.1, std::numeric_limits<double>::quiet_NaN()}) {
    c.joint_scales = {s};
    EXPECT_THROW(GravityCompensation(c, {"pitch"}), std::invalid_argument);
  }
  c.joint_scales = {1.0, 0.8};
  EXPECT_THROW(GravityCompensation(c, {"pitch"}), std::invalid_argument);
}

TEST_F(GravityTest, RejectsInvalidConfigurationAndFeedback) {
  auto invalid = config();
  invalid.model_offsets_rad.clear();
  EXPECT_THROW(GravityCompensation(invalid, {"pitch"}), std::invalid_argument);
  EXPECT_THROW(GravityCompensation(config(), {"missing_joint"}), std::invalid_argument);
  GravityCompensation gravity(config(), {"pitch"});
  std::vector<double> torque(1);
  EXPECT_FALSE(gravity.compute({std::numeric_limits<double>::quiet_NaN()}, 1.0, torque));
  EXPECT_FALSE(gravity.compute({}, 1.0, torque));
  EXPECT_FALSE(gravity.compute({0.0}, 1.1, torque));
}

TEST(GravityRobotModel, GroundArmMappingSmokeTest) {
  const char * urdf = std::getenv("GROUND_MASTER_TEST_URDF");
  if (!urdf) {
    GTEST_SKIP() << "Set GROUND_MASTER_TEST_URDF to test the actual master URDF";
  }
  std::vector<std::string> names;
  for (int i = 1; i <= 6; ++i) {
    names.push_back("link" + std::to_string(i) + "_joint");
  }
  GravityConfig config{urdf, {0.0, 0.0, -9.80665},
    std::vector<int64_t>(6, 1), std::vector<double>(6, 0.0),
    std::vector<double>(6, 14.0), 1.0};
  GravityCompensation gravity(config, names);
  std::vector<double> torque(6);
  ASSERT_TRUE(gravity.compute({0.4, -0.8, 1.2, 0.3, -0.2, 0.1}, 1.0, torque));
  double sum = 0.0;
  for (const double value : torque) {
    EXPECT_TRUE(std::isfinite(value));
    sum += std::abs(value);
  }
  EXPECT_GT(sum, 0.1);
  config.joint_scales = {1.0, 0.8, 0.8, 1.0, 1.0, 1.0};
  GravityCompensation scaled(config, names);
  std::vector<double> output(6);
  ASSERT_TRUE(scaled.compute({0.4, -0.8, 1.2, 0.3, -0.2, 0.1}, 1.0, output));
  for (size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(output[i], torque[i] * config.joint_scales[i], 1e-10);
  }
}

}  // namespace


TEST(MasterInterlock, LatchedEvenWithoutGravity)
{
  rclcpp::init(0, nullptr);
  {
    rclcpp::Node node("offline_motor_interlock");
    GravityCompensationController controller(node);
    controller.configure({"J1", "J2"}, true, {10., 10.});
    auto healthy = [&]() {
      controller.on_feedback(0, 0., false);
      controller.on_feedback(1, 0., false);
      controller.update();
    };
    controller.update();
    EXPECT_FALSE(controller.has_usable_feedback());
    EXPECT_FALSE(controller.fault_latched());
    healthy();
    EXPECT_TRUE(controller.has_usable_feedback());
    EXPECT_TRUE(controller.set_teleoperation(true));
    controller.on_feedback(1, 0., true);
    healthy();
    EXPECT_TRUE(controller.fault_latched());
    EXPECT_FALSE(controller.has_usable_feedback());
    EXPECT_TRUE(controller.set_teleoperation(false));
    EXPECT_FALSE(controller.set_teleoperation(true));
    std::string message;
    EXPECT_FALSE(controller.reset_fault(message));
    controller.set_teleoperation(false);
    EXPECT_FALSE(controller.reset_fault(message));
    for (int i = 0; i < 110; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      healthy();
    }
    EXPECT_TRUE(controller.reset_fault(message)) << message;
    EXPECT_FALSE(controller.teleoperation_enabled());
    EXPECT_TRUE(controller.has_usable_feedback());
    controller.on_feedback(0, 0., false, false);
    EXPECT_TRUE(controller.fault_latched());
    controller.on_send_failure();
    EXPECT_FALSE(controller.reset_fault(message));
  }
  rclcpp::shutdown();
}
