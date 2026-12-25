#include <chrono>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rm_master_slave_teleop/teleop_core.hpp"
#include "rm_ros_interfaces/msg/sixforce.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

class SlaveFeedbackCheck : public rclcpp::Node
{
public:
  SlaveFeedbackCheck()
  : Node("rm_wait_for_slave_feedback"), tf_(get_clock()), listener_(tf_, this, false)
  {
    timeout_ = declare_parameter<double>("timeout_s", 25.0);
    if (!std::isfinite(timeout_) || timeout_ <= 0.0) {
      throw std::invalid_argument("timeout_s must be positive and finite");
    }
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    joints_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", qos, [this](const sensor_msgs::msg::JointState & msg) {
        const rm_master_slave_teleop::JointNames names{
          "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
        rm_master_slave_teleop::JointVector position;
        valid_joints_ = rm_master_slave_teleop::decode_joint_state(msg, names, position);
        joint_time_ = Clock::now();
      });
    wrench_ = create_subscription<rm_ros_interfaces::msg::Sixforce>(
      "/rm_driver/udp_six_force", qos, [this](const rm_ros_interfaces::msg::Sixforce & msg) {
        valid_wrench_ = std::isfinite(msg.force_fx) && std::isfinite(msg.force_fy) &&
          std::isfinite(msg.force_fz) && std::isfinite(msg.force_mx) &&
          std::isfinite(msg.force_my) && std::isfinite(msg.force_mz);
        wrench_time_ = Clock::now();
      });
    lock_ = create_subscription<std_msgs::msg::Bool>(
      "/rm_teleop/hardware_enabled", rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::Bool & msg) {
        hardware_enabled_ = msg.data;
      });
  }

  double timeout() const {return timeout_;}
  bool reports_enabled() const {return hardware_enabled_.value_or(false);}

  std::string missing()
  {
    const auto current = Clock::now();
    if (hardware_enabled_.value_or(true) || count_publishers("/rm_teleop/hardware_enabled") != 1) {
      return "single bridge reporting locked hardware output";
    }
    if (!valid_joints_ || current - joint_time_ > 100ms || count_publishers("/joint_states") != 1) {
      return "fresh six-axis slave feedback from exactly one publisher";
    }
    if (!valid_wrench_ || current - wrench_time_ > 100ms ||
      count_publishers("/rm_driver/udp_six_force") != 1)
    {
      return "fresh raw wrench from exactly one publisher";
    }
    try {
      const auto transform = tf_.lookupTransform("link6", "base_link", tf2::TimePointZero);
      const auto stamp = rclcpp::Time(transform.header.stamp, get_clock()->get_clock_type());
      if (stamp.nanoseconds() != 0 && std::abs((now() - stamp).seconds()) <= 0.04) {
        return {};
      }
    } catch (const tf2::TransformException &) {
      // Retry while the feedback publishers are starting.
    }
    return "fresh base_link to link6 TF";
  }

private:
  double timeout_{0.0};
  bool valid_joints_{false}, valid_wrench_{false};
  std::optional<bool> hardware_enabled_;
  Clock::time_point joint_time_, wrench_time_;
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Sixforce>::SharedPtr wrench_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr lock_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    const auto node = std::make_shared<SlaveFeedbackCheck>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    const auto deadline = Clock::now() + std::chrono::duration<double>(node->timeout());
    std::string missing = "slave feedback";
    while (rclcpp::ok() && Clock::now() < deadline) {
      executor.spin_some();
      if (node->reports_enabled()) {
        RCLCPP_ERROR(node->get_logger(), "An existing bridge reports hardware output enabled");
        rclcpp::shutdown();
        return 1;
      }
      missing = node->missing();
      if (missing.empty()) {
        RCLCPP_INFO(node->get_logger(), "Slave feedback and TF ready; hardware output locked");
        rclcpp::shutdown();
        return 0;
      }
      std::this_thread::sleep_for(5ms);
    }
    RCLCPP_ERROR(node->get_logger(), "Startup ended while waiting for %s", missing.c_str());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("rm_wait_for_slave_feedback"), "%s", error.what());
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 1;
}
