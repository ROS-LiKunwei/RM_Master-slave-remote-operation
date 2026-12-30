#pragma once

#include "motor_load_monitor.hpp"
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <linux/can.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

// 接收线程仅更新数值快照。定时器在锁外完成故障翻译和 ROS 发布。
class MotorDiagnostics {
public:
  void configure(rclcpp::Node & node, const std::vector<std::string> & names,
    const std::vector<int64_t> & ids, const std::vector<std::string> & types);
  void receive(size_t index, const can_frame & frame);

private:
  using Clock = std::chrono::steady_clock;
  using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
  using Temperatures = std_msgs::msg::Float64MultiArray;
  struct Sample {
    Clock::time_point received{};
    double temperature_c{};
    uint8_t flags{};
    uint8_t mode{};
    // 每个发布周期内按位合并，避免短时故障被后续正常帧覆盖。
    uint8_t flags_seen{};
    uint32_t faults{};
    uint32_t warnings{};
    bool has_detail{};
    LoadReading load{};
    int peak_level{};
    bool rms_seen{};
    bool hold_seen{};
  };
  void publish(rclcpp::Node & node);

  std::mutex mutex_;
  LoadThresholds limits_;
  std::vector<MotorLoadMonitor> monitors_;
  std::vector<int> previous_alerts_;
  std::vector<Sample> samples_;
  std::vector<diagnostic_msgs::msg::DiagnosticStatus> motors_;
  rclcpp::Publisher<Diagnostics>::SharedPtr diagnostics_;
  rclcpp::Publisher<Temperatures>::SharedPtr temperatures_;
  rclcpp::TimerBase::SharedPtr timer_;
};
