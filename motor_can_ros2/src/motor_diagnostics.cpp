#include "motor_diagnostics.hpp"

#include <limits>
#include <sstream>

namespace {
using Status = diagnostic_msgs::msg::DiagnosticStatus;

uint32_t little_endian_word(const uint8_t * bytes)
{
  return uint32_t(bytes[0]) | (uint32_t(bytes[1]) << 8) |
         (uint32_t(bytes[2]) << 16) | (uint32_t(bytes[3]) << 24);
}

std::string hex_code(uint32_t value)
{
  std::ostringstream result;
  result << "0x" << std::hex << std::uppercase << value;
  return result.str();
}

void add(Status & status, const std::string & key, const std::string & value)
{
  auto & entry = status.values.emplace_back();
  entry.key = key;
  entry.value = value;
}

// RS00 通信类型 2 的故障位和类型 21 的详细故障字使用不同的位定义。
std::string describe(uint8_t flags, uint32_t faults, uint32_t warnings)
{
  std::string text;
  auto append = [&](const std::string & label) {
    if (!text.empty()) text += ", ";
    text += label;
  };
  if ((flags & 1) || (faults & 4)) append("欠压");
  if (flags & 2) append("过流");
  if ((flags & 4) || (faults & 1)) append("电机过温");
  if (flags & 8) append("磁编码器故障");
  if ((flags & 16) || (faults & (1u << 14))) append("堵转过载");
  if ((flags & 32) || (faults & 128)) append("编码器未标定");
  if (faults & 2) append("驱动芯片故障");
  if (faults & 8) append("过压");
  if (faults & ~0x408fu) append("未定义故障位 " + hex_code(faults & ~0x408fu));
  if (warnings & 1) append("电机过温预警");
  if (warnings & ~1u) append("未定义预警位 " + hex_code(warnings & ~1u));
  return text;
}
}  // namespace

void MotorDiagnostics::configure(rclcpp::Node & node, const std::vector<std::string> & names,
  const std::vector<int64_t> & ids, const std::vector<std::string> & types)
{
  const auto startup = rcl_interfaces::msg::ParameterDescriptor().set__read_only(true);
  const auto levels = node.declare_parameter("overload_temperature_levels_c",
    std::vector<double>(limits_.temperature_c.begin(), limits_.temperature_c.end()), startup);
  if (levels.size() != 3) throw std::invalid_argument("Expected three temperature levels");
  std::copy(levels.begin(), levels.end(), limits_.temperature_c.begin());
  limits_.window_s = node.declare_parameter("overload_window_s", limits_.window_s, startup);
  limits_.torque_nm = node.declare_parameter("overload_torque_nm", limits_.torque_nm, startup);
  limits_.low_speed_rad_s = node.declare_parameter(
    "overload_low_speed_rad_s", limits_.low_speed_rad_s, startup);
  limits_.hold_s = node.declare_parameter("overload_hold_s", limits_.hold_s, startup);
  limits_.validate();
  monitors_.resize(names.size());
  previous_alerts_.resize(names.size());
  samples_.resize(names.size());
  motors_.resize(names.size());
  for (size_t i = 0; i < names.size(); ++i) {
    motors_[i].name = names[i];
    motors_[i].hardware_id = types[i] + "/" + std::to_string(ids[i]);
  }
  temperatures_ = node.create_publisher<Temperatures>("/master/motor_temperature", 10);
  diagnostics_ = node.create_publisher<Diagnostics>("/master/motor_fault", 10);
  timer_ = node.create_wall_timer(std::chrono::milliseconds(100), [this, &node] { publish(node); });
}

void MotorDiagnostics::receive(size_t index, const can_frame & frame)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto & sample = samples_[index];
  if (((frame.can_id >> 24) & 0x1f) == 0x15) {
    sample.faults |= little_endian_word(frame.data);
    sample.warnings |= little_endian_word(frame.data + 4);
    sample.has_detail = true;
    return;
  }
  // 仅类型 2 刷新温度和反馈时间，温度为大端、单位 0.1 摄氏度。
  sample.temperature_c = ((frame.data[6] << 8) | frame.data[7]) / 10.0;
  sample.flags = (frame.can_id >> 16) & 0x3f;
  sample.flags_seen |= sample.flags;
  sample.mode = (frame.can_id >> 22) & 3;
  sample.received = Clock::now();
  // RS00 类型 2 的速度、力矩均为大端。监控使用幅值，不依赖关节方向。
  const double speed = ((frame.data[2] << 8) | frame.data[3]) * 66.0 / 65535 - 33.0;
  const double torque = ((frame.data[4] << 8) | frame.data[5]) * 28.0 / 65535 - 14.0;
  sample.load = monitors_[index].update(
    sample.received, sample.temperature_c, speed, torque, limits_);
  sample.peak_level = std::max(sample.peak_level, sample.load.temperature_level);
  sample.rms_seen |= sample.load.rms_warning;
  sample.hold_seen |= sample.load.hold_warning;
}

void MotorDiagnostics::publish(rclcpp::Node & node)
{
  std::vector<Sample> snapshot(samples_.size());
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (size_t i = 0; i < samples_.size(); ++i) {
      auto & sample = samples_[i];
      snapshot[i] = sample;
      sample.flags_seen = 0;
      sample.faults = sample.warnings = 0;
      sample.has_detail = false;
      sample.peak_level = 0;
      sample.rms_seen = sample.hold_seen = false;
    }
  }
  const auto now = Clock::now();
  Diagnostics report;
  report.header.stamp = node.now();
  report.status = motors_;
  Temperatures temperatures;
  for (size_t i = 0; i < snapshot.size(); ++i) {
    const auto & sample = snapshot[i];
    auto & status = report.status[i];
    const bool received = sample.received != Clock::time_point{};
    const bool fresh = received && now - sample.received <= MotorLoadMonitor::stale_after;
    temperatures.data.push_back(fresh ? sample.temperature_c : std::numeric_limits<double>::quiet_NaN());
    add(status, "temperature_c", fresh ? std::to_string(sample.temperature_c) : "NaN");
    add(status, "mode", fresh ? std::to_string(sample.mode) : "unknown");
    add(status, "feedback_flags", fresh ? hex_code(sample.flags) : "unknown");
    add(status, "flags_seen", hex_code(sample.flags_seen));
    add(status, "fault_word", sample.has_detail ? hex_code(sample.faults) : "unavailable");
    add(status, "warning_word", sample.has_detail ? hex_code(sample.warnings) : "unavailable");
    status.message = describe(sample.flags_seen, sample.faults, sample.warnings);
    const bool ready = fresh && sample.load.ready;
    add(status, "torque_rms_nm", ready ? std::to_string(sample.load.rms_nm) : "NaN");
    add(status, "temperature_rate_c_per_s",
        ready ? std::to_string(sample.load.rise_c_per_s) : "NaN");
    add(status, "low_speed_high_torque_s", fresh ? std::to_string(sample.load.hold_s) : "NaN");
    add(status, "temperature_level", fresh ? std::to_string(sample.peak_level) : "unknown");
    add(status, "rms_warning", sample.rms_seen ? "true" : "false");
    add(status, "hold_warning", sample.hold_seen ? "true" : "false");
    std::string alert;
    if (sample.peak_level) alert += "温度预警等级" + std::to_string(sample.peak_level);
    if (sample.rms_seen) alert += " 持续力矩过高";
    if (sample.hold_seen) alert += " 低速大力矩持续超时";
    if (!alert.empty()) {
      if (!status.message.empty()) status.message += ", ";
      status.message += alert;
    }
    const int flags = sample.peak_level | (sample.rms_seen ? 4 : 0) | (sample.hold_seen ? 8 : 0);
    if (fresh && flags && flags != previous_alerts_[i]) {
      RCLCPP_WARN(node.get_logger(), "%s %s: %.1f C, RMS %s Nm, %.2f s",
        status.name.c_str(), alert.c_str(), sample.temperature_c,
        ready ? std::to_string(sample.load.rms_nm).c_str() : "N/A", sample.load.hold_s);
    }
    previous_alerts_[i] = flags;
    if (!fresh) {
      status.level = Status::STALE;
      status.message = "反馈过期或缺失 " + status.message;
    } else if (sample.flags_seen || sample.faults) {
      status.level = Status::ERROR;
    } else if (sample.warnings || flags) {
      status.level = Status::WARN;
    } else {
      status.level = Status::OK;
      status.message = "OK";
    }
  }
  temperatures_->publish(temperatures);
  diagnostics_->publish(report);
}
