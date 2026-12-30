#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <optional>
#include <stdexcept>

struct LoadThresholds {
  std::array<double, 3> temperature_c{65., 75., 85.};
  double window_s = 10.;
  double torque_nm = 4.;
  double low_speed_rad_s = 0.1;
  double hold_s = 5.;

  void validate() const {
    const auto & t = temperature_c;
    if (!(0 < t[0] && t[0] < t[1] && t[1] < t[2] && std::isfinite(t[2])) ||
        !(window_s > 0 && window_s <= 600) || !(torque_nm > 0 && torque_nm <= 14) ||
        !(low_speed_rad_s > 0 && low_speed_rad_s <= 33) ||
        !(hold_s > 0 && std::isfinite(hold_s))) {
      throw std::invalid_argument("Invalid RS00 overload monitoring thresholds");
    }
  }
};

struct LoadReading {
  double rms_nm = 0;
  double rise_c_per_s = 0;
  double hold_s = 0;
  bool ready = false;
  int temperature_level = 0;
  bool rms_warning = false;
  bool hold_warning = false;
};

class MotorLoadMonitor {
public:
  using Clock = std::chrono::steady_clock;
  static constexpr auto stale_after = std::chrono::milliseconds(100);

  LoadReading update(Clock::time_point now, double temperature, double speed,
                     double torque, const LoadThresholds & limits) {
    if (!history_.empty() && (now < history_.back().time ||
        now - history_.back().time > stale_after)) {
      history_.clear();
      hold_start_.reset();
      integral_ = 0;
    }
    // 按相邻反馈时间积分，窗口左端只保留与窗口重叠的部分。
    if (!history_.empty()) {
      integral_ += history_.back().square * seconds(now - history_.back().time);
    }
    history_.push_back({now, torque * torque, temperature});
    const auto window = std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(limits.window_s));
    const auto start = now - window;
    while (history_.size() > 1 && history_[1].time <= start) {
      integral_ -= history_.front().square * seconds(history_[1].time - history_.front().time);
      history_.pop_front();
    }
    LoadReading result;
    for (double threshold : limits.temperature_c) {
      if (temperature >= threshold) ++result.temperature_level;
    }
    const auto & first = history_.front();
    if (first.time <= start && window.count() > 0) {
      const double area = integral_ - first.square * seconds(start - first.time);
      result.ready = true;
      result.rms_nm = std::sqrt(std::max(0., area) / seconds(window));
      result.rise_c_per_s = (temperature - first.temperature) / seconds(window);
      result.rms_warning = result.rms_nm >= limits.torque_nm;
    }
    if (std::abs(speed) <= limits.low_speed_rad_s && std::abs(torque) >= limits.torque_nm) {
      if (!hold_start_) hold_start_ = now;
      result.hold_s = seconds(now - *hold_start_);
      result.hold_warning = result.hold_s >= limits.hold_s;
    } else {
      hold_start_.reset();
    }
    return result;
  }

private:
  struct Point {
    Clock::time_point time;
    double square;
    double temperature;
  };
  static double seconds(Clock::duration duration) {
    return std::chrono::duration<double>(duration).count();
  }
  std::deque<Point> history_;
  std::optional<Clock::time_point> hold_start_;
  double integral_ = 0;
};
