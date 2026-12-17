#include "rm_ruckig_otg/abg_predictor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rm_ruckig_otg
{
namespace
{
constexpr double kAlpha = 0.65;
constexpr double kBeta = 0.20;
constexpr double kGamma = 0.02;
constexpr double kStationaryDelta = 1e-6;

bool positive(double value)
{
  return std::isfinite(value) && value > 0.0;
}
}  // namespace

AbgPredictor::AbgPredictor(
  const JointVector & max_velocity, const JointVector & max_acceleration,
  double horizon_s, double max_offset_rad, double max_age_s)
: max_velocity_(max_velocity), max_acceleration_(max_acceleration),
  horizon_s_(horizon_s), max_offset_rad_(max_offset_rad), max_age_s_(max_age_s)
{
  if (!positive(horizon_s_) || !positive(max_offset_rad_) || !positive(max_age_s_) ||
    !std::all_of(max_velocity_.begin(), max_velocity_.end(), positive) ||
    !std::all_of(max_acceleration_.begin(), max_acceleration_.end(), positive))
  {
    throw std::invalid_argument("ABG timing, advance and axis limits must be finite and positive");
  }
}

void AbgPredictor::clear()
{
  initialized_ = false;
  direction_.fill(0.0);
}

void AbgPredictor::observe(const JointVector & position, double dt)
{
  if (!std::all_of(position.begin(), position.end(), [](double q) {return std::isfinite(q);})) {
    clear();
    return;
  }
  if (!initialized_ || !std::isfinite(dt) || dt < 1e-4 || dt > max_age_s_) {
    raw_ = position;
    estimate_ = State{position, {}, {}};
    direction_.fill(0.0);
    initialized_ = true;
    return;
  }

  for (std::size_t i = 0; i < kAxes; ++i) {
    const double delta = position[i] - raw_[i];
    const double direction = std::abs(delta) <= kStationaryDelta ? 0.0 : std::copysign(1.0, delta);
    // 停手或换向时清除该轴的滤波惯性；换向首帧使用原始目标。
    if (direction == 0.0 || direction * direction_[i] < 0.0) {
      estimate_.position[i] = position[i];
      estimate_.velocity[i] = 0.0;
      estimate_.acceleration[i] = 0.0;
      direction_[i] = direction;
      continue;
    }

    // 常加速度模型预测到当前观测时刻，再用位置残差校正 q/v/a。
    const double a = estimate_.acceleration[i];
    const double v = estimate_.velocity[i];
    const double q_pred = estimate_.position[i] + v * dt + 0.5 * a * dt * dt;
    const double error = position[i] - q_pred;
    estimate_.position[i] = q_pred + kAlpha * error;
    estimate_.velocity[i] = std::clamp(
      v + a * dt + kBeta * error / dt, -max_velocity_[i], max_velocity_[i]);
    estimate_.acceleration[i] = std::clamp(
      a + 2.0 * kGamma * error / (dt * dt), -max_acceleration_[i], max_acceleration_[i]);
    direction_[i] = direction;
  }
  raw_ = position;
}

std::optional<JointVector> AbgPredictor::goal(double age_s) const
{
  if (!initialized_ || !std::isfinite(age_s) || age_s < 0.0 || age_s > max_age_s_) {
    return std::nullopt;
  }
  JointVector result = raw_;
  for (std::size_t i = 0; i < kAxes; ++i) {
    // 前视以原始位置为基准，只允许沿最近观测方向前移有限角度。
    const double offset = estimate_.velocity[i] * horizon_s_ +
      0.5 * estimate_.acceleration[i] * horizon_s_ * horizon_s_;
    result[i] += direction_[i] * std::clamp(direction_[i] * offset, 0.0, max_offset_rad_);
  }
  return result;
}

}  // namespace rm_ruckig_otg
