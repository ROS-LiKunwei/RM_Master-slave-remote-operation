// Adapted from the M-D-K update and state clamps in FA ft_control (Apache-2.0).
#include "rm_contact_admittance/controller.hpp"

#include <algorithm>
#include <cmath>

namespace rm_contact_admittance
{

bool valid(const Parameters & p)
{
  const auto positive = [](double x) {return std::isfinite(x) && x > 0.0;};
  return positive(p.mass_kg) && positive(p.damping_n_s_m) && positive(p.stiffness_n_m) &&
         positive(p.max_velocity_m_s) && positive(p.max_acceleration_m_s2) &&
         positive(p.max_retreat_m) && positive(p.max_approach_m);
}

void Controller::reset()
{
  position_m_ = 0.0;
  velocity_m_s_ = 0.0;
}

double Controller::step(const Parameters & p, double error, double measured, double dt, double remaining)
{
  // Discretize M*v̇ + D*v + K*(x - x_measured) = F - F_desired.
  const double lag = std::max(0.0, position_m_ - measured);
  const double candidate = (p.mass_kg * velocity_m_s_ +
    dt * (error - p.stiffness_n_m * lag)) /
    (p.mass_kg + dt * (p.damping_n_s_m + dt * p.stiffness_n_m));
  const double rate_limited = velocity_m_s_ + std::clamp(
    candidate - velocity_m_s_, -p.max_acceleration_m_s2 * dt, p.max_acceleration_m_s2 * dt);
  const double increment = std::min(
    std::max(0.0, remaining), std::clamp(rate_limited, 0.0, p.max_velocity_m_s) * dt);
  velocity_m_s_ = increment / dt;
  position_m_ += increment;
  return increment;
}

TravelLimit travel_limit(const Parameters & p, double reference, double measured,
  double reference_tolerance, double measured_tolerance)
{
  if (reference > p.max_retreat_m + reference_tolerance ||
    measured > p.max_retreat_m + measured_tolerance)
  {
    return TravelLimit::retreat;
  }
  if (reference < -p.max_approach_m - reference_tolerance ||
    measured < -p.max_approach_m - measured_tolerance)
  {
    return TravelLimit::approach;
  }
  return TravelLimit::none;
}

}  // namespace rm_contact_admittance
