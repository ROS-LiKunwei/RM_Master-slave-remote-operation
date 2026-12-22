#pragma once

namespace rm_contact_admittance
{

struct Parameters
{
  double mass_kg{};
  double damping_n_s_m{};
  double stiffness_n_m{};
  double max_velocity_m_s{};
  double max_acceleration_m_s2{};
  double max_retreat_m{};
  double max_approach_m{};
};

bool valid(const Parameters & parameters);

// The caller resolves the external force into a latched unloading direction.
class Controller
{
public:
  void reset();
  double step(const Parameters & parameters, double force_error_n, double measured_m,
              double cycle_s, double remaining_m);
  double position() const {return position_m_;}

private:
  double position_m_{0.0};
  double velocity_m_s_{0.0};
};

enum class TravelLimit {none, retreat, approach};

TravelLimit travel_limit(const Parameters & parameters, double reference_m, double measured_m,
                         double reference_tolerance_m, double measured_tolerance_m);

}  // namespace rm_contact_admittance
