#pragma once

#include "rm_ruckig_otg/online_trajectory.hpp"

namespace rm_ruckig_otg
{

// 仅估计主臂目标运动。输出是有上限的前视位置，供桥接器预检候选轨迹。
class AbgPredictor
{
public:
  AbgPredictor(
    const JointVector & max_velocity, const JointVector & max_acceleration,
    double horizon_s, double max_offset_rad, double max_age_s);

  void clear();
  void observe(const JointVector & position, double dt);
  std::optional<JointVector> goal(double age_s) const;

private:
  JointVector max_velocity_;
  JointVector max_acceleration_;
  double horizon_s_;
  double max_offset_rad_;
  double max_age_s_;
  JointVector raw_{};
  JointVector direction_{};
  State estimate_{};
  bool initialized_{false};
};

}  // namespace rm_ruckig_otg
