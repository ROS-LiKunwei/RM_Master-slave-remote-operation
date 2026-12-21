#include "rm_master_slave_teleop/contact_force_limit.hpp"

#include <gtest/gtest.h>

namespace rm_master_slave_teleop
{
namespace
{

TEST(ContactForceLimit, PreservesTransverseMotionForAnyForceDirection)
{
  const std::array<Eigen::Vector3d, 3> directions{
    Eigen::Vector3d::UnitZ(), Eigen::Vector3d::UnitX(), Eigen::Vector3d(1.0, -2.0, 3.0).normalized()};
  for (const auto & unloading : directions) {
    const Eigen::Vector3d sliding = 0.001 * unloading.unitOrthogonal();
    const Eigen::Vector3d input = sliding - 0.001 * unloading;
    const auto approaching = limit_contact_displacement(input, unloading, 12.0, 10.0, 14.0, 1e-5);
    const auto at_limit = limit_contact_displacement(input, unloading, 14.0, 10.0, 14.0, 1e-5);
    EXPECT_TRUE(approaching.isApprox(sliding - 5e-6 * unloading, 1e-10));
    EXPECT_TRUE(at_limit.isApprox(sliding, 1e-10));
  }
}

TEST(ContactForceLimit, PreservesOperatorRetreat)
{
  const Eigen::Vector3d unloading = Eigen::Vector3d::UnitY();
  const Eigen::Vector3d input(0.002, 0.001, -0.001);
  for (const double force : {10.0, 14.0, 15.0}) {
    EXPECT_TRUE(limit_contact_displacement(input, unloading, force, 10.0, 14.0, 1e-5)
      .isApprox(input, 1e-10));
  }
}

}  // namespace
}  // namespace rm_master_slave_teleop
