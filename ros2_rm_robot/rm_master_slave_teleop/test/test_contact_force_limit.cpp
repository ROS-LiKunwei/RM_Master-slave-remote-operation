#include "rm_master_slave_teleop/contact_force_limit.hpp"

#include <gtest/gtest.h>

#include "rm_contact_admittance/controller.hpp"

namespace rm_master_slave_teleop
{
namespace
{

TEST(ContactForceLimit, AdmittanceScalesAndBoundsDirectionalMotion)
{
  const rm_contact_admittance::Parameters parameters{2.0, 800.0, 200.0, 0.003, 5.0, 0.2, 0.01};
  rm_contact_admittance::Controller mild, high, lagged;
  ASSERT_TRUE(rm_contact_admittance::valid(parameters));
  EXPECT_DOUBLE_EQ(mild.step(parameters, 0.0, 0.0, 0.005, 0.2), 0.0);
  EXPECT_GT(high.step(parameters, 4.0, 0.0, 0.005, 0.2),
    mild.step(parameters, 1.0, 0.0, 0.005, 0.2));
  EXPECT_DOUBLE_EQ(lagged.step(parameters, 1.0, -0.010, 0.005, 0.2), 0.0);
  EXPECT_LE(high.step(parameters, 50.0, 0.0, 0.005, 1e-6), 1e-6);
  using Limit = rm_contact_admittance::TravelLimit;
  EXPECT_EQ(rm_contact_admittance::travel_limit(parameters, -0.009, 0.19, 0., 0.), Limit::none);
  EXPECT_EQ(rm_contact_admittance::travel_limit(parameters, -0.011, 0., 0., 0.), Limit::approach);
  EXPECT_EQ(rm_contact_admittance::travel_limit(parameters, 0., 0.201, 0., 0.), Limit::retreat);
}

TEST(ContactForceLimit, MeasuredToleranceDoesNotRelaxReferenceBrakingCheck)
{
  constexpr double candidate_tolerance_m = 0.000010;
  constexpr double recorded_displacement_m = -0.000007816451031;
  constexpr double planned_displacement_m = 0.000008535239547;
  EXPECT_TRUE(contact_retreat_exceeds_braking_distance(
    planned_displacement_m, recorded_displacement_m, 0.0, contact_retreat_numeric_tolerance_m));
  EXPECT_FALSE(contact_retreat_exceeds_braking_distance(
    planned_displacement_m, recorded_displacement_m, 0.0, candidate_tolerance_m));
  EXPECT_TRUE(contact_retreat_exceeds_braking_distance(
    -2e-6, recorded_displacement_m, 0.0, candidate_tolerance_m));
  EXPECT_TRUE(contact_retreat_exceeds_braking_distance(
    planned_displacement_m, -20e-6, 0.0, candidate_tolerance_m));
}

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
