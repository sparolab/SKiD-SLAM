#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>

#include "hexplore_energy/runtime_state_provider.hpp"

namespace hexplore_energy {
namespace {

TEST(RuntimeStateProvider, GazeboDynamicsWinsWhenPhysicalWheelsAreValid) {
  const auto decision = SelectAutoRuntimeMode(true, true, 0.1, 2.0);
  ASSERT_TRUE(decision.selected);
  EXPECT_EQ(decision.mode, RuntimeMode::GAZEBO_DYNAMICS);
}

TEST(RuntimeStateProvider, KinematicFallbackWaitsForDetectionTimeout) {
  EXPECT_FALSE(SelectAutoRuntimeMode(false, true, 1.9, 2.0).selected);
  const auto decision = SelectAutoRuntimeMode(false, true, 2.0, 2.0);
  ASSERT_TRUE(decision.selected);
  EXPECT_EQ(decision.mode, RuntimeMode::AEDE_KINEMATIC);
}

TEST(RuntimeStateProvider, AutoFailsSafelyWithoutExecutedState) {
  EXPECT_FALSE(SelectAutoRuntimeMode(false, false, 100.0, 2.0).selected);
  EXPECT_FALSE(SelectAutoRuntimeMode(false, true,
      std::numeric_limits<double>::quiet_NaN(), 2.0).selected);
}

TEST(RuntimeStateProvider, GazeboWheelValidationRejectsNonFiniteState) {
  EXPECT_TRUE(ValidWheelVelocities({{1.0, 2.0, 3.0, 4.0}}));
  EXPECT_FALSE(ValidWheelVelocities(
      {{1.0, std::numeric_limits<double>::infinity(), 3.0, 4.0}}));
}

TEST(RuntimeStateProvider, AedeTreadsUseExecutedVelocityAndCalibratedIcr) {
  const auto straight = InferTreadSpeeds(0.8, 0.0, 0.42);
  EXPECT_DOUBLE_EQ(straight.first, 0.8);
  EXPECT_DOUBLE_EQ(straight.second, 0.8);
  const auto turning = InferTreadSpeeds(0.5, 1.0, 0.42);
  EXPECT_NEAR(turning.first, 0.08, 1.0e-12);
  EXPECT_NEAR(turning.second, 0.92, 1.0e-12);
}

TEST(RuntimeStateProvider, RuntimeModeParsingIsExplicit) {
  EXPECT_EQ(ParseRuntimeMode("gazebo_dynamics"),
            RuntimeMode::GAZEBO_DYNAMICS);
  EXPECT_EQ(ParseRuntimeMode("aede_kinematic"),
            RuntimeMode::AEDE_KINEMATIC);
  EXPECT_THROW(ParseRuntimeMode("cmd_vel_guess"), std::invalid_argument);
}

TEST(RuntimeStateProvider, AggregatesMassComAndParallelAxisYawInertia) {
  LinkInertialData base;
  base.link_name = "scout::base";
  base.mass_kg = 2.0;
  base.inertia_kg_m2 = {{1.0, 0.0, 0.0, 2.0, 0.0, 3.0}};

  LinkInertialData payload;
  payload.link_name = "scout::payload";
  payload.mass_kg = 1.0;
  payload.link_position_in_reference_m = {{3.0, 0.0, 0.0}};
  payload.inertia_kg_m2 = {{0.5, 0.0, 0.0, 0.5, 0.0, 0.5}};

  const auto summary = AggregateModelInertials({base, payload});
  ASSERT_TRUE(summary.valid) << summary.status;
  EXPECT_EQ(summary.link_count, 2U);
  EXPECT_DOUBLE_EQ(summary.total_mass_kg, 3.0);
  EXPECT_NEAR(summary.com_offset_in_reference_m[0], 1.0, 1.0e-12);
  EXPECT_NEAR(summary.com_offset_in_reference_m[1], 0.0, 1.0e-12);
  EXPECT_NEAR(summary.com_offset_in_reference_m[2], 0.0, 1.0e-12);
  // Link inertias 3.0 + 0.5 plus parallel-axis terms 2*1^2 + 1*2^2.
  EXPECT_NEAR(summary.yaw_inertia_kg_m2, 9.5, 1.0e-12);
}

TEST(RuntimeStateProvider, RotatesLinkComAndInertiaIntoReferenceFrame) {
  LinkInertialData link;
  link.link_name = "scout::rotated";
  link.mass_kg = 1.0;
  link.link_position_in_reference_m = {{1.0, 2.0, 3.0}};
  const double root_half = std::sqrt(0.5);
  // Link yaw +90 degrees maps its +x COM offset to reference +y.
  link.link_orientation_in_reference_xyzw =
      {{0.0, 0.0, root_half, root_half}};
  link.com_position_in_link_m = {{1.0, 0.0, 0.0}};
  // Inertia frame roll +90 degrees maps its Iyy onto reference yaw.
  link.inertia_orientation_in_link_xyzw =
      {{root_half, 0.0, 0.0, root_half}};
  link.inertia_kg_m2 = {{1.0, 0.0, 0.0, 2.0, 0.0, 3.0}};

  const auto summary = AggregateModelInertials({link});
  ASSERT_TRUE(summary.valid) << summary.status;
  EXPECT_NEAR(summary.com_offset_in_reference_m[0], 1.0, 1.0e-12);
  EXPECT_NEAR(summary.com_offset_in_reference_m[1], 3.0, 1.0e-12);
  EXPECT_NEAR(summary.com_offset_in_reference_m[2], 3.0, 1.0e-12);
  EXPECT_NEAR(summary.yaw_inertia_kg_m2, 2.0, 1.0e-12);
}

TEST(RuntimeStateProvider, InvalidLinkInertialFailsWithoutPartialAggregate) {
  LinkInertialData invalid;
  invalid.link_name = "scout::invalid";
  invalid.mass_kg = std::numeric_limits<double>::quiet_NaN();
  invalid.inertia_kg_m2 = {{1.0, 0.0, 0.0, 1.0, 0.0, 1.0}};
  const auto summary = AggregateModelInertials({invalid});
  EXPECT_FALSE(summary.valid);
  EXPECT_EQ(summary.link_count, 0U);
  EXPECT_NE(summary.status.find("non-physical"), std::string::npos);
}

TEST(RuntimeStateProvider, RuntimeInertialsDefaultToExplicitInvalidFallback) {
  const RuntimeState state;
  EXPECT_FALSE(state.model_inertials_valid);
  EXPECT_TRUE(std::isnan(state.mass_kg));
  EXPECT_TRUE(std::isnan(state.yaw_inertia_kg_m2));
  EXPECT_TRUE(std::isnan(state.com_offset_x_m));
  EXPECT_TRUE(std::isnan(state.com_offset_y_m));
  EXPECT_TRUE(std::isnan(state.com_offset_z_m));
}

}  // namespace
}  // namespace hexplore_energy
