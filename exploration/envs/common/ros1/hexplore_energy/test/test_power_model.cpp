#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "hexplore_energy/first_order_filter.hpp"
#include "hexplore_energy/scout_skid_steer_power_model.hpp"

namespace hexplore_energy
{
namespace
{

ScoutPowerModelConfig testConfig()
{
  ScoutPowerModelConfig config;
  config.auxiliary_power_w = 35.0;
  config.dynamic_efficiency = 0.8;
  config.terrain = {"concrete", 20.0, 0.25, 0.30};
  return config;
}

TEST(FirstOrderFilter, IgnoresInvalidSamplesAndPausedTime)
{
  FirstOrderFilter filter(0.2);
  EXPECT_DOUBLE_EQ(filter.update(2.0, 0.1), 2.0);
  EXPECT_DOUBLE_EQ(filter.update(100.0, 0.0), 2.0);
  EXPECT_DOUBLE_EQ(filter.update(100.0, -1.0), 2.0);
  EXPECT_DOUBLE_EQ(filter.update(std::numeric_limits<double>::quiet_NaN(), 0.1), 2.0);
  EXPECT_TRUE(std::isfinite(filter.value()));
}

TEST(ScoutSkidSteerPowerModel, IdleContainsOnlyAuxiliaryAndExternalLoads)
{
  ScoutSkidSteerPowerModel model(testConfig());
  ScoutPowerState state;
  state.external_power_w = 12.0;
  const PowerModelBreakdown power = model.update(state, 0.1);
  EXPECT_DOUBLE_EQ(power.rolling_power_w, 0.0);
  EXPECT_DOUBLE_EQ(power.turning_power_w, 0.0);
  EXPECT_DOUBLE_EQ(power.kinetic_power_w, 0.0);
  EXPECT_DOUBLE_EQ(power.grade_power_w, 0.0);
  EXPECT_NEAR(power.total_power_w, 47.0, 1.0e-12);
}

TEST(ScoutSkidSteerPowerModel, StraightSpeedIncreasesRollingAndCumulativeEnergy)
{
  ScoutSkidSteerPowerModel slow_model(testConfig());
  ScoutSkidSteerPowerModel fast_model(testConfig());
  ScoutPowerState slow;
  slow.com_velocity_mps.x = 0.4;
  ScoutPowerState fast = slow;
  fast.com_velocity_mps.x = 0.8;
  const auto slow_power = slow_model.update(slow, 0.1);
  const auto fast_power = fast_model.update(fast, 0.1);
  EXPECT_GT(slow_power.rolling_power_w, 0.0);
  EXPECT_GT(fast_power.rolling_power_w, slow_power.rolling_power_w);

  double cumulative_wh = 0.0;
  for (int i = 0; i < 100; ++i)
  {
    cumulative_wh += fast_model.update(fast, 0.1).total_power_w * 0.1 / 3600.0;
  }
  EXPECT_GT(cumulative_wh, 0.0);
}

TEST(ScoutSkidSteerPowerModel, PointTurnExceedsIdle)
{
  ScoutSkidSteerPowerModel idle_model(testConfig());
  ScoutSkidSteerPowerModel turn_model(testConfig());
  ScoutPowerState idle;
  ScoutPowerState turn;
  turn.yaw_rate_radps = 1.0;
  const auto idle_power = idle_model.update(idle, 0.1);
  const auto turn_power = turn_model.update(turn, 0.1);
  EXPECT_GT(turn_power.turning_power_w, 0.0);
  EXPECT_GT(turn_power.rolling_power_w, 0.0);
  EXPECT_GT(turn_power.total_power_w, idle_power.total_power_w);
  EXPECT_NEAR(turn_power.left_tread_speed_mps, -0.30, 1.0e-12);
  EXPECT_NEAR(turn_power.right_tread_speed_mps, 0.30, 1.0e-12);
}

TEST(ScoutSkidSteerPowerModel, TighterCurvatureIncreasesTurningPower)
{
  ScoutSkidSteerPowerModel gentle_model(testConfig());
  ScoutSkidSteerPowerModel tight_model(testConfig());
  ScoutPowerState gentle;
  gentle.com_velocity_mps.x = 0.5;
  gentle.yaw_rate_radps = 0.2;
  ScoutPowerState tight = gentle;
  tight.yaw_rate_radps = 0.8;
  EXPECT_GT(tight_model.update(tight, 0.1).turning_power_w,
            gentle_model.update(gentle, 0.1).turning_power_w);
}

TEST(ScoutSkidSteerPowerModel, UphillExceedsFlatAndDownhillCannotRegenerate)
{
  ScoutSkidSteerPowerModel uphill_model(testConfig());
  ScoutSkidSteerPowerModel flat_model(testConfig());
  ScoutSkidSteerPowerModel downhill_model(testConfig());
  ScoutPowerState state;
  state.com_velocity_mps.x = 0.5;
  state.com_world_z_m = 1.0;
  uphill_model.update(state, 0.1);
  flat_model.update(state, 0.1);
  downhill_model.update(state, 0.1);

  ScoutPowerState uphill = state;
  uphill.com_world_z_m = 1.1;
  ScoutPowerState downhill = state;
  downhill.com_world_z_m = 0.9;
  const auto uphill_power = uphill_model.update(uphill, 0.1);
  const auto flat_power = flat_model.update(state, 0.1);
  const auto downhill_power = downhill_model.update(downhill, 0.1);
  EXPECT_GT(uphill_power.grade_power_w, 0.0);
  EXPECT_GT(uphill_power.total_power_w, flat_power.total_power_w);
  EXPECT_DOUBLE_EQ(downhill_power.grade_power_w, 0.0);
  EXPECT_GE(downhill_power.total_power_w, 0.0);
}

TEST(ScoutSkidSteerPowerModel, PayloadAffectsNormalLoadDynamicAndGradePower)
{
  ScoutSkidSteerPowerModel light_model(testConfig());
  ScoutSkidSteerPowerModel heavy_model(testConfig());
  ScoutPowerState light;
  light.mass_kg = 23.0;
  light.yaw_rate_radps = 0.5;
  light.com_velocity_mps.x = 0.2;
  light.com_world_z_m = 0.0;
  ScoutPowerState heavy = light;
  heavy.mass_kg = 35.0;
  light_model.update(light, 0.1);
  heavy_model.update(heavy, 0.1);

  light.com_velocity_mps.x = 0.8;
  light.com_world_z_m = 0.1;
  heavy.com_velocity_mps.x = 0.8;
  heavy.com_world_z_m = 0.1;
  const auto light_power = light_model.update(light, 0.1);
  const auto heavy_power = heavy_model.update(heavy, 0.1);
  EXPECT_TRUE(light_power.static_com_loads_used);
  EXPECT_GT(heavy_power.turning_power_w, light_power.turning_power_w);
  EXPECT_GT(heavy_power.kinetic_power_w, light_power.kinetic_power_w);
  EXPECT_GT(heavy_power.grade_power_w, light_power.grade_power_w);
}

TEST(ScoutSkidSteerPowerModel, PerSampleYawInertiaOverridesConfiguredValue)
{
  ScoutSkidSteerPowerModel low_inertia_model(testConfig());
  ScoutSkidSteerPowerModel high_inertia_model(testConfig());
  ScoutPowerState low;
  low.yaw_rate_radps = 0.1;
  low.yaw_inertia_kg_m2 = 1.0;
  ScoutPowerState high = low;
  high.yaw_inertia_kg_m2 = 10.0;
  low_inertia_model.update(low, 0.1);
  high_inertia_model.update(high, 0.1);
  low.yaw_rate_radps = 1.0;
  high.yaw_rate_radps = 1.0;
  const auto low_power = low_inertia_model.update(low, 0.1);
  const auto high_power = high_inertia_model.update(high, 0.1);
  EXPECT_GT(low_power.kinetic_power_w, 0.0);
  EXPECT_GT(high_power.kinetic_power_w, low_power.kinetic_power_w);
}

TEST(ScoutSkidSteerPowerModel, PerSampleComXyOverridesStaticLoadDistribution)
{
  ScoutPowerModelConfig config = testConfig();
  config.wheelbase_m = 0.5;
  config.track_width_m = 0.4;
  // Deliberately asymmetric contacts make both x and y load shifts observable
  // in the summed skid lever while retaining the documented FL,FR,RL,RR order.
  config.wheel_contact_positions_m = {
    {0.4, 0.25}, {0.4, -0.1}, {-0.1, 0.25}, {-0.1, -0.1}
  };
  config.terrain.effective_icr_half_width_m = 0.30;
  ScoutSkidSteerPowerModel centered_model(config);
  ScoutSkidSteerPowerModel forward_model(config);
  ScoutSkidSteerPowerModel left_model(config);
  ScoutPowerState centered;
  centered.yaw_rate_radps = 1.0;
  centered.com_offset_x_m = 0.0;
  centered.com_offset_y_m = 0.0;
  ScoutPowerState forward = centered;
  forward.com_offset_x_m = 0.20;
  ScoutPowerState left = centered;
  left.com_offset_y_m = 0.15;

  const auto centered_power = centered_model.update(centered, 0.1);
  const auto forward_power = forward_model.update(forward, 0.1);
  const auto left_power = left_model.update(left, 0.1);
  EXPECT_TRUE(centered_power.static_com_loads_used);
  EXPECT_TRUE(forward_power.static_com_loads_used);
  EXPECT_TRUE(left_power.static_com_loads_used);
  EXPECT_GT(forward_power.turning_power_w, centered_power.turning_power_w);
  EXPECT_LT(left_power.turning_power_w, centered_power.turning_power_w);
}

TEST(ScoutSkidSteerPowerModel, InvalidGeometryFallsBackAndResetIsFinite)
{
  ScoutPowerModelConfig config = testConfig();
  config.wheelbase_m = 0.0;
  ScoutSkidSteerPowerModel model(config);
  ScoutPowerState state;
  state.yaw_rate_radps = 1.0;
  EXPECT_FALSE(model.update(state, 0.1).static_com_loads_used);
  model.resetTemporalState();
  state.com_velocity_mps.x = std::numeric_limits<double>::quiet_NaN();
  const auto result = model.update(state, -10.0);
  EXPECT_TRUE(std::isfinite(result.total_power_w));
  EXPECT_DOUBLE_EQ(result.kinetic_power_w, 0.0);
  EXPECT_DOUBLE_EQ(result.grade_power_w, 0.0);
}

TEST(ScoutSkidSteerPowerModel, TerrainProfileSwitchIsValidated)
{
  ScoutSkidSteerPowerModel model(testConfig());
  EXPECT_TRUE(model.setTerrainProfile({"grass_soil", 40.0, 0.4, 0.35}));
  EXPECT_EQ(model.terrainProfile().name, "grass_soil");
  EXPECT_FALSE(model.setTerrainProfile({"terrain_map_intensity", 1.0, 1.0, 0.2}));
  EXPECT_EQ(model.terrainProfile().name, "grass_soil");
}

}  // namespace
}  // namespace hexplore_energy
