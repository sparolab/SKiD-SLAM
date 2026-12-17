#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include "hexplore_energy/tremblay_li_ion_battery_model.hpp"

namespace hexplore_energy
{
namespace
{

BatteryModelConfig directConfig()
{
  BatteryModelConfig config;
  config.parameterization = BatteryParameterization::DIRECT;
  config.direct.e0_v = 25.0;
  config.direct.polarization_k = 0.005;
  config.direct.exponential_a_v = 4.0;
  config.direct.exponential_b_per_ah = 2.0;
  config.direct.internal_resistance_ohm = 0.08;
  config.initial_soc = 0.8;
  config.max_discharge_current_a = 30.0;
  config.filtered_current_tau_s = 5.0;
  config.bisection_iterations = 24;
  return config;
}

TEST(TremblayLiIonBatteryModel, CurveDerivedParametersPassAllAnchors)
{
  BatteryModelConfig config;
  config.parameterization = BatteryParameterization::DISCHARGE_CURVE;
  config.curve.full_voltage_v = 29.2;
  config.curve.exponential_zone_capacity_ah = 0.5;
  config.curve.exponential_zone_voltage_v = 27.0;
  config.curve.nominal_zone_capacity_ah = 13.0;
  config.curve.nominal_zone_voltage_v = 24.0;
  config.curve.reference_discharge_current_a = 1.0;
  config.curve.internal_resistance_ohm = 0.05;
  TremblayLiIonBatteryModel model(config);

  const double current = config.curve.reference_discharge_current_a;
  EXPECT_NEAR(model.terminalVoltage(0.0, current, current),
              config.curve.full_voltage_v, 1.0e-9);
  EXPECT_NEAR(model.terminalVoltage(config.curve.exponential_zone_capacity_ah, current, current),
              config.curve.exponential_zone_voltage_v, 1.0e-9);
  EXPECT_NEAR(model.terminalVoltage(config.curve.nominal_zone_capacity_ah, current, current),
              config.curve.nominal_zone_voltage_v, 1.0e-9);
}

TEST(TremblayLiIonBatteryModel, VoltageSagAndBisectionAreDeterministic)
{
  const BatteryModelConfig config = directConfig();
  TremblayLiIonBatteryModel model(config);
  const double q = config.capacity_ah * 0.5;
  EXPECT_GT(model.terminalVoltage(q, 2.0, 2.0),
            model.terminalVoltage(q, 10.0, 10.0));

  const auto state = model.updatePower(200.0, 0.1);
  EXPECT_GE(state.bisection_iterations, 20u);
  EXPECT_GT(state.battery_current_a, 0.0);
  EXPECT_GT(state.delivered_power_w, 0.0);
  EXPECT_TRUE(std::isfinite(state.terminal_voltage_v));
}

TEST(TremblayLiIonBatteryModel, OpenCircuitLinearCompatibilityTracksSocAndSag)
{
  BatteryModelConfig config;
  config.voltage_model = BatteryVoltageModel::OPEN_CIRCUIT_LINEAR;
  config.parameterization = BatteryParameterization::DIRECT;
  config.linear_full_voltage_v = 29.0;
  config.linear_empty_voltage_v = 21.0;
  config.direct.internal_resistance_ohm = 0.1;
  TremblayLiIonBatteryModel model(config);

  EXPECT_NEAR(model.terminalVoltage(0.0, 0.0, 0.0), 29.0, 1.0e-12);
  EXPECT_NEAR(model.terminalVoltage(config.capacity_ah * 0.5, 0.0, 0.0),
              25.0, 1.0e-12);
  EXPECT_NEAR(model.terminalVoltage(config.capacity_ah * 0.5, 10.0, 10.0),
              24.0, 1.0e-12);
}

TEST(TremblayLiIonBatteryModel, IdleAuxiliaryLoadDrainsStoredEnergy)
{
  TremblayLiIonBatteryModel model(directConfig());
  const double initial_soc = model.state().soc;
  const double initial_energy_wh = model.state().remaining_energy_wh;
  const auto state = model.updatePower(47.0, 60.0);
  EXPECT_LT(state.soc, initial_soc);
  EXPECT_LT(state.remaining_energy_wh, initial_energy_wh);
}

TEST(TremblayLiIonBatteryModel, IdleLoadRemovalRelaxesFilteredCurrentAndVoltage)
{
  TremblayLiIonBatteryModel model(directConfig());
  const auto loaded = model.updatePower(250.0, 1.0);
  const auto just_removed = model.updatePower(0.0, 1.0);
  EXPECT_DOUBLE_EQ(just_removed.battery_current_a, 0.0);
  EXPECT_GT(just_removed.terminal_voltage_v, loaded.terminal_voltage_v);
  const double initial_relaxed_voltage = just_removed.terminal_voltage_v;
  BatteryModelState relaxed = just_removed;
  for (int i = 0; i < 20; ++i)
  {
    relaxed = model.updatePower(0.0, 1.0);
  }
  EXPECT_LT(std::abs(relaxed.filtered_current_a), std::abs(just_removed.filtered_current_a));
  EXPECT_GT(relaxed.terminal_voltage_v, initial_relaxed_voltage);
}

TEST(TremblayLiIonBatteryModel, WarningCutoffAndNearEmptyAreNumericallySafe)
{
  TremblayLiIonBatteryModel model(directConfig());
  ASSERT_TRUE(model.setSoc(0.02));
  EXPECT_TRUE(model.state().warning);
  EXPECT_FALSE(model.state().cutoff);
  ASSERT_TRUE(model.setSoc(0.01));
  EXPECT_TRUE(model.state().warning);
  EXPECT_TRUE(model.state().cutoff);

  ASSERT_TRUE(model.setSoc(1.0e-9));
  const auto empty = model.updatePower(1000.0, 10.0);
  EXPECT_TRUE(empty.cutoff);
  EXPECT_TRUE(empty.power_limited);
  EXPECT_DOUBLE_EQ(empty.soc, 0.0);
  EXPECT_TRUE(std::isfinite(empty.terminal_voltage_v));
  EXPECT_TRUE(std::isfinite(empty.unsatisfied_power_w));
}

TEST(TremblayLiIonBatteryModel, ExcessDemandIsReportedExplicitly)
{
  TremblayLiIonBatteryModel model(directConfig());
  const auto limited = model.updatePower(1.0e9, 0.1);
  EXPECT_TRUE(limited.power_limited);
  EXPECT_GT(limited.unsatisfied_power_w, 0.0);
  EXPECT_LE(limited.battery_current_a, directConfig().max_discharge_current_a);
}

TEST(TremblayLiIonBatteryModel, PausedAndBackwardTimeDoNotDrainOrCharge)
{
  TremblayLiIonBatteryModel model(directConfig());
  const BatteryModelState before = model.state();
  EXPECT_DOUBLE_EQ(model.updatePower(500.0, 0.0).soc, before.soc);
  EXPECT_DOUBLE_EQ(model.updatePower(500.0, -1000.0).discharged_capacity_ah,
                   before.discharged_capacity_ah);
  ChargingRequest charging;
  charging.charger_input_power_w = 240.0;
  EXPECT_DOUBLE_EQ(model.updateCharging(charging, 0.0).soc, before.soc);
}

TEST(TremblayLiIonBatteryModel, SimulationResetPreservesSocAndPreventsLargeStep)
{
  TremblayLiIonBatteryModel model(directConfig());
  model.updatePower(200.0, 10.0);
  const double soc_before_reset = model.state().soc;
  model.onSimulationTimeReset();
  EXPECT_DOUBLE_EQ(model.state().soc, soc_before_reset);
  EXPECT_DOUBLE_EQ(model.state().battery_current_a, 0.0);
  EXPECT_DOUBLE_EQ(model.state().filtered_current_a, 0.0);
  EXPECT_DOUBLE_EQ(model.updatePower(200.0, -10000.0).soc, soc_before_reset);
}

TEST(TremblayLiIonBatteryModel, ChargingIntegratesNetPowerAndHonorsTarget)
{
  BatteryModelConfig config = directConfig();
  config.initial_soc = 0.5;
  config.target_soc = 0.8;
  config.max_charge_current_a = 10.0;
  config.charge_efficiency = 0.9;
  TremblayLiIonBatteryModel low_aux(config);
  TremblayLiIonBatteryModel high_aux(config);
  ChargingRequest low_request;
  low_request.charger_input_power_w = 240.0;
  low_request.auxiliary_power_w = 10.0;
  ChargingRequest high_request = low_request;
  high_request.auxiliary_power_w = 80.0;

  for (int i = 0; i < 10; ++i)
  {
    low_aux.updateCharging(low_request, 60.0);
    high_aux.updateCharging(high_request, 60.0);
  }
  EXPECT_GT(low_aux.state().soc, 0.5);
  EXPECT_GT(high_aux.state().soc, 0.5);
  EXPECT_GT(low_aux.state().soc, high_aux.state().soc);

  for (int i = 0; i < 200 && low_aux.state().soc < config.target_soc; ++i)
  {
    low_aux.updateCharging(low_request, 60.0);
  }
  EXPECT_LE(low_aux.state().soc, config.target_soc + 1.0e-12);
  EXPECT_NEAR(low_aux.state().soc, config.target_soc, 1.0e-9);
  EXPECT_LE(low_aux.state().soc, 1.0);
}

TEST(TremblayLiIonBatteryModel, NegativeLoadCannotIncreaseSocWithoutRegeneration)
{
  BatteryModelConfig config = directConfig();
  config.regeneration_enabled = false;
  TremblayLiIonBatteryModel model(config);
  const double before = model.state().soc;
  const auto after = model.updatePower(-100.0, 10.0);
  EXPECT_DOUBLE_EQ(after.soc, before);
  EXPECT_DOUBLE_EQ(after.battery_current_a, 0.0);
}

TEST(TremblayLiIonBatteryModel, OptionalTaperReducesChargeRateAboveStartSoc)
{
  BatteryModelConfig tapered_config = directConfig();
  tapered_config.initial_soc = 0.85;
  tapered_config.target_soc = 0.95;
  tapered_config.taper_start_soc = 0.80;
  BatteryModelConfig untapered_config = tapered_config;
  untapered_config.taper_start_soc = 1.0;
  TremblayLiIonBatteryModel tapered(tapered_config);
  TremblayLiIonBatteryModel untapered(untapered_config);
  ChargingRequest request;
  request.charger_input_power_w = 500.0;
  const auto tapered_state = tapered.updateCharging(request, 10.0);
  const auto untapered_state = untapered.updateCharging(request, 10.0);
  EXPECT_LT(std::abs(tapered_state.battery_current_a),
            std::abs(untapered_state.battery_current_a));
  EXPECT_LT(tapered_state.soc, untapered_state.soc);
}

TEST(TremblayLiIonBatteryModel, NumericalChargeEpsilonReachesExactTarget)
{
  BatteryModelConfig config = directConfig();
  config.target_soc = 0.941;
  config.capacity_denominator_epsilon_ah = 1.0e-6;
  const double just_below_target =
    config.target_soc - 0.5 * config.capacity_denominator_epsilon_ah /
                          config.capacity_ah;
  config.initial_soc = just_below_target;
  TremblayLiIonBatteryModel model(config);
  ChargingRequest request;
  request.charger_input_power_w = 240.0;
  const auto state = model.updateCharging(request, 0.05);
  EXPECT_NEAR(state.soc, config.target_soc, 1.0e-14);
  EXPECT_FALSE(state.charging);
}

TEST(TremblayLiIonBatteryModel, LoadIntegrationIsTimeStepIndependentWithinOnePercent)
{
  BatteryModelConfig config = directConfig();
  config.filtered_current_tau_s = 30.0;
  TremblayLiIonBatteryModel fine(config);
  TremblayLiIonBatteryModel coarse(config);
  const double initial_wh = fine.state().remaining_energy_wh;
  for (int i = 0; i < 1200; ++i)
  {
    fine.updatePower(150.0, 0.1);
  }
  for (int i = 0; i < 120; ++i)
  {
    coarse.updatePower(150.0, 1.0);
  }
  const double fine_consumed = initial_wh - fine.state().remaining_energy_wh;
  const double coarse_consumed = initial_wh - coarse.state().remaining_energy_wh;
  ASSERT_GT(fine_consumed, 0.0);
  EXPECT_LT(std::abs(fine_consumed - coarse_consumed) / fine_consumed, 0.01);
}

TEST(TremblayLiIonBatteryModel, InvalidInputsNeverProduceNaN)
{
  TremblayLiIonBatteryModel model(directConfig());
  const auto state = model.updatePower(std::numeric_limits<double>::quiet_NaN(), 1.0);
  EXPECT_TRUE(std::isfinite(state.soc));
  EXPECT_TRUE(std::isfinite(state.terminal_voltage_v));
  EXPECT_TRUE(std::isfinite(state.remaining_energy_wh));
  EXPECT_FALSE(model.setSoc(std::numeric_limits<double>::quiet_NaN()));
}

}  // namespace
}  // namespace hexplore_energy
