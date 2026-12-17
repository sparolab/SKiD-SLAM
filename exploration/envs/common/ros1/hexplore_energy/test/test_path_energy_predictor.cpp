#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "hexplore_energy/path_energy_predictor.hpp"

namespace hexplore_energy
{
namespace
{

PathEnergyPredictor predictor()
{
  RobotEnergyProfile robot;
  robot.mass_kg = 23.0;
  robot.auxiliary_power_w = 40.0;
  robot.dynamic_efficiency = 0.8;
  TerrainPowerProfile terrain{"concrete", 20.0, 0.25, 0.30};
  PathPredictionConfig config;
  config.reference_speed_mps = 0.5;
  config.reference_yaw_rate_radps = 0.5;
  config.relative_uncertainty = 0.1;
  config.fixed_uncertainty_wh = 0.2;
  return PathEnergyPredictor(robot, terrain, config);
}

TEST(PathEnergyPredictor, LongerPathRequiresMoreEnergy)
{
  const PathEnergyPredictor model = predictor();
  const auto short_path = model.predict({{0.0, 0.0, 0.0}, {5.0, 0.0, 0.0}});
  const auto long_path = model.predict({{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}});
  EXPECT_NEAR(short_path.distance_m, 5.0, 1.0e-12);
  EXPECT_NEAR(long_path.distance_m, 10.0, 1.0e-12);
  EXPECT_GT(long_path.rolling_energy_wh, short_path.rolling_energy_wh);
  EXPECT_GT(long_path.auxiliary_energy_wh, short_path.auxiliary_energy_wh);
  EXPECT_GT(long_path.total_energy_wh, short_path.total_energy_wh);
}

TEST(PathEnergyPredictor, AccumulatedTurningAddsTurningAndAuxiliaryEnergy)
{
  const PathEnergyPredictor model = predictor();
  const std::vector<PathPoint3D> straight = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}
  };
  const std::vector<PathPoint3D> corner = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0}
  };
  const auto straight_prediction = model.predict(straight);
  const auto corner_prediction = model.predict(corner);
  EXPECT_DOUBLE_EQ(straight_prediction.total_abs_turn_rad, 0.0);
  EXPECT_NEAR(corner_prediction.total_abs_turn_rad, std::acos(-1.0) * 0.5, 1.0e-12);
  EXPECT_GT(corner_prediction.turning_energy_wh, 0.0);
  EXPECT_GT(corner_prediction.total_energy_wh, straight_prediction.total_energy_wh);
}

TEST(PathEnergyPredictor, GreaterAscentRequiresMoreEnergyAndDescentDoesNotRegenerate)
{
  const PathEnergyPredictor model = predictor();
  const auto flat = model.predict({{0.0, 0.0, 0.0}, {5.0, 0.0, 0.0}});
  const auto uphill = model.predict({{0.0, 0.0, 0.0}, {5.0, 0.0, 2.0}});
  const auto downhill = model.predict({{0.0, 0.0, 2.0}, {5.0, 0.0, 0.0}});
  EXPECT_NEAR(uphill.ascent_m, 2.0, 1.0e-12);
  EXPECT_NEAR(downhill.descent_m, 2.0, 1.0e-12);
  EXPECT_GT(uphill.grade_energy_wh, 0.0);
  EXPECT_DOUBLE_EQ(downhill.grade_energy_wh, 0.0);
  EXPECT_GT(uphill.total_energy_wh, flat.total_energy_wh);
  EXPECT_GE(downhill.total_energy_wh, 0.0);
}

TEST(PathEnergyPredictor, TighterCurvatureIncreasesEnergyAtEqualDistance)
{
  const PathEnergyPredictor model = predictor();
  const std::vector<PathPoint3D> gentle = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0},
    {1.0 + std::cos(0.2), std::sin(0.2), 0.0}
  };
  const std::vector<PathPoint3D> tight = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0},
    {1.0 + std::cos(1.0), std::sin(1.0), 0.0}
  };
  const auto gentle_prediction = model.predict(gentle);
  const auto tight_prediction = model.predict(tight);
  EXPECT_NEAR(gentle_prediction.distance_m, tight_prediction.distance_m, 1.0e-12);
  EXPECT_GT(tight_prediction.total_abs_turn_rad, gentle_prediction.total_abs_turn_rad);
  EXPECT_GT(tight_prediction.total_energy_wh, gentle_prediction.total_energy_wh);
}

TEST(PathEnergyPredictor, BatterySnapshotProducesBoundedEndSoc)
{
  BatteryEnergySnapshot battery;
  battery.remaining_energy_wh = 100.0;
  battery.usable_capacity_wh = 200.0;
  battery.soc = 0.5;
  const auto prediction = predictor().predict(
    {{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}}, battery);
  EXPECT_GE(prediction.predicted_end_soc, 0.0);
  EXPECT_LT(prediction.predicted_end_soc, battery.soc);
}

TEST(PathEnergyPredictor, InfeasibleTaskRequestsReturnAndFeasibleTaskDoesNot)
{
  PathReturnFeasibilityInput input;
  input.remaining_energy_wh = 20.0;
  input.energy_current_to_task_wh = 3.0;
  input.energy_task_execution_wh = 4.0;
  input.energy_task_to_charger_wh = 5.0;
  input.fixed_margin_wh = 2.0;
  input.uncertainty_multiplier = 2.0;
  input.uncertainty_wh = 1.0;
  auto result = PathEnergyPredictor::evaluateReturnFeasibility(input);
  EXPECT_NEAR(result.required_energy_wh, 16.0, 1.0e-12);
  EXPECT_TRUE(result.feasible);
  EXPECT_FALSE(result.return_required);

  input.remaining_energy_wh = 15.0;
  result = PathEnergyPredictor::evaluateReturnFeasibility(input);
  EXPECT_FALSE(result.feasible);
  EXPECT_TRUE(result.return_required);
  EXPECT_NEAR(result.energy_surplus_wh, -1.0, 1.0e-12);
}

TEST(PathEnergyPredictor, InvalidPointsAreSkippedWithoutNaN)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto prediction = predictor().predict({
    {0.0, 0.0, 0.0}, {nan, 1.0, 0.0}, {2.0, 0.0, 0.0}, {3.0, 0.0, 0.0}
  });
  EXPECT_NEAR(prediction.distance_m, 1.0, 1.0e-12);
  EXPECT_TRUE(std::isfinite(prediction.total_energy_wh));
  EXPECT_TRUE(std::isfinite(prediction.uncertainty_wh));
}

}  // namespace
}  // namespace hexplore_energy
