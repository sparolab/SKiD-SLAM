#pragma once

#include <vector>

#include "hexplore_energy/scout_skid_steer_power_model.hpp"

namespace hexplore_energy
{

struct PathPoint3D
{
  double x_m{0.0};
  double y_m{0.0};
  double z_m{0.0};
};

struct RobotEnergyProfile
{
  double mass_kg{23.0};
  double gravity_mps2{9.80665};
  double wheelbase_m{0.490};
  double track_width_m{0.451};
  double auxiliary_power_w{0.0};
  double dynamic_efficiency{1.0};
};

struct PathPredictionConfig
{
  double reference_speed_mps{0.5};
  double reference_yaw_rate_radps{0.5};
  double relative_uncertainty{0.15};
  double fixed_uncertainty_wh{0.0};
  double uncertainty_per_meter_wh{0.0};
};

struct BatteryEnergySnapshot
{
  double remaining_energy_wh{0.0};
  double usable_capacity_wh{0.0};
  double soc{0.0};
};

struct PathEnergyEstimate
{
  double distance_m{0.0};
  double total_abs_turn_rad{0.0};
  double ascent_m{0.0};
  double descent_m{0.0};
  double estimated_duration_s{0.0};
  double rolling_energy_wh{0.0};
  double turning_energy_wh{0.0};
  double grade_energy_wh{0.0};
  double auxiliary_energy_wh{0.0};
  double total_energy_wh{0.0};
  double uncertainty_wh{0.0};
  double predicted_end_soc{0.0};
};

struct PathReturnFeasibilityInput
{
  double remaining_energy_wh{0.0};
  double energy_current_to_task_wh{0.0};
  double energy_task_execution_wh{0.0};
  double energy_task_to_charger_wh{0.0};
  double fixed_margin_wh{0.0};
  double uncertainty_multiplier{1.0};
  double uncertainty_wh{0.0};
};

struct PathReturnFeasibilityResult
{
  bool feasible{false};
  bool return_required{true};
  double required_energy_wh{0.0};
  double energy_surplus_wh{0.0};
};

class PathEnergyPredictor
{
public:
  PathEnergyPredictor(const RobotEnergyProfile& robot,
                      const TerrainPowerProfile& terrain,
                      const PathPredictionConfig& config = PathPredictionConfig{});

  PathEnergyEstimate predict(const std::vector<PathPoint3D>& path,
                             const BatteryEnergySnapshot& battery = BatteryEnergySnapshot{}) const;

  static PathReturnFeasibilityResult evaluateReturnFeasibility(
    const PathReturnFeasibilityInput& input);

  [[nodiscard]] const RobotEnergyProfile& robotProfile() const { return robot_; }
  [[nodiscard]] const TerrainPowerProfile& terrainProfile() const { return terrain_; }
  [[nodiscard]] const PathPredictionConfig& config() const { return config_; }

private:
  static double wrappedAngleDifference(double lhs, double rhs);
  static double nonnegativeFinite(double value);

  RobotEnergyProfile robot_;
  TerrainPowerProfile terrain_;
  PathPredictionConfig config_;
};

}  // namespace hexplore_energy
