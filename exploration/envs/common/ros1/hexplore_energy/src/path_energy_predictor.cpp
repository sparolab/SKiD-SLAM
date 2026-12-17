#include "hexplore_energy/path_energy_predictor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace hexplore_energy
{
namespace
{

constexpr double kGeometryEpsilon = 1.0e-12;
constexpr double kPi = 3.141592653589793238462643383279502884;

bool finitePoint(const PathPoint3D& point)
{
  return std::isfinite(point.x_m) && std::isfinite(point.y_m) && std::isfinite(point.z_m);
}

}  // namespace

PathEnergyPredictor::PathEnergyPredictor(const RobotEnergyProfile& robot,
                                         const TerrainPowerProfile& terrain,
                                         const PathPredictionConfig& config)
  : robot_(robot), terrain_(terrain), config_(config)
{
  if (!std::isfinite(robot_.mass_kg) || robot_.mass_kg <= 0.0 ||
      !std::isfinite(robot_.gravity_mps2) || robot_.gravity_mps2 <= 0.0 ||
      !std::isfinite(robot_.wheelbase_m) || robot_.wheelbase_m <= 0.0 ||
      !std::isfinite(robot_.track_width_m) || robot_.track_width_m <= 0.0 ||
      !std::isfinite(robot_.dynamic_efficiency) || robot_.dynamic_efficiency <= 0.0 ||
      !ScoutSkidSteerPowerModel::isValidTerrainProfile(terrain_))
  {
    throw std::invalid_argument("invalid path energy profile");
  }
  robot_.auxiliary_power_w = nonnegativeFinite(robot_.auxiliary_power_w);
  if (!std::isfinite(config_.reference_speed_mps) || config_.reference_speed_mps <= 0.0 ||
      !std::isfinite(config_.reference_yaw_rate_radps) ||
      config_.reference_yaw_rate_radps <= 0.0)
  {
    throw std::invalid_argument("path prediction reference rates must be positive");
  }
  config_.relative_uncertainty = nonnegativeFinite(config_.relative_uncertainty);
  config_.fixed_uncertainty_wh = nonnegativeFinite(config_.fixed_uncertainty_wh);
  config_.uncertainty_per_meter_wh = nonnegativeFinite(config_.uncertainty_per_meter_wh);
}

PathEnergyEstimate PathEnergyPredictor::predict(
  const std::vector<PathPoint3D>& path, const BatteryEnergySnapshot& battery) const
{
  PathEnergyEstimate result;
  bool have_previous_heading = false;
  double previous_heading = 0.0;

  for (std::size_t index = 1; index < path.size(); ++index)
  {
    const PathPoint3D& from = path[index - 1];
    const PathPoint3D& to = path[index];
    if (!finitePoint(from) || !finitePoint(to))
    {
      have_previous_heading = false;
      continue;
    }
    const double dx = to.x_m - from.x_m;
    const double dy = to.y_m - from.y_m;
    const double dz = to.z_m - from.z_m;
    const double horizontal_distance_m = std::hypot(dx, dy);
    const double segment_distance_m = std::hypot(horizontal_distance_m, dz);
    if (segment_distance_m <= kGeometryEpsilon)
    {
      continue;
    }

    result.distance_m += segment_distance_m;
    if (dz > 0.0)
    {
      result.ascent_m += dz;
    }
    else
    {
      result.descent_m += -dz;
    }
    if (horizontal_distance_m > kGeometryEpsilon)
    {
      const double heading = std::atan2(dy, dx);
      if (have_previous_heading)
      {
        result.total_abs_turn_rad += std::abs(wrappedAngleDifference(heading, previous_heading));
      }
      previous_heading = heading;
      have_previous_heading = true;
    }
  }

  const double translation_duration_s = result.distance_m / config_.reference_speed_mps;
  const double turning_duration_s = result.total_abs_turn_rad /
                                    config_.reference_yaw_rate_radps;
  result.estimated_duration_s = translation_duration_s + turning_duration_s;

  // P_roll=k(|Vl|+|Vr|).  Translation has Vl=Vr=v.  A conservative
  // in-place heading change adds Vl=-b_eff*w, Vr=+b_eff*w.
  const double rolling_translation_j = 2.0 * terrain_.traction_k_n * result.distance_m;
  const double rolling_turn_j = 2.0 * terrain_.traction_k_n *
                                terrain_.effective_icr_half_width_m *
                                result.total_abs_turn_rad;
  result.rolling_energy_wh = (rolling_translation_j + rolling_turn_j) / 3600.0;

  const double half_wheelbase_m = 0.5 * robot_.wheelbase_m;
  const double half_track_m = 0.5 * robot_.track_width_m;
  const double tread_lever_m = std::hypot(half_wheelbase_m,
    half_track_m - terrain_.effective_icr_half_width_m);
  const double turn_resistance_moment_nm = terrain_.turn_friction_mu *
                                            robot_.mass_kg * robot_.gravity_mps2 *
                                            tread_lever_m;
  result.turning_energy_wh = turn_resistance_moment_nm *
                             result.total_abs_turn_rad / 3600.0;
  result.grade_energy_wh = robot_.mass_kg * robot_.gravity_mps2 * result.ascent_m /
                           (robot_.dynamic_efficiency * 3600.0);
  result.auxiliary_energy_wh = robot_.auxiliary_power_w *
                               result.estimated_duration_s / 3600.0;
  result.total_energy_wh = result.rolling_energy_wh + result.turning_energy_wh +
                           result.grade_energy_wh + result.auxiliary_energy_wh;
  result.uncertainty_wh = config_.fixed_uncertainty_wh +
                          config_.relative_uncertainty * result.total_energy_wh +
                          config_.uncertainty_per_meter_wh * result.distance_m;

  if (std::isfinite(battery.usable_capacity_wh) && battery.usable_capacity_wh > 0.0 &&
      std::isfinite(battery.remaining_energy_wh))
  {
    result.predicted_end_soc = std::clamp(
      (battery.remaining_energy_wh - result.total_energy_wh) / battery.usable_capacity_wh,
      0.0, 1.0);
  }
  else
  {
    result.predicted_end_soc = std::isfinite(battery.soc) ?
                                 std::clamp(battery.soc, 0.0, 1.0) : 0.0;
  }
  return result;
}

PathReturnFeasibilityResult PathEnergyPredictor::evaluateReturnFeasibility(
  const PathReturnFeasibilityInput& input)
{
  PathReturnFeasibilityResult result;
  if (!std::isfinite(input.remaining_energy_wh))
  {
    return result;
  }
  const double uncertainty_multiplier = nonnegativeFinite(input.uncertainty_multiplier);
  result.required_energy_wh = nonnegativeFinite(input.energy_current_to_task_wh) +
                              nonnegativeFinite(input.energy_task_execution_wh) +
                              nonnegativeFinite(input.energy_task_to_charger_wh) +
                              nonnegativeFinite(input.fixed_margin_wh) +
                              uncertainty_multiplier * nonnegativeFinite(input.uncertainty_wh);
  result.energy_surplus_wh = input.remaining_energy_wh - result.required_energy_wh;
  result.feasible = result.energy_surplus_wh >= 0.0;
  result.return_required = !result.feasible;
  return result;
}

double PathEnergyPredictor::wrappedAngleDifference(const double lhs, const double rhs)
{
  return std::remainder(lhs - rhs, 2.0 * kPi);
}

double PathEnergyPredictor::nonnegativeFinite(const double value)
{
  return std::isfinite(value) && value > 0.0 ? value : 0.0;
}

}  // namespace hexplore_energy
