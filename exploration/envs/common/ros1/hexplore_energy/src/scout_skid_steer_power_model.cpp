#include "hexplore_energy/scout_skid_steer_power_model.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>

namespace hexplore_energy
{
namespace
{

constexpr double kMinimumEfficiency = 1.0e-6;

bool finitePositive(const double value)
{
  return std::isfinite(value) && value > 0.0;
}

}  // namespace

ScoutPowerModelConfig::ScoutPowerModelConfig()
{
  // Contact positions are populated from the final wheelbase/track values in
  // the model constructor.  Callers may therefore modify Scout dimensions
  // after default-constructing this configuration without retaining stale
  // Scout Mini contact coordinates.
}

ScoutSkidSteerPowerModel::ScoutSkidSteerPowerModel(const ScoutPowerModelConfig& config)
  : config_(config)
  , left_tread_filter_(config.velocity_filter_tau_s)
  , right_tread_filter_(config.velocity_filter_tau_s)
  , vx_filter_(config.velocity_filter_tau_s)
  , vy_filter_(config.velocity_filter_tau_s)
  , yaw_rate_filter_(config.velocity_filter_tau_s)
  , vertical_velocity_filter_(config.vertical_velocity_filter_tau_s)
  , ax_filter_(config.acceleration_filter_tau_s)
  , ay_filter_(config.acceleration_filter_tau_s)
  , az_filter_(config.acceleration_filter_tau_s)
  , yaw_acceleration_filter_(config.acceleration_filter_tau_s)
{
  if (!finitePositive(config_.mass_kg))
  {
    config_.mass_kg = 23.0;
  }
  if (!finitePositive(config_.yaw_inertia_kg_m2))
  {
    config_.yaw_inertia_kg_m2 = 1.0;
  }
  if (!finitePositive(config_.gravity_mps2))
  {
    config_.gravity_mps2 = 9.80665;
  }
  if (!finitePositive(config_.dynamic_efficiency))
  {
    config_.dynamic_efficiency = 1.0;
  }
  config_.auxiliary_power_w = nonnegativeFinite(config_.auxiliary_power_w);

  if (config_.wheel_contact_positions_m.empty() && finitePositive(config_.wheelbase_m) &&
      finitePositive(config_.track_width_m))
  {
    const double half_wheelbase = config_.wheelbase_m * 0.5;
    const double half_track = config_.track_width_m * 0.5;
    // Order is front-left, front-right, rear-left, rear-right.
    config_.wheel_contact_positions_m = {
      {half_wheelbase, half_track},
      {half_wheelbase, -half_track},
      {-half_wheelbase, half_track},
      {-half_wheelbase, -half_track},
    };
  }

  if (!isValidTerrainProfile(config_.terrain))
  {
    config_.terrain = TerrainPowerProfile{};
  }
}

PowerModelBreakdown ScoutSkidSteerPowerModel::update(const ScoutPowerState& state, const double dt_s)
{
  std::lock_guard<std::mutex> lock(mutex_);
  PowerModelBreakdown result;
  result.auxiliary_power_w = config_.auxiliary_power_w;
  result.external_power_w = nonnegativeFinite(state.external_power_w);

  const bool advances_time = std::isfinite(dt_s) && dt_s > 0.0;
  const double raw_vx = finiteOr(state.com_velocity_mps.x, 0.0);
  const double raw_vy = finiteOr(state.com_velocity_mps.y, 0.0);
  const double raw_yaw_rate = finiteOr(state.yaw_rate_radps, 0.0);

  const double vx = advances_time ? vx_filter_.update(raw_vx, dt_s) : raw_vx;
  const double vy = advances_time ? vy_filter_.update(raw_vy, dt_s) : raw_vy;
  const double yaw_rate = advances_time ? yaw_rate_filter_.update(raw_yaw_rate, dt_s) : raw_yaw_rate;

  double raw_left = state.left_tread_speed_mps;
  double raw_right = state.right_tread_speed_mps;
  if (!std::isfinite(raw_left))
  {
    raw_left = vx - config_.terrain.effective_icr_half_width_m * yaw_rate;
  }
  if (!std::isfinite(raw_right))
  {
    raw_right = vx + config_.terrain.effective_icr_half_width_m * yaw_rate;
  }
  const double left = advances_time ? left_tread_filter_.update(raw_left, dt_s) : raw_left;
  const double right = advances_time ? right_tread_filter_.update(raw_right, dt_s) : raw_right;

  result.left_tread_speed_mps = finiteOr(left, 0.0);
  result.right_tread_speed_mps = finiteOr(right, 0.0);
  result.yaw_rate_radps = finiteOr(yaw_rate, 0.0);
  result.rolling_power_w = config_.terrain.traction_k_n *
                           (std::abs(result.left_tread_speed_mps) +
                            std::abs(result.right_tread_speed_mps));

  const double mass = finitePositive(state.mass_kg) ? state.mass_kg : config_.mass_kg;
  const double yaw_inertia = finitePositive(state.yaw_inertia_kg_m2) ?
                               state.yaw_inertia_kg_m2 : config_.yaw_inertia_kg_m2;
  const double com_offset_x = std::isfinite(state.com_offset_x_m) ?
                                state.com_offset_x_m : config_.com_offset_x_m;
  const double com_offset_y = std::isfinite(state.com_offset_y_m) ?
                                state.com_offset_y_m : config_.com_offset_y_m;
  bool used_static_com = false;
  const std::vector<double> loads = normalLoads(
    mass, com_offset_x, com_offset_y, &used_static_com);
  result.static_com_loads_used = used_static_com;
  const std::size_t count = std::min(loads.size(), config_.wheel_contact_positions_m.size());
  double weighted_lever_sum_nm = 0.0;
  for (std::size_t i = 0; i < count; ++i)
  {
    const Vec2& contact = config_.wheel_contact_positions_m[i];
    const double tread_icr_y = std::copysign(config_.terrain.effective_icr_half_width_m,
                                             contact.y == 0.0 ? 1.0 : contact.y);
    const double lever_m = std::hypot(contact.x, contact.y - tread_icr_y);
    if (std::isfinite(lever_m))
    {
      weighted_lever_sum_nm += loads[i] * lever_m;
    }
  }
  result.turning_power_w = config_.terrain.turn_friction_mu * std::abs(result.yaw_rate_radps) *
                           weighted_lever_sum_nm;

  if (advances_time)
  {
    const double com_z = finiteOr(state.com_world_z_m, previous_com_z_m_);
    if (!temporal_initialized_)
    {
      previous_vx_mps_ = vx;
      previous_vy_mps_ = vy;
      previous_vz_mps_ = finiteOr(state.com_velocity_mps.z, 0.0);
      previous_yaw_rate_radps_ = yaw_rate;
      previous_com_z_m_ = com_z;
      vertical_velocity_filter_.reset(previous_vz_mps_, true);
      ax_filter_.reset(0.0, true);
      ay_filter_.reset(0.0, true);
      az_filter_.reset(0.0, true);
      yaw_acceleration_filter_.reset(0.0, true);
      temporal_initialized_ = true;
    }
    else
    {
      const double height_velocity = (com_z - previous_com_z_m_) / dt_s;
      const double measured_vertical_velocity = std::isfinite(height_velocity) ?
                                                  height_velocity : finiteOr(state.com_velocity_mps.z, 0.0);
      const double vz = vertical_velocity_filter_.update(measured_vertical_velocity, dt_s);
      const double ax = ax_filter_.update((vx - previous_vx_mps_) / dt_s, dt_s);
      const double ay = ay_filter_.update((vy - previous_vy_mps_) / dt_s, dt_s);
      const double az = az_filter_.update((vz - previous_vz_mps_) / dt_s, dt_s);
      const double yaw_acceleration =
        yaw_acceleration_filter_.update((yaw_rate - previous_yaw_rate_radps_) / dt_s, dt_s);

      const double kinetic_rate_w = mass * (vx * ax + vy * ay + vz * az) +
                                      yaw_inertia * yaw_rate * yaw_acceleration;
      const double grade_rate_w = mass * config_.gravity_mps2 * vz;
      const double total_mechanical_rate_w = kinetic_rate_w + grade_rate_w;
      const double efficiency = std::max(config_.dynamic_efficiency, kMinimumEfficiency);

      if (config_.regeneration_enabled)
      {
        result.kinetic_power_w = kinetic_rate_w / efficiency;
        result.grade_power_w = grade_rate_w / efficiency;
      }
      else if (total_mechanical_rate_w > 0.0)
      {
        // Keep the diagnostic terms non-negative while preserving exactly
        // max(0, d(E_kinetic + E_potential)/dt) / efficiency.
        const double dynamic_power_w = total_mechanical_rate_w / efficiency;
        const double positive_kinetic = std::max(0.0, kinetic_rate_w);
        const double positive_grade = std::max(0.0, grade_rate_w);
        const double positive_sum = positive_kinetic + positive_grade;
        if (positive_sum > 0.0)
        {
          result.kinetic_power_w = dynamic_power_w * positive_kinetic / positive_sum;
          result.grade_power_w = dynamic_power_w * positive_grade / positive_sum;
        }
      }

      previous_vx_mps_ = vx;
      previous_vy_mps_ = vy;
      previous_vz_mps_ = vz;
      previous_yaw_rate_radps_ = yaw_rate;
      previous_com_z_m_ = com_z;
    }
  }

  result.rolling_power_w = nonnegativeFinite(result.rolling_power_w);
  result.turning_power_w = nonnegativeFinite(result.turning_power_w);
  result.total_power_w = result.auxiliary_power_w + result.rolling_power_w +
                         result.turning_power_w + result.kinetic_power_w +
                         result.grade_power_w + result.external_power_w;
  if (!std::isfinite(result.total_power_w) || (!config_.regeneration_enabled && result.total_power_w < 0.0))
  {
    result.total_power_w = 0.0;
  }
  return result;
}

bool ScoutSkidSteerPowerModel::setTerrainProfile(const TerrainPowerProfile& profile)
{
  if (!isValidTerrainProfile(profile))
  {
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  config_.terrain = profile;
  return true;
}

TerrainPowerProfile ScoutSkidSteerPowerModel::terrainProfile() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return config_.terrain;
}

ScoutPowerModelConfig ScoutSkidSteerPowerModel::config() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return config_;
}

void ScoutSkidSteerPowerModel::resetTemporalState()
{
  std::lock_guard<std::mutex> lock(mutex_);
  left_tread_filter_.reset();
  right_tread_filter_.reset();
  vx_filter_.reset();
  vy_filter_.reset();
  yaw_rate_filter_.reset();
  vertical_velocity_filter_.reset();
  ax_filter_.reset();
  ay_filter_.reset();
  az_filter_.reset();
  yaw_acceleration_filter_.reset();
  temporal_initialized_ = false;
  previous_vx_mps_ = 0.0;
  previous_vy_mps_ = 0.0;
  previous_vz_mps_ = 0.0;
  previous_yaw_rate_radps_ = 0.0;
  previous_com_z_m_ = 0.0;
}

bool ScoutSkidSteerPowerModel::isSupportedTerrainProfileName(const std::string& name)
{
  static const std::array<const char*, 6> kNames = {
    "indoor_smooth", "concrete", "asphalt", "grass_soil", "concrete_rough", "custom"
  };
  return std::any_of(kNames.begin(), kNames.end(), [&name](const char* candidate) {
    return name == candidate;
  });
}

bool ScoutSkidSteerPowerModel::isValidTerrainProfile(const TerrainPowerProfile& profile)
{
  return isSupportedTerrainProfileName(profile.name) &&
         std::isfinite(profile.traction_k_n) && profile.traction_k_n >= 0.0 &&
         std::isfinite(profile.turn_friction_mu) && profile.turn_friction_mu >= 0.0 &&
         finitePositive(profile.effective_icr_half_width_m);
}

std::vector<double> ScoutSkidSteerPowerModel::normalLoads(
  const double mass_kg, const double com_offset_x_m,
  const double com_offset_y_m, bool* used_static_com) const
{
  const std::size_t count = config_.wheel_contact_positions_m.size();
  const double total_load_n = mass_kg * config_.gravity_mps2;
  if (used_static_com != nullptr)
  {
    *used_static_com = false;
  }
  if (count == 0 || !finitePositive(total_load_n))
  {
    return {};
  }

  const auto equal_loads = [count, total_load_n]() {
    return std::vector<double>(count, total_load_n / static_cast<double>(count));
  };
  if (config_.normal_load_mode != NormalLoadMode::STATIC_COM || count != 4 ||
      !finitePositive(config_.wheelbase_m) || !finitePositive(config_.track_width_m) ||
      !std::isfinite(com_offset_x_m) || !std::isfinite(com_offset_y_m))
  {
    return equal_loads();
  }

  const double front_fraction = 0.5 + com_offset_x_m / config_.wheelbase_m;
  const double left_fraction = 0.5 + com_offset_y_m / config_.track_width_m;
  if (front_fraction < 0.0 || front_fraction > 1.0 ||
      left_fraction < 0.0 || left_fraction > 1.0)
  {
    return equal_loads();
  }

  if (used_static_com != nullptr)
  {
    *used_static_com = true;
  }
  return {
    total_load_n * front_fraction * left_fraction,
    total_load_n * front_fraction * (1.0 - left_fraction),
    total_load_n * (1.0 - front_fraction) * left_fraction,
    total_load_n * (1.0 - front_fraction) * (1.0 - left_fraction),
  };
}

double ScoutSkidSteerPowerModel::finiteOr(const double value, const double fallback)
{
  return std::isfinite(value) ? value : fallback;
}

double ScoutSkidSteerPowerModel::nonnegativeFinite(const double value)
{
  return std::isfinite(value) && value > 0.0 ? value : 0.0;
}

}  // namespace hexplore_energy
