#pragma once

#include <limits>
#include <mutex>
#include <string>
#include <vector>

#include "hexplore_energy/first_order_filter.hpp"

namespace hexplore_energy
{

struct Vec2
{
  double x{0.0};
  double y{0.0};
};

struct Vec3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

enum class NormalLoadMode
{
  EQUAL,
  STATIC_COM
};

struct TerrainPowerProfile
{
  std::string name{"custom"};
  double traction_k_n{0.0};                  // CALIBRATION_REQUIRED [N]
  double turn_friction_mu{0.0};              // CALIBRATION_REQUIRED [-]
  double effective_icr_half_width_m{0.25};   // CALIBRATION_REQUIRED [m]
};

struct ScoutPowerModelConfig
{
  double mass_kg{23.0};
  double yaw_inertia_kg_m2{1.0};             // CALIBRATION_REQUIRED
  double gravity_mps2{9.80665};
  double wheelbase_m{0.490};
  double track_width_m{0.451};
  double com_offset_x_m{0.0};
  double com_offset_y_m{0.0};
  double auxiliary_power_w{0.0};             // CALIBRATION_REQUIRED
  double dynamic_efficiency{1.0};            // CALIBRATION_REQUIRED
  bool regeneration_enabled{false};
  NormalLoadMode normal_load_mode{NormalLoadMode::STATIC_COM};
  TerrainPowerProfile terrain;
  std::vector<Vec2> wheel_contact_positions_m;
  double velocity_filter_tau_s{0.20};
  double acceleration_filter_tau_s{0.30};
  double vertical_velocity_filter_tau_s{0.40};

  ScoutPowerModelConfig();
};

struct ScoutPowerState
{
  Vec3 com_velocity_mps;
  double yaw_rate_radps{0.0};
  double com_world_z_m{0.0};
  double external_power_w{0.0};

  // Set these only when the runtime state provider has direct measurements.
  // NaN requests the model's kinematic inference/configured mass instead.
  double left_tread_speed_mps{std::numeric_limits<double>::quiet_NaN()};
  double right_tread_speed_mps{std::numeric_limits<double>::quiet_NaN()};
  double mass_kg{std::numeric_limits<double>::quiet_NaN()};
  double yaw_inertia_kg_m2{std::numeric_limits<double>::quiet_NaN()};
  double com_offset_x_m{std::numeric_limits<double>::quiet_NaN()};
  double com_offset_y_m{std::numeric_limits<double>::quiet_NaN()};
};

struct PowerModelBreakdown
{
  double auxiliary_power_w{0.0};
  double rolling_power_w{0.0};
  double turning_power_w{0.0};
  double kinetic_power_w{0.0};
  double grade_power_w{0.0};
  double external_power_w{0.0};
  double total_power_w{0.0};
  double left_tread_speed_mps{0.0};
  double right_tread_speed_mps{0.0};
  double yaw_rate_radps{0.0};
  bool static_com_loads_used{false};
};

class ScoutSkidSteerPowerModel
{
public:
  explicit ScoutSkidSteerPowerModel(const ScoutPowerModelConfig& config = ScoutPowerModelConfig{});

  // dt <= 0 is treated as paused/reset simulation time: temporal state and
  // dynamic power are not advanced.
  PowerModelBreakdown update(const ScoutPowerState& state, double dt_s);

  // The profile swap is protected as one operation.  This class owns no
  // battery state, so changing terrain can never reset SOC.
  bool setTerrainProfile(const TerrainPowerProfile& profile);
  [[nodiscard]] TerrainPowerProfile terrainProfile() const;
  [[nodiscard]] ScoutPowerModelConfig config() const;

  void resetTemporalState();

  static bool isSupportedTerrainProfileName(const std::string& name);
  static bool isValidTerrainProfile(const TerrainPowerProfile& profile);

private:
  std::vector<double> normalLoads(double mass_kg, double com_offset_x_m,
                                  double com_offset_y_m,
                                  bool* used_static_com) const;
  static double finiteOr(double value, double fallback);
  static double nonnegativeFinite(double value);

  mutable std::mutex mutex_;
  ScoutPowerModelConfig config_;
  FirstOrderFilter left_tread_filter_;
  FirstOrderFilter right_tread_filter_;
  FirstOrderFilter vx_filter_;
  FirstOrderFilter vy_filter_;
  FirstOrderFilter yaw_rate_filter_;
  FirstOrderFilter vertical_velocity_filter_;
  FirstOrderFilter ax_filter_;
  FirstOrderFilter ay_filter_;
  FirstOrderFilter az_filter_;
  FirstOrderFilter yaw_acceleration_filter_;
  bool temporal_initialized_{false};
  double previous_vx_mps_{0.0};
  double previous_vy_mps_{0.0};
  double previous_vz_mps_{0.0};
  double previous_yaw_rate_radps_{0.0};
  double previous_com_z_m_{0.0};
};

}  // namespace hexplore_energy
