#pragma once

#include <cstddef>

namespace hexplore_energy
{

enum class BatteryParameterization
{
  DIRECT,
  DISCHARGE_CURVE
};

enum class BatteryVoltageModel
{
  TREMBLAY_LI_ION,
  OPEN_CIRCUIT_LINEAR
};

struct TremblayDirectParameters
{
  double e0_v{24.0};                         // CALIBRATION_REQUIRED
  double polarization_k{0.0};                // CALIBRATION_REQUIRED
  double exponential_a_v{0.0};               // CALIBRATION_REQUIRED
  double exponential_b_per_ah{0.0};          // CALIBRATION_REQUIRED
  double internal_resistance_ohm{0.0};        // CALIBRATION_REQUIRED
};

struct DischargeCurveParameters
{
  double full_voltage_v{29.2};
  double exponential_zone_capacity_ah{0.5};  // discharged Ah at endpoint; CALIBRATION_REQUIRED
  double exponential_zone_voltage_v{27.0};   // CALIBRATION_REQUIRED
  double nominal_zone_capacity_ah{13.0};      // discharged Ah at endpoint; CALIBRATION_REQUIRED
  double nominal_zone_voltage_v{24.0};        // CALIBRATION_REQUIRED
  double reference_discharge_current_a{1.0};  // CALIBRATION_REQUIRED
  double internal_resistance_ohm{0.05};       // CALIBRATION_REQUIRED
};

struct BatteryModelConfig
{
  BatteryVoltageModel voltage_model{BatteryVoltageModel::TREMBLAY_LI_ION};
  double capacity_ah{15.0};
  double nominal_voltage_v{24.0};
  double initial_soc{1.0};
  double warning_voltage_v{22.5};
  double cutoff_voltage_v{20.5};
  double max_discharge_current_a{30.0};       // CALIBRATION_REQUIRED
  double filtered_current_tau_s{30.0};
  double capacity_denominator_epsilon_ah{1.0e-6};
  std::size_t bisection_iterations{32};
  bool regeneration_enabled{false};

  // Compatibility backend matching the CTU-style linear open-circuit model.
  // Terminal voltage is lerp(empty, full, SOC) - R*I.
  double linear_full_voltage_v{24.0};
  double linear_empty_voltage_v{20.5};

  double max_charge_current_a{10.0};
  double charge_efficiency{0.90};             // CALIBRATION_REQUIRED
  double target_soc{0.95};
  // Taper is disabled when this is greater than or equal to target_soc.
  double taper_start_soc{1.0};

  BatteryParameterization parameterization{BatteryParameterization::DIRECT};
  TremblayDirectParameters direct;
  DischargeCurveParameters curve;
};

struct ChargingRequest
{
  double charger_input_power_w{0.0};
  double auxiliary_power_w{0.0};
  // Non-positive values use the corresponding BatteryModelConfig value.
  double maximum_charge_current_a{0.0};
  double charge_efficiency{-1.0};
  double target_soc{-1.0};
};

struct BatteryModelState
{
  double soc{1.0};
  double discharged_capacity_ah{0.0};
  double remaining_charge_ah{0.0};
  double remaining_energy_wh{0.0};
  double terminal_voltage_v{0.0};
  double battery_current_a{0.0};              // discharge positive, charge negative
  double filtered_current_a{0.0};
  double demanded_power_w{0.0};
  double delivered_power_w{0.0};
  double unsatisfied_power_w{0.0};
  bool warning{false};
  bool cutoff{false};
  bool power_limited{false};
  bool charging{false};
  std::size_t bisection_iterations{0};
};

class TremblayLiIonBatteryModel
{
public:
  explicit TremblayLiIonBatteryModel(const BatteryModelConfig& config = BatteryModelConfig{});

  // Solves V(q,I,I_filtered)*I=P with a bounded bisection.  A non-positive
  // or non-finite dt leaves all electrochemical state unchanged.
  BatteryModelState updatePower(double demanded_power_w, double dt_s);
  BatteryModelState updateCharging(const ChargingRequest& request, double dt_s);

  bool setSoc(double soc);
  void reset(double soc);
  void reset();
  // Preserve SOC, but clear the temporal/current state after a /clock reset.
  void onSimulationTimeReset();

  [[nodiscard]] const BatteryModelState& state() const { return state_; }
  [[nodiscard]] const BatteryModelConfig& config() const { return config_; }
  [[nodiscard]] const TremblayDirectParameters& parameters() const { return parameters_; }

  [[nodiscard]] double terminalVoltage(double discharged_capacity_ah,
                                       double current_a,
                                       double filtered_current_a) const;

  static TremblayDirectParameters deriveParameters(double capacity_ah,
                                                    const DischargeCurveParameters& curve);

private:
  double nextFilteredCurrent(double current_a, double dt_s) const;
  void refreshState(double delivered_power_w = 0.0);
  void clearPowerState();
  static double clampFinite(double value, double lower, double upper, double fallback);

  BatteryModelConfig config_;
  TremblayDirectParameters parameters_;
  BatteryModelState state_;
};

}  // namespace hexplore_energy
