#include "hexplore_energy/tremblay_li_ion_battery_model.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace hexplore_energy
{
namespace
{

constexpr std::size_t kRequiredBisectionIterations = 20;
constexpr std::size_t kMaximumPowerSamples = 256;
constexpr double kVoltageEpsilon = 1.0e-6;

bool finitePositive(const double value)
{
  return std::isfinite(value) && value > 0.0;
}

}  // namespace

TremblayLiIonBatteryModel::TremblayLiIonBatteryModel(const BatteryModelConfig& config)
  : config_(config)
{
  if (!finitePositive(config_.capacity_ah))
  {
    throw std::invalid_argument("battery capacity must be finite and positive");
  }
  if (!finitePositive(config_.nominal_voltage_v))
  {
    throw std::invalid_argument("nominal voltage must be finite and positive");
  }
  if (!std::isfinite(config_.linear_full_voltage_v) ||
      !std::isfinite(config_.linear_empty_voltage_v) ||
      config_.linear_full_voltage_v <= 0.0 ||
      config_.linear_empty_voltage_v < 0.0 ||
      config_.linear_empty_voltage_v > config_.linear_full_voltage_v)
  {
    throw std::invalid_argument("invalid linear open-circuit voltage parameters");
  }
  config_.initial_soc = clampFinite(config_.initial_soc, 0.0, 1.0, 1.0);
  config_.max_discharge_current_a = std::isfinite(config_.max_discharge_current_a) ?
                                      std::max(0.0, config_.max_discharge_current_a) : 0.0;
  config_.filtered_current_tau_s = std::isfinite(config_.filtered_current_tau_s) ?
                                     std::max(0.0, config_.filtered_current_tau_s) : 0.0;
  config_.capacity_denominator_epsilon_ah =
    finitePositive(config_.capacity_denominator_epsilon_ah) ?
      config_.capacity_denominator_epsilon_ah : 1.0e-6;
  config_.bisection_iterations = std::max(kRequiredBisectionIterations, config_.bisection_iterations);
  config_.max_charge_current_a = std::isfinite(config_.max_charge_current_a) ?
                                   std::max(0.0, config_.max_charge_current_a) : 0.0;
  config_.charge_efficiency = clampFinite(config_.charge_efficiency, 0.0, 1.0, 0.0);
  config_.target_soc = clampFinite(config_.target_soc, 0.0, 1.0, 1.0);
  config_.taper_start_soc = clampFinite(config_.taper_start_soc, 0.0, 1.0, 1.0);

  parameters_ = config_.parameterization == BatteryParameterization::DISCHARGE_CURVE ?
                  deriveParameters(config_.capacity_ah, config_.curve) : config_.direct;
  if (!std::isfinite(parameters_.e0_v) || !std::isfinite(parameters_.polarization_k) ||
      !std::isfinite(parameters_.exponential_a_v) ||
      !std::isfinite(parameters_.exponential_b_per_ah) ||
      !std::isfinite(parameters_.internal_resistance_ohm) ||
      parameters_.polarization_k < 0.0 || parameters_.exponential_a_v < 0.0 ||
      parameters_.exponential_b_per_ah < 0.0 || parameters_.internal_resistance_ohm < 0.0)
  {
    throw std::invalid_argument("invalid Tremblay direct parameters");
  }
  reset(config_.initial_soc);
}

BatteryModelState TremblayLiIonBatteryModel::updatePower(double demanded_power_w, const double dt_s)
{
  if (!std::isfinite(dt_s) || dt_s <= 0.0)
  {
    return state_;
  }
  demanded_power_w = std::isfinite(demanded_power_w) ? demanded_power_w : 0.0;
  if (demanded_power_w < 0.0)
  {
    if (config_.regeneration_enabled)
    {
      ChargingRequest request;
      request.charger_input_power_w = -demanded_power_w;
      request.maximum_charge_current_a = config_.max_charge_current_a;
      request.charge_efficiency = 1.0;
      request.target_soc = 1.0;
      return updateCharging(request, dt_s);
    }
    demanded_power_w = 0.0;
  }

  clearPowerState();
  state_.demanded_power_w = demanded_power_w;
  state_.charging = false;

  const double remaining_ah = config_.capacity_ah - state_.discharged_capacity_ah;
  if (remaining_ah <= config_.capacity_denominator_epsilon_ah)
  {
    state_.discharged_capacity_ah = config_.capacity_ah;
    state_.filtered_current_a = nextFilteredCurrent(0.0, dt_s);
    state_.terminal_voltage_v = 0.0;
    state_.unsatisfied_power_w = demanded_power_w;
    state_.power_limited = demanded_power_w > 0.0;
    refreshState();
    return state_;
  }

  if (demanded_power_w <= 0.0)
  {
    state_.filtered_current_a = nextFilteredCurrent(0.0, dt_s);
    state_.battery_current_a = 0.0;
    state_.terminal_voltage_v = terminalVoltage(state_.discharged_capacity_ah, 0.0,
                                                state_.filtered_current_a);
    refreshState();
    return state_;
  }

  const double maximum_current_a = config_.max_discharge_current_a;
  const auto power_at = [this, dt_s](const double current_a) {
    const double filtered = nextFilteredCurrent(current_a, dt_s);
    return terminalVoltage(state_.discharged_capacity_ah, current_a, filtered) * current_a;
  };

  // Tremblay's voltage curve can cease to be monotonic near its current
  // limit.  Locate the maximum deliverable power first, then bisect only the
  // monotonic rising branch from I=0 to that peak.
  double peak_current_a = 0.0;
  double peak_power_w = 0.0;
  for (std::size_t sample = 1; sample <= kMaximumPowerSamples; ++sample)
  {
    const double current_a = maximum_current_a *
                             static_cast<double>(sample) /
                             static_cast<double>(kMaximumPowerSamples);
    const double power_w = power_at(current_a);
    if (std::isfinite(power_w) && power_w > peak_power_w)
    {
      peak_power_w = power_w;
      peak_current_a = current_a;
    }
  }

  double solved_current_a = peak_current_a;
  if (demanded_power_w <= peak_power_w && peak_current_a > 0.0)
  {
    double lower_a = 0.0;
    double upper_a = peak_current_a;
    for (std::size_t iteration = 0; iteration < config_.bisection_iterations; ++iteration)
    {
      const double midpoint_a = 0.5 * (lower_a + upper_a);
      if (power_at(midpoint_a) >= demanded_power_w)
      {
        upper_a = midpoint_a;
      }
      else
      {
        lower_a = midpoint_a;
      }
    }
    solved_current_a = 0.5 * (lower_a + upper_a);
    state_.bisection_iterations = config_.bisection_iterations;
  }
  else
  {
    state_.power_limited = true;
  }

  // Prevent a long update from integrating through q=Q.
  const double capacity_limited_current_a = remaining_ah * 3600.0 / dt_s;
  if (solved_current_a > capacity_limited_current_a)
  {
    solved_current_a = capacity_limited_current_a;
    state_.power_limited = true;
  }
  solved_current_a = std::clamp(solved_current_a, 0.0, maximum_current_a);
  state_.filtered_current_a = nextFilteredCurrent(solved_current_a, dt_s);
  state_.battery_current_a = solved_current_a;
  state_.discharged_capacity_ah = std::clamp(
    state_.discharged_capacity_ah + solved_current_a * dt_s / 3600.0,
    0.0, config_.capacity_ah);
  state_.terminal_voltage_v = terminalVoltage(state_.discharged_capacity_ah,
                                              solved_current_a,
                                              state_.filtered_current_a);
  state_.delivered_power_w = state_.terminal_voltage_v * solved_current_a;
  state_.unsatisfied_power_w = std::max(0.0, demanded_power_w - state_.delivered_power_w);
  const double power_tolerance_w = std::max(1.0e-6, demanded_power_w * 1.0e-6);
  if (state_.unsatisfied_power_w > power_tolerance_w)
  {
    state_.power_limited = true;
  }
  else
  {
    // Suppress the expected explicit-Euler endpoint discrepancy; it is not a
    // real inability to satisfy the load.
    state_.unsatisfied_power_w = 0.0;
  }
  refreshState(state_.delivered_power_w);
  return state_;
}

BatteryModelState TremblayLiIonBatteryModel::updateCharging(const ChargingRequest& request,
                                                            const double dt_s)
{
  if (!std::isfinite(dt_s) || dt_s <= 0.0)
  {
    return state_;
  }
  const double charger_power_w = std::isfinite(request.charger_input_power_w) ?
                                   std::max(0.0, request.charger_input_power_w) : 0.0;
  const double auxiliary_power_w = std::isfinite(request.auxiliary_power_w) ?
                                     std::max(0.0, request.auxiliary_power_w) : 0.0;
  const double efficiency = request.charge_efficiency >= 0.0 ?
                              clampFinite(request.charge_efficiency, 0.0, 1.0,
                                          config_.charge_efficiency) : config_.charge_efficiency;
  const double target_soc = request.target_soc >= 0.0 ?
                              clampFinite(request.target_soc, 0.0, 1.0, config_.target_soc) :
                              config_.target_soc;
  double maximum_current_a = finitePositive(request.maximum_charge_current_a) ?
                               request.maximum_charge_current_a : config_.max_charge_current_a;
  const double net_charge_power_w = charger_power_w * efficiency - auxiliary_power_w;
  if (net_charge_power_w < 0.0)
  {
    return updatePower(-net_charge_power_w, dt_s);
  }

  clearPowerState();
  state_.demanded_power_w = -net_charge_power_w;
  const double target_discharged_ah = config_.capacity_ah * (1.0 - target_soc);
  if (state_.discharged_capacity_ah <= target_discharged_ah +
      config_.capacity_denominator_epsilon_ah || net_charge_power_w <= 0.0 ||
      maximum_current_a <= 0.0)
  {
    // Tapered charging approaches the target asymptotically. Snap only the
    // final configured numerical epsilon to the exact target so the mission
    // manager can leave CHARGING; never reduce SOC when it already exceeds
    // the requested target.
    if (state_.discharged_capacity_ah > target_discharged_ah &&
        state_.discharged_capacity_ah <= target_discharged_ah +
            config_.capacity_denominator_epsilon_ah)
    {
      state_.discharged_capacity_ah = target_discharged_ah;
    }
    state_.battery_current_a = 0.0;
    state_.filtered_current_a = nextFilteredCurrent(0.0, dt_s);
    state_.terminal_voltage_v = terminalVoltage(state_.discharged_capacity_ah, 0.0,
                                                state_.filtered_current_a);
    state_.charging = false;
    refreshState();
    return state_;
  }

  if (config_.taper_start_soc < target_soc && state_.soc > config_.taper_start_soc)
  {
    const double taper_fraction = std::clamp(
      (target_soc - state_.soc) / (target_soc - config_.taper_start_soc), 0.0, 1.0);
    maximum_current_a *= taper_fraction;
  }

  double charging_current_a = std::min(maximum_current_a,
    net_charge_power_w / std::max(kVoltageEpsilon, state_.terminal_voltage_v));
  // Fixed-point refinement for the negative-current terminal voltage.
  for (std::size_t iteration = 0; iteration < 24; ++iteration)
  {
    const double filtered = nextFilteredCurrent(-charging_current_a, dt_s);
    const double voltage = terminalVoltage(state_.discharged_capacity_ah,
                                           -charging_current_a, filtered);
    const double next_current = std::min(maximum_current_a,
      net_charge_power_w / std::max(kVoltageEpsilon, voltage));
    charging_current_a = 0.5 * (charging_current_a + next_current);
  }
  const double current_to_target_a =
    (state_.discharged_capacity_ah - target_discharged_ah) * 3600.0 / dt_s;
  charging_current_a = std::clamp(charging_current_a, 0.0,
                                  std::max(0.0, current_to_target_a));

  state_.battery_current_a = -charging_current_a;
  state_.filtered_current_a = nextFilteredCurrent(state_.battery_current_a, dt_s);
  state_.discharged_capacity_ah = std::clamp(
    state_.discharged_capacity_ah - charging_current_a * dt_s / 3600.0,
    target_discharged_ah, config_.capacity_ah);
  state_.terminal_voltage_v = terminalVoltage(state_.discharged_capacity_ah,
                                              state_.battery_current_a,
                                              state_.filtered_current_a);
  state_.delivered_power_w = state_.terminal_voltage_v * state_.battery_current_a;
  state_.charging = charging_current_a > 0.0;
  refreshState(state_.delivered_power_w);
  return state_;
}

bool TremblayLiIonBatteryModel::setSoc(const double soc)
{
  if (!std::isfinite(soc) || soc < 0.0 || soc > 1.0)
  {
    return false;
  }
  reset(soc);
  return true;
}

void TremblayLiIonBatteryModel::reset(const double soc)
{
  const double safe_soc = clampFinite(soc, 0.0, 1.0, config_.initial_soc);
  state_ = BatteryModelState{};
  state_.discharged_capacity_ah = config_.capacity_ah * (1.0 - safe_soc);
  state_.filtered_current_a = 0.0;
  state_.battery_current_a = 0.0;
  state_.terminal_voltage_v = safe_soc <= 0.0 ? 0.0 :
    terminalVoltage(state_.discharged_capacity_ah, 0.0, 0.0);
  refreshState();
}

void TremblayLiIonBatteryModel::reset()
{
  reset(config_.initial_soc);
}

void TremblayLiIonBatteryModel::onSimulationTimeReset()
{
  clearPowerState();
  state_.battery_current_a = 0.0;
  state_.filtered_current_a = 0.0;
  state_.terminal_voltage_v = state_.discharged_capacity_ah >= config_.capacity_ah ? 0.0 :
    terminalVoltage(state_.discharged_capacity_ah, 0.0, 0.0);
  state_.charging = false;
  refreshState();
}

double TremblayLiIonBatteryModel::terminalVoltage(double discharged_capacity_ah,
                                                  const double current_a,
                                                  const double filtered_current_a) const
{
  if (!std::isfinite(discharged_capacity_ah) || !std::isfinite(current_a) ||
      !std::isfinite(filtered_current_a))
  {
    return 0.0;
  }
  discharged_capacity_ah = std::clamp(discharged_capacity_ah, 0.0, config_.capacity_ah);
  if (discharged_capacity_ah >= config_.capacity_ah)
  {
    return 0.0;
  }
  if (config_.voltage_model == BatteryVoltageModel::OPEN_CIRCUIT_LINEAR)
  {
    const double soc = std::clamp(
      1.0 - discharged_capacity_ah / config_.capacity_ah, 0.0, 1.0);
    const double open_circuit_voltage_v = config_.linear_empty_voltage_v +
      (config_.linear_full_voltage_v - config_.linear_empty_voltage_v) * soc;
    const double voltage_v = open_circuit_voltage_v -
      parameters_.internal_resistance_ohm * current_a;
    return std::isfinite(voltage_v) ? std::max(0.0, voltage_v) : 0.0;
  }
  const double denominator_ah = std::max(config_.capacity_ah - discharged_capacity_ah,
                                         config_.capacity_denominator_epsilon_ah);
  const double exponential_argument = std::clamp(
    -parameters_.exponential_b_per_ah * discharged_capacity_ah, -700.0, 700.0);
  const double voltage_v = parameters_.e0_v
    - parameters_.internal_resistance_ohm * current_a
    - parameters_.polarization_k * config_.capacity_ah / denominator_ah *
      (discharged_capacity_ah + filtered_current_a)
    + parameters_.exponential_a_v * std::exp(exponential_argument);
  return std::isfinite(voltage_v) ? std::max(0.0, voltage_v) : 0.0;
}

TremblayDirectParameters TremblayLiIonBatteryModel::deriveParameters(
  const double capacity_ah, const DischargeCurveParameters& curve)
{
  if (!finitePositive(capacity_ah) || !finitePositive(curve.full_voltage_v) ||
      !finitePositive(curve.exponential_zone_capacity_ah) ||
      !finitePositive(curve.nominal_zone_capacity_ah) ||
      curve.exponential_zone_capacity_ah >= curve.nominal_zone_capacity_ah ||
      curve.nominal_zone_capacity_ah >= capacity_ah ||
      !std::isfinite(curve.exponential_zone_voltage_v) ||
      !std::isfinite(curve.nominal_zone_voltage_v) ||
      !std::isfinite(curve.reference_discharge_current_a) ||
      curve.reference_discharge_current_a < 0.0 ||
      !std::isfinite(curve.internal_resistance_ohm) ||
      curve.internal_resistance_ohm < 0.0)
  {
    throw std::invalid_argument("invalid discharge-curve anchor parameters");
  }

  TremblayDirectParameters result;
  result.exponential_b_per_ah = 3.0 / curve.exponential_zone_capacity_ah;
  result.internal_resistance_ohm = curve.internal_resistance_ohm;
  const std::array<double, 3> q = {
    0.0, curve.exponential_zone_capacity_ah, curve.nominal_zone_capacity_ah
  };
  const std::array<double, 3> voltage = {
    curve.full_voltage_v, curve.exponential_zone_voltage_v, curve.nominal_zone_voltage_v
  };

  // Solve [1, -Q/(Q-q)*(q+Iref), exp(-Bq)] * [E0,K,A]^T = V+R*Iref.
  std::array<std::array<double, 4>, 3> matrix{};
  for (std::size_t row = 0; row < matrix.size(); ++row)
  {
    matrix[row][0] = 1.0;
    matrix[row][1] = -capacity_ah / (capacity_ah - q[row]) *
                     (q[row] + curve.reference_discharge_current_a);
    matrix[row][2] = std::exp(-result.exponential_b_per_ah * q[row]);
    matrix[row][3] = voltage[row] +
                     result.internal_resistance_ohm * curve.reference_discharge_current_a;
  }

  for (std::size_t pivot = 0; pivot < 3; ++pivot)
  {
    std::size_t best = pivot;
    for (std::size_t row = pivot + 1; row < 3; ++row)
    {
      if (std::abs(matrix[row][pivot]) > std::abs(matrix[best][pivot]))
      {
        best = row;
      }
    }
    if (std::abs(matrix[best][pivot]) < 1.0e-12)
    {
      throw std::invalid_argument("discharge-curve anchors produce a singular parameter system");
    }
    std::swap(matrix[pivot], matrix[best]);
    const double divisor = matrix[pivot][pivot];
    for (std::size_t column = pivot; column < 4; ++column)
    {
      matrix[pivot][column] /= divisor;
    }
    for (std::size_t row = 0; row < 3; ++row)
    {
      if (row == pivot)
      {
        continue;
      }
      const double factor = matrix[row][pivot];
      for (std::size_t column = pivot; column < 4; ++column)
      {
        matrix[row][column] -= factor * matrix[pivot][column];
      }
    }
  }
  result.e0_v = matrix[0][3];
  result.polarization_k = matrix[1][3];
  result.exponential_a_v = matrix[2][3];
  if (!std::isfinite(result.e0_v) || !std::isfinite(result.polarization_k) ||
      !std::isfinite(result.exponential_a_v) || result.polarization_k < 0.0 ||
      result.exponential_a_v < 0.0)
  {
    throw std::invalid_argument("discharge-curve anchors derive non-physical parameters");
  }
  return result;
}

double TremblayLiIonBatteryModel::nextFilteredCurrent(const double current_a,
                                                      const double dt_s) const
{
  if (!std::isfinite(current_a) || !std::isfinite(dt_s) || dt_s <= 0.0)
  {
    return state_.filtered_current_a;
  }
  if (config_.filtered_current_tau_s <= 0.0)
  {
    return current_a;
  }
  const double alpha = std::clamp(-std::expm1(-dt_s / config_.filtered_current_tau_s), 0.0, 1.0);
  const double filtered = state_.filtered_current_a +
                          alpha * (current_a - state_.filtered_current_a);
  return std::isfinite(filtered) ? filtered : 0.0;
}

void TremblayLiIonBatteryModel::refreshState(const double delivered_power_w)
{
  state_.discharged_capacity_ah = std::clamp(state_.discharged_capacity_ah,
                                             0.0, config_.capacity_ah);
  state_.remaining_charge_ah = std::max(0.0, config_.capacity_ah - state_.discharged_capacity_ah);
  state_.soc = std::clamp(state_.remaining_charge_ah / config_.capacity_ah, 0.0, 1.0);
  state_.remaining_energy_wh = state_.remaining_charge_ah * config_.nominal_voltage_v;
  state_.delivered_power_w = std::isfinite(delivered_power_w) ? delivered_power_w : 0.0;
  if (!std::isfinite(state_.terminal_voltage_v))
  {
    state_.terminal_voltage_v = 0.0;
  }
  state_.warning = state_.terminal_voltage_v <= config_.warning_voltage_v;
  state_.cutoff = state_.soc <= 0.0 || state_.terminal_voltage_v <= config_.cutoff_voltage_v;
}

void TremblayLiIonBatteryModel::clearPowerState()
{
  state_.demanded_power_w = 0.0;
  state_.delivered_power_w = 0.0;
  state_.unsatisfied_power_w = 0.0;
  state_.power_limited = false;
  state_.bisection_iterations = 0;
}

double TremblayLiIonBatteryModel::clampFinite(const double value, const double lower,
                                             const double upper, const double fallback)
{
  return std::isfinite(value) ? std::clamp(value, lower, upper) : fallback;
}

}  // namespace hexplore_energy
