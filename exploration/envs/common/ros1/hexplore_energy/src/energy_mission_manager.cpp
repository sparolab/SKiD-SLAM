#include "hexplore_energy/energy_mission_manager.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace hexplore_energy {

namespace {
constexpr std::int8_t kNoStop = 0;
constexpr std::int8_t kFullStop = 2;
constexpr double kSocEndpointComparisonUlps = 8.0;

bool isFiniteNonNegative(double value) noexcept {
  return std::isfinite(value) && value >= 0.0;
}

}  // namespace

bool chargeTargetReached(double soc, double target_soc) noexcept {
  if (!std::isfinite(soc) || !std::isfinite(target_soc)) {
    return false;
  }

  // The battery integrator clamps discharged Ah to the requested endpoint and
  // then derives SOC by subtracting and dividing by capacity.  That round trip
  // can represent the endpoint one or a few ULPs below the original target
  // (for example, 0.2099999999999999 for a requested 0.21).  Treat only that
  // floating-point endpoint residue as target reached; a physically meaningful
  // SOC deficit must remain in CHARGING.
  const double scale = std::max({1.0, std::abs(soc), std::abs(target_soc)});
  const double endpoint_tolerance =
      kSocEndpointComparisonUlps * std::numeric_limits<double>::epsilon() *
      scale;
  return soc >= target_soc || target_soc - soc <= endpoint_tolerance;
}

const char* toString(EnergyMissionMode mode) noexcept {
  switch (mode) {
    case EnergyMissionMode::EXPLORING:
      return "EXPLORING";
    case EnergyMissionMode::RETURNING_TO_CHARGER:
      return "RETURNING_TO_CHARGER";
    case EnergyMissionMode::DOCKING:
      return "DOCKING";
    case EnergyMissionMode::CHARGING:
      return "CHARGING";
    case EnergyMissionMode::RESUMING_EXPLORATION:
      return "RESUMING_EXPLORATION";
    case EnergyMissionMode::CRITICAL_STOP:
      return "CRITICAL_STOP";
    case EnergyMissionMode::MISSION_FINISHED:
      return "MISSION_FINISHED";
  }
  return "UNKNOWN";
}

ReturnFeasibilityResult evaluateReturnFeasibility(
    const ReturnFeasibilityInput& input) noexcept {
  ReturnFeasibilityResult result;

  const bool valid =
      isFiniteNonNegative(input.remaining_energy_wh) &&
      isFiniteNonNegative(input.energy_current_to_task_wh) &&
      isFiniteNonNegative(input.energy_task_execution_wh) &&
      isFiniteNonNegative(input.energy_task_to_charger_wh) &&
      isFiniteNonNegative(input.fixed_margin_wh) &&
      isFiniteNonNegative(input.uncertainty_wh) &&
      isFiniteNonNegative(input.uncertainty_multiplier);
  if (!valid) {
    return result;
  }

  result.valid = true;
  result.required_energy_wh =
      input.energy_current_to_task_wh + input.energy_task_execution_wh +
      input.energy_task_to_charger_wh + input.fixed_margin_wh +
      input.uncertainty_multiplier * input.uncertainty_wh;
  if (!std::isfinite(result.required_energy_wh)) {
    result.valid = false;
    result.required_energy_wh = 0.0;
    return result;
  }
  result.energy_margin_wh =
      input.remaining_energy_wh - result.required_energy_wh;

  if (!input.charger_available) {
    result.status = ReturnFeasibilityStatus::NO_CHARGER;
    return result;
  }

  result.feasible = input.remaining_energy_wh >= result.required_energy_wh;
  result.return_required = !result.feasible;
  result.status = result.feasible ? ReturnFeasibilityStatus::FEASIBLE
                                  : ReturnFeasibilityStatus::INFEASIBLE;
  return result;
}

bool MapStatePreservation::allPreserved() const noexcept {
  return keypose_graph && explored_coverage && visited_viewpoints &&
         terrain_maps && current_map;
}

EnergyMissionManager::EnergyMissionManager(
    std::string robot_id, const EnergyMissionManagerConfig& config)
    : robot_id_(std::move(robot_id)), config_(config) {
  if (!std::isfinite(config_.target_soc)) {
    config_.target_soc = 0.95;
  }
  if (!std::isfinite(config_.critical_recovery_soc)) {
    config_.critical_recovery_soc = 0.15;
  }
  config_.target_soc = std::clamp(config_.target_soc, 0.0, 1.0);
  config_.critical_recovery_soc =
      std::clamp(config_.critical_recovery_soc, 0.0, config_.target_soc);
}

void EnergyMissionManager::setActiveChargerId(std::string charger_id) {
  active_charger_id_ = std::move(charger_id);
}

bool EnergyMissionManager::setTargetSoc(double target_soc) noexcept {
  if (!std::isfinite(target_soc) || target_soc <= 0.0 || target_soc > 1.0 ||
      target_soc < config_.critical_recovery_soc) {
    return false;
  }
  config_.target_soc = target_soc;
  return true;
}

void EnergyMissionManager::reportMapStatePreservation(
    const MapStatePreservation& preservation) noexcept {
  map_state_preservation_ = preservation;
}

void EnergyMissionManager::resetForNewMission() noexcept {
  mode_ = EnergyMissionMode::EXPLORING;
  active_charger_id_.clear();
  map_state_preservation_ = MapStatePreservation{};
}

EnergyMissionMode EnergyMissionManager::nextMode(
    const EnergyMissionInput& input) const noexcept {
  if (mode_ == EnergyMissionMode::MISSION_FINISHED) {
    return mode_;
  }
  if (input.mission_finished) {
    return EnergyMissionMode::MISSION_FINISHED;
  }

  const bool critical = input.critical || input.battery_empty ||
                        !std::isfinite(input.soc) || input.soc <= 0.0;
  const bool infeasible_task =
      input.task_feasibility_known && !input.active_task_feasible;

  switch (mode_) {
    case EnergyMissionMode::EXPLORING:
      if (critical) {
        return EnergyMissionMode::CRITICAL_STOP;
      }
      if (input.return_requested || infeasible_task) {
        return EnergyMissionMode::RETURNING_TO_CHARGER;
      }
      return mode_;

    case EnergyMissionMode::RETURNING_TO_CHARGER:
      if (critical) {
        return EnergyMissionMode::CRITICAL_STOP;
      }
      if (input.at_charger) {
        return EnergyMissionMode::DOCKING;
      }
      return mode_;

    case EnergyMissionMode::DOCKING:
      if (!input.at_charger) {
        return critical ? EnergyMissionMode::CRITICAL_STOP
                        : EnergyMissionMode::RETURNING_TO_CHARGER;
      }
      if (input.charging_available &&
          (!config_.require_controller_stop_before_charging ||
           input.controller_stopped)) {
        return EnergyMissionMode::CHARGING;
      }
      return mode_;

    case EnergyMissionMode::CHARGING:
      if (!input.at_charger) {
        return EnergyMissionMode::CRITICAL_STOP;
      }
      if (!input.charging_available ||
          (config_.require_controller_stop_before_charging &&
           !input.controller_stopped)) {
        return EnergyMissionMode::DOCKING;
      }
      if (chargeTargetReached(input.soc, config_.target_soc)) {
        return EnergyMissionMode::RESUMING_EXPLORATION;
      }
      return mode_;

    case EnergyMissionMode::RESUMING_EXPLORATION:
      if (critical) {
        return EnergyMissionMode::CRITICAL_STOP;
      }
      // The path feasibility and automatic-return inputs can still describe
      // the retained pre-charge path while the integration is deliberately
      // waiting for a post-charge plan.  Do not bounce back to RETURNING on
      // those stale decisions: keep the physical full-stop action until a
      // fresh resume plan is present.  Once present, the checks below apply to
      // the newly received path in the same update, so an actually infeasible
      // fresh plan still cannot be released for exploration.
      if (!input.resume_plan_ready) {
        return mode_;
      }
      if (input.return_requested || infeasible_task) {
        return EnergyMissionMode::RETURNING_TO_CHARGER;
      }
      return EnergyMissionMode::EXPLORING;

    case EnergyMissionMode::CRITICAL_STOP:
      if (input.at_charger && input.charging_available &&
          (!config_.require_controller_stop_before_charging ||
           input.controller_stopped)) {
        return EnergyMissionMode::CHARGING;
      }
      if (!critical && input.clear_critical_stop &&
          std::isfinite(input.soc) &&
          input.soc >= config_.critical_recovery_soc) {
        return EnergyMissionMode::RESUMING_EXPLORATION;
      }
      return mode_;

    case EnergyMissionMode::MISSION_FINISHED:
      return mode_;
  }
  return EnergyMissionMode::CRITICAL_STOP;
}

EnergyMissionActions EnergyMissionManager::makeActions(
    EnergyMissionMode previous_mode, const EnergyMissionInput& input) const {
  EnergyMissionActions actions;
  actions.previous_mode = previous_mode;
  actions.mode = mode_;
  actions.transitioned = previous_mode != mode_;
  actions.robot_id = robot_id_;
  actions.active_charger_id = active_charger_id_;
  actions.preserve_map_state = map_state_preservation_.allPreserved();

  switch (mode_) {
    case EnergyMissionMode::EXPLORING:
      break;
    case EnergyMissionMode::RETURNING_TO_CHARGER:
      actions.return_required = true;
      actions.accept_new_exploration_targets = false;
      actions.request_return_route = true;
      break;
    case EnergyMissionMode::DOCKING:
      actions.return_required = true;
      actions.accept_new_exploration_targets = false;
      actions.request_docking = true;
      actions.battery_stop_request = kFullStop;
      break;
    case EnergyMissionMode::CHARGING:
      actions.return_required = true;
      actions.accept_new_exploration_targets = false;
      actions.charging_should_be_enabled = true;
      actions.battery_stop_request = kFullStop;
      break;
    case EnergyMissionMode::RESUMING_EXPLORATION:
      actions.accept_new_exploration_targets = false;
      actions.request_resume_plan = true;
      // Replanning is allowed to advance TARE's retained state, but no
      // post-charge waypoint may move the controller until the ROS integration
      // has observed a fresh resume plan.
      actions.battery_stop_request = kFullStop;
      break;
    case EnergyMissionMode::CRITICAL_STOP:
      actions.return_required = true;
      actions.accept_new_exploration_targets = false;
      actions.battery_stop_request = kFullStop;
      break;
    case EnergyMissionMode::MISSION_FINISHED:
      actions.accept_new_exploration_targets = false;
      actions.battery_stop_request = kFullStop;
      break;
  }

  const bool needs_assignment_repair =
      actions.transitioned &&
      (mode_ == EnergyMissionMode::RETURNING_TO_CHARGER ||
       mode_ == EnergyMissionMode::CRITICAL_STOP);
  if (needs_assignment_repair) {
    actions.release_unfinished_tasks = true;
    actions.request_plan_repair = input.plan_repair_feasible;
    actions.request_full_reallocation = !input.plan_repair_feasible;
  }

  // Warning by itself intentionally leaves stop at zero. A path-conditioned
  // infeasibility event changes mission mode but also keeps stop at zero so the
  // robot can return through TARE and AEDE collision avoidance.
  if (mode_ == EnergyMissionMode::EXPLORING ||
      mode_ == EnergyMissionMode::RETURNING_TO_CHARGER) {
    actions.battery_stop_request = kNoStop;
  }

  return actions;
}

EnergyMissionActions EnergyMissionManager::update(
    const EnergyMissionInput& input) {
  if (!input.requested_charger_id.empty() &&
      (input.return_requested || active_charger_id_.empty())) {
    active_charger_id_ = input.requested_charger_id;
  }

  const auto previous_mode = mode_;
  mode_ = nextMode(input);
  return makeActions(previous_mode, input);
}

}  // namespace hexplore_energy
