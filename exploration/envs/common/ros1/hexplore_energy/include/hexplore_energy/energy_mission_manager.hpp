#pragma once

#include <cstdint>
#include <string>

namespace hexplore_energy {

enum class EnergyMissionMode : std::uint8_t {
  EXPLORING = 0,
  RETURNING_TO_CHARGER = 1,
  DOCKING = 2,
  CHARGING = 3,
  RESUMING_EXPLORATION = 4,
  CRITICAL_STOP = 5,
  MISSION_FINISHED = 6,
};

[[nodiscard]] const char* toString(EnergyMissionMode mode) noexcept;

// Compare an integrated SOC with a configured endpoint while accepting only
// floating-point round-trip residue (a few ULPs), not a physical SOC deficit.
[[nodiscard]] bool chargeTargetReached(double soc,
                                       double target_soc) noexcept;

struct ReturnFeasibilityInput {
  double remaining_energy_wh{0.0};
  double energy_current_to_task_wh{0.0};
  double energy_task_execution_wh{0.0};
  double energy_task_to_charger_wh{0.0};
  double fixed_margin_wh{0.0};
  double uncertainty_wh{0.0};
  double uncertainty_multiplier{1.0};
  bool charger_available{true};
};

enum class ReturnFeasibilityStatus {
  FEASIBLE,
  INFEASIBLE,
  NO_CHARGER,
  INVALID_INPUT,
};

struct ReturnFeasibilityResult {
  bool valid{false};
  bool feasible{false};
  bool return_required{true};
  double required_energy_wh{0.0};
  double energy_margin_wh{0.0};
  ReturnFeasibilityStatus status{ReturnFeasibilityStatus::INVALID_INPUT};
};

// Implements the path-conditioned safety inequality without depending on ROS
// messages, allowing both TARE and a future fleet allocator to call it.
[[nodiscard]] ReturnFeasibilityResult evaluateReturnFeasibility(
    const ReturnFeasibilityInput& input) noexcept;

struct MapStatePreservation {
  bool keypose_graph{true};
  bool explored_coverage{true};
  bool visited_viewpoints{true};
  bool terrain_maps{true};
  bool current_map{true};

  [[nodiscard]] bool allPreserved() const noexcept;
};

struct EnergyMissionManagerConfig {
  double target_soc{0.95};
  double critical_recovery_soc{0.15};
  bool require_controller_stop_before_charging{true};
};

// All members are observations or events for this robot only. A ROS wrapper is
// responsible for resolving relative topic/service names inside its namespace.
struct EnergyMissionInput {
  double soc{1.0};
  bool warning{false};
  bool critical{false};
  bool battery_empty{false};

  bool return_requested{false};
  std::string requested_charger_id;
  bool task_feasibility_known{false};
  bool active_task_feasible{true};
  bool plan_repair_feasible{true};

  bool at_charger{false};
  bool controller_stopped{false};
  bool charging_available{true};
  bool resume_plan_ready{false};

  // Recovery away from a charger is deliberately an explicit operator/system
  // acknowledgement; voltage recovery alone must not release a critical stop.
  bool clear_critical_stop{false};
  bool mission_finished{false};
};

struct EnergyMissionActions {
  EnergyMissionMode previous_mode{EnergyMissionMode::EXPLORING};
  EnergyMissionMode mode{EnergyMissionMode::EXPLORING};
  bool transitioned{false};

  std::int8_t battery_stop_request{0};
  bool return_required{false};
  bool accept_new_exploration_targets{true};
  bool request_return_route{false};
  bool request_docking{false};
  bool charging_should_be_enabled{false};
  bool request_resume_plan{false};

  // These actions are scoped to robot_id. A fleet allocator can repair only
  // this robot's assignments while preserving every unaffected robot.
  bool release_unfinished_tasks{false};
  bool request_plan_repair{false};
  bool request_full_reallocation{false};

  bool preserve_map_state{true};
  std::string robot_id;
  std::string active_charger_id;
};

// Pure deterministic state machine for return, docking, physical charging,
// exploration resume, and critical-stop behavior.
class EnergyMissionManager {
 public:
  explicit EnergyMissionManager(
      std::string robot_id,
      const EnergyMissionManagerConfig& config = EnergyMissionManagerConfig{});

  [[nodiscard]] EnergyMissionActions update(
      const EnergyMissionInput& input);

  [[nodiscard]] EnergyMissionMode mode() const noexcept { return mode_; }
  [[nodiscard]] const std::string& robotId() const noexcept {
    return robot_id_;
  }
  [[nodiscard]] const std::string& activeChargerId() const noexcept {
    return active_charger_id_;
  }
  void setActiveChargerId(std::string charger_id);
  bool setTargetSoc(double target_soc) noexcept;

  // Integration code reports whether each TARE state component remains
  // retained. The manager never clears these flags during recharge/resume.
  void reportMapStatePreservation(
      const MapStatePreservation& preservation) noexcept;
  [[nodiscard]] const MapStatePreservation& mapStatePreservation() const
      noexcept {
    return map_state_preservation_;
  }
  [[nodiscard]] bool mapStatePreserved() const noexcept {
    return map_state_preservation_.allPreserved();
  }

  // Intended for a deliberate new mission, not battery reset. Normal battery
  // reset/SOC services must leave mission maps and state intact.
  void resetForNewMission() noexcept;

 private:
  [[nodiscard]] EnergyMissionMode nextMode(
      const EnergyMissionInput& input) const noexcept;
  [[nodiscard]] EnergyMissionActions makeActions(
      EnergyMissionMode previous_mode, const EnergyMissionInput& input) const;

  std::string robot_id_;
  EnergyMissionManagerConfig config_;
  EnergyMissionMode mode_{EnergyMissionMode::EXPLORING};
  std::string active_charger_id_;
  MapStatePreservation map_state_preservation_{};
};

}  // namespace hexplore_energy
