#include "hexplore_energy/energy_mission_manager.hpp"

#include <cmath>
#include <limits>
#include <string>

#include <gtest/gtest.h>

namespace hexplore_energy {
namespace {

TEST(ReturnFeasibilityTest, AppliesPathConditionedReserveInequality) {
  ReturnFeasibilityInput input;
  input.remaining_energy_wh = 50.0;
  input.energy_current_to_task_wh = 5.0;
  input.energy_task_execution_wh = 10.0;
  input.energy_task_to_charger_wh = 20.0;
  input.fixed_margin_wh = 5.0;
  input.uncertainty_wh = 3.0;
  input.uncertainty_multiplier = 2.0;

  auto result = evaluateReturnFeasibility(input);
  ASSERT_TRUE(result.valid);
  EXPECT_DOUBLE_EQ(result.required_energy_wh, 46.0);
  EXPECT_DOUBLE_EQ(result.energy_margin_wh, 4.0);
  EXPECT_TRUE(result.feasible);
  EXPECT_FALSE(result.return_required);
  EXPECT_EQ(result.status, ReturnFeasibilityStatus::FEASIBLE);

  input.remaining_energy_wh = 45.0;
  result = evaluateReturnFeasibility(input);
  ASSERT_TRUE(result.valid);
  EXPECT_FALSE(result.feasible);
  EXPECT_TRUE(result.return_required);
  EXPECT_EQ(result.status, ReturnFeasibilityStatus::INFEASIBLE);
}

TEST(ReturnFeasibilityTest, InvalidOrMissingChargerFailsSafe) {
  ReturnFeasibilityInput no_charger;
  no_charger.remaining_energy_wh = 100.0;
  no_charger.charger_available = false;
  const auto unavailable = evaluateReturnFeasibility(no_charger);
  EXPECT_TRUE(unavailable.valid);
  EXPECT_FALSE(unavailable.feasible);
  EXPECT_TRUE(unavailable.return_required);
  EXPECT_EQ(unavailable.status, ReturnFeasibilityStatus::NO_CHARGER);

  ReturnFeasibilityInput invalid;
  invalid.remaining_energy_wh =
      std::numeric_limits<double>::quiet_NaN();
  const auto invalid_result = evaluateReturnFeasibility(invalid);
  EXPECT_FALSE(invalid_result.valid);
  EXPECT_FALSE(invalid_result.feasible);
  EXPECT_TRUE(invalid_result.return_required);
  EXPECT_EQ(invalid_result.status, ReturnFeasibilityStatus::INVALID_INPUT);
}

TEST(EnergyMissionManagerTest, FeasibleTaskAndWarningKeepExploring) {
  EnergyMissionManager manager("robot_1");
  EnergyMissionInput input;
  input.soc = 0.25;
  input.warning = true;
  input.task_feasibility_known = true;
  input.active_task_feasible = true;

  const auto actions = manager.update(input);
  EXPECT_EQ(actions.mode, EnergyMissionMode::EXPLORING);
  EXPECT_EQ(actions.battery_stop_request, 0);
  EXPECT_TRUE(actions.accept_new_exploration_targets);
  EXPECT_FALSE(actions.return_required);
}

TEST(EnergyMissionManagerTest, InfeasibleTaskTriggersReturnWithoutStopping) {
  EnergyMissionManager manager("robot_1");
  EnergyMissionInput input;
  input.soc = 0.4;
  input.task_feasibility_known = true;
  input.active_task_feasible = false;
  input.requested_charger_id = "charger_west";

  const auto actions = manager.update(input);
  EXPECT_EQ(actions.mode, EnergyMissionMode::RETURNING_TO_CHARGER);
  EXPECT_TRUE(actions.transitioned);
  EXPECT_TRUE(actions.return_required);
  EXPECT_TRUE(actions.request_return_route);
  EXPECT_FALSE(actions.accept_new_exploration_targets);
  EXPECT_EQ(actions.battery_stop_request, 0);
  EXPECT_TRUE(actions.release_unfinished_tasks);
  EXPECT_TRUE(actions.request_plan_repair);
  EXPECT_FALSE(actions.request_full_reallocation);
  EXPECT_EQ(actions.active_charger_id, "charger_west");
}

TEST(EnergyMissionManagerTest, RechargePreservesMapAndResumesExploration) {
  EnergyMissionManagerConfig config;
  config.target_soc = 0.90;
  EnergyMissionManager manager("robot_1", config);

  MapStatePreservation preservation;
  manager.reportMapStatePreservation(preservation);
  ASSERT_TRUE(manager.mapStatePreserved());

  EnergyMissionInput input;
  input.soc = 0.30;
  input.return_requested = true;
  input.requested_charger_id = "charger_A";
  auto actions = manager.update(input);
  ASSERT_EQ(actions.mode, EnergyMissionMode::RETURNING_TO_CHARGER);
  EXPECT_EQ(actions.battery_stop_request, 0);

  input = EnergyMissionInput{};
  input.soc = 0.28;
  input.at_charger = true;
  actions = manager.update(input);
  ASSERT_EQ(actions.mode, EnergyMissionMode::DOCKING);
  EXPECT_EQ(actions.battery_stop_request, 2);
  EXPECT_TRUE(actions.request_docking);
  EXPECT_FALSE(actions.charging_should_be_enabled);

  input.controller_stopped = true;
  actions = manager.update(input);
  ASSERT_EQ(actions.mode, EnergyMissionMode::CHARGING);
  EXPECT_EQ(actions.battery_stop_request, 2);
  EXPECT_TRUE(actions.charging_should_be_enabled);

  input.soc = 0.89;
  actions = manager.update(input);
  EXPECT_EQ(actions.mode, EnergyMissionMode::CHARGING);
  EXPECT_TRUE(actions.charging_should_be_enabled);

  input.soc = 0.90;
  actions = manager.update(input);
  ASSERT_EQ(actions.mode, EnergyMissionMode::RESUMING_EXPLORATION);
  EXPECT_EQ(actions.battery_stop_request, 2);
  EXPECT_FALSE(actions.charging_should_be_enabled);
  EXPECT_TRUE(actions.request_resume_plan);
  EXPECT_TRUE(actions.preserve_map_state);

  input = EnergyMissionInput{};
  input.soc = 0.90;
  actions = manager.update(input);
  EXPECT_EQ(actions.mode, EnergyMissionMode::RESUMING_EXPLORATION);
  EXPECT_EQ(actions.battery_stop_request, 2);
  EXPECT_FALSE(actions.accept_new_exploration_targets);

  input.resume_plan_ready = true;
  actions = manager.update(input);
  EXPECT_EQ(actions.mode, EnergyMissionMode::EXPLORING);
  EXPECT_EQ(actions.battery_stop_request, 0);
  EXPECT_TRUE(actions.accept_new_exploration_targets);
  EXPECT_TRUE(actions.preserve_map_state);
  EXPECT_TRUE(manager.mapStatePreserved());
  EXPECT_EQ(manager.activeChargerId(), "charger_A");
}

TEST(EnergyMissionManagerTest,
     RoundedChargeEndpointTransitionsAndRequiresFreshResumePlan) {
  EnergyMissionManagerConfig config;
  config.target_soc = 0.21;
  config.critical_recovery_soc = 0.15;
  EnergyMissionManager manager("robot_1", config);

  EnergyMissionInput input;
  input.soc = 0.19;
  input.return_requested = true;
  ASSERT_EQ(manager.update(input).mode,
            EnergyMissionMode::RETURNING_TO_CHARGER);

  input.return_requested = false;
  input.at_charger = true;
  ASSERT_EQ(manager.update(input).mode, EnergyMissionMode::DOCKING);
  input.controller_stopped = true;
  ASSERT_EQ(manager.update(input).mode, EnergyMissionMode::CHARGING);

  // Reproduce the exact class of endpoint seen in the 300 s Campus artifact:
  // the physically clamped target is reported one representable double below
  // the requested decimal target.
  input.soc = std::nextafter(config.target_soc, 0.0);
  auto actions = manager.update(input);
  ASSERT_EQ(actions.mode, EnergyMissionMode::RESUMING_EXPLORATION);
  EXPECT_EQ(actions.battery_stop_request, 2);
  EXPECT_TRUE(actions.request_resume_plan);

  // Reaching the numerical charge endpoint does not itself release motion.
  // The retained pre-charge path can still report an infeasibility/return
  // request, but it must not bounce RESUMING back to RETURNING before the ROS
  // integration reports a fresh plan.
  input.return_requested = true;
  input.task_feasibility_known = true;
  input.active_task_feasible = false;
  actions = manager.update(input);
  EXPECT_EQ(actions.mode, EnergyMissionMode::RESUMING_EXPLORATION);
  EXPECT_EQ(actions.battery_stop_request, 2);
  EXPECT_FALSE(actions.accept_new_exploration_targets);

  input.return_requested = false;
  input.active_task_feasible = true;
  input.resume_plan_ready = true;
  actions = manager.update(input);
  EXPECT_EQ(actions.mode, EnergyMissionMode::EXPLORING);
  EXPECT_EQ(actions.battery_stop_request, 0);
  EXPECT_TRUE(actions.accept_new_exploration_targets);
}

TEST(EnergyMissionManagerTest, FreshInfeasibleResumePlanCannotReleaseMotion) {
  EnergyMissionManagerConfig config;
  config.target_soc = 0.21;
  EnergyMissionManager manager("robot_1", config);

  EnergyMissionInput input;
  input.soc = 0.19;
  input.return_requested = true;
  ASSERT_EQ(manager.update(input).mode,
            EnergyMissionMode::RETURNING_TO_CHARGER);
  input.return_requested = false;
  input.at_charger = true;
  ASSERT_EQ(manager.update(input).mode, EnergyMissionMode::DOCKING);
  input.controller_stopped = true;
  ASSERT_EQ(manager.update(input).mode, EnergyMissionMode::CHARGING);
  input.soc = config.target_soc;
  ASSERT_EQ(manager.update(input).mode,
            EnergyMissionMode::RESUMING_EXPLORATION);

  input.resume_plan_ready = true;
  input.task_feasibility_known = true;
  input.active_task_feasible = false;
  const auto actions = manager.update(input);
  EXPECT_EQ(actions.mode, EnergyMissionMode::RETURNING_TO_CHARGER);
  EXPECT_FALSE(actions.accept_new_exploration_targets);
  EXPECT_TRUE(actions.return_required);
}

TEST(EnergyMissionManagerTest, MaterialSocDeficitDoesNotEndCharging) {
  EnergyMissionManagerConfig config;
  config.target_soc = 0.21;
  EnergyMissionManager manager("robot_1", config);

  EnergyMissionInput input;
  input.soc = 0.19;
  input.return_requested = true;
  ASSERT_EQ(manager.update(input).mode,
            EnergyMissionMode::RETURNING_TO_CHARGER);
  input.return_requested = false;
  input.at_charger = true;
  ASSERT_EQ(manager.update(input).mode, EnergyMissionMode::DOCKING);
  input.controller_stopped = true;
  ASSERT_EQ(manager.update(input).mode, EnergyMissionMode::CHARGING);

  input.soc = config.target_soc - 1.0e-12;
  const auto actions = manager.update(input);
  EXPECT_EQ(actions.mode, EnergyMissionMode::CHARGING);
  EXPECT_TRUE(actions.charging_should_be_enabled);
  EXPECT_EQ(actions.battery_stop_request, 2);
}

TEST(EnergyMissionManagerTest, LostSettledStopReturnsChargingRobotToDocking) {
  EnergyMissionManagerConfig config;
  config.target_soc = 0.90;
  EnergyMissionManager manager("robot_1", config);

  EnergyMissionInput input;
  input.soc = 0.30;
  input.return_requested = true;
  ASSERT_EQ(manager.update(input).mode,
            EnergyMissionMode::RETURNING_TO_CHARGER);
  input.return_requested = false;
  input.at_charger = true;
  ASSERT_EQ(manager.update(input).mode, EnergyMissionMode::DOCKING);
  input.controller_stopped = true;
  ASSERT_EQ(manager.update(input).mode, EnergyMissionMode::CHARGING);

  input.controller_stopped = false;
  const auto actions = manager.update(input);
  EXPECT_EQ(actions.mode, EnergyMissionMode::DOCKING);
  EXPECT_FALSE(actions.charging_should_be_enabled);
  EXPECT_EQ(actions.battery_stop_request, 2);
}

TEST(EnergyMissionManagerTest, CriticalStopRequiresExplicitRecovery) {
  EnergyMissionManager manager("robot_1");
  EnergyMissionInput input;
  input.soc = 0.05;
  input.critical = true;

  auto actions = manager.update(input);
  ASSERT_EQ(actions.mode, EnergyMissionMode::CRITICAL_STOP);
  EXPECT_EQ(actions.battery_stop_request, 2);
  EXPECT_TRUE(actions.release_unfinished_tasks);

  input.critical = false;
  input.soc = 0.8;
  actions = manager.update(input);
  EXPECT_EQ(actions.mode, EnergyMissionMode::CRITICAL_STOP);
  EXPECT_EQ(actions.battery_stop_request, 2);

  input.clear_critical_stop = true;
  actions = manager.update(input);
  EXPECT_EQ(actions.mode, EnergyMissionMode::RESUMING_EXPLORATION);
  EXPECT_EQ(actions.battery_stop_request, 2);
}

TEST(EnergyMissionManagerTest, CriticalRobotCanChargeWhenSafelyDocked) {
  EnergyMissionManager manager("robot_1");
  EnergyMissionInput input;
  input.soc = 0.0;
  input.battery_empty = true;
  ASSERT_EQ(manager.update(input).mode, EnergyMissionMode::CRITICAL_STOP);

  input.at_charger = true;
  input.controller_stopped = true;
  input.charging_available = true;
  const auto actions = manager.update(input);
  EXPECT_EQ(actions.mode, EnergyMissionMode::CHARGING);
  EXPECT_TRUE(actions.charging_should_be_enabled);
  EXPECT_EQ(actions.battery_stop_request, 2);
}

TEST(EnergyMissionManagerTest, PlanRepairEscalatesOnlyWhenInfeasible) {
  EnergyMissionManager manager("robot_1");
  EnergyMissionInput input;
  input.soc = 0.5;
  input.return_requested = true;
  input.plan_repair_feasible = false;

  const auto actions = manager.update(input);
  EXPECT_TRUE(actions.release_unfinished_tasks);
  EXPECT_FALSE(actions.request_plan_repair);
  EXPECT_TRUE(actions.request_full_reallocation);
}

TEST(EnergyMissionManagerTest, ThreeRobotManagersRemainIndependent) {
  EnergyMissionManager robot_1("robot_1");
  EnergyMissionManager robot_2("robot_2");
  EnergyMissionManager robot_3("robot_3");

  EnergyMissionInput returning;
  returning.soc = 0.2;
  returning.return_requested = true;
  returning.requested_charger_id = "charger_1";
  ASSERT_EQ(robot_1.update(returning).mode,
            EnergyMissionMode::RETURNING_TO_CHARGER);

  EnergyMissionInput docking;
  docking.soc = 0.2;
  docking.at_charger = true;
  ASSERT_EQ(robot_1.update(docking).mode, EnergyMissionMode::DOCKING);
  docking.controller_stopped = true;
  const auto charging = robot_1.update(docking);
  ASSERT_EQ(charging.mode, EnergyMissionMode::CHARGING);
  EXPECT_EQ(charging.robot_id, "robot_1");
  EXPECT_EQ(charging.battery_stop_request, 2);

  const auto result_2 = robot_2.update(EnergyMissionInput{});
  const auto result_3 = robot_3.update(EnergyMissionInput{});
  EXPECT_EQ(result_2.mode, EnergyMissionMode::EXPLORING);
  EXPECT_EQ(result_3.mode, EnergyMissionMode::EXPLORING);
  EXPECT_EQ(result_2.battery_stop_request, 0);
  EXPECT_EQ(result_3.battery_stop_request, 0);
  EXPECT_EQ(result_2.robot_id, "robot_2");
  EXPECT_EQ(result_3.robot_id, "robot_3");
  EXPECT_TRUE(result_2.active_charger_id.empty());
  EXPECT_TRUE(result_3.active_charger_id.empty());
}

TEST(EnergyMissionManagerTest, MapPreservationStatusIsExplicit) {
  EnergyMissionManager manager("robot_1");
  MapStatePreservation status;
  status.visited_viewpoints = false;
  manager.reportMapStatePreservation(status);

  EnergyMissionInput input;
  input.return_requested = true;
  const auto actions = manager.update(input);
  EXPECT_FALSE(actions.preserve_map_state);
  EXPECT_FALSE(manager.mapStatePreserved());
  EXPECT_FALSE(manager.mapStatePreservation().visited_viewpoints);
}

}  // namespace
}  // namespace hexplore_energy
