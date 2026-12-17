#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <sensor_msgs/BatteryState.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Int8.h>

#include <hexplore_energy/AcknowledgeTaskRelay.h>
#include <hexplore_energy/EnableCharging.h>
#include <hexplore_energy/EnergyState.h>
#include <hexplore_energy/EstimatePathEnergy.h>
#include <hexplore_energy/PathEnergyPrediction.h>
#include <hexplore_energy/PowerBreakdown.h>
#include <hexplore_energy/RequestEnergyReturn.h>
#include <hexplore_energy/ResetBattery.h>
#include <hexplore_energy/SetBatterySoc.h>
#include <hexplore_energy/SetCharger.h>
#include <hexplore_energy/SetExplorationAssignment.h>
#include <hexplore_energy/SetTerrainProfile.h>

#include "hexplore_energy/aede_kinematic_state_provider.hpp"
#include "hexplore_energy/energy_mission_manager.hpp"
#include "hexplore_energy/exploration_assignment_ledger.hpp"
#include "hexplore_energy/gazebo_dynamics_state_provider.hpp"
#include "hexplore_energy/path_energy_predictor.hpp"
#include "hexplore_energy/pose_reference_contract.hpp"
#include "hexplore_energy/runtime_state_provider.hpp"
#include "hexplore_energy/scout_skid_steer_power_model.hpp"
#include "hexplore_energy/tremblay_li_ion_battery_model.hpp"

namespace hexplore_energy {
namespace {

bool Finite(double value) { return std::isfinite(value); }

bool FinitePose(const geometry_msgs::PoseStamped& pose) {
  return Finite(pose.pose.position.x) && Finite(pose.pose.position.y) &&
         Finite(pose.pose.position.z) && Finite(pose.pose.orientation.x) &&
         Finite(pose.pose.orientation.y) && Finite(pose.pose.orientation.z) &&
         Finite(pose.pose.orientation.w);
}

std::vector<PathPoint3D> ConvertPath(const nav_msgs::Path& path) {
  std::vector<PathPoint3D> points;
  points.reserve(path.poses.size());
  for (const auto& pose : path.poses) {
    const auto& position = pose.pose.position;
    if (Finite(position.x) && Finite(position.y) && Finite(position.z)) {
      points.push_back({position.x, position.y, position.z});
    }
  }
  return points;
}

double Distance3d(const geometry_msgs::Point& lhs,
                  const geometry_msgs::Point& rhs) {
  return std::sqrt(std::pow(lhs.x - rhs.x, 2.0) +
                   std::pow(lhs.y - rhs.y, 2.0) +
                   std::pow(lhs.z - rhs.z, 2.0));
}

double DistancePlanar(const geometry_msgs::Point& lhs,
                      const geometry_msgs::Point& rhs) {
  return std::hypot(lhs.x - rhs.x, lhs.y - rhs.y);
}

std::string NamespaceRobotId(const ros::NodeHandle& node) {
  std::string name = node.getNamespace();
  while (!name.empty() && name.front() == '/') name.erase(name.begin());
  return name.empty() ? "scout" : name;
}

std::uint8_t MissionModeValue(EnergyMissionMode mode) {
  return static_cast<std::uint8_t>(mode);
}

enum class ReturnRouteSafetyState {
  INACTIVE,
  READY,
  ACQUIRING,
  ACQUISITION_TIMEOUT_HOLD,
  LOST_ROUTE_HOLD,
};

const char* ReturnRouteSafetyStateName(ReturnRouteSafetyState state) {
  switch (state) {
    case ReturnRouteSafetyState::INACTIVE:
      return "INACTIVE";
    case ReturnRouteSafetyState::READY:
      return "READY";
    case ReturnRouteSafetyState::ACQUIRING:
      return "ACQUIRING";
    case ReturnRouteSafetyState::ACQUISITION_TIMEOUT_HOLD:
      return "ACQUISITION_TIMEOUT_HOLD";
    case ReturnRouteSafetyState::LOST_ROUTE_HOLD:
      return "LOST_ROUTE_HOLD";
  }
  return "UNKNOWN";
}

}  // namespace

class EnergySystemNode {
 public:
  EnergySystemNode() : private_node_("~") {
    LoadConfiguration();
    power_model_ =
        std::make_unique<ScoutSkidSteerPowerModel>(power_config_);
    battery_model_ =
        std::make_unique<TremblayLiIonBatteryModel>(battery_config_);
    mission_manager_ = std::make_unique<EnergyMissionManager>(
        robot_id_, mission_config_);
    mission_manager_->setActiveChargerId(charger_id_);
    assignment_ledger_ =
        std::make_unique<ExplorationAssignmentLedger>(robot_id_);
    RebuildPredictor(active_terrain_profile_);

    gazebo_provider_ = std::make_unique<GazeboDynamicsStateProvider>(
        node_, private_node_);
    aede_provider_ = std::make_unique<AedeKinematicStateProvider>(
        node_, private_node_);

    battery_publisher_ =
        node_.advertise<sensor_msgs::BatteryState>("battery_state", 2, true);
    remaining_energy_publisher_ =
        node_.advertise<std_msgs::Float64>("remaining_energy_wh", 2, true);
    charge_level_publisher_ =
        node_.advertise<std_msgs::Float64>("charge_level_wh", 2, true);
    power_publisher_ =
        node_.advertise<hexplore_energy::PowerBreakdown>(
            "power_breakdown", 2, true);
    energy_state_publisher_ =
        node_.advertise<hexplore_energy::EnergyState>(
            "energy_state", 2, true);
    warning_publisher_ =
        node_.advertise<std_msgs::Bool>("battery_warning", 2, true);
    cutoff_publisher_ =
        node_.advertise<std_msgs::Bool>("battery_cutoff", 2, true);
    stop_publisher_ =
        node_.advertise<std_msgs::Int8>("battery_stop_request", 2, true);
    prediction_publisher_ =
        node_.advertise<hexplore_energy::PathEnergyPrediction>(
            "path_energy_prediction", 2, true);
    return_active_publisher_ =
        node_.advertise<std_msgs::Bool>("energy_return_active", 2, true);
    exploration_suspended_publisher_ =
        node_.advertise<std_msgs::Bool>("energy_exploration_suspended", 2,
                                       true);
    charger_pose_publisher_ =
        node_.advertise<geometry_msgs::PoseStamped>("active_charger_pose", 2,
                                                    true);

    global_path_subscriber_ = node_.subscribe(
        "sensor_coverage_planner/global_path_full", 2,
        &EnergySystemNode::GlobalPathCallback, this);
    return_route_subscriber_ = node_.subscribe(
        "energy_return_route", 2,
        &EnergySystemNode::ReturnRouteCallback, this);
    return_route_valid_subscriber_ = node_.subscribe(
        "energy_return_route_valid", 2,
        &EnergySystemNode::ReturnRouteValidCallback, this);
    // The executed pose used for docking must come from the same configured
    // odometry stream as the selected runtime-state provider.  In particular,
    // do not silently fall back to the default topic when ~odometry_topic is
    // remapped for an experiment.
    odometry_subscriber_ = node_.subscribe(
        odometry_topic_, 5, &EnergySystemNode::OdometryCallback, this);
    final_stop_subscriber_ = node_.subscribe(
        "final_stop", 5, &EnergySystemNode::FinalStopCallback, this);
    external_power_subscriber_ = node_.subscribe(
        "external_power_w", 5, &EnergySystemNode::ExternalPowerCallback,
        this);
    plan_repair_subscriber_ = node_.subscribe(
        "plan_repair_feasible", 5,
        &EnergySystemNode::PlanRepairFeasibleCallback, this);

    reset_service_ = node_.advertiseService(
        "reset_battery", &EnergySystemNode::ResetBatteryCallback, this);
    set_soc_service_ = node_.advertiseService(
        "set_battery_soc", &EnergySystemNode::SetBatterySocCallback, this);
    terrain_service_ = node_.advertiseService(
        "set_terrain_profile", &EnergySystemNode::SetTerrainCallback, this);
    charger_service_ = node_.advertiseService(
        "set_charger", &EnergySystemNode::SetChargerCallback, this);
    charging_service_ = node_.advertiseService(
        "enable_charging", &EnergySystemNode::EnableChargingCallback, this);
    estimate_service_ = node_.advertiseService(
        "estimate_path_energy", &EnergySystemNode::EstimatePathCallback,
        this);
    return_service_ = node_.advertiseService(
        "request_energy_return", &EnergySystemNode::RequestReturnCallback,
        this);
    assignment_service_ = node_.advertiseService(
        "set_exploration_assignment",
        &EnergySystemNode::SetExplorationAssignmentCallback, this);
    relay_ack_service_ = node_.advertiseService(
        "acknowledge_task_relay",
        &EnergySystemNode::AcknowledgeTaskRelayCallback, this);

    const auto& parameters = battery_model_->parameters();
    if (battery_config_.parameterization ==
        BatteryParameterization::DISCHARGE_CURVE) {
      ROS_INFO_STREAM("[" << robot_id_
                           << "] derived Tremblay parameters: E0="
                           << parameters.e0_v << " V, K="
                           << parameters.polarization_k << ", A="
                           << parameters.exponential_a_v << " V, B="
                           << parameters.exponential_b_per_ah
                           << " 1/Ah, R="
                           << parameters.internal_resistance_ohm
                           << " ohm");
    }
    ROS_WARN_STREAM("[" << robot_id_
                         << "] power and Tremblay values tagged "
                            "CALIBRATION_REQUIRED are provisional; do not "
                            "treat simulated Wh as calibrated field data");
    ROS_INFO_STREAM("[" << robot_id_ << "] pose_reference_mode="
                         << pose_reference_mode_
                         << " expected_navigation_frame="
                         << expected_navigation_frame_);

    startup_ros_time_s_ = ros::Time::now().toSec();
    timer_ = node_.createTimer(ros::Duration(1.0 / update_rate_hz_),
                               &EnergySystemNode::TimerCallback, this);
    PublishChargerPose();
    PublishOutputs(ros::Time::now(), PowerModelBreakdown{},
                   battery_model_->state(), PathEnergyEstimate{}, false,
                   "waiting for runtime state");
  }

 private:
  template <typename T>
  void Param(const std::string& name, T* value) {
    private_node_.param(name, *value, *value);
  }

  template <typename T>
  void ParamWithLegacyName(const std::string& name,
                           const std::string& legacy_name, T* value) {
    if (!private_node_.getParam(name, *value)) {
      private_node_.param(legacy_name, *value, *value);
    }
  }

  void LoadConfiguration() {
    robot_id_ = NamespaceRobotId(node_);
    Param("robot_id", &robot_id_);
    Param("pose_reference_mode", &pose_reference_mode_);
    Param("expected_navigation_frame", &expected_navigation_frame_);
    if (!ValidPoseReferenceContract(pose_reference_mode_,
                                    expected_navigation_frame_,
                                    node_.getNamespace())) {
      throw std::runtime_error(
          "invalid pose-reference contract: mode must be global_known or "
          "local_origin, frame must be canonical, and a local-origin frame "
          "must belong to this node namespace");
    }
    std::string runtime_mode = "auto";
    Param("runtime_mode", &runtime_mode);
    configured_runtime_mode_ = ParseRuntimeMode(runtime_mode);
    Param("auto_detection_timeout_s", &auto_detection_timeout_s_);
    Param("runtime_state_timeout_s", &runtime_state_timeout_s_);
    Param("runtime_state_startup_grace_s",
          &runtime_state_startup_grace_s_);
    Param("runtime_state_stale_stop_grace_s",
          &runtime_state_stale_stop_grace_s_);
    Param("odometry_topic", &odometry_topic_);
    Param("update_rate_hz", &update_rate_hz_);
    Param("max_integration_dt_s", &max_integration_dt_s_);
    update_rate_hz_ = std::max(1.0, update_rate_hz_);
    runtime_state_timeout_s_ = std::max(0.01, runtime_state_timeout_s_);
    runtime_state_startup_grace_s_ =
        std::max(0.0, runtime_state_startup_grace_s_);
    runtime_state_stale_stop_grace_s_ =
        std::max(0.0, runtime_state_stale_stop_grace_s_);

    Param("power_model/mass_kg", &power_config_.mass_kg);
    Param("power_model/yaw_inertia_kg_m2", &power_config_.yaw_inertia_kg_m2);
    Param("power_model/gravity_mps2", &power_config_.gravity_mps2);
    Param("power_model/wheelbase_m", &power_config_.wheelbase_m);
    Param("power_model/track_width_m", &power_config_.track_width_m);
    Param("power_model/com_offset_x_m", &power_config_.com_offset_x_m);
    Param("power_model/com_offset_y_m", &power_config_.com_offset_y_m);
    Param("power_model/auxiliary_power_w", &power_config_.auxiliary_power_w);
    Param("power_model/dynamic_efficiency", &power_config_.dynamic_efficiency);
    Param("power_model/regeneration_enabled",
          &power_config_.regeneration_enabled);
    Param("power_model/velocity_filter_tau_s",
          &power_config_.velocity_filter_tau_s);
    Param("power_model/acceleration_filter_tau_s",
          &power_config_.acceleration_filter_tau_s);
    Param("power_model/vertical_velocity_filter_tau_s",
          &power_config_.vertical_velocity_filter_tau_s);
    std::string load_mode = "static_com";
    Param("power_model/normal_load_mode", &load_mode);
    power_config_.normal_load_mode =
        load_mode == "equal" ? NormalLoadMode::EQUAL
                             : NormalLoadMode::STATIC_COM;
    const double half_wheelbase = 0.5 * power_config_.wheelbase_m;
    const double half_track = 0.5 * power_config_.track_width_m;
    power_config_.wheel_contact_positions_m = {
        {half_wheelbase, half_track}, {half_wheelbase, -half_track},
        {-half_wheelbase, half_track}, {-half_wheelbase, -half_track}};

    LoadTerrainProfiles();
    active_terrain_profile_ = "concrete";
    Param("terrain_profile", &active_terrain_profile_);
    const auto terrain = terrain_profiles_.find(active_terrain_profile_);
    if (terrain == terrain_profiles_.end()) {
      throw std::runtime_error("configured terrain profile is unavailable: " +
                               active_terrain_profile_);
    }
    power_config_.terrain = terrain->second;

    std::string battery_model_type = "tremblay_li_ion";
    Param("battery_model_type", &battery_model_type);
    Param("battery/capacity_ah", &battery_config_.capacity_ah);
    Param("battery/nominal_voltage_v",
          &battery_config_.nominal_voltage_v);
    Param("battery/initial_soc", &battery_config_.initial_soc);
    Param("battery/warning_voltage_v", &battery_config_.warning_voltage_v);
    Param("battery/cutoff_voltage_v", &battery_config_.cutoff_voltage_v);
    Param("battery/max_discharge_current_a",
          &battery_config_.max_discharge_current_a);
    Param("battery/filtered_current_tau_s",
          &battery_config_.filtered_current_tau_s);
    int bisection_iterations =
        static_cast<int>(battery_config_.bisection_iterations);
    Param("battery/bisection_iterations", &bisection_iterations);
    battery_config_.bisection_iterations =
        static_cast<std::size_t>(std::max(20, bisection_iterations));
    battery_config_.regeneration_enabled =
        power_config_.regeneration_enabled;
    Param("charging/max_charge_current_a",
          &battery_config_.max_charge_current_a);
    Param("charging/charge_efficiency", &battery_config_.charge_efficiency);
    Param("charging/target_soc", &battery_config_.target_soc);
    Param("charging/enabled_by_default", &charging_allowed_);
    Param("battery/num_cells", &num_cells_);
    num_cells_ = std::max(0, num_cells_);

    std::string parameterization = "curve_points";
    Param("battery/parameterization", &parameterization);
    if (battery_model_type == "open_circuit_linear") {
      battery_config_.voltage_model = BatteryVoltageModel::OPEN_CIRCUIT_LINEAR;
      battery_config_.parameterization = BatteryParameterization::DIRECT;
      battery_config_.direct.e0_v = battery_config_.nominal_voltage_v;
      battery_config_.direct.polarization_k = 0.0;
      battery_config_.direct.exponential_a_v = 0.0;
      battery_config_.direct.exponential_b_per_ah = 0.0;
      Param("battery/direct/internal_resistance_ohm",
            &battery_config_.direct.internal_resistance_ohm);
      battery_config_.linear_full_voltage_v =
          battery_config_.nominal_voltage_v;
      battery_config_.linear_empty_voltage_v =
          std::max(0.0, battery_config_.cutoff_voltage_v);
      Param("battery/open_circuit/full_voltage_v",
            &battery_config_.linear_full_voltage_v);
      Param("battery/open_circuit/empty_voltage_v",
            &battery_config_.linear_empty_voltage_v);
    } else if (battery_model_type == "tremblay_li_ion" &&
               (parameterization == "curve_points" ||
                parameterization == "discharge_curve")) {
      battery_config_.voltage_model = BatteryVoltageModel::TREMBLAY_LI_ION;
      battery_config_.parameterization =
          BatteryParameterization::DISCHARGE_CURVE;
      auto& curve = battery_config_.curve;
      Param("battery/discharge_curve/full_voltage_v", &curve.full_voltage_v);
      Param("battery/discharge_curve/exponential_zone_capacity_ah",
            &curve.exponential_zone_capacity_ah);
      Param("battery/discharge_curve/exponential_zone_voltage_v",
            &curve.exponential_zone_voltage_v);
      Param("battery/discharge_curve/nominal_zone_capacity_ah",
            &curve.nominal_zone_capacity_ah);
      Param("battery/discharge_curve/nominal_zone_voltage_v",
            &curve.nominal_zone_voltage_v);
      Param("battery/discharge_curve/reference_discharge_current_a",
            &curve.reference_discharge_current_a);
      Param("battery/discharge_curve/internal_resistance_ohm",
            &curve.internal_resistance_ohm);
    } else if (battery_model_type == "tremblay_li_ion" &&
               parameterization == "direct") {
      battery_config_.voltage_model = BatteryVoltageModel::TREMBLAY_LI_ION;
      battery_config_.parameterization = BatteryParameterization::DIRECT;
      auto& direct = battery_config_.direct;
      // The lower-case names are emitted by fit_tremblay_parameters.py and
      // used by the shipped YAML. Keep the original prototype names as
      // read-only fallbacks so older experiment files remain usable.
      ParamWithLegacyName("battery/direct/e0_v", "battery/direct/E0_v",
                          &direct.e0_v);
      ParamWithLegacyName("battery/direct/polarization_k",
                          "battery/direct/battery_polarization_k",
                          &direct.polarization_k);
      ParamWithLegacyName("battery/direct/exponential_a_v",
                          "battery/direct/A_v",
                          &direct.exponential_a_v);
      ParamWithLegacyName("battery/direct/exponential_b_per_ah",
                          "battery/direct/B_per_ah",
                          &direct.exponential_b_per_ah);
      Param("battery/direct/internal_resistance_ohm",
            &direct.internal_resistance_ohm);
    } else {
      throw std::runtime_error("unsupported battery_model_type or parameterization");
    }

    Param("prediction/reference_speed_mps",
          &prediction_config_.reference_speed_mps);
    Param("prediction/reference_yaw_rate_radps",
          &prediction_config_.reference_yaw_rate_radps);
    Param("prediction/relative_uncertainty",
          &prediction_config_.relative_uncertainty);
    Param("prediction/fixed_uncertainty_wh",
          &prediction_config_.fixed_uncertainty_wh);
    Param("prediction/uncertainty_per_meter_wh",
          &prediction_config_.uncertainty_per_meter_wh);
    Param("mission/fixed_margin_wh", &fixed_margin_wh_);
    Param("mission/uncertainty_multiplier", &uncertainty_multiplier_);
    Param("mission/next_task_execution_energy_wh",
          &next_task_execution_energy_wh_);
    Param("mission/docking_state_timeout_s", &docking_state_timeout_s_);
    Param("mission/docking_future_stamp_tolerance_s",
          &docking_future_stamp_tolerance_s_);
    Param("mission/docking_max_linear_speed_mps",
          &docking_max_linear_speed_mps_);
    Param("mission/docking_max_angular_speed_radps",
          &docking_max_angular_speed_radps_);
    Param("mission/docking_settle_duration_s",
          &docking_settle_duration_s_);
    Param("mission/final_stop_timeout_s", &final_stop_timeout_s_);
    Param("mission/docking_entry_margin_m", &docking_entry_margin_m_);
    Param("mission/docking_exit_hysteresis_m",
          &docking_exit_hysteresis_m_);
    Param("mission/require_valid_return_route_for_explicit_request",
          &require_valid_return_route_for_explicit_request_);
    Param("mission/require_path_for_resume", &require_path_for_resume_);
    Param("mission/return_route_acquisition_grace_s",
          &return_route_acquisition_grace_s_);
    docking_state_timeout_s_ = std::max(0.01, docking_state_timeout_s_);
    docking_future_stamp_tolerance_s_ =
        std::max(0.0, docking_future_stamp_tolerance_s_);
    docking_max_linear_speed_mps_ =
        std::max(0.0, docking_max_linear_speed_mps_);
    docking_max_angular_speed_radps_ =
        std::max(0.0, docking_max_angular_speed_radps_);
    docking_settle_duration_s_ =
        std::max(0.0, docking_settle_duration_s_);
    final_stop_timeout_s_ = std::max(0.01, final_stop_timeout_s_);
    docking_entry_margin_m_ = std::max(0.0, docking_entry_margin_m_);
    docking_exit_hysteresis_m_ =
        std::max(0.0, docking_exit_hysteresis_m_);
    return_route_acquisition_grace_s_ =
        std::max(0.0, return_route_acquisition_grace_s_);
    mission_config_.target_soc = battery_config_.target_soc;
    Param("mission/critical_recovery_soc",
          &mission_config_.critical_recovery_soc);

    charger_id_ = "home";
    Param("charger/id", &charger_id_);
    if (pose_reference_mode_ == "local_origin" && charger_id_.empty()) {
      throw std::runtime_error(
          "local-origin charger ID must be explicit and robot-specific");
    }
    charger_pose_.header.frame_id = expected_navigation_frame_;
    Param("charger/frame_id", &charger_pose_.header.frame_id);
    Param("charger/x", &charger_pose_.pose.position.x);
    Param("charger/y", &charger_pose_.pose.position.y);
    Param("charger/z", &charger_pose_.pose.position.z);
    charger_pose_.pose.orientation.w = 1.0;
    if (!FrameMatchesExpected(charger_pose_.header.frame_id,
                              expected_navigation_frame_) ||
        !FinitePose(charger_pose_)) {
      throw std::runtime_error(
          "configured charger pose must be finite and use "
          "expected_navigation_frame exactly");
    }
    Param("charger/docking_radius_m", &docking_radius_m_);
    Param("charger/use_3d_distance", &charger_use_3d_distance_);
    charger_maximum_current_a_ = battery_config_.max_charge_current_a;
    Param("charger/maximum_charge_current_a",
          &charger_maximum_current_a_);
    charger_charge_efficiency_ = battery_config_.charge_efficiency;
    Param("charger/charge_efficiency", &charger_charge_efficiency_);
    charger_target_soc_ = battery_config_.target_soc;
    Param("charger/target_soc", &charger_target_soc_);
    // The physical charge integrator and mission transition must use the same
    // target.  Otherwise the battery can stop at the charger override while
    // the state machine waits forever for the earlier global target.
    mission_config_.target_soc = charger_target_soc_;
    Param("charging/taper_start_soc", &charger_taper_start_soc_);
    Param("charger/taper_start_soc", &charger_taper_start_soc_);
    charger_input_power_w_ = charger_maximum_current_a_ *
                             battery_config_.nominal_voltage_v;
    Param("charger/input_power_w", &charger_input_power_w_);
    auxiliary_while_charging_w_ = power_config_.auxiliary_power_w;
    Param("charging/auxiliary_while_charging_w",
          &auxiliary_while_charging_w_);
    Param("charger/auxiliary_while_charging_w",
          &auxiliary_while_charging_w_);
    Param("charger/fixed_planning_duration_s",
          &fixed_recharge_planning_duration_s_);
  }

  void LoadTerrainProfiles() {
    static const std::vector<std::string> names{
        "indoor_smooth", "concrete", "asphalt", "grass_soil",
        "concrete_rough", "custom"};
    for (const std::string& name : names) {
      TerrainPowerProfile profile;
      profile.name = name;
      bool have_traction = private_node_.getParam(
          "profiles/" + name + "/traction_k_n",
          profile.traction_k_n);
      bool have_turn = private_node_.getParam(
          "profiles/" + name + "/turn_friction_mu",
          profile.turn_friction_mu);
      bool have_icr = private_node_.getParam(
          "profiles/" + name + "/effective_icr_half_width_m",
          profile.effective_icr_half_width_m);
      if (have_traction && have_turn && have_icr &&
          ScoutSkidSteerPowerModel::isValidTerrainProfile(profile)) {
        terrain_profiles_.emplace(name, profile);
      }
    }
    if (terrain_profiles_.find("custom") == terrain_profiles_.end()) {
      TerrainPowerProfile custom;
      custom.name = "custom";
      custom.effective_icr_half_width_m =
          std::max(1.0e-3, 0.5 * power_config_.track_width_m);
      Param("power_model/traction_k_n", &custom.traction_k_n);
      Param("power_model/turn_friction_mu", &custom.turn_friction_mu);
      Param("power_model/effective_icr_half_width_m",
            &custom.effective_icr_half_width_m);
      terrain_profiles_.emplace("custom", custom);
    }
  }

  void RebuildPredictor(const std::string& profile_name) {
    const auto found = terrain_profiles_.find(profile_name);
    if (found == terrain_profiles_.end()) {
      throw std::runtime_error("unknown terrain profile: " + profile_name);
    }
    RobotEnergyProfile robot;
    robot.mass_kg = power_config_.mass_kg;
    robot.gravity_mps2 = power_config_.gravity_mps2;
    robot.wheelbase_m = power_config_.wheelbase_m;
    robot.track_width_m = power_config_.track_width_m;
    robot.auxiliary_power_w = power_config_.auxiliary_power_w;
    robot.dynamic_efficiency = power_config_.dynamic_efficiency;
    path_predictor_ = std::make_unique<PathEnergyPredictor>(
        robot, found->second, prediction_config_);
  }

  bool SelectRuntimeMode(double now_s) {
    if (runtime_selected_) return true;
    RuntimeMode choice = configured_runtime_mode_;
    std::string reason;
    if (configured_runtime_mode_ == RuntimeMode::AUTO) {
      const RuntimeModeDecision decision = SelectAutoRuntimeMode(
          gazebo_provider_->ready(), aede_provider_->ready(),
          now_s - startup_ros_time_s_, auto_detection_timeout_s_);
      if (!decision.selected) return false;
      choice = decision.mode;
      if (choice == RuntimeMode::GAZEBO_DYNAMICS) {
        reason = gazebo_provider_->reason();
      } else {
        reason = "physical wheel state was not valid before timeout; " +
                 aede_provider_->reason();
      }
    } else if (choice == RuntimeMode::GAZEBO_DYNAMICS) {
      if (!gazebo_provider_->ready()) return false;
      reason = gazebo_provider_->reason();
    } else {
      if (!aede_provider_->ready()) return false;
      reason = aede_provider_->reason();
    }
    selected_runtime_mode_ = choice;
    runtime_provider_ = choice == RuntimeMode::GAZEBO_DYNAMICS
                            ? static_cast<RuntimeStateProvider*>(
                                  gazebo_provider_.get())
                            : static_cast<RuntimeStateProvider*>(
                                  aede_provider_.get());
    runtime_selected_ = true;
    ROS_INFO_STREAM("[" << robot_id_ << "] selected runtime_mode="
                         << RuntimeModeName(selected_runtime_mode_)
                         << " once at startup: " << reason);
    return true;
  }

  PathEnergyEstimate Predict(const nav_msgs::Path& path) const {
    BatteryEnergySnapshot battery;
    const auto& state = battery_model_->state();
    battery.remaining_energy_wh = state.remaining_energy_wh;
    battery.usable_capacity_wh = battery_config_.capacity_ah *
                                 battery_config_.nominal_voltage_v;
    battery.soc = state.soc;
    return path_predictor_->predict(ConvertPath(path), battery);
  }

  void GlobalPathCallback(const nav_msgs::Path::ConstPtr& message) {
    active_path_ = *message;
    // Pinned official TARE leaves embedded PoseStamped headers empty in its
    // legacy global-known output.  Preserve that public message contract, but
    // normalize the private energy copy before applying the stricter framed
    // path check.  Local-origin paths pass through frame_contract_relay and
    // must already carry explicit, matching per-pose frame IDs.
    if (pose_reference_mode_ == "global_known") {
      for (geometry_msgs::PoseStamped& pose : active_path_.poses) {
        if (pose.header.frame_id.empty()) pose.header = active_path_.header;
      }
    }
    have_active_path_ =
        ValidFramedPath(active_path_, expected_navigation_frame_);
    if (!have_active_path_) {
      ROS_WARN_STREAM_THROTTLE(
          2.0, "[" << robot_id_
                     << "] rejecting global_path_full outside configured "
                        "frame contract; expected path and every pose in "
                     << expected_navigation_frame_);
    }
    if (have_active_path_) {
      // Callback ordering, rather than only ROS stamps, distinguishes a plan
      // produced after recharge from the valid pre-charge path retained for
      // energy accounting. This remains well-defined across /clock resets.
      ++valid_global_path_generation_;
      valid_global_path_received_at_ = ros::Time::now();
      if (mission_manager_->mode() ==
          EnergyMissionMode::RESUMING_EXPLORATION) {
        ROS_INFO_STREAM("[" << robot_id_
                             << "] received framed valid post-resume path; "
                                "valid_path_generation="
                             << valid_global_path_generation_
                             << "; source_stamp="
                             << message->header.stamp.toSec()
                             << "; receipt_stamp="
                             << valid_global_path_received_at_.toSec());
      }
    }
  }

  void ArmResumePlanBarrier(const ros::Time& now,
                            const char* reason) {
    resume_transition_time_ = now;
    resume_path_generation_at_transition_ =
        valid_global_path_generation_;
    ROS_INFO_STREAM("[" << robot_id_
                         << "] armed post-charge resume-plan barrier ("
                         << reason << "); valid_path_generation="
                         << resume_path_generation_at_transition_
                         << "; required=" << require_path_for_resume_);
  }

  bool FreshResumePlanReady() const {
    if (!require_path_for_resume_) return true;
    if (!have_active_path_ ||
        valid_global_path_generation_ <=
            resume_path_generation_at_transition_) {
      return false;
    }
    // Generation ordering is authoritative and also handles zero ROS time.
    // When timestamps are available, reject a callback from an older clock
    // epoch until the reset path re-arms the barrier and another plan arrives.
    if (!resume_transition_time_.isZero() &&
        !valid_global_path_received_at_.isZero()) {
      const double elapsed_s =
          (valid_global_path_received_at_ - resume_transition_time_).toSec();
      if (!Finite(elapsed_s) || elapsed_s < 0.0) return false;
    }
    return true;
  }

  void ReturnRouteCallback(const nav_msgs::Path::ConstPtr& message) {
    return_route_ = *message;
    const bool route_geometry_valid =
        ValidFramedPath(return_route_, expected_navigation_frame_);
    route_valid_ = return_route_signal_valid_ && route_geometry_valid;
    if (!route_geometry_valid && !message->poses.empty()) {
      ROS_WARN_STREAM_THROTTLE(
          2.0, "[" << robot_id_
                     << "] rejecting malformed or wrong-frame energy return "
                        "route; expected path and every pose in "
                     << expected_navigation_frame_);
    }
  }

  void ReturnRouteValidCallback(const std_msgs::Bool::ConstPtr& message) {
    return_route_signal_valid_ = message->data;
    route_valid_ = return_route_signal_valid_ &&
                   ValidFramedPath(return_route_,
                                   expected_navigation_frame_);
  }

  static double NonnegativeElapsed(const ros::Time& now,
                                   const ros::Time& started) {
    if (now.isZero() || started.isZero()) return 0.0;
    const double elapsed_s = (now - started).toSec();
    return Finite(elapsed_s) && elapsed_s >= 0.0 ? elapsed_s : 0.0;
  }

  PowerModelBreakdown NonLocomotionPower() const {
    PowerModelBreakdown power;
    power.auxiliary_power_w = power_config_.auxiliary_power_w;
    power.external_power_w = external_power_w_;
    power.total_power_w = power.auxiliary_power_w + power.external_power_w;
    return power;
  }

  void PublishPendingRuntimeState(const ros::Time& now) {
    const double now_s = now.toSec();
    const bool clock_regressed =
        Finite(now_s) && Finite(startup_ros_time_s_) &&
        now_s + 1.0e-9 < startup_ros_time_s_;
    const double elapsed_s =
        !Finite(now_s) || !Finite(startup_ros_time_s_) || clock_regressed
            ? 0.0
            : std::max(0.0, now_s - startup_ros_time_s_);
    // A clock reset cannot be evidence of a healthy executed-state stream.
    // Keep the robot held until a provider produces a fresh state again.
    runtime_state_fail_safe_stop_ =
        clock_regressed || elapsed_s >= runtime_state_startup_grace_s_;
    const std::string status =
        runtime_state_fail_safe_stop_
            ? "RUNTIME_STATE_STARTUP_HOLD: no safe executed-state provider; "
              "battery stop level 2 until a fresh provider is selected"
            : "RUNTIME_STATE_STARTUP_GRACE: waiting for a safe executed-state "
              "provider; fail-closed hold in " +
                  std::to_string(std::max(
                      0.0, runtime_state_startup_grace_s_ - elapsed_s)) +
                  " s";
    PublishOutputs(now, NonLocomotionPower(), battery_model_->state(),
                   PathEnergyEstimate{}, false, status);
    PublishChargerPose();
  }

  void OdometryCallback(const nav_msgs::Odometry::ConstPtr& message) {
    const ros::Time receipt_time = ros::Time::now();
    const auto& point = message->pose.pose.position;
    const bool clock_reset =
        !robot_position_receipt_time_.isZero() && !receipt_time.isZero() &&
        (receipt_time - robot_position_receipt_time_).toSec() <
            -docking_future_stamp_tolerance_s_;
    if (clock_reset) {
      have_robot_position_ = false;
      robot_position_source_stamp_ = ros::Time();
      robot_position_receipt_time_ = ros::Time();
    }
    const double source_age_s =
        (receipt_time - message->header.stamp).toSec();
    const bool regressed =
        !robot_position_source_stamp_.isZero() &&
        (message->header.stamp - robot_position_source_stamp_).toSec() <
            -docking_future_stamp_tolerance_s_;
    const bool valid =
        Finite(point.x) && Finite(point.y) && Finite(point.z) &&
        FrameMatchesExpected(message->header.frame_id,
                             expected_navigation_frame_) &&
        !receipt_time.isZero() &&
        !message->header.stamp.isZero() && Finite(source_age_s) &&
        source_age_s >= -docking_future_stamp_tolerance_s_ &&
        source_age_s <= docking_state_timeout_s_ && !regressed;
    if (!valid) {
      have_robot_position_ = false;
      ROS_WARN_THROTTLE(
          2.0, "Rejecting invalid, stale, future, zero, regressed, or "
               "wrong-frame docking odometry");
      return;
    }
    robot_position_ = point;
    robot_position_frame_id_ = message->header.frame_id;
    robot_position_source_stamp_ = message->header.stamp;
    robot_position_receipt_time_ = receipt_time;
    have_robot_position_ = true;
  }

  void FinalStopCallback(const std_msgs::Int8::ConstPtr& message) {
    final_stop_level_ = std::clamp<int>(message->data, 0, 2);
    final_stop_receipt_time_ = ros::Time::now();
  }

  void ExternalPowerCallback(const std_msgs::Float64::ConstPtr& message) {
    if (Finite(message->data)) external_power_w_ = std::max(0.0, message->data);
  }

  void PlanRepairFeasibleCallback(const std_msgs::Bool::ConstPtr& message) {
    plan_repair_feasible_ = message->data;
  }

  bool UpdateAtCharger(const ros::Time& now) {
    if (!have_robot_position_ || !FinitePose(charger_pose_) || now.isZero() ||
        robot_position_source_stamp_.isZero() ||
        robot_position_receipt_time_.isZero() ||
        robot_position_frame_id_.empty() ||
        robot_position_frame_id_ != charger_pose_.header.frame_id) {
      at_charger_latched_ = false;
      return false;
    }
    const double source_age_s = (now - robot_position_source_stamp_).toSec();
    const double receipt_age_s = (now - robot_position_receipt_time_).toSec();
    if (!Finite(source_age_s) || !Finite(receipt_age_s) ||
        source_age_s < -docking_future_stamp_tolerance_s_ ||
        receipt_age_s < -docking_future_stamp_tolerance_s_ ||
        source_age_s > docking_state_timeout_s_ ||
        receipt_age_s > docking_state_timeout_s_) {
      at_charger_latched_ = false;
      return false;
    }
    const double distance =
        charger_use_3d_distance_
            ? Distance3d(robot_position_, charger_pose_.pose.position)
            : DistancePlanar(robot_position_, charger_pose_.pose.position);
    const double entry_radius =
        std::max(0.0, docking_radius_m_ -
                          std::min(docking_entry_margin_m_, docking_radius_m_));
    const double exit_radius =
        docking_radius_m_ + docking_exit_hysteresis_m_;
    if (at_charger_latched_) {
      if (!Finite(distance) || distance > exit_radius) {
        at_charger_latched_ = false;
      }
    } else if (Finite(distance) && distance <= entry_radius) {
      at_charger_latched_ = true;
    }
    return at_charger_latched_;
  }

  bool FreshFinalStop(const ros::Time& now) const {
    if (final_stop_level_ < 2 || now.isZero() ||
        final_stop_receipt_time_.isZero()) {
      return false;
    }
    const double age_s = (now - final_stop_receipt_time_).toSec();
    return Finite(age_s) && age_s >= 0.0 && age_s <= final_stop_timeout_s_;
  }

  bool UpdateDockingSettled(const ros::Time& now,
                            const RuntimeState& runtime,
                            bool runtime_stale,
                            bool at_charger) {
    const double executed_linear_speed_mps = std::sqrt(
        runtime.body_linear_x_mps * runtime.body_linear_x_mps +
        runtime.body_linear_y_mps * runtime.body_linear_y_mps +
        runtime.body_linear_z_mps * runtime.body_linear_z_mps);
    const bool executed_motion_stopped =
        !runtime_stale && Finite(executed_linear_speed_mps) &&
        Finite(runtime.yaw_rate_radps) &&
        executed_linear_speed_mps <= docking_max_linear_speed_mps_ &&
        std::abs(runtime.yaw_rate_radps) <=
            docking_max_angular_speed_radps_;
    const EnergyMissionMode mode = mission_manager_->mode();
    const bool docking_mode = mode == EnergyMissionMode::DOCKING ||
                              mode == EnergyMissionMode::CHARGING ||
                              mode == EnergyMissionMode::CRITICAL_STOP;
    const bool stopped_now = docking_mode && at_charger &&
                             FreshFinalStop(now) && executed_motion_stopped;
    if (stopped_now) {
      if (docking_stopped_since_.isZero() || now.isZero() ||
          (now - docking_stopped_since_).toSec() < 0.0) {
        docking_stopped_since_ = now;
      }
    } else {
      if (docking_mode && !docking_stopped_since_.isZero()) {
        ROS_WARN_STREAM_THROTTLE(
            0.25, "[" << robot_id_
                       << "] docking settle reset: mode=" << toString(mode)
                       << " at_charger=" << at_charger
                       << " final_stop=" << final_stop_level_
                       << " final_stop_fresh=" << FreshFinalStop(now)
                       << " linear_speed=" << executed_linear_speed_mps
                       << " yaw_rate=" << runtime.yaw_rate_radps
                       << " runtime_stale=" << runtime_stale);
      }
      docking_stopped_since_ = ros::Time();
    }
    if (docking_mode) {
      ROS_INFO_STREAM_THROTTLE(
          1.0, "[" << robot_id_ << "] docking charge gate: at_charger="
                    << at_charger << " final_stop=" << final_stop_level_
                    << " final_stop_fresh=" << FreshFinalStop(now)
                    << " linear_speed=" << executed_linear_speed_mps
                    << " yaw_rate=" << runtime.yaw_rate_radps
                    << " runtime_stale=" << runtime_stale
                    << " settled_s="
                    << NonnegativeElapsed(now, docking_stopped_since_));
    }
    return stopped_now &&
           (docking_settle_duration_s_ <= 0.0 ||
            (!now.isZero() && !docking_stopped_since_.isZero() &&
             NonnegativeElapsed(now, docking_stopped_since_) >=
                 docking_settle_duration_s_));
  }

  double TaperedChargeCurrent(double soc) const {
    if (charger_taper_start_soc_ >= charger_target_soc_ ||
        soc <= charger_taper_start_soc_) {
      return charger_maximum_current_a_;
    }
    const double fraction = std::clamp(
        (charger_target_soc_ - soc) /
            (charger_target_soc_ - charger_taper_start_soc_),
        0.0, 1.0);
    return charger_maximum_current_a_ * fraction;
  }

  bool RouteAcquisitionHoldActive() const {
    return return_route_safety_state_ ==
               ReturnRouteSafetyState::ACQUISITION_TIMEOUT_HOLD ||
           return_route_safety_state_ ==
               ReturnRouteSafetyState::LOST_ROUTE_HOLD;
  }

  bool ReturnRouteUnavailable() const {
    return return_route_safety_state_ == ReturnRouteSafetyState::ACQUIRING ||
           RouteAcquisitionHoldActive();
  }

  void UpdateReturnRouteSafetyState(const ros::Time& now) {
    const ReturnRouteSafetyState previous_state = return_route_safety_state_;
    if (previous_actions_.mode !=
        EnergyMissionMode::RETURNING_TO_CHARGER) {
      return_route_safety_state_ = ReturnRouteSafetyState::INACTIVE;
      return_route_seen_valid_ = false;
      return_route_acquisition_started_ = ros::Time();
    } else if (route_valid_) {
      return_route_safety_state_ = ReturnRouteSafetyState::READY;
      return_route_seen_valid_ = true;
      return_route_acquisition_started_ = ros::Time();
    } else if (return_route_seen_valid_) {
      // Once a connected route has been used in this return cycle, losing it
      // is not a new acquisition: stop immediately and rebuild the graph.
      return_route_safety_state_ = ReturnRouteSafetyState::LOST_ROUTE_HOLD;
    } else {
      if (return_route_acquisition_started_.isZero() || now.isZero() ||
          (!return_route_acquisition_started_.isZero() &&
           (now - return_route_acquisition_started_).toSec() < 0.0)) {
        return_route_acquisition_started_ = now;
      }
      const double elapsed_s =
          now.isZero() || return_route_acquisition_started_.isZero()
              ? 0.0
              : (now - return_route_acquisition_started_).toSec();
      return_route_safety_state_ =
          Finite(elapsed_s) &&
                  elapsed_s >= return_route_acquisition_grace_s_
              ? ReturnRouteSafetyState::ACQUISITION_TIMEOUT_HOLD
              : ReturnRouteSafetyState::ACQUIRING;
    }

    if (return_route_safety_state_ != previous_state) {
      const bool holding = RouteAcquisitionHoldActive();
      ROS_WARN_STREAM("[" << robot_id_ << "] return-route safety state "
                           << ReturnRouteSafetyStateName(previous_state)
                           << " -> "
                           << ReturnRouteSafetyStateName(
                                  return_route_safety_state_)
                           << "; route_valid=" << route_valid_
                           << "; stop_level=" << (holding ? 2 : 0)
                           << "; registered-scan gate="
                           << (ReturnRouteUnavailable() ? "open" : "closed"));
    }
  }

  std::string ReturnRouteSafetyDiagnostic(const ros::Time& now) const {
    switch (return_route_safety_state_) {
      case ReturnRouteSafetyState::ACQUIRING: {
        const double elapsed_s =
            now.isZero() || return_route_acquisition_started_.isZero()
                ? 0.0
                : std::max(
                      0.0,
                      (now - return_route_acquisition_started_).toSec());
        const double remaining_s =
            std::max(0.0, return_route_acquisition_grace_s_ - elapsed_s);
        return "RETURN_ROUTE_ACQUISITION_PENDING: return is active, no new "
               "exploration waypoint is accepted, TARE scan gate is open; "
               "fail-closed hold in " +
               std::to_string(remaining_s) + " s unless a fresh connected "
               "graph route appears";
      }
      case ReturnRouteSafetyState::ACQUISITION_TIMEOUT_HOLD:
        return "RETURN_ROUTE_ACQUISITION_TIMEOUT_HOLD: stop level 2; TARE "
               "scan gate remains open for graph reacquisition";
      case ReturnRouteSafetyState::LOST_ROUTE_HOLD:
        return "RETURN_ROUTE_LOST_HOLD: previously valid route was lost; "
               "stop level 2 and TARE scan gate open until recovery";
      case ReturnRouteSafetyState::READY:
      case ReturnRouteSafetyState::INACTIVE:
        return std::string();
    }
    return std::string();
  }

  void TimerCallback(const ros::TimerEvent&) {
    const ros::Time now = ros::Time::now();
    const double now_s = now.toSec();
    if (!SelectRuntimeMode(now_s)) {
      ROS_INFO_THROTTLE(5.0,
                        "Waiting for a safe energy runtime state provider");
      PublishPendingRuntimeState(now);
      return;
    }

    if (!time_initialized_) {
      previous_update_time_s_ = now_s;
      time_initialized_ = true;
      PublishChargerPose();
      return;
    }
    const double dt_s = now_s - previous_update_time_s_;
    previous_update_time_s_ = now_s;
    if (!Finite(dt_s) || dt_s <= 0.0 || dt_s > max_integration_dt_s_) {
      if (dt_s < 0.0 || dt_s > max_integration_dt_s_) {
        power_model_->resetTemporalState();
        battery_model_->onSimulationTimeReset();
        runtime_state_fail_safe_stop_ = true;
        runtime_state_stale_started_ = now;
        docking_stopped_since_ = ros::Time();
        at_charger_latched_ = false;
        if (mission_manager_->mode() ==
            EnergyMissionMode::RESUMING_EXPLORATION) {
          // A plan observed before a clock discontinuity cannot release a
          // post-charge hold in the new epoch. Registered scans remain open,
          // so unchanged TARE can immediately produce another plan.
          ArmResumePlanBarrier(now, "simulation time reset/jump");
        }
        ROS_WARN_STREAM_THROTTLE(
            2.0, "[" << robot_id_
                       << "] simulation time reset/jump; integration step "
                          "discarded (dt="
                       << dt_s << " s)");
      }
      return;
    }

    RuntimeState runtime = runtime_provider_->state();
    const bool runtime_stale =
        !runtime.valid || !Finite(runtime.stamp_s) ||
        now_s - runtime.stamp_s < -0.1 ||
        now_s - runtime.stamp_s > runtime_state_timeout_s_;
    if (runtime_stale) {
      if (runtime_state_stale_started_.isZero() || now.isZero() ||
          (now - runtime_state_stale_started_).toSec() < 0.0) {
        runtime_state_stale_started_ = now;
      }
      const double stale_elapsed_s =
          NonnegativeElapsed(now, runtime_state_stale_started_);
      runtime_state_fail_safe_stop_ =
          runtime_state_fail_safe_stop_ ||
          stale_elapsed_s >= runtime_state_stale_stop_grace_s_;
      ROS_WARN_STREAM_THROTTLE(
          2.0, "[" << robot_id_
                     << "] runtime state stale; applying auxiliary/external "
                        "load only; fail-safe stop="
                  << runtime_state_fail_safe_stop_);
    } else {
      runtime_state_stale_started_ = ros::Time();
      runtime_state_fail_safe_stop_ = false;
    }

    PowerModelBreakdown power;
    if (runtime_stale) {
      // Do not inject a fake COM height into the temporal model: doing so can
      // create a grade-power spike when valid state returns. The first fresh
      // sample after reset initializes the filters without dynamic power.
      power_model_->resetTemporalState();
      power = NonLocomotionPower();
    } else {
      ScoutPowerState power_state;
      power_state.com_velocity_mps =
          {runtime.body_linear_x_mps, runtime.body_linear_y_mps,
           runtime.body_linear_z_mps};
      power_state.yaw_rate_radps = runtime.yaw_rate_radps;
      power_state.com_world_z_m = runtime.com_world_z_m;
      power_state.left_tread_speed_mps = runtime.left_tread_speed_mps;
      power_state.right_tread_speed_mps = runtime.right_tread_speed_mps;
      power_state.mass_kg = runtime.mass_kg;
      power_state.yaw_inertia_kg_m2 = runtime.yaw_inertia_kg_m2;
      power_state.com_offset_x_m = runtime.com_offset_x_m;
      power_state.com_offset_y_m = runtime.com_offset_y_m;
      power_state.external_power_w = external_power_w_;
      power = power_model_->update(power_state, dt_s);
    }

    const bool at_charger = UpdateAtCharger(now);
    const bool controller_stopped =
        UpdateDockingSettled(now, runtime, runtime_stale, at_charger);
    BatteryModelState battery;
    const bool physically_charging =
        previous_actions_.charging_should_be_enabled && charging_allowed_ &&
        at_charger && controller_stopped;
    if (physically_charging) {
      ChargingRequest request;
      request.charger_input_power_w = charger_input_power_w_;
      request.auxiliary_power_w = auxiliary_while_charging_w_ +
                                  power.external_power_w;
      request.maximum_charge_current_a =
          TaperedChargeCurrent(battery_model_->state().soc);
      request.charge_efficiency = charger_charge_efficiency_;
      request.target_soc = charger_target_soc_;
      battery = battery_model_->updateCharging(request, dt_s);
    } else {
      battery = battery_model_->updatePower(power.total_power_w, dt_s);
    }

    const PathEnergyEstimate active_prediction =
        have_active_path_ ? Predict(active_path_) : PathEnergyEstimate{};
    const PathEnergyEstimate return_prediction =
        route_valid_ ? Predict(return_route_) : PathEnergyEstimate{};
    const double reserve_to_charger_wh =
        route_valid_
            ? return_prediction.total_energy_wh + fixed_margin_wh_ +
                  uncertainty_multiplier_ * return_prediction.uncertainty_wh
            : 0.0;

    ReturnFeasibilityInput feasibility_input;
    feasibility_input.remaining_energy_wh = battery.remaining_energy_wh;
    feasibility_input.energy_current_to_task_wh =
        active_prediction.total_energy_wh;
    feasibility_input.energy_task_execution_wh =
        next_task_execution_energy_wh_;
    // Phase 1 has a planner-produced current->task TARE path and a
    // graph-connected current->charger route, but no exposed TARE API for a
    // direct task->charger query. Use the conservative, executable fallback
    // task->current (reverse active path) + current->charger. This avoids the
    // unsafe underestimate of treating current->charger as task->charger.
    feasibility_input.energy_task_to_charger_wh =
        active_prediction.total_energy_wh +
        return_prediction.total_energy_wh;
    feasibility_input.fixed_margin_wh = fixed_margin_wh_;
    feasibility_input.uncertainty_wh =
        2.0 * active_prediction.uncertainty_wh +
        return_prediction.uncertainty_wh;
    feasibility_input.uncertainty_multiplier = uncertainty_multiplier_;
    const bool task_route_frames_compatible =
        have_active_path_ && route_valid_ &&
        FrameMatchesExpected(active_path_.header.frame_id,
                             expected_navigation_frame_) &&
        FrameMatchesExpected(return_route_.header.frame_id,
                             expected_navigation_frame_) &&
        FrameMatchesExpected(charger_pose_.header.frame_id,
                             expected_navigation_frame_);
    feasibility_input.charger_available = task_route_frames_compatible;
    const ReturnFeasibilityResult feasibility =
        evaluateReturnFeasibility(feasibility_input);

    // Even without a charger graph, a lower bound can prove that the active
    // task is infeasible: the unknown graph leg is non-negative, while the
    // task-to-current reverse leg and all configured margins are known.  This
    // is deliberately sufficient, not necessary, and cannot understate a
    // decision by inventing a zero-cost charger route.
    const double route_independent_required_wh =
        2.0 * active_prediction.total_energy_wh +
        next_task_execution_energy_wh_ + fixed_margin_wh_ +
        uncertainty_multiplier_ *
            (2.0 * active_prediction.uncertainty_wh);
    const bool path_proven_infeasible_without_route =
        have_active_path_ && !route_valid_ &&
        Finite(route_independent_required_wh) &&
        battery.remaining_energy_wh < route_independent_required_wh;

    EnergyMissionInput mission_input;
    mission_input.soc = battery.soc;
    mission_input.warning = battery.warning;
    mission_input.critical = battery.cutoff;
    mission_input.battery_empty = battery.soc <= 0.0;
    const bool path_conditioned_pre_recharge =
        task_route_frames_compatible && feasibility.valid &&
        feasibility.return_required;
    // Warning voltage requests a controlled return, not an immediate stop.
    // With no route, the explicit ACQUIRING state allows a bounded grace
    // period for official TARE to publish a stable graph; timeout then applies
    // stop level 2. Critical/cutoff behavior remains immediately fail-closed.
    const bool automatic_pre_recharge =
        path_conditioned_pre_recharge || battery.warning ||
        path_proven_infeasible_without_route;
    mission_input.return_requested = explicit_return_requested_ ||
                                     automatic_pre_recharge;
    mission_input.requested_charger_id = charger_id_;
    mission_input.task_feasibility_known =
        task_route_frames_compatible && feasibility.valid;
    mission_input.active_task_feasible = feasibility.feasible;
    mission_input.plan_repair_feasible = plan_repair_feasible_;
    mission_input.at_charger = at_charger;
    mission_input.controller_stopped = controller_stopped;
    mission_input.charging_available = charging_allowed_;
    mission_input.resume_plan_ready =
        mission_manager_->mode() ==
            EnergyMissionMode::RESUMING_EXPLORATION &&
        FreshResumePlanReady();
    mission_input.clear_critical_stop = clear_critical_stop_once_;
    clear_critical_stop_once_ = false;
    previous_actions_ = mission_manager_->update(mission_input);
    UpdateReturnRouteSafetyState(now);
    if (previous_actions_.transitioned &&
        previous_actions_.mode ==
            EnergyMissionMode::RESUMING_EXPLORATION) {
      explicit_return_requested_ = false;
      ArmResumePlanBarrier(now, "entered RESUMING_EXPLORATION");
    }
    if (previous_actions_.transitioned) {
      ROS_INFO_STREAM("[" << robot_id_ << "] energy mission "
                           << toString(previous_actions_.previous_mode)
                           << " -> " << toString(previous_actions_.mode)
                           << "; map/keypose/coverage state preserved="
                           << previous_actions_.preserve_map_state);
      if (previous_actions_.mode ==
          EnergyMissionMode::RETURNING_TO_CHARGER) {
        const double required_wh = std::max(
            0.0, charger_target_soc_ * battery_config_.capacity_ah *
                         battery_config_.nominal_voltage_v -
                     battery.remaining_energy_wh);
        const double effective_charge_power_w = std::max(
            1.0e-6, charger_input_power_w_ * charger_charge_efficiency_ -
                        auxiliary_while_charging_w_);
        const double physical_estimate_s =
            3600.0 * required_wh / effective_charge_power_w;
        const double planning_estimate_s =
            fixed_recharge_planning_duration_s_ > 0.0
                ? fixed_recharge_planning_duration_s_
                : physical_estimate_s;
        ROS_INFO_STREAM("[" << robot_id_
                             << "] recharge planning duration="
                             << planning_estimate_s
                             << " s (physical energy estimate="
                             << physical_estimate_s
                             << " s; battery SOC is always physically integrated)");
      }
    }

    const bool path_feasible = task_route_frames_compatible &&
                               feasibility.valid && feasibility.feasible;
    const std::string return_route_safety_diagnostic =
        ReturnRouteSafetyDiagnostic(now);
    const std::string runtime_state_diagnostic =
        runtime_stale
            ? runtime_state_fail_safe_stop_
                  ? "RUNTIME_STATE_STALE_HOLD: executed state is stale or "
                    "invalid; auxiliary/external load only and battery stop "
                    "level 2 until fresh state recovers"
                  : "RUNTIME_STATE_STALE_GRACE: executed state is stale or "
                    "invalid; auxiliary/external load only during bounded "
                    "grace"
            : std::string();
    const std::string resume_plan_diagnostic =
        previous_actions_.mode ==
                    EnergyMissionMode::RESUMING_EXPLORATION &&
                !FreshResumePlanReady()
            ? "RESUME_PLAN_PENDING_HOLD: stop level 2; TARE registered-scan "
              "gate open; waiting for a framed valid global_path_full received "
              "after the RESUMING_EXPLORATION transition"
            : std::string();
    const std::string prediction_status =
        !runtime_state_diagnostic.empty()
            ? runtime_state_diagnostic
        : !return_route_safety_diagnostic.empty()
            ? return_route_safety_diagnostic
        : !resume_plan_diagnostic.empty()
            ? resume_plan_diagnostic
        : !have_active_path_
            ? "waiting for a framed TARE active path with at least two poses"
        : !route_valid_ ? "charger is not connected to current TARE keypose graph"
        : !task_route_frames_compatible
            ? "active TARE path and charger route frames do not match"
        : path_feasible ? "active task and charger return are energy-feasible"
                        : "pre-recharge requested by path-conditioned reserve";
    reserve_to_charger_wh_ = reserve_to_charger_wh;
    last_active_prediction_ = active_prediction;
    last_feasibility_ = feasibility;
    PublishOutputs(now, power, battery, active_prediction, path_feasible,
                   prediction_status);
    PublishChargerPose();
  }

  void PublishOutputs(const ros::Time& stamp,
                      const PowerModelBreakdown& power,
                      const BatteryModelState& battery,
                      const PathEnergyEstimate& prediction,
                      bool return_feasible,
                      const std::string& prediction_status) {
    sensor_msgs::BatteryState battery_message;
    battery_message.header.stamp = stamp;
    battery_message.header.frame_id = robot_id_ + "/base_link";
    battery_message.voltage = battery.terminal_voltage_v;
    // sensor_msgs/BatteryState uses negative current while discharging.
    battery_message.current = -battery.battery_current_a;
    battery_message.charge = battery.remaining_charge_ah;
    battery_message.capacity = battery_config_.capacity_ah;
    battery_message.design_capacity = battery_config_.capacity_ah;
    battery_message.percentage = battery.soc;
    battery_message.power_supply_health =
        sensor_msgs::BatteryState::POWER_SUPPLY_HEALTH_GOOD;
    battery_message.power_supply_technology =
        sensor_msgs::BatteryState::POWER_SUPPLY_TECHNOLOGY_LION;
    battery_message.present = true;
    battery_message.location = robot_id_;
    if (battery.charging) {
      battery_message.power_supply_status =
          sensor_msgs::BatteryState::POWER_SUPPLY_STATUS_CHARGING;
    } else if (chargeTargetReached(battery.soc, charger_target_soc_)) {
      battery_message.power_supply_status =
          sensor_msgs::BatteryState::POWER_SUPPLY_STATUS_FULL;
    } else {
      battery_message.power_supply_status =
          sensor_msgs::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
    }
    if (num_cells_ > 0) {
      battery_message.cell_voltage.assign(
          static_cast<std::size_t>(num_cells_),
          battery.terminal_voltage_v / static_cast<double>(num_cells_));
    }
    battery_publisher_.publish(battery_message);

    std_msgs::Float64 remaining;
    remaining.data = battery.remaining_energy_wh;
    remaining_energy_publisher_.publish(remaining);
    // CTU gazebo_ros_battery-compatible state-topic alias. The default
    // backend remains this Tremblay integrator, not CTU's linear backend.
    charge_level_publisher_.publish(remaining);

    hexplore_energy::PowerBreakdown power_message;
    power_message.header.stamp = stamp;
    power_message.auxiliary_power_w = power.auxiliary_power_w;
    power_message.rolling_power_w = power.rolling_power_w;
    power_message.turning_power_w = power.turning_power_w;
    power_message.kinetic_power_w = power.kinetic_power_w;
    power_message.grade_power_w = power.grade_power_w;
    power_message.external_power_w = power.external_power_w;
    power_message.total_power_w = power.total_power_w;
    power_message.battery_voltage_v = battery.terminal_voltage_v;
    power_message.battery_current_a = battery.battery_current_a;
    power_message.remaining_charge_ah = battery.remaining_charge_ah;
    power_message.remaining_energy_wh = battery.remaining_energy_wh;
    power_message.soc = battery.soc;
    power_message.left_tread_speed_mps = power.left_tread_speed_mps;
    power_message.right_tread_speed_mps = power.right_tread_speed_mps;
    power_message.yaw_rate_radps = power.yaw_rate_radps;
    power_message.runtime_mode = runtime_selected_
                                     ? RuntimeModeName(selected_runtime_mode_)
                                     : "pending";
    power_message.terrain_profile = active_terrain_profile_;
    power_message.warning = battery.warning;
    power_message.cutoff = battery.cutoff;
    power_message.power_limited = battery.power_limited;
    power_publisher_.publish(power_message);

    std_msgs::Bool warning;
    warning.data = battery.warning;
    warning_publisher_.publish(warning);
    std_msgs::Bool cutoff;
    cutoff.data = battery.cutoff;
    cutoff_publisher_.publish(cutoff);
    const bool return_route_unavailable = ReturnRouteUnavailable();
    const bool return_route_hold = RouteAcquisitionHoldActive();
    std_msgs::Int8 stop;
    // A previously valid route is held immediately on loss. Initial graph
    // acquisition gets only the configured bounded grace period; it then uses
    // the same fail-closed hold until the route is recovered.
    stop.data = std::max<std::int8_t>(
        std::max<std::int8_t>(
            previous_actions_.battery_stop_request,
            return_route_hold ? static_cast<std::int8_t>(2)
                              : static_cast<std::int8_t>(0)),
        runtime_state_fail_safe_stop_ ? static_cast<std::int8_t>(2)
                                      : static_cast<std::int8_t>(0));
    stop_publisher_.publish(stop);
    std_msgs::Bool return_active;
    return_active.data =
        previous_actions_.mode ==
        EnergyMissionMode::RETURNING_TO_CHARGER;
    return_active_publisher_.publish(return_active);
    std_msgs::Bool exploration_suspended;
    // Re-open only the registered-scan input while acquiring/recovering a
    // return route or while obtaining the mandatory post-charge plan. During
    // resume the manager keeps battery_stop_request at level 2, so a raw TARE
    // waypoint may be refreshed but cannot physically move the controller.
    const bool resume_plan_acquisition =
        previous_actions_.mode ==
        EnergyMissionMode::RESUMING_EXPLORATION;
    exploration_suspended.data =
        !previous_actions_.accept_new_exploration_targets &&
        !return_route_unavailable && !resume_plan_acquisition;
    exploration_suspended_publisher_.publish(exploration_suspended);

    hexplore_energy::PathEnergyPrediction prediction_message;
    prediction_message.header.stamp = stamp;
    prediction_message.header.frame_id =
        have_active_path_ ? active_path_.header.frame_id
                          : expected_navigation_frame_;
    prediction_message.robot_id = robot_id_;
    FillPrediction(prediction, &prediction_message);
    prediction_message.return_feasible = return_feasible;
    prediction_message.valid = have_active_path_;
    prediction_message.status_message = prediction_status;
    prediction_publisher_.publish(prediction_message);

    hexplore_energy::EnergyState energy;
    energy.header.stamp = stamp;
    energy.robot_id = robot_id_;
    energy.soc = battery.soc;
    energy.terminal_voltage_v = battery.terminal_voltage_v;
    energy.remaining_energy_wh = battery.remaining_energy_wh;
    energy.reserve_to_nearest_charger_wh = reserve_to_charger_wh_;
    energy.active_path_energy_wh = prediction.total_energy_wh;
    energy.predicted_end_soc = prediction.predicted_end_soc;
    energy.return_required = previous_actions_.return_required ||
                             explicit_return_requested_ ||
                             (route_valid_ && have_active_path_ &&
                              last_feasibility_.valid &&
                              last_feasibility_.status ==
                                  ReturnFeasibilityStatus::INFEASIBLE &&
                              last_feasibility_.return_required);
    energy.charging = battery.charging;
    energy.critical = battery.cutoff;
    energy.active_charger_id = charger_id_;
    energy.mission_mode = MissionModeValue(previous_actions_.mode);
    energy.mission_mode_name = toString(previous_actions_.mode);
    energy.map_state_preserved = mission_manager_->mapStatePreserved();
    // The integration never clears or restarts TARE, but this node does not
    // snapshot all upstream coverage/viewpoint/map containers. Keep that
    // distinction machine-readable instead of presenting the contract as a
    // measured end-to-end verification.
    energy.map_state_preservation_verified = false;
    energy.accept_new_exploration_targets =
        previous_actions_.accept_new_exploration_targets;
    // Keep fleet repair requests observable for the whole return/critical
    // phase instead of exposing a one-cycle transition pulse that a central
    // allocator could miss.
    const bool repair_request_active =
        previous_actions_.mode == EnergyMissionMode::RETURNING_TO_CHARGER ||
        previous_actions_.mode == EnergyMissionMode::CRITICAL_STOP;
    energy.release_unfinished_tasks = repair_request_active;
    energy.request_plan_repair =
        repair_request_active && plan_repair_feasible_;
    energy.request_full_reallocation =
        repair_request_active && !plan_repair_feasible_;

    const auto& assignment = assignment_ledger_->assignment();
    energy.assignment_initialized = assignment.initialized;
    energy.assignment_generation = assignment.generation;
    energy.unfinished_cell_ids = assignment.unfinished.cell_ids;
    energy.unfinished_viewpoint_ids = assignment.unfinished.viewpoint_ids;
    energy.unfinished_task_ids = assignment.unfinished.task_ids;
    const auto& acknowledgement = assignment_ledger_->lastAcknowledgement();
    energy.last_relay_ack_valid = acknowledgement.valid;
    energy.last_relay_target_robot_id = acknowledgement.target_robot_id;
    energy.last_relay_source_generation =
        acknowledgement.source_generation;
    energy.last_relay_resulting_generation =
        acknowledgement.resulting_generation;
    energy.last_relay_cell_ids = acknowledgement.relayed.cell_ids;
    energy.last_relay_viewpoint_ids = acknowledgement.relayed.viewpoint_ids;
    energy.last_relay_task_ids = acknowledgement.relayed.task_ids;
    energy_state_publisher_.publish(energy);
  }

  static void FillPrediction(
      const PathEnergyEstimate& source,
      hexplore_energy::PathEnergyPrediction* target) {
    target->distance_m = source.distance_m;
    target->total_abs_turn_rad = source.total_abs_turn_rad;
    target->ascent_m = source.ascent_m;
    target->descent_m = source.descent_m;
    target->estimated_duration_s = source.estimated_duration_s;
    target->rolling_energy_wh = source.rolling_energy_wh;
    target->turning_energy_wh = source.turning_energy_wh;
    target->grade_energy_wh = source.grade_energy_wh;
    target->auxiliary_energy_wh = source.auxiliary_energy_wh;
    target->total_energy_wh = source.total_energy_wh;
    target->uncertainty_wh = source.uncertainty_wh;
    target->predicted_end_soc = source.predicted_end_soc;
  }

  void PublishChargerPose() {
    charger_pose_.header.stamp = ros::Time::now();
    charger_pose_publisher_.publish(charger_pose_);
  }

  bool SetExplorationAssignmentCallback(
      SetExplorationAssignment::Request& request,
      SetExplorationAssignment::Response& response) {
    ExplorationTaskIds unfinished;
    unfinished.cell_ids = request.unfinished_cell_ids;
    unfinished.viewpoint_ids = request.unfinished_viewpoint_ids;
    unfinished.task_ids = request.unfinished_task_ids;
    const auto result = assignment_ledger_->setAssignment(
        request.assignment_generation, std::move(unfinished));
    response.accepted = result.accepted;
    response.changed = result.changed;
    response.active_assignment_generation = result.assignment.generation;
    response.active_unfinished_cell_ids =
        result.assignment.unfinished.cell_ids;
    response.active_unfinished_viewpoint_ids =
        result.assignment.unfinished.viewpoint_ids;
    response.active_unfinished_task_ids =
        result.assignment.unfinished.task_ids;
    response.message = result.message;
    return true;
  }

  bool AcknowledgeTaskRelayCallback(
      AcknowledgeTaskRelay::Request& request,
      AcknowledgeTaskRelay::Response& response) {
    ExplorationTaskIds relayed;
    relayed.cell_ids = request.relayed_cell_ids;
    relayed.viewpoint_ids = request.relayed_viewpoint_ids;
    relayed.task_ids = request.relayed_task_ids;
    const EnergyMissionMode mode = mission_manager_->mode();
    const bool repair_active =
        mode == EnergyMissionMode::RETURNING_TO_CHARGER ||
        mode == EnergyMissionMode::CRITICAL_STOP;
    const auto result = assignment_ledger_->acknowledgeRelay(
        request.source_assignment_generation, request.target_robot_id,
        std::move(relayed), repair_active);
    response.accepted = result.accepted;
    response.resulting_assignment_generation = result.assignment.generation;
    response.remaining_cell_ids = result.assignment.unfinished.cell_ids;
    response.remaining_viewpoint_ids =
        result.assignment.unfinished.viewpoint_ids;
    response.remaining_task_ids = result.assignment.unfinished.task_ids;
    response.message = result.message;
    return true;
  }

  bool ResetBatteryCallback(ResetBattery::Request& request,
                            ResetBattery::Response& response) {
    const double soc = request.use_configured_initial_soc
                           ? battery_config_.initial_soc
                           : request.requested_soc;
    response.success = battery_model_->setSoc(soc);
    response.applied_soc = battery_model_->state().soc;
    response.message = response.success
                           ? "battery reset; TARE map and coverage retained"
                           : "SOC must be finite and within [0,1]";
    if (response.success) clear_critical_stop_once_ = true;
    return true;
  }

  bool SetBatterySocCallback(SetBatterySoc::Request& request,
                             SetBatterySoc::Response& response) {
    response.success = battery_model_->setSoc(request.soc);
    response.applied_soc = battery_model_->state().soc;
    response.message = response.success
                           ? "SOC applied without resetting mission maps"
                           : "SOC must be finite and within [0,1]";
    if (response.success) clear_critical_stop_once_ = true;
    return true;
  }

  bool SetTerrainCallback(SetTerrainProfile::Request& request,
                          SetTerrainProfile::Response& response) {
    const auto found = terrain_profiles_.find(request.terrain_profile);
    if (found == terrain_profiles_.end()) {
      response.success = false;
      response.active_terrain_profile = active_terrain_profile_;
      response.message = "unknown or invalid configured terrain profile";
      return true;
    }
    response.success = power_model_->setTerrainProfile(found->second);
    if (response.success) {
      active_terrain_profile_ = request.terrain_profile;
      RebuildPredictor(active_terrain_profile_);
    }
    response.active_terrain_profile = active_terrain_profile_;
    response.message = response.success
                           ? "terrain profile switched atomically; SOC retained"
                           : "terrain profile validation failed";
    return true;
  }

  bool SetChargerCallback(SetCharger::Request& request,
                          SetCharger::Response& response) {
    const bool frame_ok = FrameMatchesExpected(
        request.pose.header.frame_id, expected_navigation_frame_);
    const bool id_ok = pose_reference_mode_ != "local_origin" ||
                       !request.charger_id.empty();
    const bool valid = FinitePose(request.pose) && frame_ok && id_ok &&
                       Finite(request.docking_radius_m) &&
                       request.docking_radius_m > 0.0 &&
                       Finite(request.maximum_charge_current_a) &&
                       request.maximum_charge_current_a > 0.0 &&
                       Finite(request.charge_efficiency) &&
                       request.charge_efficiency > 0.0 &&
                       request.charge_efficiency <= 1.0 &&
                       Finite(request.target_soc) &&
                       request.target_soc > 0.0 &&
                       request.target_soc <= 1.0 &&
                       Finite(request.taper_start_soc) &&
                       request.taper_start_soc >= 0.0 &&
                       request.taper_start_soc <= 1.0;
    if (!valid) {
      response.success = false;
      response.active_charger_id = charger_id_;
      response.message =
          "invalid charger ID, values, or frame; expected " +
          expected_navigation_frame_ +
          " exactly (local-origin charger IDs must be explicit)";
      return true;
    }
    // Validate and update the mission target before committing any charger
    // fields. A target below critical_recovery_soc would otherwise be accepted
    // by this service, stop physical charging early, and leave the mission
    // manager waiting forever for its previous higher target.
    if (!mission_manager_->setTargetSoc(request.target_soc)) {
      response.success = false;
      response.active_charger_id = charger_id_;
      response.message =
          "target SOC is below the configured critical recovery SOC";
      return true;
    }
    // A return route is bound to the charger pose that produced it. Clear it
    // before publishing the replacement charger so an immediate return
    // request cannot accidentally reuse a cached path to the old charger.
    route_valid_ = false;
    return_route_signal_valid_ = false;
    return_route_ = nav_msgs::Path{};
    return_route_seen_valid_ = false;
    return_route_acquisition_started_ = ros::Time();
    return_route_safety_state_ = ReturnRouteSafetyState::INACTIVE;
    reserve_to_charger_wh_ = 0.0;
    last_feasibility_ = ReturnFeasibilityResult{};
    docking_stopped_since_ = ros::Time();
    at_charger_latched_ = false;
    charger_id_ = request.charger_id.empty() ? "charger" : request.charger_id;
    charger_pose_ = request.pose;
    charger_pose_.header.frame_id = expected_navigation_frame_;
    docking_radius_m_ = request.docking_radius_m;
    charger_maximum_current_a_ = request.maximum_charge_current_a;
    charger_charge_efficiency_ = request.charge_efficiency;
    charger_target_soc_ = request.target_soc;
    charger_taper_start_soc_ = request.taper_start_soc;
    charger_input_power_w_ = charger_maximum_current_a_ *
                             battery_config_.nominal_voltage_v;
    mission_manager_->setActiveChargerId(charger_id_);
    response.success = true;
    response.active_charger_id = charger_id_;
    response.message =
        "charger updated; graph route must become valid before return";
    PublishChargerPose();
    return true;
  }

  bool EnableChargingCallback(EnableCharging::Request& request,
                              EnableCharging::Response& response) {
    if (!request.charger_id.empty() && request.charger_id != charger_id_) {
      response.success = false;
      response.charging_enabled = charging_allowed_;
      response.message = "requested charger is not this robot's assignment";
      return true;
    }
    charging_allowed_ = request.enable;
    response.success = true;
    response.charging_enabled = charging_allowed_;
    response.message = request.enable
                           ? "physical charging allowed when docked and stopped"
                           : "charging disabled; SOC was not reset";
    return true;
  }

  bool EstimatePathCallback(EstimatePathEnergy::Request& request,
                            EstimatePathEnergy::Response& response) {
    const std::string profile_name = request.terrain_profile.empty()
                                         ? active_terrain_profile_
                                         : request.terrain_profile;
    const auto found = terrain_profiles_.find(profile_name);
    if (found == terrain_profiles_.end()) {
      response.success = false;
      response.message = "unknown terrain profile";
      return true;
    }
    PathPredictionConfig config = prediction_config_;
    if (Finite(request.reference_speed_mps) &&
        request.reference_speed_mps > 0.0) {
      config.reference_speed_mps = request.reference_speed_mps;
    }
    if (Finite(request.reference_yaw_rate_radps) &&
        request.reference_yaw_rate_radps > 0.0) {
      config.reference_yaw_rate_radps = request.reference_yaw_rate_radps;
    }
    RobotEnergyProfile robot = path_predictor_->robotProfile();
    PathEnergyPredictor predictor(robot, found->second, config);
    BatteryEnergySnapshot snapshot;
    snapshot.remaining_energy_wh =
        request.current_remaining_energy_wh > 0.0
            ? request.current_remaining_energy_wh
            : battery_model_->state().remaining_energy_wh;
    snapshot.usable_capacity_wh = battery_config_.capacity_ah *
                                  battery_config_.nominal_voltage_v;
    snapshot.soc = Finite(request.current_soc)
                       ? std::clamp(request.current_soc, 0.0, 1.0)
                       : battery_model_->state().soc;
    const auto estimate = predictor.predict(ConvertPath(request.path), snapshot);
    response.prediction.header = request.path.header;
    response.prediction.robot_id = robot_id_;
    FillPrediction(estimate, &response.prediction);
    response.prediction.valid =
        ValidFramedPath(request.path, expected_navigation_frame_);
    response.prediction.return_feasible =
        estimate.total_energy_wh + estimate.uncertainty_wh <=
        snapshot.remaining_energy_wh;
    response.prediction.status_message =
        "phase-2 candidate hook: collision/traversability must be checked first";
    response.success = response.prediction.valid;
    response.message =
        response.success
            ? "path estimate computed"
            : "path and every pose must use the configured navigation frame "
                  "and contain a finite nonzero segment";
    return true;
  }

  bool RequestReturnCallback(RequestEnergyReturn::Request& request,
                             RequestEnergyReturn::Response& response) {
    if (!request.charger_id.empty() && request.charger_id != charger_id_) {
      response.accepted = false;
      response.mission_mode = MissionModeValue(mission_manager_->mode());
      response.mission_mode_name = toString(mission_manager_->mode());
      response.message = "charger is not assigned to this robot";
      return true;
    }
    if (!request.request &&
        mission_manager_->mode() != EnergyMissionMode::EXPLORING) {
      response.accepted = false;
      response.mission_mode = MissionModeValue(mission_manager_->mode());
      response.mission_mode_name = toString(mission_manager_->mode());
      response.message =
          "an in-progress recharge cycle is not cancelled implicitly";
      return true;
    }
    const bool connected_route_ready =
        route_valid_ &&
        ValidFramedPath(return_route_, expected_navigation_frame_) &&
        FrameMatchesExpected(charger_pose_.header.frame_id,
                             expected_navigation_frame_);
    if (request.request &&
        require_valid_return_route_for_explicit_request_ &&
        !connected_route_ready) {
      response.accepted = false;
      response.mission_mode = MissionModeValue(mission_manager_->mode());
      response.mission_mode_name = toString(mission_manager_->mode());
      response.message =
          "return rejected until a fresh, framed, connected TARE graph route "
          "is available";
      return true;
    }
    explicit_return_requested_ = request.request;
    response.accepted = true;
    response.mission_mode = MissionModeValue(mission_manager_->mode());
    response.mission_mode_name = toString(mission_manager_->mode());
    response.message = request.request
                           ? "return request accepted; waiting for a connected TARE graph route"
                           : "pending return request cleared";
    return true;
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  ScoutPowerModelConfig power_config_;
  BatteryModelConfig battery_config_;
  PathPredictionConfig prediction_config_;
  EnergyMissionManagerConfig mission_config_;
  std::map<std::string, TerrainPowerProfile> terrain_profiles_;
  std::unique_ptr<ScoutSkidSteerPowerModel> power_model_;
  std::unique_ptr<TremblayLiIonBatteryModel> battery_model_;
  std::unique_ptr<PathEnergyPredictor> path_predictor_;
  std::unique_ptr<EnergyMissionManager> mission_manager_;
  std::unique_ptr<ExplorationAssignmentLedger> assignment_ledger_;
  std::unique_ptr<GazeboDynamicsStateProvider> gazebo_provider_;
  std::unique_ptr<AedeKinematicStateProvider> aede_provider_;
  RuntimeStateProvider* runtime_provider_{nullptr};
  RuntimeMode configured_runtime_mode_{RuntimeMode::AUTO};
  RuntimeMode selected_runtime_mode_{RuntimeMode::AUTO};
  EnergyMissionActions previous_actions_;
  ReturnFeasibilityResult last_feasibility_;
  PathEnergyEstimate last_active_prediction_;

  ros::Publisher battery_publisher_;
  ros::Publisher remaining_energy_publisher_;
  ros::Publisher charge_level_publisher_;
  ros::Publisher power_publisher_;
  ros::Publisher energy_state_publisher_;
  ros::Publisher warning_publisher_;
  ros::Publisher cutoff_publisher_;
  ros::Publisher stop_publisher_;
  ros::Publisher prediction_publisher_;
  ros::Publisher return_active_publisher_;
  ros::Publisher exploration_suspended_publisher_;
  ros::Publisher charger_pose_publisher_;
  ros::Subscriber global_path_subscriber_;
  ros::Subscriber return_route_subscriber_;
  ros::Subscriber return_route_valid_subscriber_;
  ros::Subscriber odometry_subscriber_;
  ros::Subscriber final_stop_subscriber_;
  ros::Subscriber external_power_subscriber_;
  ros::Subscriber plan_repair_subscriber_;
  ros::ServiceServer reset_service_;
  ros::ServiceServer set_soc_service_;
  ros::ServiceServer terrain_service_;
  ros::ServiceServer charger_service_;
  ros::ServiceServer charging_service_;
  ros::ServiceServer estimate_service_;
  ros::ServiceServer return_service_;
  ros::ServiceServer assignment_service_;
  ros::ServiceServer relay_ack_service_;
  ros::Timer timer_;

  nav_msgs::Path active_path_;
  nav_msgs::Path return_route_;
  geometry_msgs::PoseStamped charger_pose_;
  geometry_msgs::Point robot_position_;
  ros::Time robot_position_source_stamp_;
  ros::Time robot_position_receipt_time_;
  ros::Time resume_transition_time_;
  ros::Time valid_global_path_received_at_;
  std::string robot_id_;
  std::string pose_reference_mode_{"global_known"};
  std::string expected_navigation_frame_{"map"};
  std::string active_terrain_profile_;
  std::string charger_id_;
  std::string robot_position_frame_id_;
  std::string odometry_topic_{"state_estimation"};
  double auto_detection_timeout_s_{2.0};
  double runtime_state_timeout_s_{1.0};
  double runtime_state_startup_grace_s_{2.0};
  double runtime_state_stale_stop_grace_s_{0.5};
  double update_rate_hz_{20.0};
  double max_integration_dt_s_{0.5};
  double startup_ros_time_s_{0.0};
  double previous_update_time_s_{0.0};
  double external_power_w_{0.0};
  double fixed_margin_wh_{5.0};
  double uncertainty_multiplier_{2.0};
  double next_task_execution_energy_wh_{0.0};
  double reserve_to_charger_wh_{0.0};
  double docking_radius_m_{0.75};
  double charger_maximum_current_a_{10.0};
  double charger_charge_efficiency_{0.9};
  double charger_target_soc_{0.95};
  double charger_taper_start_soc_{0.8};
  double charger_input_power_w_{240.0};
  double auxiliary_while_charging_w_{35.0};
  double fixed_recharge_planning_duration_s_{0.0};
  double docking_state_timeout_s_{1.0};
  double docking_future_stamp_tolerance_s_{0.1};
  double docking_max_linear_speed_mps_{0.05};
  double docking_max_angular_speed_radps_{0.05};
  double docking_settle_duration_s_{0.5};
  // stop_arbiter emits immediately on changes and a 1 Hz unchanged-value
  // heartbeat. Keep this strictly above that heartbeat period while still
  // failing closed promptly if the feedback publisher disappears.
  double final_stop_timeout_s_{1.5};
  double docking_entry_margin_m_{0.10};
  double docking_exit_hysteresis_m_{0.15};
  double return_route_acquisition_grace_s_{2.0};
  int final_stop_level_{0};
  int num_cells_{0};
  bool runtime_selected_{false};
  bool runtime_state_fail_safe_stop_{false};
  bool time_initialized_{false};
  bool have_active_path_{false};
  bool route_valid_{false};
  bool return_route_signal_valid_{false};
  bool have_robot_position_{false};
  bool explicit_return_requested_{false};
  bool charging_allowed_{false};
  bool charger_use_3d_distance_{false};
  bool clear_critical_stop_once_{false};
  bool plan_repair_feasible_{true};
  bool require_path_for_resume_{true};
  bool require_valid_return_route_for_explicit_request_{true};
  bool at_charger_latched_{false};
  std::uint64_t valid_global_path_generation_{0};
  std::uint64_t resume_path_generation_at_transition_{0};
  ros::Time return_route_acquisition_started_;
  ros::Time runtime_state_stale_started_;
  ros::Time docking_stopped_since_;
  ros::Time final_stop_receipt_time_;
  ReturnRouteSafetyState return_route_safety_state_{
      ReturnRouteSafetyState::INACTIVE};
  bool return_route_seen_valid_{false};
};

}  // namespace hexplore_energy

int main(int argc, char** argv) {
  ros::init(argc, argv, "energy_system");
  try {
    hexplore_energy::EnergySystemNode node;
    ros::spin();
  } catch (const std::exception& error) {
    ROS_FATAL_STREAM("Failed to initialize Scout energy system: "
                     << error.what());
    return 1;
  }
  return 0;
}
