#pragma once

#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>

namespace skid_rendezvous {
// Motion scheduling and experimental controls. Registration is asynchronous;
// these controls cannot suppress safety stops or change native matching.
struct ExperimentControls {
  bool gradient_guidance_enabled{true};
  bool active_observation_enabled{true};
  bool pre_overlap_guidance_only{false};
  bool stop_on_first_merged_map{true};
  // Opt-in two-phase experiment. Merge truth is supplied only by the existing
  // accepted-registration + validated actual joint-map evidence chain.
  bool gradient_only_premerge{false};
  // Explicit unbudgeted Campus experiment. Operational safety remains active;
  // only a verified joint map is a planned experiment completion condition.
  bool run_until_merged{false};
  std::string gradient_estimator{"gls"};
  std::string stationary_robot_id;
  double stationary_hold_until_s{0};
  double startup_hold_s{0};

  void validate() const {
    if ((gradient_estimator != "gls" && gradient_estimator != "grid") ||
        (!stationary_robot_id.empty() && stationary_robot_id != "robot1" &&
         stationary_robot_id != "robot2") ||
        !std::isfinite(stationary_hold_until_s) || stationary_hold_until_s < 0 ||
        !std::isfinite(startup_hold_s) || startup_hold_s < 0 ||
        (stationary_robot_id.empty() && stationary_hold_until_s != 0) ||
        (run_until_merged && (!gradient_only_premerge || !stop_on_first_merged_map)) ||
        (gradient_only_premerge && ((!run_until_merged && stop_on_first_merged_map) ||
          gradient_estimator != "grid" || !stationary_robot_id.empty())))
      throw std::invalid_argument("invalid experimental ablation/hold parameters");
  }
  bool hold(const std::string& robot, double now,
            std::optional<double> both_ready_at = 0.) const {
    return (startup_hold_s>0 && (!both_ready_at || now-*both_ready_at<startup_hold_s)) ||
      (robot == stationary_robot_id && now < stationary_hold_until_s);
  }
  bool guidanceAllowed(bool common_candidate_seen) const {
    return !gradient_only_premerge && gradient_guidance_enabled &&
      !(pre_overlap_guidance_only && common_candidate_seen);
  }
  bool gradientOnlyActive(bool verified_joint_map) const {
    return gradient_only_premerge && !verified_joint_map;
  }
  std::string explorationPhase(bool verified_joint_map) const {
    if (!gradient_only_premerge) return {};
    return verified_joint_map ? "POST_MERGE_LOCAL" : "PRE_MERGE_GRADIENT_ONLY";
  }
  bool observationOverrideAllowed() const {
    return active_observation_enabled && !gradient_only_premerge;
  }
  bool observationBudgetActive(bool verified_joint_map) const {
    return !run_until_merged && active_observation_enabled &&
      !(gradient_only_premerge && verified_joint_map);
  }
  bool mapWaitDeadlineReached(double now, double approval_at, bool joint_map_seen) const {
    return !run_until_merged && approval_at > 0 && !joint_map_seen && now-approval_at > 10.;
  }
  static bool registrationWait(const std::string& policy_mode) {
    return policy_mode == "WAIT_RESULT" || policy_mode == "WAIT_RELATION" || policy_mode == "WAIT_MAP";
  }
  std::string motionMode(const std::string& policy_mode) const {
    // Waiting for registration evidence never replaces a navigation goal or
    // commands a stop. The native policy still tracks all acceptance gates.
    if (registrationWait(policy_mode)) return "LOCAL_PLANNER";
    if (policy_mode == "COMPLETE" && !stop_on_first_merged_map) return "LOCAL_PLANNER";
    // Natural exploration continues with active observation OFF. Terminal and
    // safety decisions remain intact.
    if ((!active_observation_enabled || gradient_only_premerge) &&
        (policy_mode == "OBSERVE" || policy_mode == "REOBSERVE" ||
         policy_mode == "WAIT_NATIVE" || policy_mode == "CONTINUE_SEGMENT"))
      return "LOCAL_PLANNER";
    return policy_mode;
  }
};
}  // namespace skid_rendezvous
