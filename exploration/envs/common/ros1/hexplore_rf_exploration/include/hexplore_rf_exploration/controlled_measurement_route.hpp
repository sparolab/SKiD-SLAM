#pragma once

#include <Eigen/Core>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace hexplore_rf_exploration {

// Experimental measurement schedule, not a gradient/probe policy. All offsets
// are fixed in the receiver's existing own-local axes; no RSSI/GT input exists.
struct ControlledRouteConfig {
  bool enabled{false};
  double start_s{25.};
  double side_m{2.};
  double dwell_s{3.};
  void validate(bool gradient_guidance_enabled, bool active_observation_enabled) const {
    if (!std::isfinite(start_s) || start_s <= 0. || !std::isfinite(side_m) ||
        side_m < .5 || side_m > 2.5 || !std::isfinite(dwell_s) || dwell_s < 0. || dwell_s > 30.)
      throw std::invalid_argument("invalid controlled measurement route configuration");
    if (enabled && (gradient_guidance_enabled || active_observation_enabled))
      throw std::invalid_argument("controlled measurement route requires gradient and active-observation guidance OFF");
  }
};

class ControlledMeasurementRoute {
 public:
  explicit ControlledMeasurementRoute(ControlledRouteConfig config = {}) : config_(config) {}
  bool enabled() const { return config_.enabled; }
  const std::string& phase() const { return phase_; }
  const std::string& reason() const { return reason_; }
  bool started() const { return phase_ != "BOOTSTRAP"; }
  bool failed() const { return phase_ == "FAILED"; }
  bool complete() const { return phase_ == "COMPLETE"; }
  bool driving() const { return phase_ == "DRIVING"; }
  bool due(double now) const { return enabled() && !started() && now >= config_.start_s; }
  std::size_t completedLegs() const { return leg_; }
  std::size_t legIndex() const { return leg_; }
  const Eigen::Vector3d& anchor() const { return anchor_; }
  std::vector<Eigen::Vector3d> planned(const Eigen::Vector3d& anchor) const {
    const double a = config_.side_m;
    return {anchor, anchor + Eigen::Vector3d(a,0.,0.), anchor + Eigen::Vector3d(a,a,0.),
            anchor + Eigen::Vector3d(0.,a,0.), anchor};
  }
  Eigen::Vector3d target() const {
    if (!started() || leg_ >= 4) throw std::logic_error("controlled route has no current target");
    return planned(anchor_).at(leg_ + 1);
  }
  // Preserve the existing 2.5 m segment bound without ever clipping a fixed
  // experimental corner. Vertical setpoint follows the existing local planner.
  bool cornerAdmissible(const Eigen::Vector3d& position) const {
    return started() && leg_ < 4 && position.allFinite() &&
      (target().head<2>() - position.head<2>()).norm() <= 2.5;
  }
  bool fixedCornerReached(const Eigen::Vector3d& position) const {
    return started() && leg_ < 4 && position.allFinite() &&
      (target().head<2>() - position.head<2>()).norm() <= .25;
  }
  bool latch(double now, const Eigen::Vector3d& anchor, const std::string& admission_failure) {
    if (!due(now)) return false;
    if (!anchor.allFinite() || !admission_failure.empty()) {
      fail(admission_failure.empty() ? "invalid_anchor" : admission_failure); return false;
    }
    anchor_ = anchor; phase_ = "START_DWELL"; phase_started_s_ = now; return true;
  }
  void advanceClock(double now) {
    if (phase_ == "START_DWELL" && now - phase_started_s_ >= config_.dwell_s) phase_ = "READY";
    if (phase_ == "END_DWELL" && now - phase_started_s_ >= config_.dwell_s) phase_ = "COMPLETE";
  }
  bool ready() const { return phase_ == "READY"; }
  void issued() {
    if (!ready()) throw std::logic_error("controlled route issue outside READY");
    phase_ = "DRIVING";
  }
  void segmentEnded(double now, const std::string& reason) {
    if (!driving()) return;
    if (reason == "goal_reached") {
      ++leg_; phase_ = leg_ == 4 ? "END_DWELL" : "READY"; phase_started_s_ = now;
    } else fail(reason);
  }
  void fail(const std::string& reason) { phase_ = "FAILED"; reason_ = reason; }
 private:
  ControlledRouteConfig config_;
  std::string phase_{"BOOTSTRAP"}, reason_;
  Eigen::Vector3d anchor_ = Eigen::Vector3d::Zero();
  std::size_t leg_{0};
  double phase_started_s_{0.};
};
} // namespace hexplore_rf_exploration
