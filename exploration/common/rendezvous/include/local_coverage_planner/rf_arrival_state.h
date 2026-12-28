#ifndef LOCAL_COVERAGE_PLANNER_RF_ARRIVAL_STATE_H
#define LOCAL_COVERAGE_PLANNER_RF_ARRIVAL_STATE_H

// RF arrival at the fixed anchor, before the robot's first accepted merge.
//
// Hold: once the median of the last anchor RSSI samples reaches hold_dbm the
// robot stops (hysteresis: it resumes below hold_dbm - release_margin_db).
//
// Touch (optional, touch_dbm set): on arrival the robot keeps exploring until
// the median reaches touch_dbm or touch_timeout_s passes, then drives back to
// where it first arrived and holds there. This leaves the strongest-signal
// area free for the other robots.
//
// Pure logic, no ROS: the planner feeds samples and the robot position and
// acts on the returned Mode; Transitions() reports what changed for logging.

#include <algorithm>
#include <cstdio>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <string>
#include <vector>

namespace rf_arrival {

struct Config {
  // NaN disables the feature (hold) or the touch phase (touch).
  double hold_dbm = std::numeric_limits<double>::quiet_NaN();
  double release_margin_db = 6.0;
  double touch_dbm = std::numeric_limits<double>::quiet_NaN();
  double touch_timeout_s = 25.0;
  double release_timeout_s = std::numeric_limits<double>::infinity();
  std::size_t window = 5;          // samples kept for the median
  std::size_t min_samples = 3;     // samples needed before deciding
  double max_sample_age_s = 3.0;   // hold decision ignores older windows
  double retreat_reached_m = 0.8;  // retreat target reached within this radius
};

enum class Mode { kPlan = 0, kHold = 1, kRetreat = 2 };

class State {
 public:
  explicit State(Config config = Config()) : config_(config) {}

  bool Enabled() const { return std::isfinite(config_.hold_dbm); }
  bool TouchEnabled() const { return std::isfinite(config_.touch_dbm); }
  const Config& GetConfig() const { return config_; }

  void AddSample(double dbm, double now) {
    samples_.push_back(dbm);
    stamp_ = now;
    while (samples_.size() > config_.window) samples_.pop_front();
  }

  // premerge_active: the robot is still in its gradient-only phase.
  // x, y, z: current position in the robot's frame.
  // On kRetreat, *target_x/y/z hold the point to drive to.
  Mode Update(double now, bool premerge_active, double x, double y, double z,
              double* target_x, double* target_y, double* target_z) {
    transitions_.clear();
    const bool arrived = UpdateHold(now, premerge_active);
    if (!TouchEnabled()) return arrived ? Mode::kHold : Mode::kPlan;
    if (!premerge_active) {
      phase_ = Phase::kNone;
      return Mode::kPlan;
    }
    const double median = samples_.size() >= config_.min_samples ? Median()
                                                                 : -1e9;
    if (phase_ == Phase::kNone && arrived) {
      phase_ = Phase::kTouch;
      touch_start_ = now;
      arrival_x_ = x; arrival_y_ = y; arrival_z_ = z;
      transitions_.push_back("TOUCH start at (" + Num(x) + "," + Num(y) + "), median " + Num(median) + " dBm");
    }
    if (phase_ == Phase::kTouch) {
      const bool touched = median >= config_.touch_dbm;
      if (!touched && now - touch_start_ <= config_.touch_timeout_s) return Mode::kPlan;
      phase_ = Phase::kRetreat;
      transitions_.push_back(std::string("RETREAT (") + (touched ? "touched" : "timeout") + ", median " +
                             Num(median) + " dBm) to (" + Num(arrival_x_) + "," + Num(arrival_y_) + ")");
    }
    if (phase_ == Phase::kRetreat) {
      if (std::hypot(x - arrival_x_, y - arrival_y_) < config_.retreat_reached_m) {
        phase_ = Phase::kHeld;
        transitions_.push_back("HOLD at retreat point");
      } else {
        *target_x = arrival_x_; *target_y = arrival_y_; *target_z = arrival_z_;
        return Mode::kRetreat;
      }
    }
    return phase_ == Phase::kHeld ? Mode::kHold : Mode::kPlan;
  }

  // What changed during the last Update(), in order (empty if nothing).
  const std::vector<std::string>& Transitions() const { return transitions_; }
  bool Holding() const { return hold_; }

  // Release a robot that has waited at the RF arrival point for too long.
  // Suppression lasts until RSSI falls below the normal hysteresis threshold,
  // preventing an immediate re-hold while the robot is still at the anchor.
  void ForceRelease() {
    hold_ = false;
    phase_ = Phase::kNone;
    suppress_hold_ = true;
    transitions_.push_back("FORCED release after arrival hold timeout");
  }

 private:
  enum class Phase { kNone, kTouch, kRetreat, kHeld };

  bool UpdateHold(double now, bool premerge_active) {
    if (!Enabled() || !premerge_active) {
      hold_ = false;
      suppress_hold_ = false;
      return false;
    }
    if (samples_.size() < config_.min_samples || now - stamp_ > config_.max_sample_age_s) return hold_;
    const double median = Median();
    if (suppress_hold_) {
      if (median < config_.hold_dbm - config_.release_margin_db) suppress_hold_ = false;
      else return false;
    }
    if (!hold_ && median >= config_.hold_dbm) {
      hold_ = true;
      transitions_.push_back("hold ON, median RSSI " + Num(median) + " dBm");
    } else if (hold_ && median < config_.hold_dbm - config_.release_margin_db) {
      hold_ = false;
      transitions_.push_back("hold OFF, median RSSI " + Num(median) + " dBm");
    }
    return hold_;
  }

  double Median() const {
    std::vector<double> v(samples_.begin(), samples_.end());
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
  }

  static std::string Num(double v) {
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%g", v);
    return buffer;
  }

  Config config_;
  std::deque<double> samples_;
  double stamp_ = -1;
  bool hold_ = false;
  bool suppress_hold_ = false;
  Phase phase_ = Phase::kNone;
  double touch_start_ = 0, arrival_x_ = 0, arrival_y_ = 0, arrival_z_ = 0;
  std::vector<std::string> transitions_;
};

}  // namespace rf_arrival

#endif  // LOCAL_COVERAGE_PLANNER_RF_ARRIVAL_STATE_H
