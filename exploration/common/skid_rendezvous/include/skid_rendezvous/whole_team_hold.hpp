#pragma once

// Whole-team rendezvous (SKID_WHOLE_TEAM_RENDEZVOUS, default off): what one robot does after its own merge has
// joined it to part of the team. ROS-free; rssi_planner_inlet_node runs it, test/test_whole_team_hold.cpp tests it.
//
// Every input is this robot's own: its RSSI level of the anchor, its own merge's view of which teammates are joined,
// its position, and the poses its joined teammates share over the link (already in this robot's frame).
//
//   guiding   from the join on, while some teammate is not joined in this robot's view: the RSSI guidance toward
//             the anchor goes on (the planner keeps the anchor side eligible, gbplanner rssi_whole_team).
//   arrival   the level reaches the hold level once (latched).
//   spacing   (spacing_m > 0) at arrival a fresh joined teammate is closer than spacing_m (centre to centre): drive
//             to the point spacing_m + 0.5 m from it on the line teammate -> robot, then hold; at the latest after
//             spacing_timeout_s, hold where the robot is.
//   holding   held in place until the whole team is joined (release "team_joined") or max_wait_s has passed since
//             the hold began (release "max_wait").
//   released  terminal: exploration as usual; the robot never goes back to the anchor by itself.
// A whole team joined while guiding releases at once ("team_joined", without a hold).

#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace skid_rendezvous {

struct WholeTeamConfig {
  double hold_dbm = std::numeric_limits<double>::quiet_NaN();   // the arrival judge's hold level
  double max_wait_s = 200.0;
  double spacing_m = 2.0;             // 0: no spacing
  double spacing_timeout_s = 30.0;
  double pose_timeout_s = 10.0;       // a teammate pose older than this is not used
};

struct MatePose {
  std::string name;
  double x = 0, y = 0, z = 0, stamp = 0;
};

class WholeTeamHold {
 public:
  enum class Phase { kOff, kGuiding, kSpacing, kHolding, kReleased };
  enum class Event { kArrival, kSpacingStart, kHoldStart, kReleaseTeamJoined, kReleaseMaxWait };

  struct Output {
    bool guidance = false;   // the post-join guidance goes on (cue, target, planner exemption)
    bool hold = false;       // hold in place (rf_arrival_hold)
    bool goal = false;       // drive to (gx, gy, gz) (rf_arrival_retreat), spacing only
    double gx = 0, gy = 0, gz = 0;
    std::vector<Event> events;
  };

  explicit WholeTeamHold(const WholeTeamConfig& config = WholeTeamConfig()) : config_(config) {}

  // At this robot's join. team_joined: its merge already holds every teammate (then nothing to do).
  void Start(double now, bool team_joined) {
    if (phase_ != Phase::kOff) return;
    phase_ = team_joined ? Phase::kReleased : Phase::kGuiding;
    if (team_joined) release_cause_ = "team_joined";
    started_ = now;
  }

  Output Step(double now, double level_dbm, bool team_joined, double x, double y, double z,
              const std::vector<MatePose>& mates) {
    Output out;
    if (phase_ == Phase::kGuiding) {
      if (team_joined) {
        Release(now, Event::kReleaseTeamJoined, &out);
      } else if (std::isfinite(level_dbm) && std::isfinite(config_.hold_dbm) && level_dbm >= config_.hold_dbm) {
        arrived_ = now;
        arrival_dbm_ = level_dbm;
        out.events.push_back(Event::kArrival);
        double mx = 0, my = 0;
        const double d = Nearest(now, x, y, z, mates, &mx, &my, &nearest_);
        if (config_.spacing_m > 0 && d < config_.spacing_m) {
          double ux = x - mx, uy = y - my;
          const double n = std::hypot(ux, uy);
          if (n > 1e-3) { ux /= n; uy /= n; } else { ux = 1; uy = 0; }
          const double r = config_.spacing_m + 0.5;
          gx_ = mx + r * ux; gy_ = my + r * uy; gz_ = z;
          spacing_from_ = d;
          phase_ = Phase::kSpacing;
          spacing_since_ = now;
          out.events.push_back(Event::kSpacingStart);
        } else {
          StartHold(now, &out);
        }
      }
    } else if (phase_ == Phase::kSpacing) {
      if (team_joined) {
        Release(now, Event::kReleaseTeamJoined, &out);
      } else {
        std::string name;
        const double d = Nearest(now, x, y, z, mates, nullptr, nullptr, &name);
        if (!(d < config_.spacing_m) || now - spacing_since_ >= config_.spacing_timeout_s) {
          spacing_timed_out_ = d < config_.spacing_m;
          StartHold(now, &out);
        }
      }
    } else if (phase_ == Phase::kHolding) {
      if (team_joined) Release(now, Event::kReleaseTeamJoined, &out);
      else if (now - hold_since_ >= config_.max_wait_s) Release(now, Event::kReleaseMaxWait, &out);
    }
    out.guidance = phase_ == Phase::kGuiding || phase_ == Phase::kSpacing || phase_ == Phase::kHolding;
    out.hold = phase_ == Phase::kHolding;
    out.goal = phase_ == Phase::kSpacing;
    if (out.goal) { out.gx = gx_; out.gy = gy_; out.gz = gz_; }
    return out;
  }

  // Centre distance to the nearest fresh teammate pose (3D); infinity without one.
  double Nearest(double now, double x, double y, double z, const std::vector<MatePose>& mates, double* mx,
                 double* my, std::string* name) const {
    double best = std::numeric_limits<double>::infinity();
    for (const auto& m : mates) {
      if (now - m.stamp > config_.pose_timeout_s || now < m.stamp - 1.0) continue;
      const double d = std::sqrt((m.x - x) * (m.x - x) + (m.y - y) * (m.y - y) + (m.z - z) * (m.z - z));
      if (d < best) {
        best = d;
        if (mx) *mx = m.x;
        if (my) *my = m.y;
        if (name) *name = m.name;
      }
    }
    return best;
  }

  Phase phase() const { return phase_; }
  const char* release_cause() const { return release_cause_; }
  double hold_since() const { return hold_since_; }
  double arrived() const { return arrived_; }
  double arrival_dbm() const { return arrival_dbm_; }
  double released() const { return released_; }
  double spacing_from() const { return spacing_from_; }
  bool spacing_timed_out() const { return spacing_timed_out_; }
  const std::string& nearest() const { return nearest_; }
  const WholeTeamConfig& config() const { return config_; }
  static const char* Name(Phase p) {
    switch (p) {
      case Phase::kOff: return "off";
      case Phase::kGuiding: return "guiding";
      case Phase::kSpacing: return "spacing";
      case Phase::kHolding: return "holding";
      case Phase::kReleased: return "released";
    }
    return "?";
  }

 private:
  void StartHold(double now, Output* out) {
    phase_ = Phase::kHolding;
    hold_since_ = now;
    out->events.push_back(Event::kHoldStart);
  }
  void Release(double now, Event why, Output* out) {
    phase_ = Phase::kReleased;
    released_ = now;
    release_cause_ = why == Event::kReleaseMaxWait ? "max_wait" : "team_joined";
    out->events.push_back(why);
  }

  WholeTeamConfig config_;
  Phase phase_ = Phase::kOff;
  const char* release_cause_ = "";
  double started_ = 0, arrived_ = -1, arrival_dbm_ = 0, spacing_since_ = 0, hold_since_ = -1, released_ = -1;
  double gx_ = 0, gy_ = 0, gz_ = 0, spacing_from_ = 0;
  bool spacing_timed_out_ = false;
  std::string nearest_;
};

}  // namespace skid_rendezvous
