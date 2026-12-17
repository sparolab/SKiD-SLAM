#pragma once

// Waiting at the anchor by nearby exploration (whole-team rendezvous, SKID_WHOLE_TEAM_WAIT=explore; hold = the
// standing hold before). ROS-free; rssi_planner_inlet_node runs it, test/test_wait_excursion.cpp tests it. Design and
// derivations: outputs/whole_team_rendezvous/WAITING_DESIGN.md.
//
// The caller starts it when the robot is held at the hold level (before its join: the arrival judge; after: the
// whole-team hold) and ends it with Release() when the whole-team hold releases. Every tick Step() says whether the
// robot is held (rf_arrival_hold) and, if so, where it drives (rf_arrival_retreat); otherwise the planner explores.
//
//   dwell       held at the anchor point (where the wait began) for dwell_s
//   out         the planner explores; the arrival judge is paused by the caller (not released). Turn back at the
//               first of: the return estimate (own track back, loops cut, / achieved speed) >= return_s; return_s
//               since leaving; a teammate's arrival message (its own anchor level >= hold_dbm).
//               Nothing reachable (moved < no_progress_m in no_progress_s): the ring fallback for the next trips.
//   ring        a trip to one point of a circle around the anchor (opposite points first), R = min(ring_max_m,
//               v * return_s / ring_detour); trips go on until the points reached span ring_span_m (join.min_span).
//   back        along the own track to the anchor point (a goal ahead_m along it), then dwell again.
//   group       two or more robots not joined to each other at the anchor (this one and fresh arrival messages):
//               all stand for group_stand_s (dwell + one guided check); then one robot at a time makes a short trip
//               (half the bounds) while the others stay as reference, in slots of group_slot_s; the lowest name
//               stays first (movers: 2nd, 3rd, ..., 1st). Ends when they are joined.
//   limit       before this robot's join: limit_s after the first arrival the wait ends as a release ("limit").
//   release     the farthest point of the trips is handed over at once as a goal (until reached or return_s), then
//               normal exploration; while some teammate is not joined, the robot comes back on a teammate's arrival
//               message (once per arrival) or every revisit_s, dwells, and leaves again.

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace skid_rendezvous {

struct WaitConfig {
  double hold_dbm = std::numeric_limits<double>::quiet_NaN();
  double return_s = 45.0;         // T_ret: bound on the return along the known way back
  double dwell_s = 10.0;          // at the anchor between trips (guided.dense_keyframes = 10 keyframes at 1 Hz)
  double check_s = 15.0;          // one guided check, worst case (scan_timeout_s; measured: answers 0.24 s median)
  double reach_m = 1.0;           // at the anchor / at a goal
  double ahead_m = 3.0;           // the way-back goal, along the track
  double track_spacing_m = 0.5;
  double loop_cut_m = 1.0;        // the track is cut back to an older point closer than this
  double prior_speed = 0.3, min_speed = 0.1;   // m/s; achieved speed measured online after speed_after_s moving
  double speed_after_s = 20.0, moving_speed = 0.05;
  double mate_fresh_s = 10.0;     // an arrival message older than this does not count as "at the anchor"
  double no_progress_m = 1.0, no_progress_s = 15.0;
  double ring_max_m = 6.0, ring_detour = 1.5, ring_span_m = 10.0, ring_extra_s = 10.0;
  int ring_points = 6;
  double limit_s = 200.0;         // before the join (0: none)
  double revisit_s = 100.0;       // after a release, while a teammate is not joined (0: never)
  double group_stand_s() const { return dwell_s + check_s; }
  double group_slot_s() const { return return_s + dwell_s; }
};

class WaitExcursion {
 public:
  enum class Phase { kIdle, kDwell, kOut, kRing, kBack, kGroup, kReleaseGoal, kReleased, kRevisit, kRevisitDwell, kDone };

  struct Event {
    std::string name;    // wait_start, wait_excursion, wait_turn_back, wait_at_anchor, wait_ring_point, ...
    std::string cause;
    double value = std::numeric_limits<double>::quiet_NaN();
  };
  struct Output {
    bool active = false;   // the wait owns hold and goal (the caller pauses the arrival judge)
    bool hold = false;
    bool goal = false;
    double gx = 0, gy = 0, gz = 0;
    std::vector<Event> events;
  };

  WaitExcursion(const WaitConfig& config = WaitConfig(), const std::string& self = "") : c_(config), self_(self) {}

  // A teammate's arrival message: its own anchor level at its keyframe stamp.
  void MateLevel(const std::string& mate, double stamp, double level_dbm) {
    auto& m = mates_[mate];
    if (stamp <= m.stamp) return;
    m.stamp = stamp;
    m.level = level_dbm;
    if (Arrived(level_dbm)) {
      if (!m.at) { m.at = true; m.arrived_at = stamp; }
      m.last_at = stamp;
    } else {
      m.at = false;
    }
  }

  // The robot is held at the hold level (first call starts the wait; later calls while active do nothing).
  void Begin(double now, double x, double y, double z, Output* out = nullptr) {
    if (phase_ != Phase::kIdle) return;
    ax_ = x; ay_ = y; az_ = z;
    first_ = now;
    track_.clear();
    Enter(Phase::kDwell, now);
    if (out) out->events.push_back({"wait_start", "", 0});
  }

  // The whole-team hold released (team_joined, max_wait): the release goal, then normal exploration.
  void Release(double now, const std::string& cause, Output* out) { DoRelease(now, cause, out); }

  // joined: this robot is joined to some teammate; unjoined: the teammates not joined to it in its view.
  Output Step(double now, double x, double y, double z, bool joined, const std::set<std::string>& unjoined) {
    Output out;
    Speed(now, x, y);
    if (phase_ == Phase::kIdle || phase_ == Phase::kDone) return out;
    Record(x, y, z);
    if (!joined && c_.limit_s > 0 && now - first_ >= c_.limit_s && phase_ != Phase::kReleaseGoal &&
        phase_ != Phase::kReleased && phase_ != Phase::kRevisit && phase_ != Phase::kRevisitDwell)
      DoRelease(now, "limit", &out);
    const auto group = Group(now, unjoined);
    switch (phase_) {
      case Phase::kDwell:
        if (group.size() >= 2) { EnterGroup(now, group, &out); break; }
        if (now - since_ >= c_.dwell_s) StartTrip(now, x, y, &out);
        break;
      case Phase::kOut:
      case Phase::kRing: {
        const char* why = TurnBack(now, unjoined, 1.0);
        if (!why && phase_ == Phase::kOut && NoProgress(now, x, y)) {
          ring_mode_ = true;
          why = "nothing_reachable";
        }
        if (!why && phase_ == Phase::kRing && (Dist(x, y, gx_, gy_) <= c_.reach_m || now > goal_deadline_)) {
          const bool reached = Dist(x, y, gx_, gy_) <= c_.reach_m;
          if (reached) ring_reached_.push_back({gx_, gy_});
          out.events.push_back({reached ? "wait_ring_point" : "wait_ring_skip", "", RingSpan()});
          why = "ring_point";
        }
        if (why) { out.events.push_back({"wait_turn_back", why, ReturnEstimate()}); Enter(Phase::kBack, now); }
        break;
      }
      case Phase::kBack:
      case Phase::kRevisit:
        if (Dist(x, y, ax_, ay_) <= c_.reach_m || now - since_ > 2 * c_.return_s + 30) {
          const bool timeout = Dist(x, y, ax_, ay_) > c_.reach_m;
          out.events.push_back({timeout ? "wait_back_timeout" : "wait_at_anchor",
                                phase_ == Phase::kRevisit ? "revisit" : group_trip_ ? "group_turn" : "",
                                timeout ? Dist(x, y, ax_, ay_) : now - since_});
          track_.clear();
          Enter(phase_ == Phase::kRevisit ? Phase::kRevisitDwell : group_trip_ ? Phase::kGroup : Phase::kDwell, now);
          group_trip_ = false;
        }
        break;
      case Phase::kGroup: {
        if (group.size() < 2) {   // joined (or the others left): the usual rule
          out.events.push_back({"wait_group_end", "", static_cast<double>(group.size())});
          Enter(Phase::kDwell, now);
          break;
        }
        const double t = now - group_since_;
        if (t < c_.group_stand_s()) break;
        const int slot = static_cast<int>((t - c_.group_stand_s()) / c_.group_slot_s());
        const double in_slot = t - c_.group_stand_s() - slot * c_.group_slot_s();
        const std::vector<std::string> order(group.begin(), group.end());   // sorted names
        const std::string& mover = order[(slot + 1) % order.size()];
        if (mover == self_ && slot != group_trip_slot_ && in_slot < c_.return_s / 2) {
          group_trip_slot_ = slot;
          out.events.push_back({"wait_group_turn", mover, static_cast<double>(slot)});
          StartTrip(now, x, y, &out, true);
        }
        break;
      }
      case Phase::kReleaseGoal:
        if (Dist(x, y, gx_, gy_) <= c_.reach_m || now > goal_deadline_) {
          out.events.push_back({"wait_release_goal_end", Dist(x, y, gx_, gy_) <= c_.reach_m ? "reached" : "timeout",
                                0});
          Enter(Phase::kReleased, now);
          last_visit_ = now;
        }
        break;
      case Phase::kReleased: {
        if (unjoined.empty()) { out.events.push_back({"wait_done", "team_joined", 0}); Enter(Phase::kDone, now); break; }
        std::string why;
        for (const auto& m : mates_)
          if (unjoined.count(m.first) && m.second.at && m.second.arrived_at > m.second.revisited &&
              now - m.second.stamp <= c_.mate_fresh_s) {
            why = "mate_arrival";
            mates_[m.first].revisited = m.second.arrived_at;
            break;
          }
        if (why.empty() && c_.revisit_s > 0 && now - last_visit_ >= c_.revisit_s) why = "period";
        if (!why.empty()) { out.events.push_back({"wait_revisit", why, ReturnEstimate()}); Enter(Phase::kRevisit, now); }
        break;
      }
      case Phase::kRevisitDwell:
        if (group.size() >= 2) { EnterGroup(now, group, &out); break; }
        if (now - since_ >= c_.dwell_s) {
          last_visit_ = now;
          out.events.push_back({"wait_revisit_end", "", 0});
          Enter(unjoined.empty() ? Phase::kDone : Phase::kReleased, now);
        }
        break;
      default:
        break;
    }
    // the trip inside a group slot: back by the slot's end (half the bounds, see StartTrip)
    out.active = phase_ != Phase::kIdle && phase_ != Phase::kDone && phase_ != Phase::kReleased;
    out.hold = phase_ == Phase::kDwell || phase_ == Phase::kRevisitDwell || phase_ == Phase::kGroup;
    if (phase_ == Phase::kBack || phase_ == Phase::kRevisit) {
      WayBackGoal(x, y, &out.gx, &out.gy);
      out.gz = az_;
      out.goal = true;
    } else if (phase_ == Phase::kRing || phase_ == Phase::kReleaseGoal) {
      out.gx = gx_; out.gy = gy_; out.gz = az_;
      out.goal = true;
    }
    return out;
  }

  Phase phase() const { return phase_; }
  bool released() const {
    return phase_ == Phase::kReleaseGoal || phase_ == Phase::kReleased || phase_ == Phase::kRevisit ||
           phase_ == Phase::kRevisitDwell || phase_ == Phase::kDone;
  }
  double Speed() const { return moving_s_ >= c_.speed_after_s ? std::max(c_.min_speed, moving_m_ / moving_s_)
                                                               : std::max(c_.min_speed, c_.prior_speed); }
  double ReturnEstimate() const { return TrackLength() / Speed(); }
  double RingRadius() const { return std::min(c_.ring_max_m, Speed() * c_.return_s / c_.ring_detour); }
  double RingSpan() const {
    double best = 0;
    for (std::size_t i = 0; i < ring_reached_.size(); ++i)
      for (std::size_t j = i + 1; j < ring_reached_.size(); ++j)
        best = std::max(best, Dist(ring_reached_[i].first, ring_reached_[i].second, ring_reached_[j].first,
                                   ring_reached_[j].second));
    return best;
  }
  double anchor_x() const { return ax_; }
  double anchor_y() const { return ay_; }
  const WaitConfig& config() const { return c_; }
  static const char* Name(Phase p) {
    switch (p) {
      case Phase::kIdle: return "idle";
      case Phase::kDwell: return "dwell";
      case Phase::kOut: return "out";
      case Phase::kRing: return "ring";
      case Phase::kBack: return "back";
      case Phase::kGroup: return "group";
      case Phase::kReleaseGoal: return "release_goal";
      case Phase::kReleased: return "released";
      case Phase::kRevisit: return "revisit";
      case Phase::kRevisitDwell: return "revisit_dwell";
      case Phase::kDone: return "done";
    }
    return "?";
  }

 private:
  struct Mate { double stamp = -1e18, level = 0, arrived_at = -1e18, last_at = -1e18, revisited = -1e18; bool at = false; };

  static double Dist(double x0, double y0, double x1, double y1) { return std::hypot(x1 - x0, y1 - y0); }
  bool Arrived(double level) const { return std::isfinite(c_.hold_dbm) && std::isfinite(level) && level >= c_.hold_dbm; }

  void Enter(Phase p, double now) { phase_ = p; since_ = now; }

  void Speed(double now, double x, double y) {
    if (last_t_ > -1e17 && now > last_t_) {
      const double d = Dist(last_x_, last_y_, x, y), dt = now - last_t_;
      if (d / dt >= c_.moving_speed && dt < 5.0) { moving_m_ += d; moving_s_ += dt; }
    }
    last_t_ = now; last_x_ = x; last_y_ = y;
  }

  // The known way back: positions since the anchor every track_spacing_m, cut back at loops; not while going back.
  void Record(double x, double y, double z) {
    (void)z;
    if (phase_ == Phase::kBack || phase_ == Phase::kRevisit) {
      // The way back may cut a corner of the track (a drone flies straight to the goal): the track is cut after its
      // point nearest the robot first, else an end left behind kept the goal where the robot already is
      // (anchor_run_qe2h41, drone: 120 s until the back timeout).
      std::size_t nearest = track_.size();
      double best = 1e18;
      for (std::size_t i = 0; i < track_.size(); ++i) {
        const double d = Dist(x, y, track_[i].first, track_[i].second);
        if (d < best) { best = d; nearest = i; }
      }
      if (nearest < track_.size()) track_.resize(nearest + 1);
      while (!track_.empty() && Dist(x, y, track_.back().first, track_.back().second) <= c_.ahead_m * 0.5)
        track_.pop_back();
      return;
    }
    if (phase_ == Phase::kDwell || phase_ == Phase::kGroup || phase_ == Phase::kRevisitDwell) return;
    if (!track_.empty() && Dist(x, y, track_.back().first, track_.back().second) < c_.track_spacing_m) return;
    if (Dist(x, y, ax_, ay_) < c_.loop_cut_m) { track_.clear(); return; }
    for (std::size_t i = 0; i + 2 < track_.size(); ++i)
      if (Dist(x, y, track_[i].first, track_[i].second) < c_.loop_cut_m) { track_.resize(i + 1); break; }
    track_.push_back({x, y});
    if (phase_ == Phase::kOut || phase_ == Phase::kRing) {
      const double d = Dist(x, y, ax_, ay_);
      if (d > far_d_) { far_d_ = d; fx_ = x; fy_ = y; }
    }
  }
  double TrackLength() const {
    if (track_.empty()) return 0;
    double s = Dist(ax_, ay_, track_.front().first, track_.front().second);
    for (std::size_t i = 1; i < track_.size(); ++i)
      s += Dist(track_[i - 1].first, track_[i - 1].second, track_[i].first, track_[i].second);
    return s;
  }
  void WayBackGoal(double x, double y, double* gx, double* gy) const {
    // the track point ahead_m back along the track from its end (the end is near the robot), else the anchor
    double s = track_.empty() ? 0 : Dist(x, y, track_.back().first, track_.back().second);
    for (int i = static_cast<int>(track_.size()) - 1; i >= 0; --i) {
      if (i + 1 < static_cast<int>(track_.size()))
        s += Dist(track_[i + 1].first, track_[i + 1].second, track_[i].first, track_[i].second);
      if (s >= c_.ahead_m) { *gx = track_[i].first; *gy = track_[i].second; return; }
    }
    *gx = ax_; *gy = ay_;
  }

  // This robot and the teammates not joined to it that are at the anchor: arrived (fresh message) to form a group;
  // in a group, a teammate on its turn (below the hold level) stays a member for one slot.
  std::set<std::string> Group(double now, const std::set<std::string>& unjoined) const {
    std::set<std::string> g;
    const double keep = phase_ == Phase::kGroup || group_trip_ ? c_.group_slot_s() + c_.mate_fresh_s : c_.mate_fresh_s;
    for (const auto& m : mates_)
      if (unjoined.count(m.first) && now - m.second.last_at <= keep) g.insert(m.first);
    if (!g.empty()) g.insert(self_);
    return g;
  }
  void EnterGroup(double now, const std::set<std::string>& group, Output* out) {
    out->events.push_back({"wait_group", "", static_cast<double>(group.size())});
    group_since_ = now;
    group_trip_slot_ = -1;
    Enter(Phase::kGroup, now);
  }

  void StartTrip(double now, double x, double y, Output* out, bool group_trip = false) {
    group_trip_ = group_trip;
    trip_start_ = now;
    progress_x_ = x; progress_y_ = y; progress_t_ = now;
    track_.clear();
    if (ring_mode_ && !group_trip && RingSpan() < c_.ring_span_m && ring_next_ < c_.ring_points) {
      const int n = c_.ring_points, k = ring_next_++;
      const int idx = (k % 2 == 0) ? k / 2 : k / 2 + n / 2;     // 0, n/2, 1, n/2+1, ...
      const double a = 2 * M_PI * idx / n, r = RingRadius();
      gx_ = ax_ + r * std::cos(a);
      gy_ = ay_ + r * std::sin(a);
      goal_deadline_ = now + c_.ring_detour * Dist(x, y, gx_, gy_) / Speed() + c_.ring_extra_s;
      out->events.push_back({"wait_ring_trip", "", r});
      Enter(Phase::kRing, now);
      return;
    }
    if (ring_mode_ && (RingSpan() >= c_.ring_span_m || ring_next_ >= c_.ring_points)) {
      ring_mode_ = false;      // span reached (or every point tried): exploration again
      ring_next_ = 0;
    }
    out->events.push_back({"wait_excursion", group_trip ? "group_turn" : "", Speed()});
    Enter(Phase::kOut, now);
  }

  const char* TurnBack(double now, const std::set<std::string>& unjoined, double scale) {
    const double bound = c_.return_s * (group_trip_ ? 0.5 : scale);
    if (ReturnEstimate() >= bound) return "return_time";
    if (now - trip_start_ >= bound) return "time_away";
    for (const auto& m : mates_)
      if (!group_trip_ && unjoined.count(m.first) && m.second.at && m.second.arrived_at > trip_start_)
        return "mate_arrival";
    return nullptr;
  }
  bool NoProgress(double now, double x, double y) {
    if (Dist(x, y, progress_x_, progress_y_) >= c_.no_progress_m) {
      progress_x_ = x; progress_y_ = y; progress_t_ = now;
      return false;
    }
    return now - progress_t_ >= c_.no_progress_s;
  }

  void DoRelease(double now, const std::string& cause, Output* out) {
    if (phase_ == Phase::kIdle || released()) return;
    out->events.push_back({"wait_release", cause, far_d_});
    if (far_d_ > c_.reach_m) {
      gx_ = fx_; gy_ = fy_;
      goal_deadline_ = now + c_.return_s;
      out->events.push_back({"wait_release_goal", "", far_d_});
      Enter(Phase::kReleaseGoal, now);
    } else {
      Enter(Phase::kReleased, now);
      last_visit_ = now;
    }
  }

  WaitConfig c_;
  std::string self_;
  Phase phase_ = Phase::kIdle;
  double since_ = 0, first_ = 0, ax_ = 0, ay_ = 0, az_ = 0;
  std::vector<std::pair<double, double>> track_;
  std::map<std::string, Mate> mates_;
  double last_t_ = -1e18, last_x_ = 0, last_y_ = 0, moving_m_ = 0, moving_s_ = 0;
  double far_d_ = 0, fx_ = 0, fy_ = 0;
  double gx_ = 0, gy_ = 0, goal_deadline_ = 0;
  double trip_start_ = 0, progress_x_ = 0, progress_y_ = 0, progress_t_ = 0;
  bool ring_mode_ = false, group_trip_ = false;
  int ring_next_ = 0;
  std::vector<std::pair<double, double>> ring_reached_;
  double group_since_ = 0;
  int group_trip_slot_ = -1;
  double last_visit_ = 0;
};

}  // namespace skid_rendezvous
