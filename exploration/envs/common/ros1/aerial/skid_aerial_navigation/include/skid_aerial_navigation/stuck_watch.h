#pragma once

#include <algorithm>
#include <cmath>
#include <string>

namespace skid_aerial {

// SKID_AERIAL_ESCAPE_BY_TIME: a drone at rest with a blocked voxel in its body volume asks for the rim escape (rim_escape.h)
// by time, once per escape period, and not only after a refused goal. When every attempt has been refused for `after`
// seconds, it is stuck: that is said, and it ends once the body volume has been free for `free_for` seconds. No ROS here; the
// node gives the state at every tick and flies the escape. Tested by test/stuck_watch_test.cpp.
struct StuckInput {
  double now = 0.;
  bool known = false;     // fresh odometry and a fresh map: `blocked` is an observation
  bool blocked = false;   // the body volume is not observed free
  bool at_rest = false;   // no faster than the arrival speed
  bool held = false;      // external stop or radio hold, or no goal has been flown yet
  bool active = false;    // a flight is under way
  bool due = false;       // the escape period is over, counted together with the attempts after a refused goal
};
struct StuckOutput {
  bool attempt = false;   // ask for the escape now
  bool begin = false;     // stuck from now on
  bool end = false;       // not stuck any more
  double duration = 0.;   // with `end`: how long it was stuck
  int attempts = 0;       // with `begin`: attempts refused since the body came to rest there
};

class StuckWatch {
 public:
  explicit StuckWatch(double after = 10., double free_for = 1.) : after_(after), free_for_(free_for) {}
  // An escape was refused.
  void refused(const std::string& why) { ++refused_; why_ = why.substr(0, why.find(';')); }
  bool stuck() const { return stuck_since_ >= 0.; }
  const std::string& lastReason() const { return why_; }

  StuckOutput step(const StuckInput& in) {
    StuckOutput out;
    const bool waits = in.known && in.blocked && in.at_rest && !in.held && !in.active;
    if (!waits) blocked_since_ = -1.;
    else if (blocked_since_ < 0. || in.now < blocked_since_) { blocked_since_ = in.now; refused_ = 0; }
    if (!in.known || in.blocked) free_since_ = -1.;
    else if (free_since_ < 0. || in.now < free_since_) free_since_ = in.now;
    if (stuck() && free_since_ >= 0. && in.now-free_since_ >= free_for_-1e-9) {
      out.end = true; out.duration = in.now-stuck_since_; stuck_since_ = -1.;
    }
    if (!stuck() && waits && refused_ > 0 && in.now-blocked_since_ >= after_-1e-9) {
      out.begin = true; out.attempts = refused_; stuck_since_ = in.now;
    }
    out.attempt = waits && in.due;
    return out;
  }

 private:
  double after_, free_for_;
  double blocked_since_ = -1., free_since_ = -1., stuck_since_ = -1.;
  int refused_ = 0;
  std::string why_;
};

}  // namespace skid_aerial
