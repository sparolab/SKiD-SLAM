#pragma once

namespace skid_aerial {

// SKID_DRONE_NEARBY_GROUND: a drone at rest outside its height range has every start refused, whatever goal comes. The way back
// into the range (agl_recovery.h: straight up, or straight down) is therefore asked for by time, once per period while it
// stands there with its body volume free, and not only after a refused goal. No ROS here; the node gives the state at every
// tick and flies the recovery. Tested by test/height_watch_test.cpp.
struct HeightWatchInput {
  double now = 0.;
  bool known = false;        // fresh odometry and a fresh map: the rest is an observation
  bool outside = false;      // the body is above or below its height range
  bool volume_free = false;  // nothing but the height is wrong (a blocked body volume is for the rim escape)
  bool at_rest = false;      // no faster than the arrival speed
  bool held = false;         // external stop or radio hold, or no goal has come yet
  bool active = false;       // a flight is under way
};

class HeightWatch {
 public:
  explicit HeightWatch(double period = 1.) : period_(period) {}
  // Ask now? The period starts with the answer yes.
  bool ask(const HeightWatchInput& in) {
    if (!in.known || !in.outside || !in.volume_free || !in.at_rest || in.held || in.active) return false;
    if (asked_ && in.now >= last_ && in.now-last_ < period_-1e-9) return false;
    asked_ = true; last_ = in.now;
    return true;
  }
  // The attempt came to nothing only because the drone still moved: that says nothing about the way, the next tick asks again.
  void moved() { asked_ = false; }

 private:
  double period_, last_ = 0.;
  bool asked_ = false;
};

}  // namespace skid_aerial
