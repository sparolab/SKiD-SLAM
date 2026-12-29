#include <skid_aerial_navigation/height_watch.h>
#include <gtest/gtest.h>
#include <cmath>
using namespace skid_aerial;

namespace {
// The node's side: ticks of 0.1 s. What becomes of an attempt is `outcome`: refused for good, or because the drone still moved.
struct Drone {
  enum Outcome { REFUSED, MOVED, FLOWN } outcome = REFUSED;
  HeightWatch watch;
  HeightWatchInput in;
  int tick = 0, attempts = 0;
  double first = -1.;
  Drone() { in.known = in.outside = in.volume_free = in.at_rest = true; }
  void run(double seconds) {
    for (int i = 0; i < int(std::lround(seconds*10)); ++i) {
      in.now = 100.+.1*tick++;
      if (!watch.ask(in)) continue;
      ++attempts;
      if (first < 0.) first = in.now-100.;
      if (outcome == MOVED) watch.moved();
      if (outcome == FLOWN) in.active = true;
    }
  }
};
}

TEST(HeightWatch, AsksAtOnceAndThenOncePerSecond) {
  Drone d;d.run(10.);
  EXPECT_NEAR(d.first, 0., 1e-9);EXPECT_EQ(d.attempts, 10);
}
TEST(HeightWatch, AnAttemptThatFailsBecauseTheDroneMovedDoesNotUseUpTheTime) {
  Drone d;d.outcome = Drone::MOVED;d.run(.5);
  EXPECT_EQ(d.attempts, 5);                       // every tick
  d.outcome = Drone::FLOWN;d.run(.1);
  EXPECT_EQ(d.attempts, 6);                       // the first tick at rest
  d.run(5.);EXPECT_EQ(d.attempts, 6);             // nothing while it flies
}
TEST(HeightWatch, NothingUnlessOnlyTheHeightIsWrongAtRest) {
  for (int k = 0; k < 6; ++k) {
    Drone d;
    if (k == 0) d.in.known = false; else if (k == 1) d.in.outside = false; else if (k == 2) d.in.volume_free = false;
    else if (k == 3) d.in.at_rest = false; else if (k == 4) d.in.held = true; else d.in.active = true;
    d.run(5.);EXPECT_EQ(d.attempts, 0) << k;
  }
}
TEST(HeightWatch, GoesOnAfterTheClockWentBack) {
  Drone d;d.run(1.);d.tick = -500;d.run(1.);
  EXPECT_EQ(d.attempts, 2);
}

int main(int argc, char** argv) { testing::InitGoogleTest(&argc, argv);return RUN_ALL_TESTS(); }
