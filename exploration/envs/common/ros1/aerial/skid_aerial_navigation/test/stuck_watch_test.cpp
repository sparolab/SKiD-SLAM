#include <skid_aerial_navigation/stuck_watch.h>
#include <gtest/gtest.h>

using namespace skid_aerial;

namespace {
// The node's side: ticks of 0.1 s, one clock for the attempts, every attempt refused unless `offered`.
struct Drone {
  StuckWatch watch;
  StuckInput in;
  double last = -1e9, period = 1.;
  int attempts = 0, begins = 0, ends = 0, tick = 0;
  double begun = -1., ended = -1., duration = 0., first_attempt = -1.;
  bool offered = false;
  Drone() { in.known = in.blocked = in.at_rest = true; }
  void run(double seconds) {
    for (int i = 0; i < int(std::lround(seconds*10)); ++i) {
      in.now = 100.+.1*tick++;
      in.due = in.now-last >= period-1e-9;
      const auto out = watch.step(in);
      if (out.begin) { ++begins; begun = in.now-100.; }
      if (out.end) { ++ends; ended = in.now-100.; duration = out.duration; }
      if (!out.attempt) continue;
      last = in.now; ++attempts;
      if (first_attempt < 0.) first_attempt = in.now-100.;
      if (offered) in.active = true; else watch.refused("blocked_voxel_too_deep_in_body;depth=0.165");
    }
  }
};
}

TEST(StuckWatch, AsksOncePerSecondAndIsStuckAfterTenSeconds) {
  Drone d; d.run(9.9);
  EXPECT_NEAR(d.first_attempt, 0., 1e-9);
  EXPECT_EQ(d.attempts, 10); EXPECT_EQ(d.begins, 0); EXPECT_FALSE(d.watch.stuck());
  d.run(10.);
  EXPECT_EQ(d.begins, 1); EXPECT_NEAR(d.begun, 10., 1e-6); EXPECT_TRUE(d.watch.stuck());
  EXPECT_EQ(d.watch.lastReason(), "blocked_voxel_too_deep_in_body");
  EXPECT_NEAR(d.attempts, 20, 1);   // the attempts go on
}
TEST(StuckWatch, EndsAfterOneSecondFree) {
  Drone d; d.run(20.); d.in.blocked = false; d.run(.9);
  EXPECT_TRUE(d.watch.stuck());
  d.run(.3); EXPECT_FALSE(d.watch.stuck()); EXPECT_EQ(d.ends, 1); EXPECT_NEAR(d.ended, 21., .11); EXPECT_NEAR(d.duration, 11., .11);
  const int n = d.attempts; d.run(20.); EXPECT_EQ(d.attempts, n); EXPECT_EQ(d.begins, 1);
}
TEST(StuckWatch, AFlickerOfFreeDoesNotEndIt) {
  Drone d; d.run(20.);
  for (int i = 0; i < 20; ++i) { d.in.blocked = false; d.run(.5); d.in.blocked = true; d.run(.5); }
  EXPECT_TRUE(d.watch.stuck()); EXPECT_EQ(d.ends, 0); EXPECT_EQ(d.begins, 1);
}
TEST(StuckWatch, AnOfferedEscapeIsNotStuck) {
  Drone d; d.offered = true; d.run(3.);
  EXPECT_EQ(d.attempts, 1); d.in.active = false; d.in.blocked = false; d.run(30.);
  EXPECT_EQ(d.attempts, 1); EXPECT_EQ(d.begins, 0);
}
TEST(StuckWatch, NothingWhileHeldMovingFlyingOrUnknown) {
  for (int k = 0; k < 4; ++k) {
    Drone d;
    if (k == 0) d.in.held = true; else if (k == 1) d.in.at_rest = false; else if (k == 2) d.in.active = true; else d.in.known = false;
    d.run(60.); EXPECT_EQ(d.attempts, 0) << k; EXPECT_EQ(d.begins, 0) << k;
  }
}
TEST(StuckWatch, AHoldDuringTheTenSecondsStartsThemAgain) {
  Drone d; d.run(8.); d.in.held = true; d.run(1.); d.in.held = false; d.run(8.);
  EXPECT_EQ(d.begins, 0); d.run(3.); EXPECT_EQ(d.begins, 1);
}
TEST(StuckWatch, AHoldDoesNotEndIt) {
  Drone d; d.run(20.); d.in.held = true; d.run(30.); EXPECT_TRUE(d.watch.stuck()); EXPECT_EQ(d.ends, 0);
}
TEST(StuckWatch, NotStuckWithoutARefusedAttempt) {
  StuckWatch w; StuckInput in; in.known = in.blocked = in.at_rest = true;   // the period is never over: nothing was tried
  for (int i = 0; i < 300; ++i) { in.now = .1*i; EXPECT_FALSE(w.step(in).begin); }
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
