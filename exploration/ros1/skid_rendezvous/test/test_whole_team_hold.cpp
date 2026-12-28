// Whole-team rendezvous (skid_rendezvous/whole_team_hold.hpp): arrive -> hold -> release on team_joined or on
// max_wait, no return after the timeout, and the spacing to a joined teammate at the hold.
#include <gtest/gtest.h>

#include "skid_rendezvous/whole_team_hold.hpp"

namespace {

using skid_rendezvous::MatePose;
using skid_rendezvous::WholeTeamConfig;
using skid_rendezvous::WholeTeamHold;
using Phase = WholeTeamHold::Phase;
using Event = WholeTeamHold::Event;

WholeTeamConfig Config(double spacing = 2.0) {
  WholeTeamConfig c;
  c.hold_dbm = -40.0;
  c.max_wait_s = 140.0;
  c.spacing_m = spacing;
  c.spacing_timeout_s = 30.0;
  c.pose_timeout_s = 10.0;
  return c;
}

bool Has(const WholeTeamHold::Output& o, Event e) {
  for (Event x : o.events) if (x == e) return true;
  return false;
}

const std::vector<MatePose> kNone;

}  // namespace

TEST(WholeTeamHold, OffUntilStarted) {
  WholeTeamHold w(Config());
  const auto o = w.Step(10, -30, false, 0, 0, 0, kNone);
  EXPECT_EQ(w.phase(), Phase::kOff);
  EXPECT_FALSE(o.guidance);
  EXPECT_FALSE(o.hold);
  EXPECT_TRUE(o.events.empty());
}

TEST(WholeTeamHold, GuidesUntilArrivalThenHoldsAndReleasesOnTeamJoined) {
  WholeTeamHold w(Config());
  w.Start(319.5, false);
  auto o = w.Step(320, -46.8, false, 0, 0, 0, kNone);   // below the hold level: guidance goes on
  EXPECT_EQ(w.phase(), Phase::kGuiding);
  EXPECT_TRUE(o.guidance);
  EXPECT_FALSE(o.hold);
  o = w.Step(350, -39.5, false, 0, 0, 0, kNone);        // arrival
  EXPECT_TRUE(Has(o, Event::kArrival));
  EXPECT_TRUE(Has(o, Event::kHoldStart));
  EXPECT_EQ(w.phase(), Phase::kHolding);
  EXPECT_TRUE(o.hold);
  o = w.Step(380, -45.0, false, 0, 0, 0, kNone);        // the level drops while held: still held (arrival latched)
  EXPECT_TRUE(o.hold);
  o = w.Step(400, -39.0, true, 0, 0, 0, kNone);         // the own merge now holds the whole team
  EXPECT_TRUE(Has(o, Event::kReleaseTeamJoined));
  EXPECT_EQ(w.phase(), Phase::kReleased);
  EXPECT_STREQ(w.release_cause(), "team_joined");
  EXPECT_FALSE(o.hold);
  EXPECT_FALSE(o.guidance);
}

TEST(WholeTeamHold, ReleasesOnMaxWaitAndNeverReturns) {
  WholeTeamHold w(Config());
  w.Start(100, false);
  auto o = w.Step(150, -38, false, 0, 0, 0, kNone);
  ASSERT_EQ(w.phase(), Phase::kHolding);
  o = w.Step(150 + 139.9, -38, false, 0, 0, 0, kNone);
  EXPECT_TRUE(o.hold);
  o = w.Step(150 + 140.0, -38, false, 0, 0, 0, kNone);
  EXPECT_TRUE(Has(o, Event::kReleaseMaxWait));
  EXPECT_STREQ(w.release_cause(), "max_wait");
  EXPECT_FALSE(o.hold);
  EXPECT_FALSE(o.guidance);
  // No return by itself: a strong level, a late team join, anything later changes nothing.
  for (double t = 300; t < 900; t += 10) {
    o = w.Step(t, -30, t > 500, 0, 0, 0, kNone);
    EXPECT_FALSE(o.hold);
    EXPECT_FALSE(o.guidance);
    EXPECT_FALSE(o.goal);
    EXPECT_TRUE(o.events.empty());
  }
  EXPECT_EQ(w.phase(), Phase::kReleased);
  EXPECT_STREQ(w.release_cause(), "max_wait");
}

TEST(WholeTeamHold, TeamJoinedBeforeArrivalReleasesWithoutHold) {
  WholeTeamHold w(Config());
  w.Start(100, false);
  auto o = w.Step(120, -50, true, 0, 0, 0, kNone);
  EXPECT_TRUE(Has(o, Event::kReleaseTeamJoined));
  EXPECT_FALSE(Has(o, Event::kHoldStart));
  EXPECT_FALSE(o.guidance);
  EXPECT_EQ(w.phase(), Phase::kReleased);
}

TEST(WholeTeamHold, WholeTeamAtTheJoinDoesNothing) {
  WholeTeamHold w(Config());
  w.Start(100, true);
  EXPECT_EQ(w.phase(), Phase::kReleased);
  const auto o = w.Step(101, -30, true, 0, 0, 0, kNone);
  EXPECT_FALSE(o.guidance);
  EXPECT_FALSE(o.hold);
}

TEST(WholeTeamHold, MaxWaitCountsFromTheHoldNotFromTheJoin) {
  WholeTeamHold w(Config());
  w.Start(100, false);
  w.Step(300, -39, false, 0, 0, 0, kNone);   // arrives 200 s after the join
  const auto o = w.Step(300 + 100, -39, false, 0, 0, 0, kNone);
  EXPECT_TRUE(o.hold);
}

TEST(WholeTeamHold, KeepsItsDistanceFromAJoinedTeammateAtTheHold) {
  WholeTeamHold w(Config(2.0));
  w.Start(100, false);
  std::vector<MatePose> mates{{"robot2", 0.6, 0.0, 0.0, 149.0}};   // 0.6 m away, as Scout and ANYmal in GBPhKj
  auto o = w.Step(150, -39, false, 0, 0, 0, mates);
  EXPECT_TRUE(Has(o, Event::kArrival));
  EXPECT_TRUE(Has(o, Event::kSpacingStart));
  EXPECT_EQ(w.phase(), Phase::kSpacing);
  EXPECT_FALSE(o.hold);
  ASSERT_TRUE(o.goal);
  EXPECT_NEAR(o.gx, 0.6 - 2.5, 1e-9);   // 2.5 m from the teammate, on its far side from it
  EXPECT_NEAR(o.gy, 0.0, 1e-9);
  o = w.Step(155, -39, false, -1.0, 0, 0, mates);   // 1.6 m: still too close
  EXPECT_TRUE(o.goal);
  o = w.Step(160, -40.5, false, -1.6, 0, 0, mates);   // 2.2 m: hold here (the level may have dropped a little)
  EXPECT_TRUE(Has(o, Event::kHoldStart));
  EXPECT_TRUE(o.hold);
  EXPECT_FALSE(o.goal);
  EXPECT_FALSE(w.spacing_timed_out());
  o = w.Step(160 + 140, -41, false, -1.6, 0, 0, mates);
  EXPECT_TRUE(Has(o, Event::kReleaseMaxWait));
}

TEST(WholeTeamHold, SpacingGivesUpAfterItsTimeoutAndIgnoresStalePoses) {
  WholeTeamHold w(Config(2.0));
  w.Start(100, false);
  std::vector<MatePose> mates{{"robot2", 1.0, 0.0, 0.0, 149.0}};
  w.Step(150, -39, false, 0, 0, 0, mates);
  ASSERT_EQ(w.phase(), Phase::kSpacing);
  mates[0].stamp = 175.0;   // still fresh, the robot is blocked and does not get away
  auto o = w.Step(179.9, -39, false, 0, 0, 0, mates);
  EXPECT_EQ(w.phase(), Phase::kSpacing);
  o = w.Step(180.0, -39, false, 0, 0, 0, mates);
  EXPECT_TRUE(Has(o, Event::kHoldStart));
  EXPECT_TRUE(w.spacing_timed_out());

  WholeTeamHold stale(Config(2.0));
  stale.Start(100, false);
  std::vector<MatePose> old{{"robot2", 0.5, 0.0, 0.0, 130.0}};   // 20 s old: not used
  o = stale.Step(150, -39, false, 0, 0, 0, old);
  EXPECT_TRUE(Has(o, Event::kHoldStart));
  EXPECT_FALSE(Has(o, Event::kSpacingStart));
}

TEST(WholeTeamHold, NoSpacingWhenDisabled) {
  WholeTeamHold w(Config(0.0));
  w.Start(100, false);
  std::vector<MatePose> mates{{"robot2", 0.3, 0.0, 0.0, 149.0}};
  const auto o = w.Step(150, -39, false, 0, 0, 0, mates);
  EXPECT_TRUE(Has(o, Event::kHoldStart));
  EXPECT_TRUE(o.hold);
}

TEST(WholeTeamHold, TeamJoinedDuringSpacingReleases) {
  WholeTeamHold w(Config(2.0));
  w.Start(100, false);
  std::vector<MatePose> mates{{"robot2", 0.5, 0.0, 0.0, 149.0}};
  w.Step(150, -39, false, 0, 0, 0, mates);
  const auto o = w.Step(152, -39, true, 0, 0, 0, mates);
  EXPECT_TRUE(Has(o, Event::kReleaseTeamJoined));
  EXPECT_FALSE(o.goal);
  EXPECT_FALSE(o.hold);
}
