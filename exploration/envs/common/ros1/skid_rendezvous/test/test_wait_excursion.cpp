// WaitExcursion (skid_rendezvous/wait_excursion.hpp): waiting at the anchor by nearby exploration.
#include "skid_rendezvous/wait_excursion.hpp"
#include "skid_rendezvous/whole_team_hold.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <functional>

using skid_rendezvous::WaitConfig;
using skid_rendezvous::WaitExcursion;
using Phase = WaitExcursion::Phase;

namespace {

WaitConfig Config() {
  WaitConfig c;
  c.hold_dbm = -40;
  c.prior_speed = 0.5;
  c.speed_after_s = 1e9;   // the prior speed throughout, unless a test measures it
  return c;
}

bool Has(const WaitExcursion::Output& out, const std::string& name, const std::string& cause = "*") {
  for (const auto& e : out.events)
    if (e.name == name && (cause == "*" || e.cause == cause)) return true;
  return false;
}

// Steps at 10 Hz from t0 to t1; pose(t) gives the position; returns the outputs.
std::vector<WaitExcursion::Output> Drive(WaitExcursion& w, double t0, double t1,
                                       const std::function<std::pair<double, double>(double)>& pose,
                                       bool joined = false, std::set<std::string> unjoined = {"robot2"}) {
  std::vector<WaitExcursion::Output> outs;
  for (double t = t0; t < t1 - 1e-9; t += 0.1) {
    const auto p = pose(t);
    outs.push_back(w.Step(t, p.first, p.second, 0, joined, unjoined));
  }
  return outs;
}
bool Any(const std::vector<WaitExcursion::Output>& outs, const std::string& name, const std::string& cause = "*") {
  for (const auto& o : outs) if (Has(o, name, cause)) return true;
  return false;
}
const std::pair<double, double> kAnchor{0, 0};

}  // namespace

TEST(WaitExcursion, IdleUntilBegunThenDwellsThenExplores) {
  WaitExcursion w(Config(), "robot1");
  auto out = w.Step(0, 0, 0, 0, false, {"robot2"});
  EXPECT_FALSE(out.active);
  w.Begin(1, 0, 0, 0);
  auto outs = Drive(w, 1, 10.9, [](double) { return kAnchor; });
  EXPECT_TRUE(outs.back().active && outs.back().hold) << "held during the 10 s dwell";
  outs = Drive(w, 10.9, 11.5, [](double) { return kAnchor; });
  EXPECT_TRUE(Any(outs, "wait_excursion"));
  EXPECT_EQ(w.phase(), Phase::kOut);
  EXPECT_TRUE(outs.back().active && !outs.back().hold && !outs.back().goal) << "the planner explores";
}

TEST(WaitExcursion, TurnsBackOnReturnTimeAndDrivesBackAlongTheTrack) {
  WaitExcursion w(Config(), "robot1");
  w.Begin(0, 0, 0, 0);
  Drive(w, 0, 10.05, [](double) { return kAnchor; });
  // out at 1 m/s along x: return estimate = distance / 0.5 m/s reaches 45 s at 22.5 m, before 45 s away
  auto outs = Drive(w, 10.05, 40, [](double t) { return std::make_pair(t - 10.05, 0.0); });
  ASSERT_TRUE(Any(outs, "wait_turn_back", "return_time"));
  EXPECT_EQ(w.phase(), Phase::kBack);
  const auto& last = outs.back();
  EXPECT_TRUE(last.goal);
  EXPECT_LT(last.gx, 22.5) << "the way-back goal lies behind the robot on its track";
  // drive back to the anchor
  outs = Drive(w, 40, 65, [](double t) { return std::make_pair(std::max(0.0, 22.5 - (t - 40)), 0.0); });
  EXPECT_TRUE(Any(outs, "wait_at_anchor"));
  EXPECT_EQ(w.phase(), Phase::kDwell);
}

TEST(WaitExcursion, TurnsBackAfterReturnTimeAwayEvenNearby) {
  WaitExcursion w(Config(), "robot1");
  w.Begin(0, 0, 0, 0);
  Drive(w, 0, 10.05, [](double) { return kAnchor; });
  // circling 2-4 m from the anchor: the track is cut at every loop, so the return estimate stays small
  auto outs = Drive(w, 10.05, 56, [](double t) { return std::make_pair(3 + std::cos(t), std::sin(t)); });
  EXPECT_TRUE(Any(outs, "wait_turn_back", "time_away"));
  EXPECT_FALSE(Any(outs, "wait_turn_back", "return_time"));
  EXPECT_LT(w.ReturnEstimate(), 20.0);
}

TEST(WaitExcursion, TurnsBackWhenAMateReportsItsArrival) {
  WaitExcursion w(Config(), "robot1");
  w.Begin(0, 0, 0, 0);
  Drive(w, 0, 10.05, [](double) { return kAnchor; });
  Drive(w, 10.05, 15, [](double t) { return std::make_pair((t - 10.05) * 0.5, 0.0); });
  w.MateLevel("robot2", 15, -50);   // below the hold level: not arrived
  auto outs = Drive(w, 15, 16, [](double) { return std::make_pair(2.5, 0.0); });
  EXPECT_FALSE(Any(outs, "wait_turn_back"));
  w.MateLevel("robot2", 16, -38);
  outs = Drive(w, 16, 17, [](double) { return std::make_pair(2.5, 0.0); });
  EXPECT_TRUE(Any(outs, "wait_turn_back", "mate_arrival"));
}

TEST(WaitExcursion, NothingReachableGivesRingTripsOppositeFirstUntilTheSpan) {
  WaitConfig c = Config();
  WaitExcursion w(c, "robot1");
  w.Begin(0, 0, 0, 0);
  Drive(w, 0, 10.05, [](double) { return kAnchor; });
  auto outs = Drive(w, 10.05, 26, [](double) { return std::make_pair(0.5, 0.0); });   // stuck 0.5 m out
  ASSERT_TRUE(Any(outs, "wait_turn_back", "nothing_reachable"));
  Drive(w, 26, 27, [](double) { return kAnchor; });   // back, dwell
  outs = Drive(w, 27, 37.2, [](double) { return kAnchor; });
  ASSERT_TRUE(Any(outs, "wait_ring_trip"));
  ASSERT_EQ(w.phase(), Phase::kRing);
  const double r = w.RingRadius();
  EXPECT_DOUBLE_EQ(r, 6.0) << "min(6 m, 0.5 m/s * 45 s / 1.5 = 15 m)";
  EXPECT_NEAR(outs.back().gx, 6.0, 1e-9);   // point 0
  outs = Drive(w, 37.2, 38, [](double) { return std::make_pair(6.0, 0.0); });
  EXPECT_TRUE(Any(outs, "wait_ring_point"));
  Drive(w, 38, 39, [](double) { return kAnchor; });
  outs = Drive(w, 39, 49.2, [](double) { return kAnchor; });
  ASSERT_EQ(w.phase(), Phase::kRing);
  EXPECT_NEAR(outs.back().gx, -6.0, 1e-9) << "the opposite point next";
  Drive(w, 49.2, 50, [](double) { return std::make_pair(-6.0, 0.0); });
  EXPECT_DOUBLE_EQ(w.RingSpan(), 12.0);
  Drive(w, 50, 51, [](double) { return kAnchor; });
  outs = Drive(w, 51, 61.2, [](double) { return kAnchor; });
  EXPECT_TRUE(Any(outs, "wait_excursion")) << "span >= 10 m: exploration again";
  EXPECT_EQ(w.phase(), Phase::kOut);
}

TEST(WaitExcursion, RingRadiusIsBoundedByTheReturnTimeOfASlowRobot) {
  WaitConfig c = Config();
  c.prior_speed = 0.176;   // the ANYmal's achieved speed
  WaitExcursion w(c, "robot2");
  EXPECT_NEAR(w.RingRadius(), 0.176 * 45 / 1.5, 1e-9);   // 5.28 m
}

TEST(WaitExcursion, AchievedSpeedIsMeasuredOnlineAfterEnoughMotion) {
  WaitConfig c = Config();
  c.speed_after_s = 20;
  WaitExcursion w(c, "robot1");
  w.Begin(0, 0, 0, 0);
  Drive(w, 0, 10.05, [](double) { return kAnchor; });
  Drive(w, 10.05, 35, [](double t) { return std::make_pair(0.2 * (t - 10.05), 0.0); });
  EXPECT_NEAR(w.Speed(), 0.2, 0.01);
}

TEST(WaitExcursion, BeforeTheJoinTheWaitEndsAtTheLimitWithTheFarthestPointAsGoal) {
  WaitExcursion w(Config(), "robot3");
  w.Begin(0, 0, 0, 0);
  Drive(w, 0, 10.05, [](double) { return kAnchor; });
  Drive(w, 10.05, 30, [](double t) { return std::make_pair(0.5 * (t - 10.05), 0.0); });   // out to ~10 m
  Drive(w, 30, 199.9, [](double) { return std::make_pair(10.0, 0.0); });                  // (back, dwell, ...)
  auto outs = Drive(w, 199.9, 200.2, [](double) { return std::make_pair(1.0, 0.0); });
  ASSERT_TRUE(Any(outs, "wait_release", "limit"));
  EXPECT_TRUE(Any(outs, "wait_release_goal"));
  EXPECT_EQ(w.phase(), Phase::kReleaseGoal);
  EXPECT_TRUE(outs.back().goal);
  EXPECT_NEAR(outs.back().gx, 10.0, 0.6) << "the farthest point of the trips";
  EXPECT_TRUE(w.released());
}

TEST(WaitExcursion, AfterTheJoinThereIsNoLimitOfItsOwn) {
  WaitExcursion w(Config(), "robot1");
  w.Begin(0, 0, 0, 0);
  auto outs = Drive(w, 0, 300, [](double) { return kAnchor; }, true, {"robot3"});
  EXPECT_FALSE(Any(outs, "wait_release"));
  w.Release(300, "max_wait", &outs.back());
  EXPECT_TRUE(w.released());
}

TEST(WaitExcursion, AfterReleaseComesBackOnAnArrivalMessageAndPeriodicallyUntilTheTeamIsJoined) {
  WaitConfig c = Config();
  WaitExcursion w(c, "robot3");
  w.Begin(0, 0, 0, 0);
  WaitExcursion::Output out;
  w.Release(1, "max_wait", &out);   // no trip yet: no release goal
  ASSERT_EQ(w.phase(), Phase::kReleased);
  auto outs = Drive(w, 1, 50, [](double t) { return std::make_pair(0.3 * t, 0.0); }, true, {"robot2"});
  EXPECT_FALSE(Any(outs, "wait_revisit"));
  w.MateLevel("robot2", 50, -35);
  outs = Drive(w, 50, 51, [](double) { return std::make_pair(15.0, 0.0); }, true, {"robot2"});
  ASSERT_TRUE(Any(outs, "wait_revisit", "mate_arrival"));
  EXPECT_TRUE(outs.back().goal);
  outs = Drive(w, 51, 70, [](double t) { return std::make_pair(std::max(0.0, 15 - (t - 51)), 0.0); }, true, {"robot2"});
  EXPECT_TRUE(Any(outs, "wait_at_anchor", "revisit"));
  // the same arrival does not call it back twice; without messages, every revisit_s
  outs = Drive(w, 70, 200, [](double t) { return std::make_pair(0.2 * (t - 70), 0.0); }, true, {"robot2"});
  EXPECT_FALSE(Any(outs, "wait_revisit", "mate_arrival"));
  EXPECT_TRUE(Any(outs, "wait_revisit", "period"));
  // team joined: done
  outs = Drive(w, 200, 260, [](double) { return kAnchor; }, true, {});
  EXPECT_EQ(w.phase(), Phase::kDone);
  EXPECT_FALSE(outs.back().active);
}

// Two or more robots not joined to each other at the anchor: stand dwell + one guided check, then one at a time.
namespace {
struct Team {
  std::vector<std::string> names;
  std::vector<WaitExcursion> robots;
  std::vector<std::pair<double, double>> pose;
  std::vector<double> level;
  explicit Team(const std::vector<std::string>& n) : names(n) {
    for (const auto& name : n) robots.emplace_back(Config(), name);
    pose.assign(n.size(), kAnchor);
    level.assign(n.size(), -35);
  }
  std::set<std::string> Unjoined(std::size_t i, const std::set<std::string>& joined_pairs) const {
    std::set<std::string> u;
    for (std::size_t j = 0; j < names.size(); ++j)
      if (j != i && !joined_pairs.count(names[std::min(i, j)] + names[std::max(i, j)])) u.insert(names[j]);
    return u;
  }
  // one 0.1 s tick: messages every 1 s (keyframes), a robot on a trip moves 0.5 m/s out then back
  std::vector<WaitExcursion::Output> Tick(double t, const std::set<std::string>& joined_pairs = {}) {
    std::vector<WaitExcursion::Output> outs;
    for (std::size_t i = 0; i < robots.size(); ++i) {
      if (std::fmod(t + 1e-6, 1.0) < 0.1)
        for (std::size_t j = 0; j < robots.size(); ++j)
          if (j != i) robots[i].MateLevel(names[j], t, level[j]);
      outs.push_back(robots[i].Step(t, pose[i].first, pose[i].second, 0, false, Unjoined(i, joined_pairs)));
    }
    for (std::size_t i = 0; i < robots.size(); ++i) {
      const auto& o = outs[i];
      if (o.goal) {   // drive toward the goal
        const double dx = o.gx - pose[i].first, dy = o.gy - pose[i].second, d = std::hypot(dx, dy);
        if (d > 1e-6) { pose[i].first += dx / d * std::min(d, 0.05); pose[i].second += dy / d * std::min(d, 0.05); }
      } else if (!o.hold && o.active) {
        pose[i].first += 0.05;   // the planner explores outward
      }
      level[i] = std::hypot(pose[i].first, pose[i].second) < 1.5 ? -35 : -50;
    }
    return outs;
  }
};
}  // namespace

TEST(WaitExcursion, TwoUnjoinedRobotsStandThenTakeTurnsLowerNameStaysFirstAndStopOnJoin) {
  Team team({"robot1", "robot3"});
  for (auto& r : team.robots) r.Begin(0, 0, 0, 0);
  const double stand = Config().group_stand_s(), slot = Config().group_slot_s();
  EXPECT_DOUBLE_EQ(stand, 25.0);
  std::vector<std::string> movers;
  bool both_held_before_stand = true;
  for (double t = 0; t < stand + 2 * slot; t += 0.1) {
    const auto outs = team.Tick(t);
    if (t > 2 && t < stand - 0.5 && !(outs[0].hold && outs[1].hold)) both_held_before_stand = false;
    for (std::size_t i = 0; i < outs.size(); ++i)
      if (Has(outs[i], "wait_group_turn")) movers.push_back(team.names[i]);
    if (t > stand) EXPECT_FALSE(!outs[0].hold && !outs[1].hold) << "never both away, t=" << t;
  }
  EXPECT_TRUE(both_held_before_stand);
  EXPECT_EQ(movers, (std::vector<std::string>{"robot3", "robot1"}));
  // joined: the group ends
  std::vector<WaitExcursion::Output> outs;
  for (double t = stand + 2 * slot; t < stand + 2 * slot + 2; t += 0.1) {
    outs = team.Tick(t, {"robot1robot3"});
    if (Has(outs[0], "wait_group_end")) break;
  }
  EXPECT_TRUE(Has(outs[0], "wait_group_end"));
}

TEST(WaitExcursion, ThreeUnjoinedRobotsMoveOneAtATimeInNameOrderSecondFirst) {
  Team team({"robot1", "robot2", "robot3"});
  for (auto& r : team.robots) r.Begin(0, 0, 0, 0);
  const double stand = Config().group_stand_s(), slot = Config().group_slot_s();
  std::vector<std::string> movers;
  for (double t = 0; t < stand + 3 * slot; t += 0.1) {
    const auto outs = team.Tick(t);
    int away = 0;
    for (std::size_t i = 0; i < outs.size(); ++i) {
      if (Has(outs[i], "wait_group_turn")) movers.push_back(team.names[i]);
      if (!outs[i].hold) ++away;
    }
    if (t > 2) EXPECT_LE(away, 1) << "t=" << t;
  }
  EXPECT_EQ(movers, (std::vector<std::string>{"robot2", "robot3", "robot1"}));
}

// Steps at 10 Hz from t0 to t1 driving the robot toward the wait's goal at `speed` (straight, as a drone flies:
// corners of the track are cut); returns the outputs and leaves the pose in *p.
std::vector<WaitExcursion::Output> Follow(WaitExcursion& w, double t0, double t1, std::pair<double, double>* p,
                                          double speed, bool joined = false,
                                          std::set<std::string> unjoined = {"robot2"}) {
  std::vector<WaitExcursion::Output> outs;
  for (double t = t0; t < t1 - 1e-9; t += 0.1) {
    outs.push_back(w.Step(t, p->first, p->second, 0, joined, unjoined));
    const auto& o = outs.back();
    if (!o.goal) continue;
    const double dx = o.gx - p->first, dy = o.gy - p->second, d = std::hypot(dx, dy), s = std::min(d, speed * 0.1);
    if (d > 1e-9) { p->first += s * dx / d; p->second += s * dy / d; }
  }
  return outs;
}

// anchor_run_qe2h41 (drone, sim 263-383 s): the way back passed a spur of the track (a short hairpin at its end)
// without coming within ahead_m/2 of the spur's tip; at the track point where it stood, the point ahead_m back
// along the track from that tip was that very point: the goal was where the robot already was, until the back
// timeout (120 s). The poses are the logged ones (the track every >= 0.5 m, the return at 1 Hz).
TEST(WaitExcursion, WayBackPastASpurOfTheTrackStillReachesTheAnchor) {
  const std::pair<double, double> anchor{25.93, -2.74};
  const std::vector<std::pair<double, double>> out_track = {
      {27.18, -2.06}, {27.86, -1.65}, {27.78, -1.08}, {27.13, -0.65}, {26.29, -0.20}, {25.82, 0.01}, {25.01, 0.46},
      {24.45, 1.07},  {23.87, 1.68},  {23.25, 2.34},  {22.90, 2.71},  {22.23, 3.41}, {21.87, 3.78}, {21.45, 4.19},
      {21.05, 4.60},  {20.64, 5.01},  {20.23, 5.41},  {19.82, 5.82},  {19.42, 6.22}, {19.01, 6.63}, {18.70, 7.06},
      {18.41, 7.49},  {18.07, 7.95},  {18.89, 8.53},  {19.39, 8.74},  {19.88, 8.96}};
  const std::vector<std::pair<double, double>> way_back = {
      {20.37, 9.18}, {20.79, 9.35}, {20.95, 9.36}, {20.85, 9.16}, {20.61, 8.83}, {20.34, 8.46}, {20.08, 8.08},
      {19.81, 7.71}, {19.54, 7.34}, {19.27, 6.98}, {19.07, 6.70}, {19.01, 6.62}};
  WaitExcursion w(Config());
  w.Begin(0, anchor.first, anchor.second, 0);
  Drive(w, 0, 10.15, [&](double) { return anchor; });
  ASSERT_EQ(w.phase(), Phase::kOut);
  double t = 10.15;
  for (const auto& p : out_track) { w.Step(t, p.first, p.second, 0, false, {"robot2"}); t += 1.0; }
  std::pair<double, double> p = out_track.back();
  while (w.phase() != Phase::kBack && t < 120) { w.Step(t, p.first, p.second, 0, false, {"robot2"}); t += 0.1; }
  ASSERT_EQ(w.phase(), Phase::kBack);
  for (const auto& q : way_back) { w.Step(t, q.first, q.second, 0, false, {"robot2"}); t += 1.0; }
  p = way_back.back();
  const auto first = w.Step(t, p.first, p.second, 0, false, {"robot2"});
  ASSERT_TRUE(first.goal);
  EXPECT_GT(std::hypot(first.gx - p.first, first.gy - p.second), 1.0) << "the goal is where the robot stands";
  const auto outs = Follow(w, t + 0.1, t + 60, &p, 0.5);
  EXPECT_TRUE(Any(outs, "wait_at_anchor"));
  EXPECT_FALSE(Any(outs, "wait_back_timeout"));
}

// anchor_run_qe2h41 (drone): the verified joint map ended the pre-merge phase before coop/joined came; the
// inlet now starts the whole-team hold there as at the join (team joined: released at once), and that release
// ends the wait. Here: the release reaching a robot on a trip ends its wait (release goal, then done).
TEST(WaitExcursion, ReleaseOnATripWithTheTeamJoinedEndsTheWait) {
  WaitExcursion w(Config());
  w.Begin(0, 0, 0, 0);
  Drive(w, 0, 10.15, [](double) { return kAnchor; });
  Drive(w, 10.15, 20, [](double t) { return std::make_pair((t - 10.05) * 0.5, 0.0); });
  ASSERT_EQ(w.phase(), Phase::kOut);
  skid_rendezvous::WholeTeamHold hold;
  hold.Start(20, /*team_joined=*/true);
  ASSERT_EQ(hold.phase(), skid_rendezvous::WholeTeamHold::Phase::kReleased);
  WaitExcursion::Output out;
  w.Release(20, hold.release_cause(), &out);
  EXPECT_TRUE(w.released());
  std::pair<double, double> p{(20 - 10.05) * 0.5, 0.0};
  const auto outs = Follow(w, 20, 80, &p, 0.5, /*joined=*/true, /*unjoined=*/{});
  EXPECT_TRUE(Any(outs, "wait_done", "team_joined"));
  EXPECT_EQ(w.phase(), Phase::kDone);
  EXPECT_FALSE(outs.back().active);
}
