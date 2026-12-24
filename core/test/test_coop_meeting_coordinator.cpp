// skid_coop's MeetingCoordinator (exploration/envs/common/ros1/skid_coop/include, ROS-free): when a natural meeting
// (fusion_complete) starts. Switch off (default): the join, then a same-topology map revision after an anchor signal
// and 8 m of motion. SKID_MEET_MATE_PROXIMITY_M: a joined teammate in range again after the pair parted.
// SKID_MEET_MATE_REGISTER: that meeting as one ordered episode; SKID_MEET_MATE_REGISTER_AT: when it registers.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "skid_coop/meeting_coordinator.hpp"

using skid_coop::MeetingCoordinator;
using Events = std::vector<MeetingCoordinator::Event>;
using V = Eigen::Vector3d;

namespace {

const std::vector<std::string> kTeam{"robot1", "robot2", "robot3"};

int count(const Events& ev, const std::string& name)
{
    int n = 0;
    for (const auto& e : ev) n += e.name == name;
    return n;
}
const MeetingCoordinator::Event* find(const Events& ev, const std::string& name)
{
    for (const auto& e : ev)
        if (e.name == name) return &e;
    return nullptr;
}

// one world frame for every robot unless a test says otherwise: the teammate's pose as this robot holds it (its own
// frame) and as the teammate's odometry has it are the same numbers
void mate(MeetingCoordinator& c, const std::string& name, const V& p, double t)
{
    c.matePosition(name, p, t);
    c.mateOdometry(name, p, t);
}

// robot1 joined with robot2 and robot3 at the origin at t = 100 (the join's own fusion_complete taken)
MeetingCoordinator joined(double range_m)
{
    MeetingCoordinator c("robot1");
    c.setMateProximity(range_m);
    c.mapState(2, kTeam, "t0", V(0, 0, 0), 100);
    const Events ev = c.takeEvents();
    EXPECT_EQ(count(ev, "fusion_complete"), 1);
    return c;
}

// ---- switch off: as before ---------------------------------------------------------------------------------------

TEST(MeetingCoordinator, OffJoinIsOneFusionWithTheFirstOtherName)
{
    MeetingCoordinator c("robot2");
    EXPECT_FALSE(c.mateProximity());
    c.mapState(2, kTeam, "t0", V(0, 0, 0), 10);
    const Events ev = c.takeEvents();
    ASSERT_EQ(ev.size(), 2u);
    EXPECT_EQ(ev[0].name, "map_state");
    EXPECT_EQ(ev[1].name, "fusion_complete");
    EXPECT_EQ(ev[1].mate, "robot1");
    EXPECT_EQ(ev[1].revision, "2|t0");
    EXPECT_LT(ev[1].dist_m, 0) << "no proximity field without the switch";
    EXPECT_TRUE(ev[1].why.empty());
    EXPECT_TRUE(ev[1].mates.empty());
}

TEST(MeetingCoordinator, OffSameTopologyNeedsAnAnchorSignalAndEightMetres)
{
    MeetingCoordinator c("robot1");
    c.mapState(2, kTeam, "t0", V(0, 0, 0), 10);
    c.takeEvents();
    c.mapState(2, kTeam, "t1", V(20, 0, 0), 20);
    EXPECT_TRUE(c.takeEvents().empty()) << "not armed";
    c.proximity(true, "post_join_guidance");
    c.proximity(false, "post_join_guidance");  // a falling edge does not disarm (as before)
    c.mapState(2, kTeam, "t2", V(7.9, 0, 0), 30);
    EXPECT_TRUE(c.takeEvents().empty()) << "moved < 8 m";
    c.mapState(2, kTeam, "t3", V(8.1, 0, 0), 40);
    Events ev = c.takeEvents();
    ASSERT_EQ(count(ev, "fusion_complete"), 1);
    EXPECT_EQ(find(ev, "fusion_complete")->mate, "robot2") << "the first other name (as before)";
    c.mapState(2, kTeam, "t4", V(30, 0, 0), 50);
    EXPECT_TRUE(c.takeEvents().empty()) << "the episode is used up";
}

TEST(MeetingCoordinator, OffIgnoresTeammatePositionsAndTicks)
{
    MeetingCoordinator c("robot1");
    c.mapState(2, kTeam, "t0", V(0, 0, 0), 10);
    c.takeEvents();
    for (double t = 11; t < 200; t += 1) {
        mate(c, "robot2", V(t < 100 ? 100 : 1, 0, 0), t);
        c.tick(V(t, 0, 0), t);
    }
    EXPECT_TRUE(c.takeEvents().empty());
    c.setMateProximity(0.0);
    c.tick(V(500, 0, 0), 300);
    EXPECT_TRUE(c.takeEvents().empty());
}

// ---- SKID_MEET_MATE_PROXIMITY_M ----------------------------------------------------------------------------------

TEST(MeetingCoordinator, TeammateInsideAtTheJoinIsNearButNotArmed)
{
    MeetingCoordinator c = joined(30);
    mate(c, "robot2", V(1, 0, 0), 101);
    c.tick(V(0, 0, 0), 101);
    Events ev = c.takeEvents();
    ASSERT_EQ(count(ev, "mate_proximity_enter"), 1);
    EXPECT_FALSE(find(ev, "mate_proximity_enter")->armed);
    EXPECT_EQ(find(ev, "mate_proximity_enter")->why, "first_seen");
    // both drive off together 20 m (inside R all the time): no meeting
    for (double t = 102; t < 200; t += 1) {
        mate(c, "robot2", V(1 + 0.3 * (t - 101), 0, 0), t);
        c.tick(V(0.3 * (t - 101), 0, 0), t);
    }
    EXPECT_TRUE(c.takeEvents().empty());
}

TEST(MeetingCoordinator, EnterAfterPartingMeetsOnceAndNamesTheRobotInRange)
{
    MeetingCoordinator c = joined(30);
    mate(c, "robot2", V(1, 0, 0), 101);
    mate(c, "robot3", V(2, 0, 0), 101);
    c.tick(V(0, 0, 0), 101);
    c.takeEvents();
    // robot3 goes far and returns; robot2 (the first other name) stays far away
    mate(c, "robot2", V(0, 200, 0), 150);
    mate(c, "robot3", V(100, 0, 0), 150);
    c.tick(V(0, 0, 0), 150);
    Events ev = c.takeEvents();
    EXPECT_EQ(count(ev, "mate_proximity_leave"), 2);
    EXPECT_EQ(count(ev, "fusion_complete"), 0);
    mate(c, "robot2", V(0, 200, 0), 300);
    mate(c, "robot3", V(29, 0, 0), 300);
    c.tick(V(0, 0, 0), 300);
    ev = c.takeEvents();
    ASSERT_EQ(count(ev, "mate_proximity_enter"), 1);
    EXPECT_TRUE(find(ev, "mate_proximity_enter")->armed);
    EXPECT_NEAR(find(ev, "mate_proximity_enter")->dist_m, 29.0, 1e-9);
    EXPECT_NEAR(find(ev, "mate_proximity_enter")->age_s, 0.0, 1e-9);
    ASSERT_EQ(count(ev, "fusion_complete"), 1) << "robot3 moved >= 8 m since the join: the pair's gate";
    const auto* f = find(ev, "fusion_complete");
    EXPECT_EQ(f->mate, "robot3");
    EXPECT_EQ(f->mates, "robot3");
    EXPECT_EQ(f->revision, "proximity|1");
    // staying in range: nothing more, whatever they do inside R + margin
    for (double t = 301; t < 400; t += 1) {
        mate(c, "robot3", V(29 + 5.5 * std::sin(t), 0, 0), t);
        c.tick(V(0.5 * (t - 300), 0, 0), t);
    }
    EXPECT_EQ(count(c.takeEvents(), "fusion_complete"), 0);
}

TEST(MeetingCoordinator, HysteresisLeavesOnlyBeyondRangePlusMargin)
{
    MeetingCoordinator c = joined(30);
    auto at = [&](double d, double t) {
        mate(c, "robot2", V(d, 0, 0), t);
        c.tick(V(0, 0, 0), t);
        return c.takeEvents();
    };
    at(50, 101);                                   // far
    EXPECT_EQ(count(at(29.9, 110), "mate_proximity_enter"), 1);
    for (double t = 111, d = 28; t < 140; t += 1, d = d < 31 ? 34.9 : 28)   // chatter between 28 and 34.9 m
        EXPECT_TRUE(at(d, t).empty()) << d;
    EXPECT_EQ(count(at(35.1, 140), "mate_proximity_leave"), 1);
    EXPECT_TRUE(at(30.5, 141).empty()) << "between R and R + margin from outside: still far";
    EXPECT_EQ(count(at(29.0, 142), "mate_proximity_enter"), 1);
}

TEST(MeetingCoordinator, EightMetreGateHoldsUntilEitherRobotMoved)
{
    MeetingCoordinator c = joined(30);
    mate(c, "robot2", V(40, 0, 0), 101);   // its place at the join as far as known: 40 m away
    c.tick(V(0, 0, 0), 101);
    c.takeEvents();
    mate(c, "robot2", V(33, 0, 0), 110);   // moved 7 m, own 0 m ...
    c.tick(V(3.5, 0, 0), 110);                    // ... own 3.5 m: 29.5 m apart
    Events ev = c.takeEvents();
    EXPECT_EQ(count(ev, "mate_proximity_enter"), 1);
    ASSERT_EQ(count(ev, "mate_meeting_held"), 1);
    EXPECT_EQ(find(ev, "mate_meeting_held")->why, "not_moved_8m");
    EXPECT_EQ(count(ev, "fusion_complete"), 0);
    mate(c, "robot2", V(33, 0, 0), 112);
    c.tick(V(3.6, 0, 0), 112);
    EXPECT_TRUE(c.takeEvents().empty()) << "the reason is said once";
    mate(c, "robot2", V(31.9, 0, 0), 114);  // the teammate has now moved 8.1 m: this robot (3.6 m) meets too
    c.tick(V(3.6, 0, 0), 114);
    ev = c.takeEvents();
    ASSERT_EQ(count(ev, "fusion_complete"), 1);
    EXPECT_EQ(find(ev, "fusion_complete")->mate, "robot2");
}

TEST(MeetingCoordinator, FrameTransformJumpIsNotTeammateMotion)
{
    // The teammate stands still 40 m away (its own odometry says so). The merge refines the frame transform: its
    // position in this robot's frame jumps 12 m, into range. That arms (the robots believe they are near), but
    // nobody has moved 8 m: no meeting. Without the teammate's own-frame pose its apparent motion would have passed.
    MeetingCoordinator c = joined(30);
    c.matePosition("robot2", V(40, 0, 0), 101);
    c.mateOdometry("robot2", V(-3, 7, 0), 101);    // its own frame: other numbers altogether
    c.tick(V(0, 0, 0), 101);
    c.takeEvents();
    c.matePosition("robot2", V(28, 0, 0), 110);    // the transform changed
    c.mateOdometry("robot2", V(-3, 7, 0), 110);
    c.tick(V(0, 0, 0), 110);
    Events ev = c.takeEvents();
    EXPECT_EQ(count(ev, "mate_proximity_enter"), 1);
    ASSERT_EQ(count(ev, "mate_meeting_held"), 1);
    EXPECT_EQ(find(ev, "mate_meeting_held")->why, "not_moved_8m");
    EXPECT_EQ(count(ev, "fusion_complete"), 0);
    c.matePosition("robot2", V(20, 0, 0), 120);    // now it really drives 8.1 m (own frame, rotated axes)
    c.mateOdometry("robot2", V(-3, 15.1, 0), 120);
    c.tick(V(0, 0, 0), 120);
    EXPECT_EQ(count(c.takeEvents(), "fusion_complete"), 1);
}

TEST(MeetingCoordinator, WithoutTheTeammatesOwnFramePoseOnlyOwnMotionCounts)
{
    MeetingCoordinator c = joined(30);
    c.matePosition("robot2", V(100, 0, 0), 101);
    c.tick(V(0, 0, 0), 101);
    c.matePosition("robot2", V(20, 0, 0), 200);    // 80 m in this robot's frame, no own-frame pose received
    c.tick(V(0, 0, 0), 200);
    Events ev = c.takeEvents();
    ASSERT_EQ(count(ev, "mate_meeting_held"), 1);
    EXPECT_EQ(find(ev, "mate_meeting_held")->why, "not_moved_8m");
    c.matePosition("robot2", V(20, 0, 0), 202);
    c.tick(V(8.1, 0, 0), 202);
    EXPECT_EQ(count(c.takeEvents(), "fusion_complete"), 1);
}

TEST(MeetingCoordinator, BothRobotsOfAPairDecideAlike)
{
    // robot1 stands at its join place; robot2 drives 60 m away and comes back. Each judges its own pose and the
    // other's as received (2 s period, 1 s apart): both meet, within one period.
    MeetingCoordinator a = joined(30);
    MeetingCoordinator b("robot2");
    b.setMateProximity(30);
    b.mapState(2, kTeam, "t0", V(0, 0, 0), 100);
    b.takeEvents();
    double ta = -1, tb = -1;
    for (double t = 101; t < 500; t += 0.2) {
        const double x = t < 300 ? 0.3 * (t - 101) : 0.3 * (300 - 101) - 0.3 * (t - 300);
        const V p1(0, 0, 0), p2(std::max(1.0, x), 0, 0);
        const long k = std::lround((t - 101) / 0.2);
        if (k % 10 == 0) mate(a, "robot2", p2, t);
        if (k % 10 == 5) mate(b, "robot1", p1, t);
        a.tick(p1, t);
        b.tick(p2, t);
        if (count(a.takeEvents(), "fusion_complete")) { EXPECT_LT(ta, 0); ta = t; }
        if (count(b.takeEvents(), "fusion_complete")) { EXPECT_LT(tb, 0); tb = t; }
    }
    ASSERT_GT(ta, 0);
    ASSERT_GT(tb, 0);
    EXPECT_LE(std::abs(ta - tb), 2.0 + 1e-9);
}

TEST(MeetingCoordinator, ThreeRobotsInRangeAtOnceAreOneMeeting)
{
    MeetingCoordinator c = joined(30);
    mate(c, "robot2", V(100, 0, 0), 101);
    mate(c, "robot3", V(0, 100, 0), 101);
    c.tick(V(0, 0, 0), 101);
    c.takeEvents();
    mate(c, "robot2", V(20, 0, 0), 200);
    mate(c, "robot3", V(0, 10, 0), 200);
    c.tick(V(0, 0, 0), 200);
    Events ev = c.takeEvents();
    EXPECT_EQ(count(ev, "mate_proximity_enter"), 2);
    ASSERT_EQ(count(ev, "fusion_complete"), 1) << "one meeting, not one per teammate";
    EXPECT_EQ(find(ev, "fusion_complete")->mate, "robot3") << "the nearest";
    EXPECT_EQ(find(ev, "fusion_complete")->mates, "robot2,robot3");
    mate(c, "robot2", V(15, 0, 0), 210);
    mate(c, "robot3", V(0, 12, 0), 210);
    c.tick(V(9, 0, 0), 210);
    EXPECT_EQ(count(c.takeEvents(), "fusion_complete"), 0) << "both episodes were used by the one meeting";
}

TEST(MeetingCoordinator, ASecondTeammateArrivingLaterIsItsOwnMeeting)
{
    MeetingCoordinator c = joined(30);
    mate(c, "robot2", V(100, 0, 0), 101);
    mate(c, "robot3", V(0, 100, 0), 101);
    c.tick(V(0, 0, 0), 101);
    mate(c, "robot2", V(20, 0, 0), 200);
    c.tick(V(0, 0, 0), 200);
    EXPECT_EQ(count(c.takeEvents(), "fusion_complete"), 1);
    mate(c, "robot2", V(20, 0, 0), 300);
    mate(c, "robot3", V(0, 10, 0), 300);   // robot3 has moved 90 m since this robot's last fusion
    c.tick(V(0, 0, 0), 300);
    Events ev = c.takeEvents();
    ASSERT_EQ(count(ev, "fusion_complete"), 1);
    EXPECT_EQ(find(ev, "fusion_complete")->mate, "robot3");
    EXPECT_EQ(find(ev, "fusion_complete")->mates, "robot3");
    EXPECT_EQ(find(ev, "fusion_complete")->revision, "proximity|2");
}

TEST(MeetingCoordinator, StalePositionChangesNothingAndStartsNothing)
{
    MeetingCoordinator c = joined(30);              // max age 6 s
    mate(c, "robot2", V(100, 0, 0), 101);
    c.tick(V(0, 0, 0), 101);
    c.takeEvents();
    // the link went down at 101 s; this robot drives to where the teammate was: the old position is not judged
    for (double t = 108; t < 200; t += 1) c.tick(V(std::min(95.0, t - 100), 0, 0), t);
    EXPECT_TRUE(c.takeEvents().empty()) << "no enter on a position older than 6 s";
    // a fresh one arms; the node holds the meeting back; then the positions stop coming
    mate(c, "robot2", V(100, 0, 0), 200);
    c.tick(V(95, 0, 0), 200, "min_gap");
    Events ev = c.takeEvents();
    EXPECT_EQ(count(ev, "mate_proximity_enter"), 1);
    ASSERT_EQ(count(ev, "mate_meeting_held"), 1);
    EXPECT_EQ(find(ev, "mate_meeting_held")->why, "min_gap");
    c.tick(V(95, 0, 0), 206.0, "min_gap");
    EXPECT_TRUE(c.takeEvents().empty()) << "6 s old: still valid, the same reason is not repeated";
    c.tick(V(95, 0, 0), 207, nullptr);
    ev = c.takeEvents();
    ASSERT_EQ(ev.size(), 1u);
    EXPECT_EQ(ev[0].name, "mate_meeting_held");
    EXPECT_EQ(ev[0].why, "stale_position");
    EXPECT_EQ(ev[0].mates, "robot2");
    c.tick(V(95, 0, 0), 300, nullptr);
    EXPECT_TRUE(c.takeEvents().empty());
    mate(c, "robot2", V(100, 0, 0), 301);    // back: the armed episode meets
    c.tick(V(95, 0, 0), 301, nullptr);
    ev = c.takeEvents();
    ASSERT_EQ(count(ev, "fusion_complete"), 1);
    EXPECT_NEAR(find(ev, "fusion_complete")->age_s, 0.0, 1e-9);
}

TEST(MeetingCoordinator, HeldMeetingStartsWhenTheHoldEndsAndIsDroppedWhenThePairParts)
{
    MeetingCoordinator c = joined(30);
    mate(c, "robot2", V(100, 0, 0), 101);
    c.tick(V(0, 0, 0), 101);
    mate(c, "robot2", V(20, 0, 0), 200);
    c.tick(V(0, 0, 0), 200, "min_gap");
    EXPECT_EQ(count(c.takeEvents(), "fusion_complete"), 0);
    mate(c, "robot2", V(20, 0, 0), 202);
    c.tick(V(0, 0, 0), 202, nullptr);
    EXPECT_EQ(count(c.takeEvents(), "fusion_complete"), 1) << "held, then started";

    MeetingCoordinator d = joined(30);
    mate(d, "robot2", V(100, 0, 0), 101);
    d.tick(V(0, 0, 0), 101);
    mate(d, "robot2", V(20, 0, 0), 200);
    d.tick(V(0, 0, 0), 200, "min_gap");
    mate(d, "robot2", V(40, 0, 0), 202);     // gone again before the gap had passed
    d.tick(V(0, 0, 0), 202, "min_gap");
    mate(d, "robot2", V(40, 0, 0), 204);
    d.tick(V(0, 0, 0), 204, nullptr);
    EXPECT_EQ(count(d.takeEvents(), "fusion_complete"), 0);
}

TEST(MeetingCoordinator, OnAnchorSignalsAndMapRevisionsAloneStartNothing)
{
    MeetingCoordinator c = joined(30);
    c.proximity(true, "post_join_guidance");        // the pulse that armed robot1 in a recorded run
    c.proximity(false, "post_join_guidance");
    c.mapState(2, kTeam, "t1", V(20, 0, 0), 130);
    EXPECT_TRUE(c.takeEvents().empty());
    c.tick(V(20, 0, 0), 131);
    EXPECT_TRUE(c.takeEvents().empty());
}

TEST(MeetingCoordinator, OnAJoinNamesTheNewRobot)
{
    MeetingCoordinator c("robot1");
    c.setMateProximity(30);
    c.mapState(1, {"robot1", "robot3"}, "a", V(0, 0, 0), 10);
    Events ev = c.takeEvents();
    EXPECT_EQ(find(ev, "fusion_complete")->mate, "robot3");
    c.mapState(2, kTeam, "b", V(0, 0, 0), 20);
    ev = c.takeEvents();
    ASSERT_EQ(count(ev, "fusion_complete"), 1);
    EXPECT_EQ(find(ev, "fusion_complete")->mate, "robot2") << "the robot that joined now";

    MeetingCoordinator off("robot3");               // off: the first other name, as before
    off.mapState(1, {"robot2", "robot3"}, "a", V(0, 0, 0), 10);
    off.takeEvents();
    off.mapState(2, kTeam, "b", V(0, 0, 0), 20);
    EXPECT_EQ(find(off.takeEvents(), "fusion_complete")->mate, "robot1");
}

TEST(MeetingCoordinator, NothingBeforeTheJoin)
{
    MeetingCoordinator c("robot1");
    c.setMateProximity(30);
    mate(c, "robot2", V(100, 0, 0), 1);
    c.tick(V(0, 0, 0), 1);
    mate(c, "robot2", V(5, 0, 0), 2);
    c.tick(V(0, 0, 0), 2);
    EXPECT_TRUE(c.takeEvents().empty());
}

// ---- SKID_MEET_MATE_REGISTER: the proximity meeting as one ordered episode ---------------------------------------

using Registered = MeetingCoordinator::Registered;

// robot1 (joined, register on) drives along +x at 1 m/s from t = 100; robot2 stands at (60, 5): in range (30 m) from
// x = 30.5 (t = 131), closest (5 m) at x = 60, 1 m above the minimum again at t = 164. Timeout 120 s unless a test
// says otherwise, so that the request's deadline (half of it) is not what asks
struct Drive
{
    MeetingCoordinator c = joined(30);
    Events all;
    explicit Drive(double timeout_s = 120.0) { c.setMateRegister(true, timeout_s); }
    Events step(double t, const V& mate_pos = V(60, 5, 0))
    {
        mate(c, "robot2", mate_pos, t);
        c.tick(V(t - 100, 0, 0), t);
        Events ev = c.takeEvents();
        all.insert(all.end(), ev.begin(), ev.end());
        return ev;
    }
    void until(double t0, double t1) { for (double t = t0; t <= t1; t += 1) step(t); }
};

Registered answer(unsigned added, bool pcm = false, double change_m = 0)
{
    Registered r;
    r.attempted = true;
    r.registrations = 5;
    r.passed_fit = added + 1;
    r.passed_dense = added;
    r.added = added;
    r.pcm_updated = pcm;
    r.change_m = change_m;
    r.change_deg = change_m > 0 ? 0.5 : 0;
    r.seconds = 3;
    return r;
}

TEST(MeetingCoordinatorRegister, NeedsTheProximitySwitch)
{
    MeetingCoordinator c("robot1");
    c.setMateRegister(true);
    EXPECT_FALSE(c.mateRegister()) << "R = 0: the register switch alone is nothing";
    c.setMateProximity(30);
    EXPECT_TRUE(c.mateRegister());
    c.setMateRegister(false);
    EXPECT_FALSE(c.mateRegister());
}

TEST(MeetingCoordinatorRegister, OffTheMeetingFiresAtEntryAsBefore)
{
    MeetingCoordinator c = joined(30);
    for (double t = 101; t <= 140; t += 1) {
        mate(c, "robot2", V(60, 5, 0), t);
        c.tick(V(t - 100, 0, 0), t);
    }
    const Events ev = c.takeEvents();
    EXPECT_EQ(count(ev, "fusion_complete"), 1);
    EXPECT_EQ(count(ev, "mate_meeting_open"), 0);
    EXPECT_EQ(count(ev, "mate_register_request"), 0);
    EXPECT_EQ(find(ev, "fusion_complete")->meeting, 0u);
    EXPECT_FALSE(c.meetingOpen());
}

TEST(MeetingCoordinatorRegister, OpenThenRegisterAtClosestApproachThenOneFusion)
{
    Drive d;
    d.until(101, 131);
    ASSERT_EQ(count(d.all, "mate_meeting_open"), 1) << "opened where the meeting would have fired";
    EXPECT_EQ(count(d.all, "fusion_complete"), 0) << "the auction is the last step";
    EXPECT_EQ(find(d.all, "mate_meeting_open")->meeting, 1u);
    EXPECT_EQ(find(d.all, "mate_meeting_open")->mates, "robot2");
    EXPECT_TRUE(d.c.meetingOpen());
    d.until(132, 163);
    EXPECT_EQ(count(d.all, "mate_register_request"), 0) << "still approaching or within 1 m of the minimum";
    d.step(164);
    ASSERT_EQ(count(d.all, "mate_register_request"), 1);
    const auto* ask = find(d.all, "mate_register_request");
    EXPECT_EQ(ask->mate, "robot2");
    EXPECT_EQ(ask->why, "passed_closest");
    EXPECT_EQ(ask->meeting, 1u);
    EXPECT_NEAR(ask->dist_m, std::hypot(4.0, 5.0), 1e-9);
    d.until(165, 170);
    EXPECT_EQ(count(d.all, "mate_register_request"), 1) << "one request per teammate and meeting";
    EXPECT_EQ(count(d.all, "fusion_complete"), 0) << "waits for the answer";
    d.c.registered("robot2", 1, answer(2, true, 0.4), 170.5);
    const Events ev = d.step(171);
    ASSERT_EQ(ev.size(), 2u);
    EXPECT_EQ(ev[0].name, "mate_meeting_closed");
    EXPECT_EQ(ev[1].name, "fusion_complete") << "after the record, never before the registration";
    EXPECT_TRUE(ev[0].registered);
    EXPECT_TRUE(ev[0].why.empty());
    EXPECT_NE(ev[0].detail.find("\"registered\":true"), std::string::npos) << ev[0].detail;
    EXPECT_NE(ev[0].detail.find("\"hypotheses_added\":2"), std::string::npos) << ev[0].detail;
    EXPECT_NE(ev[0].detail.find("\"transform_change_m\":0.4"), std::string::npos) << ev[0].detail;
    EXPECT_NE(ev[0].detail.find("\"timeout\":false"), std::string::npos) << ev[0].detail;
    EXPECT_NE(ev[0].detail.find("\"asked_why\":\"passed_closest\""), std::string::npos) << ev[0].detail;
    EXPECT_NE(ev[0].detail.find("\"open_to_request\":33"), std::string::npos) << ev[0].detail;
    EXPECT_EQ(ev[1].revision, "proximity|1");
    EXPECT_EQ(ev[1].mate, "robot2");
    EXPECT_EQ(ev[1].meeting, 1u);
    EXPECT_TRUE(ev[1].registered);
    EXPECT_FALSE(d.c.meetingOpen());
    d.until(172, 190);  // still inside R + 5 m of the teammate (x up to 90: 30.4 m), then leaving
    EXPECT_EQ(count(d.all, "fusion_complete"), 1) << "one auction per meeting";
    EXPECT_EQ(count(d.all, "mate_meeting_open"), 1);
}

// SKID_COOP_MEETING_JOIN: the partner may close first; until then this robot's meeting with it counts as open
TEST(MeetingCoordinatorRegister, OpenMeetingWithNamesTheMeetingUntilItCloses)
{
    Drive d;
    d.until(100, 129);
    EXPECT_EQ(d.c.openMeetingWith("robot2"), 0u);
    d.until(130, 140);
    ASSERT_TRUE(d.c.meetingOpen());
    const std::uint64_t n = d.c.openMeetingWith("robot2");
    EXPECT_GT(n, 0u);
    EXPECT_EQ(d.c.openMeetingWith("robot3"), 0u);
    d.until(141, 165);  // asked at the closest approach
    d.c.registered("robot2", n, answer(1), 166);
    const Events ev = d.step(166);
    EXPECT_FALSE(d.c.meetingOpen());
    EXPECT_EQ(d.c.openMeetingWith("robot2"), 0u);
    std::uint64_t closed = 0;
    for (const auto& e : ev)
        if (e.name == "fusion_complete") closed = e.meeting;
    EXPECT_EQ(closed, n) << "the node knows this fusion's auction by the same number";
}

TEST(MeetingCoordinatorRegister, NothingRegisteredStillExchangesAndAuctions)
{
    Drive d;
    d.until(101, 164);
    Registered none = answer(0);
    d.c.registered("robot2", 1, none, 165);
    const Events ev = d.step(166);
    ASSERT_EQ(ev.size(), 2u);
    EXPECT_EQ(ev[0].name, "mate_meeting_closed");
    EXPECT_FALSE(ev[0].registered);
    EXPECT_NE(ev[0].detail.find("\"registered\":false"), std::string::npos);
    EXPECT_NE(ev[0].detail.find("\"hypotheses_added\":0"), std::string::npos);
    EXPECT_EQ(ev[1].name, "fusion_complete");
    EXPECT_FALSE(ev[1].registered);
}

TEST(MeetingCoordinatorRegister, AnAnswerThatCouldNotTryClosesToo)
{
    Drive d;
    d.until(101, 164);
    Registered r;
    r.reason = "few_keyframes";
    d.c.registered("robot2", 1, r, 165);
    const Events ev = d.step(166);
    ASSERT_EQ(count(ev, "fusion_complete"), 1);
    EXPECT_NE(find(ev, "mate_meeting_closed")->detail.find("\"reason\":\"few_keyframes\""), std::string::npos);
    EXPECT_NE(find(ev, "mate_meeting_closed")->detail.find("\"attempted\":0"), std::string::npos);
}

TEST(MeetingCoordinatorRegister, TimeoutStartsTheAuctionWithoutAnAnswer)
{
    Drive d(60.0);
    d.until(101, 190);
    ASSERT_EQ(count(d.all, "mate_register_request"), 1);
    EXPECT_EQ(find(d.all, "mate_register_request")->why, "deadline") << "30 s after the opening, before the closest point";
    EXPECT_EQ(count(d.all, "fusion_complete"), 0) << "opened at 131: 59 s";
    const Events ev = d.step(191);
    ASSERT_EQ(ev.size(), 2u);
    EXPECT_EQ(ev[0].name, "mate_meeting_closed");
    EXPECT_EQ(ev[0].why, "timeout");
    EXPECT_NE(ev[0].detail.find("\"timeout\":true"), std::string::npos);
    EXPECT_NE(ev[0].detail.find("\"answers\":0"), std::string::npos);
    EXPECT_EQ(ev[1].name, "fusion_complete");
    d.c.registered("robot2", 1, answer(3), 192);  // the late answer: its hypotheses are in the graph, no second auction
    d.until(192, 200);
    EXPECT_EQ(count(d.all, "fusion_complete"), 1);
    EXPECT_EQ(count(d.all, "mate_meeting_closed"), 1);
}

TEST(MeetingCoordinatorRegister, StandingNearEachOtherAsksAfterTheMinimumHeld)
{
    MeetingCoordinator c = joined(30);
    c.setMateRegister(true);
    Events all;
    const auto step = [&](double t, const V& self, const V& other) {
        mate(c, "robot2", other, t);
        c.tick(self, t);
        const Events ev = c.takeEvents();
        all.insert(all.end(), ev.begin(), ev.end());
    };
    step(101, V(0, 0, 0), V(60, 0, 0));
    step(102, V(40, 0, 0), V(60, 0, 0));  // 20 m: in range, moved 40 m -> open; then both stand
    ASSERT_EQ(count(all, "mate_meeting_open"), 1);
    for (double t = 103; t <= 111; t += 1) step(t, V(40, 0, 0), V(60, 0, 0));
    EXPECT_EQ(count(all, "mate_register_request"), 0);
    step(112, V(40, 0, 0), V(60, 0, 0));
    ASSERT_EQ(count(all, "mate_register_request"), 1);
    EXPECT_EQ(find(all, "mate_register_request")->why, "closest_held");
}

TEST(MeetingCoordinatorRegister, ASlowApproachAsksAtHalfTheTimeout)
{
    MeetingCoordinator c = joined(30);
    c.setMateRegister(true, 40.0);
    Events all;
    mate(c, "robot2", V(60, 0, 0), 101);
    c.tick(V(20, 0, 0), 101);  // 40 m: outside
    double x = 31;
    for (double t = 102; t <= 125; t += 1) {  // enters at 29 m, then creeps toward robot2 by 0.5 m/s
        mate(c, "robot2", V(60, 0, 0), t);
        c.tick(V(x, 0, 0), t);
        x += 0.5;
        const Events ev = c.takeEvents();
        all.insert(all.end(), ev.begin(), ev.end());
    }
    ASSERT_EQ(count(all, "mate_meeting_open"), 1);
    ASSERT_EQ(count(all, "mate_register_request"), 1);
    EXPECT_EQ(find(all, "mate_register_request")->why, "deadline");
    EXPECT_DOUBLE_EQ(find(all, "mate_register_request")->stamp - find(all, "mate_meeting_open")->stamp, 20.0);
}

TEST(MeetingCoordinatorRegister, AnswersOfAnotherMeetingOrTeammateAreIgnored)
{
    Drive d;
    d.until(101, 164);
    d.c.registered("robot2", 7, answer(2), 165);
    d.c.registered("robot3", 1, answer(2), 165);
    d.until(165, 170);
    EXPECT_EQ(count(d.all, "fusion_complete"), 0);
    d.c.registered("robot2", 1, answer(1), 170.5);
    d.step(171);
    EXPECT_EQ(count(d.all, "fusion_complete"), 1);
}

TEST(MeetingCoordinatorRegister, TwoTeammatesOneMeetingOneAuction)
{
    MeetingCoordinator c = joined(30);
    c.setMateRegister(true);
    Events all;
    const auto step = [&](double t, const V& self) {
        mate(c, "robot2", V(60, 5, 0), t);
        mate(c, "robot3", V(60, -5, 0), t);
        c.tick(self, t);
        const Events ev = c.takeEvents();
        all.insert(all.end(), ev.begin(), ev.end());
    };
    for (double t = 101; t <= 164; t += 1) step(t, V(t - 100, 0, 0));
    ASSERT_EQ(count(all, "mate_meeting_open"), 1);
    EXPECT_EQ(find(all, "mate_meeting_open")->mates, "robot2,robot3");
    EXPECT_EQ(count(all, "mate_register_request"), 2);
    c.registered("robot2", 1, answer(0), 165);
    step(166, V(66, 0, 0));
    EXPECT_EQ(count(all, "fusion_complete"), 0) << "robot3's answer is still out";
    c.registered("robot3", 1, answer(1), 166.5);
    step(167, V(67, 0, 0));
    ASSERT_EQ(count(all, "fusion_complete"), 1);
    EXPECT_TRUE(find(all, "fusion_complete")->registered);
    EXPECT_NE(find(all, "mate_meeting_closed")->detail.find("\"requests\":2,\"answers\":2"), std::string::npos);
}

TEST(MeetingCoordinatorRegister, AJoinDuringAnOpenMeetingTakesOver)
{
    MeetingCoordinator c("robot1");
    c.setMateProximity(30);
    c.setMateRegister(true);
    c.mapState(1, {"robot1", "robot2"}, "t0", V(0, 0, 0), 100);
    c.takeEvents();
    for (double t = 101; t <= 140; t += 1) {
        mate(c, "robot2", V(60, 5, 0), t);
        c.tick(V(t - 100, 0, 0), t);
    }
    ASSERT_EQ(count(c.takeEvents(), "mate_meeting_open"), 1);
    c.mapState(2, kTeam, "t1", V(40, 0, 0), 141);  // robot3 joins
    const Events ev = c.takeEvents();
    ASSERT_EQ(count(ev, "mate_meeting_closed"), 1);
    EXPECT_EQ(find(ev, "mate_meeting_closed")->why, "superseded_by_join");
    ASSERT_EQ(count(ev, "fusion_complete"), 1) << "the join's, not a second one of the meeting";
    EXPECT_EQ(find(ev, "fusion_complete")->mate, "robot3");
    EXPECT_EQ(find(ev, "fusion_complete")->meeting, 0u);
    EXPECT_FALSE(c.meetingOpen());
}

TEST(MeetingCoordinatorRegister, AHoldKeepsTheMeetingFromOpeningNotFromClosing)
{
    Drive d;
    for (double t = 101; t <= 135; t += 1) {
        mate(d.c, "robot2", V(60, 5, 0), t);
        d.c.tick(V(t - 100, 0, 0), t, "min_gap");
    }
    Events ev = d.c.takeEvents();
    EXPECT_EQ(count(ev, "mate_meeting_open"), 0);
    EXPECT_EQ(count(ev, "mate_meeting_held"), 1);
    d.until(136, 164);
    ASSERT_EQ(count(d.all, "mate_meeting_open"), 1);
    d.c.registered("robot2", 1, answer(1), 165);
    mate(d.c, "robot2", V(60, 5, 0), 166);
    d.c.tick(V(66, 0, 0), 166, "min_gap");  // a hold that appears meanwhile does not keep the meeting open
    ev = d.c.takeEvents();
    EXPECT_EQ(count(ev, "fusion_complete"), 1);
}

TEST(MeetingCoordinatorRegister, ParsesTheMergeNodesReport)
{
    const std::string json =
        "{\"added\":2,\"crosses\":2,\"event\":\"meet_proximity\",\"frame_known\":true,\"frame_updates\":1,"
        "\"gate_rejected\":0,\"in_map_after\":[\"robot1\",\"robot3\"],\"joined\":false,\"meeting\":4,"
        "\"passed_dense\":2,\"passed_fit\":3,\"path\":\"graph_check\",\"pcm_updated\":true,\"pool\":[0,0],"
        "\"registrations\":5,\"result\":\"done\",\"seconds\":6.25,\"source_robot_id\":\"robot3\",\"stamp\":1521.7,"
        "\"target_robot_id\":\"robot1\",\"transform_change_deg\":0.31,\"transform_change_m\":0.42}";
    std::string who;
    std::uint64_t meeting = 0;
    Registered r;
    ASSERT_TRUE(MeetingCoordinator::parseRegistered(json, who, meeting, r));
    EXPECT_EQ(who, "robot3");
    EXPECT_EQ(meeting, 4u);
    EXPECT_TRUE(r.attempted);
    EXPECT_EQ(r.registrations, 5u);
    EXPECT_EQ(r.passed_fit, 3u);
    EXPECT_EQ(r.passed_dense, 2u);
    EXPECT_EQ(r.added, 2u);
    EXPECT_FALSE(r.joined);
    EXPECT_TRUE(r.pcm_updated);
    EXPECT_DOUBLE_EQ(r.change_m, 0.42);
    EXPECT_DOUBLE_EQ(r.change_deg, 0.31);
    EXPECT_DOUBLE_EQ(r.seconds, 6.25);

    const std::string off = "{\"event\":\"meet_proximity\",\"meeting\":5,\"reason\":\"off\",\"result\":\"not_attempted\","
                            "\"seconds\":0,\"source_robot_id\":\"robot2\",\"target_robot_id\":\"robot1\"}";
    ASSERT_TRUE(MeetingCoordinator::parseRegistered(off, who, meeting, r));
    EXPECT_EQ(who, "robot2");
    EXPECT_EQ(meeting, 5u);
    EXPECT_FALSE(r.attempted);
    EXPECT_EQ(r.reason, "off");
    EXPECT_EQ(r.added, 0u);
    EXPECT_FALSE(MeetingCoordinator::parseRegistered("{\"event\":\"join\"}", who, meeting, r));
    EXPECT_FALSE(MeetingCoordinator::parseRegistered("", who, meeting, r));
}

// ---- SKID_MEET_MATE_REGISTER_AT = distance | rssi: when the meeting's one request is made ------------------------

// Drive (robot1 along +x at 1 m/s, x = t - 100) with the request at a distance or a radio level. With the teammate
// at (60, 5) the meeting opens at t = 131 and the distance is 9.43 m at t = 152 (10.3 m at 151); with it at (60, 12)
// the meeting opens at t = 133, the closest approach is 12 m at t = 160 (the minimum the coordinator holds is
// 12.04 m, of t = 159: 12 m is not 0.25 m lower) and the distance is 5 m above that minimum from t = 173 (17.69 m;
// 16.97 m at 172); the pair leaves (> 35 m) at t = 193.
struct DriveAt : Drive
{
    DriveAt(const std::string& at, double register_m = 5.0, double register_dbm = -40.0, double max_wait_s = 120.0,
            double timeout_s = 120.0)
        : Drive(timeout_s)
    {
        c.setMateRegisterAt(at, register_m, register_dbm, max_wait_s);
    }
    using Drive::until;
    void until(double t0, double t1, const V& mate_pos)
    {
        for (double t = t0; t <= t1; t += 1) step(t, mate_pos);
    }
};

TEST(MeetingCoordinatorRegisterAt, ClosestOrAnUnknownValueIsTheStreamAsBefore)
{
    Drive before;
    DriveAt closest("closest", 10.0, -40.0, 20.0), unknown("nearest", 10.0, -40.0, 20.0);
    EXPECT_EQ(closest.c.mateRegisterAt(), MeetingCoordinator::RegisterAt::kClosest);
    EXPECT_EQ(unknown.c.mateRegisterAt(), MeetingCoordinator::RegisterAt::kClosest);
    for (Drive* d : {&before, static_cast<Drive*>(&closest), static_cast<Drive*>(&unknown)}) {
        d->until(101, 170);
        d->c.mateRssi("robot2", -20.0, 170.2);  // a level changes nothing here
        d->c.registered("robot2", 1, answer(1), 170.5);
        d->until(171, 200);
    }
    ASSERT_EQ(count(before.all, "mate_register_request"), 1);
    EXPECT_EQ(find(before.all, "mate_register_request")->why, "passed_closest");
    for (const Drive* d : {static_cast<const Drive*>(&closest), static_cast<const Drive*>(&unknown)}) {
        ASSERT_EQ(d->all.size(), before.all.size());
        for (std::size_t i = 0; i < before.all.size(); ++i) {
            const auto &a = before.all[i], &b = d->all[i];
            EXPECT_EQ(a.name, b.name) << i;
            EXPECT_EQ(a.mate, b.mate) << i;
            EXPECT_EQ(a.revision, b.revision) << i;
            EXPECT_EQ(a.stamp, b.stamp) << i;
            EXPECT_EQ(a.dist_m, b.dist_m) << i;
            EXPECT_EQ(a.why, b.why) << i;
            EXPECT_EQ(a.mates, b.mates) << i;
            EXPECT_EQ(a.meeting, b.meeting) << i;
            EXPECT_EQ(a.registered, b.registered) << i;
            EXPECT_EQ(a.detail, b.detail) << i << ": the record has no new member";
            EXPECT_TRUE(std::isnan(b.rssi_dbm)) << i;
        }
    }
    EXPECT_EQ(find(before.all, "mate_meeting_closed")->detail.find("register_at"), std::string::npos);
}

TEST(MeetingCoordinatorRegisterAt, WithoutTheRegisterSwitchItIsNothing)
{
    MeetingCoordinator c = joined(30);
    c.setMateRegisterAt("distance", 10.0);
    EXPECT_EQ(c.mateRegisterAt(), MeetingCoordinator::RegisterAt::kClosest);
    for (double t = 101; t <= 140; t += 1) {
        mate(c, "robot2", V(60, 5, 0), t);
        c.tick(V(t - 100, 0, 0), t);
    }
    const Events ev = c.takeEvents();
    EXPECT_EQ(count(ev, "fusion_complete"), 1) << "the meeting fires at entry, as with the register switch off";
    EXPECT_EQ(count(ev, "mate_meeting_open"), 0);
    EXPECT_EQ(count(ev, "mate_register_request"), 0);
}

TEST(MeetingCoordinatorRegisterAt, DistanceAsksWhenTheTeammateIsWithinIt)
{
    DriveAt d("distance", 10.0);
    EXPECT_EQ(d.c.mateRegisterAt(), MeetingCoordinator::RegisterAt::kDistance);
    d.until(101, 151);
    ASSERT_EQ(count(d.all, "mate_meeting_open"), 1) << "the meeting opens by the range, as before";
    EXPECT_EQ(find(d.all, "mate_meeting_open")->stamp, 131);
    EXPECT_EQ(count(d.all, "mate_register_request"), 0) << "10.3 m at t = 151";
    d.step(152);
    ASSERT_EQ(count(d.all, "mate_register_request"), 1);
    const auto* ask = find(d.all, "mate_register_request");
    EXPECT_EQ(ask->mate, "robot2");
    EXPECT_EQ(ask->why, "within_distance");
    EXPECT_EQ(ask->meeting, 1u);
    EXPECT_NEAR(ask->dist_m, std::hypot(8.0, 5.0), 1e-9);
    EXPECT_TRUE(std::isnan(ask->rssi_dbm));
    EXPECT_EQ(count(d.all, "fusion_complete"), 0) << "waits for the answer";
    d.c.registered("robot2", 1, answer(2, true, 0.4), 152.5);
    const Events ev = d.step(153);
    ASSERT_EQ(ev.size(), 2u);
    EXPECT_EQ(ev[0].name, "mate_meeting_closed");
    EXPECT_TRUE(ev[0].why.empty());
    EXPECT_TRUE(ev[0].registered);
    EXPECT_NE(ev[0].detail.find("\"asked_why\":\"within_distance\""), std::string::npos) << ev[0].detail;
    EXPECT_NE(ev[0].detail.find("\"open_to_request\":21"), std::string::npos) << ev[0].detail;
    EXPECT_NE(ev[0].detail.find("\"timeout\":false"), std::string::npos) << ev[0].detail;
    EXPECT_NE(ev[0].detail.find(",\"register_at\":\"distance\",\"register_m\":10,\"max_wait_s\":120"), std::string::npos)
        << ev[0].detail;
    EXPECT_EQ(ev[0].detail.find("asked_at_dbm"), std::string::npos) << ev[0].detail;
    EXPECT_EQ(ev[1].name, "fusion_complete");
    EXPECT_EQ(ev[1].revision, "proximity|1");
    d.until(154, 200);  // past the closest point and out of the range
    EXPECT_EQ(count(d.all, "mate_register_request"), 1) << "one request per teammate and meeting";
    EXPECT_EQ(count(d.all, "mate_meeting_closed"), 1);
    EXPECT_EQ(count(d.all, "fusion_complete"), 1) << "one auction per meeting";
    EXPECT_EQ(count(d.all, "mate_meeting_open"), 1);
}

TEST(MeetingCoordinatorRegisterAt, NeverWithinItAsksOnceWhenThePairParts)
{
    const V far(60, 12, 0);
    DriveAt d("distance", 5.0);
    d.until(101, 172, far);
    ASSERT_EQ(count(d.all, "mate_meeting_open"), 1);
    EXPECT_EQ(find(d.all, "mate_meeting_open")->stamp, 133);
    EXPECT_EQ(count(d.all, "mate_register_request"), 0)
        << "not at the closest point (t = 160), not 1 m past it, not after 10 s: 16.97 m at t = 172";
    EXPECT_EQ(count(d.all, "fusion_complete"), 0) << "the auction waits for the request";
    EXPECT_TRUE(d.c.meetingOpen());
    d.step(173, far);
    ASSERT_EQ(count(d.all, "mate_register_request"), 1);
    const auto* ask = find(d.all, "mate_register_request");
    EXPECT_EQ(ask->why, "parting");
    EXPECT_NEAR(ask->dist_m, std::hypot(13.0, 12.0), 1e-9);
    d.c.registered("robot2", 1, answer(0), 173.5);
    const Events ev = d.step(174, far);
    ASSERT_EQ(ev.size(), 2u);
    EXPECT_EQ(ev[0].name, "mate_meeting_closed");
    EXPECT_FALSE(ev[0].registered);
    EXPECT_NE(ev[0].detail.find("\"asked_why\":\"parting\""), std::string::npos) << ev[0].detail;
    EXPECT_NE(ev[0].detail.find("\"closest_m\":12.0416"), std::string::npos) << ev[0].detail;
    EXPECT_NE(ev[0].detail.find("\"requests\":1,\"answers\":1"), std::string::npos) << ev[0].detail;
    EXPECT_EQ(ev[1].name, "fusion_complete");
    d.until(175, 200, far);  // leaves the range at t = 193
    EXPECT_EQ(count(d.all, "mate_proximity_leave"), 1);
    EXPECT_EQ(count(d.all, "mate_register_request"), 1) << "exactly one request";
    EXPECT_EQ(count(d.all, "mate_meeting_closed"), 1);
    EXPECT_EQ(count(d.all, "fusion_complete"), 1) << "exactly one auction";
    EXPECT_EQ(count(d.all, "mate_meeting_open"), 1);
}

TEST(MeetingCoordinatorRegisterAt, TheTimeoutCountsFromTheRequestNotFromTheOpening)
{
    const V far(60, 12, 0);
    DriveAt d("distance", 5.0, -40.0, 120.0, 20.0);  // closest: asked at 143 (deadline), closed at 153
    d.until(101, 172, far);
    EXPECT_EQ(count(d.all, "mate_register_request"), 0) << "the timeout asks for nothing";
    EXPECT_EQ(count(d.all, "mate_meeting_closed"), 0) << "and closes nothing before the request";
    d.until(173, 182, far);
    ASSERT_EQ(count(d.all, "mate_register_request"), 1);
    EXPECT_EQ(find(d.all, "mate_register_request")->stamp, 173);
    EXPECT_EQ(count(d.all, "fusion_complete"), 0) << "9 s after the request";
    const Events ev = d.step(183, far);
    ASSERT_EQ(ev.size(), 2u) << "half the timeout after the request, without an answer";
    EXPECT_EQ(ev[0].name, "mate_meeting_closed");
    EXPECT_EQ(ev[0].why, "timeout");
    EXPECT_NE(ev[0].detail.find("\"timeout\":true"), std::string::npos) << ev[0].detail;
    EXPECT_NE(ev[0].detail.find("\"answers\":0"), std::string::npos) << ev[0].detail;
    EXPECT_EQ(ev[1].name, "fusion_complete");
    d.c.registered("robot2", 1, answer(3), 184);  // the late answer starts no second auction
    d.until(184, 192, far);
    EXPECT_EQ(count(d.all, "fusion_complete"), 1);
    EXPECT_EQ(count(d.all, "mate_meeting_closed"), 1);
}

TEST(MeetingCoordinatorRegisterAt, MaxWaitAsksWhereThePairIs)
{
    // robot1 stops at x = 45: the pair stays 19.21 m apart, neither within 5 m nor parting
    MeetingCoordinator c = joined(30);
    c.setMateRegister(true, 20.0);
    c.setMateRegisterAt("distance", 5.0, -40.0, 40.0);
    Events all;
    const auto step = [&](double t) {
        mate(c, "robot2", V(60, 12, 0), t);
        c.tick(V(std::min(t - 100, 45.0), 0, 0), t);
        const Events ev = c.takeEvents();
        all.insert(all.end(), ev.begin(), ev.end());
        return ev;
    };
    for (double t = 101; t <= 172; t += 1) step(t);
    ASSERT_EQ(count(all, "mate_meeting_open"), 1);
    EXPECT_EQ(find(all, "mate_meeting_open")->stamp, 133);
    EXPECT_EQ(count(all, "mate_register_request"), 0) << "39 s after the opening; standing still asks for nothing";
    step(173);
    ASSERT_EQ(count(all, "mate_register_request"), 1);
    EXPECT_EQ(find(all, "mate_register_request")->why, "max_wait");
    EXPECT_NEAR(find(all, "mate_register_request")->dist_m, std::hypot(15.0, 12.0), 1e-9);
    for (double t = 174; t <= 182; t += 1) step(t);
    EXPECT_EQ(count(all, "fusion_complete"), 0);
    const Events ev = step(183);
    ASSERT_EQ(ev.size(), 2u) << "max wait + half the timeout after the opening at the latest";
    EXPECT_EQ(ev[0].why, "timeout");
    EXPECT_NE(ev[0].detail.find("\"asked_why\":\"max_wait\""), std::string::npos) << ev[0].detail;
    EXPECT_NE(ev[0].detail.find("\"max_wait_s\":40"), std::string::npos) << ev[0].detail;
    EXPECT_EQ(ev[1].name, "fusion_complete");
    for (double t = 184; t <= 230; t += 1) step(t);
    EXPECT_EQ(count(all, "mate_register_request"), 1);
    EXPECT_EQ(count(all, "fusion_complete"), 1) << "the pair has not parted: no second meeting";
}

TEST(MeetingCoordinatorRegisterAt, OutOfTheRangeAfterAGapInThePositionsIsTheEpisodesEnd)
{
    const V far(60, 12, 0);
    DriveAt d("distance", 5.0);
    d.until(101, 165, far);
    ASSERT_TRUE(d.c.meetingOpen());
    for (double t = 166; t <= 199; t += 1) {  // no position of the teammate: nothing is decided on an old one
        d.c.tick(V(t - 100, 0, 0), t);
        const Events ev = d.c.takeEvents();
        d.all.insert(d.all.end(), ev.begin(), ev.end());
    }
    EXPECT_EQ(count(d.all, "mate_register_request"), 0);
    d.step(200, far);  // 41.76 m
    ASSERT_EQ(count(d.all, "mate_register_request"), 1);
    EXPECT_EQ(find(d.all, "mate_register_request")->why, "episode_end");
    EXPECT_NEAR(find(d.all, "mate_register_request")->dist_m, std::hypot(40.0, 12.0), 1e-9);
    EXPECT_EQ(count(d.all, "mate_proximity_leave"), 1);
}

TEST(MeetingCoordinatorRegisterAt, TwoTeammatesEachAskedOnceOneAuction)
{
    MeetingCoordinator c = joined(30);
    c.setMateRegister(true, 120.0);
    c.setMateRegisterAt("distance", 10.0);
    Events all;
    const auto step = [&](double t) {
        mate(c, "robot2", V(60, 5, 0), t);
        mate(c, "robot3", V(60, -5, 0), t);
        c.tick(V(t - 100, 0, 0), t);
        const Events ev = c.takeEvents();
        all.insert(all.end(), ev.begin(), ev.end());
    };
    for (double t = 101; t <= 152; t += 1) step(t);
    ASSERT_EQ(count(all, "mate_meeting_open"), 1);
    EXPECT_EQ(find(all, "mate_meeting_open")->mates, "robot2,robot3");
    EXPECT_EQ(count(all, "mate_meeting_joined"), 0);
    ASSERT_EQ(count(all, "mate_register_request"), 2) << "both within 10 m at t = 152";
    c.registered("robot2", 1, answer(0), 152.5);
    step(153);
    EXPECT_EQ(count(all, "fusion_complete"), 0) << "robot3's answer is still out";
    c.registered("robot3", 1, answer(1), 153.5);
    for (double t = 154; t <= 200; t += 1) step(t);
    EXPECT_EQ(count(all, "mate_register_request"), 2);
    ASSERT_EQ(count(all, "fusion_complete"), 1);
    EXPECT_TRUE(find(all, "fusion_complete")->registered);
    EXPECT_EQ(find(all, "fusion_complete")->stamp, 154);
    EXPECT_NE(find(all, "mate_meeting_closed")->detail.find("\"requests\":2,\"answers\":2"), std::string::npos);
}

TEST(MeetingCoordinatorRegisterAt, ATeammateEnteringDuringTheMeetingJoinsIt)
{
    // robot2 at (60, 5): in range at t = 131, within 10 m at t = 152. robot3 at (60, -12): in range at t = 133,
    // never within 10 m, parting at t = 173
    MeetingCoordinator c = joined(30);
    c.setMateRegister(true, 120.0);
    c.setMateRegisterAt("distance", 10.0);
    Events all;
    const auto step = [&](double t) {
        mate(c, "robot2", V(60, 5, 0), t);
        mate(c, "robot3", V(60, -12, 0), t);
        c.tick(V(t - 100, 0, 0), t);
        const Events ev = c.takeEvents();
        all.insert(all.end(), ev.begin(), ev.end());
        return ev;
    };
    for (double t = 101; t <= 132; t += 1) step(t);
    ASSERT_EQ(count(all, "mate_meeting_open"), 1);
    EXPECT_EQ(find(all, "mate_meeting_open")->mates, "robot2");
    EXPECT_EQ(count(all, "mate_meeting_joined"), 0);
    step(133);
    ASSERT_EQ(count(all, "mate_meeting_joined"), 1);
    EXPECT_EQ(find(all, "mate_meeting_joined")->mate, "robot3");
    EXPECT_EQ(find(all, "mate_meeting_joined")->mates, "robot2,robot3");
    EXPECT_EQ(find(all, "mate_meeting_joined")->meeting, 1u);
    for (double t = 134; t <= 152; t += 1) step(t);
    ASSERT_EQ(count(all, "mate_register_request"), 1);
    EXPECT_EQ(find(all, "mate_register_request")->mate, "robot2");
    EXPECT_EQ(find(all, "mate_register_request")->why, "within_distance");
    c.registered("robot2", 1, answer(1), 152.5);
    for (double t = 153; t <= 172; t += 1) step(t);
    EXPECT_EQ(count(all, "fusion_complete"), 0) << "robot3 has not been asked yet";
    EXPECT_EQ(count(all, "mate_register_request"), 1);
    const Events ask = step(173);
    ASSERT_EQ(count(ask, "mate_register_request"), 1);
    EXPECT_EQ(find(ask, "mate_register_request")->mate, "robot3");
    EXPECT_EQ(find(ask, "mate_register_request")->why, "parting");
    c.registered("robot3", 1, answer(0), 173.5);
    const Events ev = step(174);
    ASSERT_EQ(ev.size(), 2u);
    EXPECT_EQ(ev[0].name, "mate_meeting_closed");
    EXPECT_EQ(ev[0].mates, "robot2,robot3");
    EXPECT_TRUE(ev[0].registered) << "robot2's hypothesis";
    EXPECT_NE(ev[0].detail.find("\"requests\":2,\"answers\":2"), std::string::npos) << ev[0].detail;
    EXPECT_EQ(ev[1].name, "fusion_complete");
    EXPECT_EQ(ev[1].mates, "robot2,robot3");
    for (double t = 175; t <= 200; t += 1) step(t);
    EXPECT_EQ(count(all, "mate_meeting_open"), 1) << "one meeting";
    EXPECT_EQ(count(all, "mate_register_request"), 2) << "one request per teammate";
    EXPECT_EQ(count(all, "fusion_complete"), 1) << "one auction";
}

TEST(MeetingCoordinatorRegisterAt, RssiAsksAtTheLevelAndNotOnOneSpike)
{
    const V far(60, 12, 0);
    DriveAt d("rssi", 5.0, -40.0);
    EXPECT_EQ(d.c.mateRegisterAt(), MeetingCoordinator::RegisterAt::kRssi);
    // five levels in the second before t, the last one at t
    const auto levels = [&d](double t, const std::vector<double>& dbm) {
        for (std::size_t i = 0; i < dbm.size(); ++i) d.c.mateRssi("robot2", dbm[i], t - 0.2 * (dbm.size() - 1 - i));
    };
    d.until(101, 134, far);
    ASSERT_EQ(count(d.all, "mate_meeting_open"), 1);
    levels(135, {-30.0, -30.0});  // two measurements are not a level
    d.until(135, 139, far);
    EXPECT_EQ(count(d.all, "mate_register_request"), 0);
    levels(140, {-60.0, -60.0, -20.0, -60.0, -60.0});  // one spike: the median is -60
    d.step(140, far);
    EXPECT_EQ(count(d.all, "mate_register_request"), 0);
    levels(141, {-30.0});  // of the last five two are high
    d.step(141, far);
    EXPECT_EQ(count(d.all, "mate_register_request"), 0);
    d.until(142, 149, far);  // nothing measured: the old levels ask for nothing
    EXPECT_EQ(count(d.all, "mate_register_request"), 0);
    levels(150, {-35.0, -35.0, -35.0, -35.0, -35.0});
    d.step(150, far);
    ASSERT_EQ(count(d.all, "mate_register_request"), 1);
    const auto* ask = find(d.all, "mate_register_request");
    EXPECT_EQ(ask->why, "within_rssi");
    EXPECT_NEAR(ask->rssi_dbm, -35.0, 1e-12);
    EXPECT_NEAR(ask->dist_m, std::hypot(10.0, 12.0), 1e-9) << "the distance is recorded, not used";
    d.c.registered("robot2", 1, answer(1), 150.5);
    const Events ev = d.step(151, far);
    ASSERT_EQ(ev.size(), 2u);
    EXPECT_NE(ev[0].detail.find("\"asked_why\":\"within_rssi\""), std::string::npos) << ev[0].detail;
    EXPECT_NE(ev[0].detail.find("\"asked_at_dbm\":-35"), std::string::npos) << ev[0].detail;
    EXPECT_NE(ev[0].detail.find(",\"register_at\":\"rssi\",\"register_dbm\":-40,\"max_wait_s\":120"), std::string::npos)
        << ev[0].detail;
    EXPECT_EQ(ev[1].name, "fusion_complete");
    d.until(152, 200, far);
    EXPECT_EQ(count(d.all, "mate_register_request"), 1);
    EXPECT_EQ(count(d.all, "fusion_complete"), 1);
}

TEST(MeetingCoordinatorRegisterAt, RssiNeverAtTheLevelAsksWhenThePairPartsAndIgnoresTheDistance)
{
    DriveAt d("rssi", 10.0, -40.0);  // 10 m is not read in this mode: the teammate passes at 5 m
    for (double t = 101; t <= 170; t += 1) {
        for (double dt : {0.8, 0.6, 0.4, 0.2, 0.0}) d.c.mateRssi("robot2", -48.0, t - dt);
        d.step(t);
    }
    ASSERT_EQ(count(d.all, "mate_meeting_open"), 1);
    ASSERT_EQ(count(d.all, "mate_register_request"), 1);
    const auto* ask = find(d.all, "mate_register_request");
    EXPECT_EQ(ask->why, "parting") << "5 m above the minimum it holds (5.10 m, t = 159): 10.3 m at t = 169, 9.43 m at 168";
    EXPECT_EQ(ask->stamp, 169);
    EXPECT_NEAR(ask->rssi_dbm, -48.0, 1e-12) << "the level at the request is recorded";
}

}  // namespace
// ---- four robots --------------------------------------------------------------------------------------------------

const std::vector<std::string> kFour{"robot1", "robot2", "robot3", "robot4"};

// `self` joined with the three others at the origin at t = 100, register on
MeetingCoordinator joinedFour(const std::string& self)
{
    MeetingCoordinator c(self);
    c.setMateProximity(30);
    c.setMateRegister(true, 120.0);
    c.mapState(3, kFour, "t0", V(0, 0, 0), 100);
    EXPECT_EQ(count(c.takeEvents(), "fusion_complete"), 1);
    return c;
}

TEST(MeetingCoordinatorFour, AllInRangeAreOneMeetingWithThreeRequests)
{
    MeetingCoordinator c = joinedFour("robot1");
    Events all;
    const auto step = [&](double t, const V& self) {
        mate(c, "robot2", V(60, 5, 0), t);
        mate(c, "robot3", V(60, -5, 0), t);
        mate(c, "robot4", V(60, 8, 0), t);
        c.tick(self, t);
        const Events ev = c.takeEvents();
        all.insert(all.end(), ev.begin(), ev.end());
    };
    // the three come into range at the same tick (x = 31.5)
    step(101, V(0, 0, 0));
    for (double t = 132; t <= 166; t += 1) step(t, V(t - 100, 0, 0));
    ASSERT_EQ(count(all, "mate_meeting_open"), 1);
    EXPECT_EQ(find(all, "mate_meeting_open")->mates, "robot2,robot3,robot4");
    EXPECT_EQ(count(all, "mate_register_request"), 3);
    c.registered("robot2", 1, answer(1), 167);
    c.registered("robot3", 1, answer(0), 167);
    step(168, V(68, 0, 0));
    EXPECT_EQ(count(all, "fusion_complete"), 0) << "the auction waits for the last answer (or the timeout)";
    c.registered("robot4", 1, answer(1), 168.5);
    step(169, V(69, 0, 0));
    EXPECT_EQ(count(all, "fusion_complete"), 1);
}

TEST(MeetingCoordinatorFour, ATeammateThatEntersDuringAnOpenMeetingIsLeftOutAndDisarmed)
{
    // PRESENT BEHAVIOUR, not a requirement: robot1's meeting with robot2 is open when robot4 comes into range. robot4
    // is not added (no request, not in the record), and the meeting's fusion uses up its episode too: they meet only
    // after robot4 has left (> 35 m) and come back.
    MeetingCoordinator c = joinedFour("robot1");
    Events all;
    const auto step = [&](double t, const V& self, const V& four) {
        mate(c, "robot2", V(60, 5, 0), t);
        mate(c, "robot3", V(60, 300, 0), t);
        mate(c, "robot4", four, t);
        c.tick(self, t);
        const Events ev = c.takeEvents();
        all.insert(all.end(), ev.begin(), ev.end());
        return ev;
    };
    const V far(300, 0, 0), near(60, -10, 0);
    for (double t = 101; t < 140; t += 1) step(t, V(t - 100, 0, 0), far);
    ASSERT_EQ(count(all, "mate_meeting_open"), 1);
    ASSERT_TRUE(c.meetingOpen());
    const Events enter = step(140, V(40, 0, 0), near);
    ASSERT_EQ(count(enter, "mate_proximity_enter"), 1);
    EXPECT_EQ(find(enter, "mate_proximity_enter")->mate, "robot4");
    EXPECT_TRUE(find(enter, "mate_proximity_enter")->armed);
    for (double t = 141; t <= 164; t += 1) step(t, V(t - 100, 0, 0), near);
    ASSERT_EQ(count(all, "mate_register_request"), 1);
    EXPECT_EQ(find(all, "mate_register_request")->mate, "robot2") << "none for robot4";
    c.registered("robot2", 1, answer(1), 165);
    step(166, V(66, 0, 0), near);
    ASSERT_EQ(count(all, "fusion_complete"), 1);
    EXPECT_EQ(find(all, "mate_meeting_closed")->mates, "robot2");
    EXPECT_EQ(find(all, "fusion_complete")->mates, "robot2");
    all.clear();
    // robot4 stays about 11 m away and drives around there, robot1 too: no meeting with it, and no event says so
    for (double t = 167; t <= 600; t += 1)
        step(t, V(66 + 10 * std::sin(t / 20), 0, 0), near + V(0, 9 * std::sin(t / 30), 0));
    EXPECT_TRUE(all.empty()) << all.size() << " events, first " << all.front().name;
    // it leaves and comes back: now they meet
    step(601, V(66, 0, 0), far);
    step(602, V(66, 0, 0), V(60, -19, 0));
    ASSERT_EQ(count(all, "mate_meeting_open"), 1);
    EXPECT_EQ(find(all, "mate_meeting_open")->mates, "robot4");
}

TEST(MeetingCoordinatorFour, TheNewcomerOpensItsOwnMeetingWithRobotsThatLeaveItOut)
{
    // PRESENT BEHAVIOUR: the same moment seen by robot4. For it robot1 and robot2 are new in range, so it opens a
    // meeting with both, while robot1's open one (test above) does not contain robot4.
    MeetingCoordinator c = joinedFour("robot4");
    Events all;
    for (double t = 101; t <= 141; t += 1) {
        mate(c, "robot1", V(t - 100, 0, 0), t);
        mate(c, "robot2", V(60, 5, 0), t);
        mate(c, "robot3", V(60, 300, 0), t);
        c.tick(t < 140 ? V(300, 0, 0) : V(60, -10, 0), t);
        const Events ev = c.takeEvents();
        all.insert(all.end(), ev.begin(), ev.end());
    }
    ASSERT_EQ(count(all, "mate_meeting_open"), 1);
    EXPECT_EQ(find(all, "mate_meeting_open")->mates, "robot1,robot2");
}

TEST(MeetingCoordinatorFour, TheOtherPairIsOneNewFusionAndARefinedFrameIsNone)
{
    // the merge state names the other pair once registrations tie it to this robot (test_merge_connected.cpp)
    MeetingCoordinator c("robot1");
    c.setMateProximity(30);
    c.setMateRegister(true);
    c.mapState(1, {"robot1", "robot2"}, "a", V(0, 0, 0), 195);
    EXPECT_EQ(count(c.takeEvents(), "fusion_complete"), 1);
    c.mapState(1, {"robot1", "robot2"}, "b", V(0, 0, 0), 200);  // the other pair joined: nothing new here
    EXPECT_TRUE(c.takeEvents().empty());
    c.mapState(3, kFour, "tied", V(0, 0, 0), 240);
    const Events ev = c.takeEvents();
    ASSERT_EQ(count(ev, "fusion_complete"), 1);
    EXPECT_EQ(find(ev, "fusion_complete")->mate, "robot3");
    c.mapState(3, kFour, "refined", V(20, 0, 0), 250);
    EXPECT_TRUE(c.takeEvents().empty());
}

