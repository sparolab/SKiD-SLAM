// skid_coop's MeetingCoordinator (exploration/envs/common/ros1/skid_coop/include, ROS-free): when a natural meeting
// (fusion_complete) starts. Switch off (default): the join, then a same-topology map revision after an anchor signal
// and 8 m of motion. SKID_MEET_MATE_PROXIMITY_M: a joined teammate in range again after the pair parted.
#include <gtest/gtest.h>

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
    c.proximity(true, "post_join_guidance");        // the pulse that armed robot1 in anchor_run_wv6I2V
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

}  // namespace
