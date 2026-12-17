// Part C: who steers (core/include/skid_slam/coop/steer.hpp).
#include <gtest/gtest.h>

#include "skid_slam/coop/steer.hpp"

using namespace skid_slam::coop;

namespace {
SteerInput freeIn(double now, double way = 40, double gain = 2000, const std::string& key = "robot1:1:0")
{
    SteerInput in;
    in.now = now;
    in.option = true;
    in.joined = true;
    in.assigned = true;
    in.key = key;
    in.region = {40, 0};
    in.ahead = {15, 0};
    in.way_m = way;
    in.gain_m3 = gain;
    return in;
}
bool has(const SteerOutput& o, const std::string& e)
{
    for (const auto& x : o.events)
        if (x == e) return true;
    return false;
}
}  // namespace

TEST(CoopSteer, OptionOffChangesNothing)
{
    Steer s;
    SteerInput in = freeIn(0);
    in.option = false;
    for (double t = 0; t < 200; t += 1) {
        in.now = t;
        SteerOutput o = s.step(in);
        EXPECT_EQ(o.owner, SteerOutput::Owner::kNone);
        EXPECT_FALSE(o.target || o.assigned_rule || o.give_back);
        EXPECT_TRUE(o.events.empty());
    }
}

TEST(CoopSteer, TargetUntilNearThenLocalPlanning)
{
    Steer s;
    SteerOutput o = s.step(freeIn(0, 40));
    EXPECT_TRUE(has(o, "assigned"));
    EXPECT_EQ(o.owner, SteerOutput::Owner::kCoop);
    ASSERT_TRUE(o.target);
    EXPECT_DOUBLE_EQ(o.target_xy.x(), 15);
    EXPECT_TRUE(o.assigned_rule);
    o = s.step(freeIn(30, 9.5));
    EXPECT_TRUE(has(o, "near"));
    EXPECT_FALSE(o.target) << "within 10 m: normal local planning";
    EXPECT_TRUE(o.assigned_rule);
    // a new key: changed, target again
    o = s.step(freeIn(31, 30, 2000, "robot2:2:1"));
    EXPECT_TRUE(has(o, "changed"));
    EXPECT_TRUE(o.target);
}

TEST(CoopSteer, NoProgressFor60SecondsGivesBack)
{
    Steer s;
    s.step(freeIn(0, 40));
    SteerOutput o;
    for (double t = 1; t <= 59; t += 1) {  // 0.5 m closer every 2 s: progress (a path cell is 0.4 m)
        o = s.step(freeIn(t, 40 - 0.25 * t));
        EXPECT_FALSE(o.give_back) << t;
    }
    double given = -1;
    for (double t = 60; t <= 125 && given < 0; t += 1) {  // stands from t = 59 (last progress at 58)
        o = s.step(freeIn(t, 25.25));
        if (o.give_back) given = t;
    }
    EXPECT_NEAR(given, 119, 1.0);
    EXPECT_EQ(o.reason, "no_progress");
    // the given-back key is not taken again until the agreement moves on
    o = s.step(freeIn(126, 25.25));
    EXPECT_FALSE(o.target);
    EXPECT_FALSE(o.assigned_rule);
    o = s.step(freeIn(127, 30, 2000, "robot1:2:3"));
    EXPECT_TRUE(o.target);
    // within 10 m, progress = the region's gain shrinking
    Steer n;
    n.step(freeIn(0, 8, 2000));
    for (double t = 1; t < 100; t += 1) {
        o = n.step(freeIn(t, 8, 2000 - 2 * t));  // 2 m3 a second
        EXPECT_FALSE(o.give_back) << t;
    }
}

TEST(CoopSteer, ExhaustedGivesBackAtOnce)
{
    Steer s;
    s.step(freeIn(0, 40));
    SteerInput in = freeIn(5, 8);
    in.exhausted = true;
    SteerOutput o = s.step(in);
    EXPECT_TRUE(o.give_back);
    EXPECT_EQ(o.reason, "exhausted");
    EXPECT_FALSE(o.assigned_rule) << "rule 2 until the new round settles";
}

TEST(CoopSteer, RendezvousWinsAndCoopDrivesOnlyAfterTheRelease)
{
    for (WaitPhase p : {WaitPhase::kDwell, WaitPhase::kOut, WaitPhase::kRing, WaitPhase::kBack, WaitPhase::kGroup,
                        WaitPhase::kReleaseGoal, WaitPhase::kRevisit, WaitPhase::kRevisitDwell}) {
        Steer s;
        SteerInput in = freeIn(0);
        in.wait = p;
        SteerOutput o = s.step(in);
        EXPECT_EQ(o.owner, SteerOutput::Owner::kRendezvous) << waitPhaseName(p);
        EXPECT_FALSE(o.target || o.assigned_rule);
    }
    for (WaitPhase p : {WaitPhase::kNone, WaitPhase::kReleased, WaitPhase::kDone}) {
        Steer s;
        SteerInput in = freeIn(0);
        in.wait = p;
        EXPECT_EQ(s.step(in).owner, SteerOutput::Owner::kCoop) << waitPhaseName(p);
    }
    Steer g;
    SteerInput in = freeIn(0);
    in.guided_to_anchor = true;
    EXPECT_EQ(g.step(in).owner, SteerOutput::Owner::kRendezvous);
    in.guided_to_anchor = false;
    in.hold = true;
    EXPECT_EQ(g.step(in).owner, SteerOutput::Owner::kRendezvous);
    // not joined: nobody steers, rule 2
    Steer j;
    in = freeIn(0);
    in.joined = false;
    SteerOutput o = j.step(in);
    EXPECT_EQ(o.owner, SteerOutput::Owner::kNone);
    EXPECT_FALSE(o.target || o.assigned_rule);
}

TEST(CoopSteer, ComebackKeepsTheRegionOnlyWithinTheProgressRule)
{
    // short comeback (30 s): kept
    Steer s;
    s.step(freeIn(0, 40));
    SteerInput in = freeIn(10, 38);
    s.step(in);
    in = freeIn(11, 38);
    in.wait = WaitPhase::kRevisit;
    SteerOutput o = s.step(in);
    EXPECT_TRUE(has(o, "interrupted"));
    in.now = 40;
    in.wait = WaitPhase::kRevisitDwell;
    s.step(in);
    o = s.step(freeIn(41, 38));
    EXPECT_TRUE(has(o, "resumed"));
    EXPECT_FALSE(o.give_back);
    EXPECT_TRUE(o.target);
    // long comeback (80 s since the last progress): given back
    Steer l;
    l.step(freeIn(0, 40));
    in = freeIn(5, 40);
    in.wait = WaitPhase::kRevisit;
    l.step(in);
    o = l.step(freeIn(85, 40));
    EXPECT_TRUE(has(o, "resumed"));
    EXPECT_TRUE(o.give_back);
    EXPECT_EQ(o.reason, "no_progress_after_comeback");
}

TEST(CoopSteer, WaitPhaseNamesRoundTrip)
{
    for (int i = 0; i <= int(WaitPhase::kDone); ++i) EXPECT_EQ(waitPhaseOf(waitPhaseName(WaitPhase(i))), WaitPhase(i));
    EXPECT_EQ(waitPhaseOf("idle"), WaitPhase::kNone);
    EXPECT_EQ(waitPhaseOf("something"), WaitPhase::kNone);
}

// Option (a), keep_while_progressing (default off): the same region under a new round's key.
namespace {
// keys change every 20 s (new rounds), the centre moves by 5 m each time; way: as given per time
template <class Way>
double firstGiveBack(bool option, Way way, double* last_progress_seen = nullptr, int* continued = nullptr)
{
    Params P;
    P.keep_while_progressing = option;
    Steer s(P);
    for (double t = 0; t < 300; t += 1) {
        const int round = int(t / 20);
        SteerInput in = freeIn(t, way(t), 2000, "robot2:" + std::to_string(round + 1) + ":0");
        in.region = {40.0 + 5.0 * (round % 2), 0};
        if (int(t) % 20 == 0 && t > 0) in.assigned = false, in.key.clear();  // the round settles for one tick
        SteerOutput o = s.step(in);
        if (continued && has(o, "continued")) ++*continued;
        if (o.give_back) return t;
    }
    if (last_progress_seen) *last_progress_seen = s.lastProgress();
    return -1;
}
}  // namespace

TEST(CoopSteer, KeepOffResetsTheTimerAtEveryNewKey)
{
    // stuck (way never shrinks): off, every new key starts the timer again, so it is never given back
    EXPECT_LT(firstGiveBack(false, [](double) { return 40.0; }), 0);
}

TEST(CoopSteer, KeepOnStuckRobotLosesItsRegionAcrossRounds)
{
    int continued = 0;
    const double t = firstGiveBack(true, [](double) { return 40.0; }, nullptr, &continued);
    EXPECT_GT(continued, 0);
    EXPECT_GE(t, 60.0);
    EXPECT_LE(t, 62.0) << "the no-progress timer runs across rounds";
}

TEST(CoopSteer, KeepOnProgressingRobotKeepsItsRegion)
{
    int continued = 0;
    // 0.2 m/s toward the region: progress at every key; never near within 300 s (way 70 -> 10)
    EXPECT_LT(firstGiveBack(true, [](double t) { return 70.0 - 0.2 * t; }, nullptr, &continued), 0);
    EXPECT_GE(continued, 10);
}

TEST(CoopSteer, KeepOnAFarNewRegionIsANewAssignment)
{
    Params P;
    P.keep_while_progressing = true;
    Steer s(P);
    SteerInput in = freeIn(0, 40, 2000, "robot2:1:0");
    EXPECT_TRUE(has(s.step(in), "assigned"));
    in = freeIn(30, 40, 2000, "robot2:2:0");
    in.region = {40, 30};  // 30 m away: another region
    SteerOutput o = s.step(in);
    EXPECT_TRUE(has(o, "changed"));
    EXPECT_DOUBLE_EQ(s.lastProgress(), 30.0);
}

// Option (a), the drone's side (2FQ3AA): a region the robot has exhausted is never held, and being near a region
// whose gain does not shrink still ends in a give-back, across rounds.
TEST(CoopSteer, KeepOnNeverHoldsAnExhaustedRegion)
{
    Params P;
    P.keep_while_progressing = true;
    Steer s(P);
    SteerInput in = freeIn(0, 30, 2000, "robot3:4:2");
    EXPECT_TRUE(has(s.step(in), "assigned"));
    in = freeIn(10, 25, 2000, "robot3:5:4");   // a new round, the same spot: continued
    EXPECT_TRUE(has(s.step(in), "continued"));
    in = freeIn(11, 25, 2000, "robot3:5:4");
    in.exhausted = true;
    SteerOutput o = s.step(in);
    EXPECT_TRUE(o.give_back);
    EXPECT_EQ(o.reason, "exhausted");
    // exhausted on the very tick a new round's key arrives: given back, not continued
    Steer s2(P);
    s2.step(freeIn(0, 30, 2000, "robot3:4:2"));
    in = freeIn(5, 28, 2000, "robot3:5:4");
    in.exhausted = true;
    o = s2.step(in);
    EXPECT_TRUE(o.give_back);
    EXPECT_EQ(o.reason, "exhausted");
    EXPECT_NE(o.owner, SteerOutput::Owner::kCoop);
}

TEST(CoopSteer, KeepOnNearWithoutGainEndsInAGiveBackAcrossRounds)
{
    for (bool keep : {false, true}) {
        Params P;
        P.keep_while_progressing = keep;
        Steer s(P);
        double gave = -1;
        for (double t = 0; t < 300 && gave < 0; t += 1) {
            const int round = int(t / 20);
            // near (way 5 m <= near_region_m) and the gain never shrinks; a new round every 20 s settles for a tick
            SteerInput in = freeIn(t, 5.0, 1500, "robot3:" + std::to_string(round + 1) + ":0");
            if (int(t) % 20 == 0 && t > 0) in.assigned = false, in.key.clear();
            if (s.step(in).give_back) gave = t;
        }
        if (keep) {
            EXPECT_GE(gave, 60.0) << "keep on";
            EXPECT_LE(gave, 62.0) << "keep on: the near timer runs across rounds";
        } else {
            EXPECT_LT(gave, 0) << "keep off: every new key restarts the timer (as before)";
        }
    }
}
