// Part C: who steers (core/include/skid_slam/coop/steer.hpp).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>

#include <string>
#include <utility>
#include <vector>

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

namespace {
// 0V4GS3 robot2, region robot3:2:6 (coop_cbba_robot2.jsonl): assigned at 318.2 s with way 15.29 m at 0.19 m/s
// (predicted arrival 81.2 s); the replanned way grew to 21.38 m, then fell while the robot drove.
const std::vector<std::pair<double, double>> kWay = {
    {318.2, 15.29}, {319.6, 18.25}, {324.6, 18.65}, {334.6, 21.38}, {339.6, 20.02}, {344.6, 20.82}, {350.6, 20.49},
    {356.6, 19.99}, {359.6, 19.19}, {365.6, 17.99}, {371.6, 16.95}, {374.6, 16.25}};
SteerInput caseIn(double now, double way)
{
    SteerInput in = freeIn(now, way, 4537, "robot3:2:6");
    in.speed_mps = 0.19;
    return in;
}
// feed the case every 0.2 s as the node ticks (the last way held between samples) until t_end; returns the first
// give-back reason, and its time after the assignment in *held
std::string replay(Steer& s, double t_end, double* held = nullptr, double stall_from = 1e9)
{
    size_t k = 0;
    for (int i = 0; 318.2 + 0.2 * i <= t_end; ++i) {
        const double t = 318.2 + 0.2 * i;
        while (k + 1 < kWay.size() && kWay[k + 1].first <= t + 1e-9) ++k;
        const double way = t < stall_from ? kWay[k].second : 16.25;
        SteerOutput o = s.step(caseIn(t, way));
        if (o.give_back) {
            if (held) *held = t - 318.2;
            return o.reason;
        }
    }
    return "";
}
}  // namespace

TEST(CoopSteer, WayProgressOffReproduces0V4GS3GiveBack)
{
    Params P;  // way_progress off: only a way below the best ever (15.29) is progress
    Steer s(P);
    double held = 0;
    EXPECT_EQ(replay(s, 380.0, &held), "no_progress") << "the bug: given back while the way fell";
    EXPECT_NEAR(held, 60.2, 0.01) << "as in the run (held_s 60.2)";
}

TEST(CoopSteer, WayProgressKeepsWhileTheWayFalls)
{
    Params P;
    P.way_progress = true;
    Steer s(P);
    EXPECT_EQ(replay(s, 400.0), "") << "no give-back: the way fell 21.38 -> 16.25 m (last fall 374.6 s)";
}

TEST(CoopSteer, WayProgressGivesBackWhenTheWayStalls)
{
    Params P;
    P.way_progress = true;
    Steer s(P);
    // the way stops falling at 16.25 m from 374.6 s on (last fall): give back no_progress_s later
    double held = 0;
    EXPECT_EQ(replay(s, 500.0, &held, 374.6), "no_progress");
    EXPECT_NEAR(held, 374.6 - 318.2 + 60.2, 0.01) << "no_progress_s after the last fall";
}

TEST(CoopSteer, WayProgressGivesBackPastPredictedArrival)
{
    Params P;
    P.way_progress = true;
    Steer s(P);
    // way 15.29 m at 0.19 m/s: predicted 80.5 s + no_progress_s 60: the deadline 140.5 s after assignment. A way that
    // keeps falling and growing again (replanning) never stalls for 60 s, but the robot never gets near.
    std::string why;
    for (double t = 0; t < 300 && why.empty(); t += 1.0) {
        SteerInput in = freeIn(t, t == 0 ? 15.29 : 20 - 0.25 * (int(t) % 20), 4537, "r");
        in.speed_mps = 0.19;
        SteerOutput o = s.step(in);
        if (o.give_back) why = o.reason + "@" + std::to_string(int(t));
    }
    EXPECT_EQ(why, "past_predicted_arrival@141");
}

TEST(CoopSteer, WayProgressAfterArrivalCountsTheRegionGain)
{
    Params P;
    P.way_progress = true;
    Steer s(P);
    SteerInput in = freeIn(0, 15, 2000);
    in.speed_mps = 0.19;
    s.step(in);
    in = freeIn(10, 9.0, 2000);
    in.speed_mps = 0.19;
    EXPECT_TRUE(has(s.step(in), "near"));
    std::string why;
    for (double t = 11; t < 200 && why.empty(); t += 1.0) {  // near, the gain does not shrink: no_progress at 10 + 60
        in = freeIn(t, 9.0 - 0.1 * (t - 10), 2000);       // the way still falls: not progress after arrival
        in.speed_mps = 0.19;
        SteerOutput o = s.step(in);
        if (o.give_back) why = o.reason + "@" + std::to_string(int(t));
    }
    EXPECT_EQ(why, "no_progress@71");
}

// ---- agreed_region (SKID_COOP_AGREED_REGION) --------------------------------------------------------------------
namespace {
struct Row
{
    double t, x, y, way, gain;
};
// 4eTueu, robot3 (drone) while it held robot3:4:5 (data/4eTueu_robot3_4_5.txt, from coop_cbba_robot3.jsonl)
std::vector<Row> droneRows()
{
    std::ifstream f(std::string(SKID_COOP_TEST_DATA_DIR) + "/4eTueu_robot3_4_5.txt");
    std::vector<Row> rows;
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream s(line);
        Row r;
        std::string key, way;
        s >> r.t >> key >> r.x >> r.y >> way >> r.gain;
        r.way = way == "inf" ? std::numeric_limits<double>::infinity() : std::stod(way);
        rows.push_back(r);
    }
    return rows;
}
Params runParams(bool agreed)
{
    Params P;  // as run 8 (run.sh): SKID_COOP_KEEP, SKID_COOP_WAY_PROGRESS on
    P.keep_while_progressing = true;
    P.way_progress = true;
    P.agreed_region = agreed;
    return P;
}
// the drone's hold replayed; returns "<event>@<t>" of every near / give_back
std::vector<std::string> replayDrone(bool agreed)
{
    Steer s(runParams(agreed));
    std::vector<Row> rows = droneRows();
    EXPECT_GT(rows.size(), 70u);
    std::vector<std::string> out;
    bool first = true;
    for (const Row& r : rows) {
        SteerInput in = freeIn(first ? 266.4 : r.t, r.way, r.gain, "robot3:4:5");  // assigned at 266.4 s
        first = false;
        in.pos = {r.x, r.y};
        in.region = {57.2, 19.6};
        in.ahead = in.region;
        in.speed_mps = 0.565;
        in.matched = std::isfinite(r.way);
        in.agreed_gain_m3 = 5251.07;  // region_end predicted_gain_m3; seen not known per tick (-1)
        SteerOutput o = s.step(in);
        for (const auto& e : o.events)
            if (e == "near" || e.rfind("give_back", 0) == 0) out.push_back(e + "@" + std::to_string(int(in.now)));
        if (o.give_back) break;
    }
    return out;
}
}  // namespace

TEST(CoopSteer, AgreedRegionOffReproduces4eTueuDroneGiveBack)
{
    // the logged way stays 11.9-22.6 m (the re-matched region's frontier) while the drone crosses the centre: never
    // near; given back at 266.4 + 11.45 / 0.565 + 60 = 346.7 s (logged 346.81)
    std::vector<std::string> ev = replayDrone(false);
    ASSERT_EQ(ev.size(), 1u);
    EXPECT_EQ(ev[0], "give_back:past_predicted_arrival@346");
}

TEST(CoopSteer, AgreedRegionOn4eTueuDroneArrivesAndKeepsItsRegion)
{
    // arrival is the straight distance to the agreed centre: within 10 m from about 318 s, before the deadline
    std::vector<std::string> ev = replayDrone(true);
    ASSERT_FALSE(ev.empty());
    EXPECT_EQ(ev[0].substr(0, 5), "near@");
    const int t_near = std::stoi(ev[0].substr(5));
    EXPECT_GE(t_near, 310);
    EXPECT_LE(t_near, 325);
    for (const auto& e : ev) EXPECT_EQ(e.rfind("give_back", 0), std::string::npos) << e;
}

namespace {
// 4eTueu, robot1: robot3:7:0 assigned at 347.6 s, centre (-48.4, 6.8); the latest 5 s plan (made before it) had no
// region within match_radius_m of it, the next one did (robot1:9:0 at (-50.0, 7.6), way 16.98 m, round 9 at 348.61)
SteerInput r1In(double now, bool matched, double plan_t)
{
    SteerInput in = freeIn(now, matched ? 16.98 : std::numeric_limits<double>::infinity(), matched ? 8865.79 : 0.0,
                           "robot3:7:0");
    in.pos = {-33.17, 17.42};
    in.region = {-48.4, 6.8};
    in.ahead = {-45.0, 9.0};
    in.speed_mps = 0.46;
    in.matched = matched;
    in.exhausted = !matched;  // as the node sets it without the option
    in.plan_t = plan_t;
    in.agreed_gain_m3 = 7989.76;  // robot1's bid for it
    return in;
}
}  // namespace

TEST(CoopSteer, AgreedRegionOffReproduces4eTueuZeroSecondGiveBack)
{
    Steer s(runParams(false));
    SteerOutput o = s.step(r1In(347.6, false, 345.0));
    EXPECT_TRUE(o.give_back);
    EXPECT_EQ(o.reason, "exhausted");
}

TEST(CoopSteer, AgreedRegionOnWaitsForAPlanMadeAfterTheAssignment)
{
    Steer s(runParams(true));
    SteerOutput o = s.step(r1In(347.6, false, 345.0));  // the plan predates the assignment
    EXPECT_FALSE(o.give_back);
    EXPECT_TRUE(has(o, "unmatched"));
    ASSERT_TRUE(o.target);
    EXPECT_DOUBLE_EQ(o.target_xy.x(), -48.4) << "no way yet: the agreed centre itself";
    o = s.step(r1In(348.0, false, 345.0));
    EXPECT_FALSE(o.give_back);
    EXPECT_FALSE(has(o, "unmatched")) << "logged once";
    o = s.step(r1In(350.0, true, 349.9));  // the next plan has it (robot1:9:0 was 1.8 m away)
    EXPECT_FALSE(o.give_back);
    ASSERT_TRUE(o.target);
    EXPECT_DOUBLE_EQ(o.target_xy.x(), -45.0);
}

TEST(CoopSteer, AgreedRegionOnConsumedOnlyByAPlanAfterTheAssignment)
{
    Steer s(runParams(true));
    s.step(r1In(347.6, false, 345.0));
    SteerOutput o = s.step(r1In(350.0, false, 349.9));
    EXPECT_TRUE(o.give_back);
    EXPECT_EQ(o.reason, "consumed");
}

TEST(CoopSteer, AgreedRegionOnDoneWhenTheUnseenRestIsBelowMinGain)
{
    Params P = runParams(true);
    Steer s(P);
    SteerInput in = freeIn(0, 30, 5000);
    in.agreed_gain_m3 = 5000;
    in.seen_m3 = 0;
    EXPECT_FALSE(s.step(in).give_back);
    in.now = 10;
    in.seen_m3 = 5000 - P.min_gain_m3;  // rest exactly min_gain_m3: still a region
    EXPECT_FALSE(s.step(in).give_back);
    in.now = 15;
    in.seen_m3 = 5000 - P.min_gain_m3 + 1;
    SteerOutput o = s.step(in);
    EXPECT_TRUE(o.give_back);
    EXPECT_EQ(o.reason, "done");
}

TEST(CoopSteer, AgreedRegionOnAfterArrivalTheSeenPartIsProgress)
{
    Params P = runParams(true);
    Steer s(P);
    SteerInput in = freeIn(0, 30, 5000);
    in.agreed_gain_m3 = 5000;
    in.seen_m3 = 0;
    in.pos = {35, 0};  // 5 m from the centre (40, 0): near
    in.speed_mps = 0.5;
    EXPECT_TRUE(has(s.step(in), "near"));
    std::string why;
    for (double t = 1; t < 300 && why.empty(); t += 1.0) {
        in.now = t;
        in.gain_m3 = 5000;                       // the re-matched gain does not move
        in.seen_m3 = t < 100 ? 10.0 * t : 990;   // the agreed region is seen until 100 s
        SteerOutput o = s.step(in);
        if (o.give_back) why = o.reason + "@" + std::to_string(int(t));
    }
    EXPECT_EQ(why, "no_progress@160");
}

namespace {
// GY0ilI drone, robot3:16:21 -> robot3:18:24 (coop_cbba_robot3.jsonl), shifted to t = 0 at the assignment:
// assigned way 10.79 m at 0.5 m/s, so the deadline is 0 + 21.58 + 60 = 81.58 s; near at 15 s; at 63 s a new round
// continues the region with its centre moved 14 m (pos 22.6 m from it, so "near" is cleared), way 14.02 m.
// SKID_STEER_CONTINUE_DEADLINE: the deadline becomes 63 + 28.04 + 60 = 151.04 s.
// arrive_again: the robot is within 10 m of the moved centre from 95 s; otherwise it stays 20 m away.
std::vector<std::string> continuedReplay(bool continue_deadline, bool arrive_again)
{
    Params P = runParams(true);
    P.continue_deadline = continue_deadline;
    Steer s(P);
    std::vector<std::string> ev;
    for (double t = 0; t <= 250; t += 1.0) {
        const bool second = t >= 63;
        SteerInput in = freeIn(t, 0, 5000, second ? "robot3:18:24" : "robot3:16:21");
        in.speed_mps = 0.5;
        in.agreed_gain_m3 = 5000;
        in.region = second ? Eigen::Vector2d(40, -14) : Eigen::Vector2d(40, 0);
        if (!second) {
            in.pos = t < 30 ? Eigen::Vector2d(25 + t / 3.0, 0) : Eigen::Vector2d(35, 0);  // near (<= 10 m) from 15 s
            in.way_m = t < 30 ? 10.79 - 0.2 * t : 4.0;
        } else if (arrive_again) {
            const double a = std::min(1.0, (t - 63) / 40.0);                             // (35, 8) -> (40, -8)
            in.pos = Eigen::Vector2d(35 + 5 * a, 8 - 16 * a);
            in.way_m = 14.02 * (1 - a) + 2.0 * a;
        } else {
            in.pos = Eigen::Vector2d(35, 8);                                              // 22.6 m away for ever
            in.way_m = 14.02 - 0.05 * (t - 63);                                           // the way keeps falling
        }
        in.seen_m3 = std::min(4000.0, 5.0 * t);
        SteerOutput o = s.step(in);
        for (const auto& e : o.events)
            if (e == "near" || e == "continued") ev.push_back(e + "@" + std::to_string(int(t)));
        if (o.give_back) {
            ev.push_back("give_back:" + o.reason + "@" + std::to_string(int(t)));
            break;
        }
    }
    return ev;
}
std::string giveBackOf(const std::vector<std::string>& ev)
{
    for (const auto& e : ev)
        if (e.rfind("give_back:", 0) == 0) return e.substr(10);
    return "";
}
}  // namespace

TEST(CoopSteer, ContinueDeadlineOffReproducesGY0ilIDroneGiveBack)
{
    // off: the deadline of the first assignment (81.58 s) is kept while "near" was cleared at "continued"
    const auto ev = continuedReplay(false, true);
    EXPECT_EQ(giveBackOf(ev), "past_predicted_arrival@82");
}

TEST(CoopSteer, ContinueDeadlineOnResetsTheDeadlineAtContinued)
{
    const auto ev = continuedReplay(true, true);
    EXPECT_EQ(giveBackOf(ev), "");
    bool continued = false, near_again = false;
    for (const auto& e : ev) {
        if (e == "continued@63") continued = true;
        if (continued && e.rfind("near@", 0) == 0) near_again = true;
    }
    EXPECT_TRUE(continued);
    EXPECT_TRUE(near_again);
}

TEST(CoopSteer, ContinueDeadlineOnATrulyLateArrivalStillGivesBack)
{
    // on, but the robot never gets within 10 m of the moved centre: given back at the new deadline 151.04 s
    const auto ev = continuedReplay(true, false);
    EXPECT_EQ(giveBackOf(ev), "past_predicted_arrival@152");
}

TEST(CoopSteer, ContinueDeadlineOffIsTheOldRuleWhenTheRobotStaysAway)
{
    // off, robot stays away: the old (first) deadline fires, as before the switch existed
    const auto ev = continuedReplay(false, false);
    EXPECT_EQ(giveBackOf(ev), "past_predicted_arrival@82");
}

// Unreachable give-back (Params::unreachable_giveback, SKID_COOP_UNREACHABLE_GIVEBACK). The GY0ilI robot2 case, in the
// coop frame: held centre (74.8, -9.2); ART goals 34, 35, 37 became UNREACHABLE at 705.1, 714.8 and 725.0 s with the
// robot standing at (71.0, -4.9), 5.7 m from the centre; the region went back only at 727.9 s (no_progress).
// R = the region's extent + unreachable_margin_m (Params::unreachableRadius). The held region's extent at round 17
// (region_extent_replay on the GY0ilI logs, coarse terrain): 8.62 m. Here by default a smaller region (4.6 m).
namespace {
SteerInput atRegion(double now, std::uint32_t refusals, double no_path_s = 0, Eigen::Vector2d pos = {74.0, -12.0},
                    const std::string& key = "robot3:17:34", double extent_m = 4.6)
{
    SteerInput in = freeIn(now, 1.0, 3000, key);
    in.region = {74.8, -9.2};
    in.pos = pos;
    in.nav_unreachable = refusals;
    in.no_path_s = no_path_s;
    in.region_extent_m = extent_m;
    return in;
}
Params unreachableOn(double margin = 0.45)
{
    Params P;
    P.unreachable_giveback = true;
    P.unreachable_margin_m = margin;
    return P;
}
}  // namespace

TEST(CoopSteer, UnreachableRadiusIsRegionExtentPlusMargin)
{
    Params P;
    EXPECT_DOUBLE_EQ(P.unreachable_margin_m, 0.45);           // the ANYmal C's footprint half-length
    EXPECT_DOUBLE_EQ(P.unreachableRadius(8.62), 9.07);
    EXPECT_DOUBLE_EQ(P.unreachableRadius(0.0), 0.45);
    EXPECT_DOUBLE_EQ(P.unreachableRadius(-1.0), 0.45);         // unknown extent: the margin alone
    P.unreachable_margin_m = 0.2;
    EXPECT_DOUBLE_EQ(P.unreachableRadius(3.0), 3.2);
    // the steer's zone carries the same R
    Steer s(unreachableOn());
    s.step(atRegion(700, 0, 0, {74.0, -12.0}, "robot3:17:34", 3.0));
    s.step(atRegion(701, 1, 0, {74.0, -12.0}, "robot3:17:34", 3.0));
    s.step(atRegion(702, 2, 0, {74.0, -12.0}, "robot3:17:34", 3.0));
    SteerOutput o = s.step(atRegion(703, 3, 0, {74.0, -12.0}, "robot3:17:34", 3.0));
    ASSERT_TRUE(o.give_back);
    EXPECT_DOUBLE_EQ(o.avoid_radius_m, 3.45);
}

TEST(CoopSteer, UnreachableGivebackOffIgnoresRefusalsAndNoPath)
{
    Steer s;
    s.step(atRegion(700, 0));
    for (int i = 1; i <= 10; ++i) {
        SteerOutput o = s.step(atRegion(700 + i, std::uint32_t(i), 200.0));
        EXPECT_FALSE(o.give_back) << i;
        EXPECT_FALSE(o.avoid);
    }
}

TEST(CoopSteer, UnreachableGivebackOnThreeRefusalsNearTheRegion)
{
    Steer s(unreachableOn());
    EXPECT_TRUE(has(s.step(atRegion(700, 4)), "assigned"));  // refusals before the assignment do not count
    EXPECT_FALSE(s.step(atRegion(705.1, 5)).give_back);
    EXPECT_FALSE(s.step(atRegion(710.0, 5)).give_back);       // the same count again: nothing new
    EXPECT_FALSE(s.step(atRegion(714.8, 6)).give_back);
    SteerOutput o = s.step(atRegion(725.0, 7));
    EXPECT_TRUE(o.give_back);
    EXPECT_EQ(o.reason, "unreachable");
    EXPECT_TRUE(has(o, "give_back:unreachable"));
    EXPECT_TRUE(o.avoid);
    EXPECT_NEAR((o.avoid_xy - Eigen::Vector2d(74.8, -9.2)).norm(), 0.0, 1e-9);
    EXPECT_TRUE(s.key().empty());
}

TEST(CoopSteer, UnreachableGivebackOnRefusalsAwayFromTheRegionDoNotCount)
{
    Steer s(unreachableOn());
    const Eigen::Vector2d gy0ilI(71.0, -4.86);                 // 5.7 m from the centre: outside 4.6 + 0.45 m
    s.step(atRegion(700, 0, 0, gy0ilI));
    for (std::uint32_t i = 1; i <= 5; ++i) EXPECT_FALSE(s.step(atRegion(700 + 10 * i, i, 0, gy0ilI)).give_back);
    // the GY0ilI region itself (extent 8.62 m, R 9.07 m): its refusals count (log replay: given back at 714.8 s)
    const std::string k = "robot3:17:34";
    Steer w(unreachableOn());
    w.step(atRegion(700, 0, 0, gy0ilI, k, 8.62));
    EXPECT_FALSE(w.step(atRegion(705.1, 1, 0, gy0ilI, k, 8.62)).give_back);
    EXPECT_FALSE(w.step(atRegion(714.8, 2, 0, gy0ilI, k, 8.62)).give_back);
    SteerOutput o = w.step(atRegion(725.0, 3, 0, gy0ilI, k, 8.62));
    EXPECT_TRUE(o.give_back);
    EXPECT_NEAR(o.avoid_radius_m, 9.07, 1e-9);
}

TEST(CoopSteer, UnreachableGivebackOnPlannerNoPathOverSixtySeconds)
{
    Steer s(unreachableOn());
    s.step(atRegion(700, 0));
    EXPECT_FALSE(s.step(atRegion(730, 0, 30.0)).give_back);
    EXPECT_FALSE(s.step(atRegion(759, 0, 59.0)).give_back);   // no_progress_s (60) not run out either: way 1 m, gain
    SteerOutput o = s.step(atRegion(761.5, 0, 60.5));
    // (no_progress would also fire at 760 s here; what matters: the reason is unreachable and the zone is set)
    EXPECT_TRUE(o.give_back);
    EXPECT_EQ(o.reason, "unreachable");
    EXPECT_TRUE(o.avoid);
}

TEST(CoopSteer, UnreachableGivebackOnNoPathAwayFromTheRegionIsNoProgressAsBefore)
{
    Steer s(unreachableOn());
    s.step(atRegion(700, 0, 0, {60.0, 0.0}));
    SteerOutput o;
    for (double t = 701; t <= 770 && !o.give_back; t += 1) o = s.step(atRegion(t, 0, t - 700, {60.0, 0.0}));
    EXPECT_TRUE(o.give_back);
    EXPECT_EQ(o.reason, "no_progress");
    EXPECT_FALSE(o.avoid);
}

TEST(CoopSteer, UnreachableGivebackOnCountKeptWhenContinuedAndResetWhenChanged)
{
    Params P = unreachableOn();
    P.keep_while_progressing = true;
    Steer s(P);
    s.step(atRegion(700, 0));
    EXPECT_FALSE(s.step(atRegion(705, 1)).give_back);
    EXPECT_FALSE(s.step(atRegion(710, 2)).give_back);
    SteerInput c = atRegion(715, 2, 0, {74.0, -12.0}, "robot3:18:40");  // same region, new round's key: continued
    c.region = {74.8, -10.0};
    SteerOutput o = s.step(c);
    EXPECT_TRUE(has(o, "continued"));
    c.now = 720;
    c.nav_unreachable = 3;
    o = s.step(c);
    EXPECT_TRUE(o.give_back) << "the two refusals before the continued key count";
    EXPECT_NEAR((o.avoid_xy - Eigen::Vector2d(74.8, -10.0)).norm(), 0.0, 1e-9);

    Steer t(P);
    t.step(atRegion(700, 0));
    t.step(atRegion(705, 1));
    t.step(atRegion(710, 2));
    SteerInput d = atRegion(715, 2, 0, {100.0, 40.0}, "robot2:20:3");   // another region (beyond 15 m): changed
    d.region = {100.0, 41.0};
    EXPECT_TRUE(has(t.step(d), "changed"));
    d.now = 720;
    d.nav_unreachable = 3;
    EXPECT_FALSE(t.step(d).give_back) << "a new region starts the count again";
}

TEST(CoopSteerNavFeed, CountsEachUnreachableGoalOnceAndNotThePlannersOwnFailures)
{
    NavFeed f;
    // as art_nav_adapter publishes it (json.dumps), shortened
    auto st = [](int goal, bool un, const char* reason) {
        return std::string("{\"state\": \"") + (un ? "UNREACHABLE" : "PLANNING") + "\", \"reason\": \"" + reason +
               "\", \"stamp\": 705.1, \"goal\": [68.936, 0.24, -0.932], \"goal_id\": " + std::to_string(goal) +
               ", \"unreachable\": " + (un ? "true" : "false") + ", \"no_path_s\": 8.1, \"fails\": 3, " +
               "\"last_failure\": \"" + reason + "\", \"rejected_goals\": 2}";
    };
    EXPECT_FALSE(f.artStatus(st(34, false, "no_known_ground")));
    EXPECT_TRUE(f.artStatus(st(34, true, "no_known_ground")));
    EXPECT_FALSE(f.artStatus(st(34, true, "no_known_ground")));   // 2 Hz: the same goal again
    EXPECT_FALSE(f.artStatus(st(35, true, "timeout")));           // ART itself did not answer
    EXPECT_FALSE(f.artStatus(st(35, true, "no_map")));
    EXPECT_TRUE(f.artStatus(st(35, true, "map_stale")));           // SKID_ART_MAP_STALE's reason counts
    EXPECT_TRUE(f.artStatus(st(37, true, "no_solution")));
    EXPECT_FALSE(f.artStatus("not json"));
    EXPECT_FALSE(f.artStatus("{\"unreachable\": true}"));         // no goal id
    EXPECT_EQ(f.unreachable(), 3u);
    // a restarted adapter numbers its goals from 1 again: a different id from the last one counts
    EXPECT_TRUE(f.artStatus(st(1, true, "no_known_ground")));
    EXPECT_EQ(f.unreachable(), 4u);
}

TEST(CoopSteerNavFeed, PlannerNoPathTime)
{
    NavFeed f;
    EXPECT_EQ(f.noPathS(10), 0.0);
    f.plannerStatus(730.7, false);
    f.plannerStatus(740.0, false);                                 // still none: the time runs from the first
    EXPECT_NEAR(f.noPathS(755.9), 25.2, 1e-9);
    f.plannerStatus(755.98, true);
    EXPECT_EQ(f.noPathS(760), 0.0);
}

// ---- SKID_COOP_CONSUMED_CONFIRM (Params::consumed_confirm_plans) ------------------------------------------------
// Run 11 CfQlOr, robot1 and robot2:2:4 (coop_cbba_robot1.jsonl): assigned 311.80 s, centre (-5.20, 54.80), way 21.95 m,
// gain 5181.95 m3, speed 0.48; robot1's 5 s plans at 310.81 (before the assignment, had it: matched_offset 0.00) and
// 315.81 (no region within 15 m: give_back:consumed at 315.81, held 4.0 s, seen 74.75 m3). Its way to P (0.5 m from
// the centre) was planned / none at 311.6 / 316.6 / 326.6 / 331.6 / 336.6 s: the way drops out of single plans.
namespace {
Params run11Params(int confirm)
{
    Params P;  // run 11: SKID_COOP_KEEP, SKID_COOP_WAY_PROGRESS, SKID_COOP_AGREED_REGION on
    P.keep_while_progressing = true;
    P.way_progress = true;
    P.agreed_region = true;
    P.consumed_confirm_plans = confirm;
    return P;
}
SteerInput r11In(double now, bool matched, double plan_t, double x = -10.20, double y = 32.98)
{
    SteerInput in = freeIn(now, matched ? 21.95 : std::numeric_limits<double>::infinity(), matched ? 5181.95 : 0.0,
                           "robot2:2:4");
    in.pos = {x, y};
    in.region = {-5.20, 54.80};
    in.ahead = {-8.0, 40.0};
    in.speed_mps = 0.48;
    in.matched = matched;
    in.plan_t = plan_t;
    in.agreed_gain_m3 = 5181.95;
    in.seen_m3 = 74.75;
    return in;
}
// ticks every 0.2 s from the assignment to `until`; plans every 5 s from 310.81; `has_region(plan_t)` says whether
// that plan had the region. Returns "<give_back reason>@<t>" or "".
std::string run11Replay(int confirm, double until, bool (*has_region)(double))
{
    Steer s(run11Params(confirm));
    for (int k = 0;; ++k) {
        const double t = 311.81 + 0.2 * k;  // the node's 0.2 s tick, in step with the plans
        if (t > until) break;
        const double plan_t = 310.81 + 5.0 * std::floor((t - 310.81) / 5.0 + 1e-6);
        const double f = (t - 311.81) / 60.0;  // driving towards the centre at about the logged pace
        SteerOutput o = s.step(r11In(t, has_region(plan_t), plan_t, -10.20 + 5.0 * f, 32.98 + 21.8 * f));
        if (o.give_back) {
            char b[64];
            std::snprintf(b, sizeof b, "%s@%.2f", o.reason.c_str(), t);
            return b;
        }
    }
    return "";
}
bool onlyFirstPlan(double plan_t) { return plan_t < 311.0; }  // run 11: the 315.81 plan lost it
bool flicker(double plan_t) { return int(std::lround((plan_t - 310.81) / 5.0)) % 2 == 0; }  // every other plan
bool lostFor(double plan_t) { return plan_t < 311.0 || plan_t > 324.0; }          // 315.81, 320.81 lost; back at 325.81
}  // namespace

TEST(CoopSteer, ConsumedConfirmOffReproducesRun11FourSecondGiveBack)
{
    EXPECT_EQ(run11Replay(1, 340.0, onlyFirstPlan), "consumed@315.81");
}

TEST(CoopSteer, ConsumedConfirmOnKeepsTheRegionAcrossOneLostPlan)
{
    EXPECT_EQ(run11Replay(3, 345.0, flicker), "") << "a plan with the region starts the count again";
    EXPECT_EQ(run11Replay(3, 345.0, lostFor), "") << "two plans without it, then it is back";
}

TEST(CoopSteer, ConsumedConfirmOnGivesBackAfterThreePlansInARow)
{
    // lost from the 315.81 plan on: 315.81, 320.81, 325.81 -> consumed at the first tick that sees the 325.81 plan
    EXPECT_EQ(run11Replay(3, 345.0, onlyFirstPlan), "consumed@325.81");
}

TEST(CoopSteer, ConsumedConfirmOnCountsEachPlanOnceAndWaitsForPlansAfterTheAssignment)
{
    Steer s(run11Params(3));
    SteerOutput o = s.step(r11In(311.81, false, 310.81));  // the plan predates the assignment: never counted
    EXPECT_FALSE(o.give_back);
    EXPECT_TRUE(has(o, "unmatched"));
    for (int i = 0; i < 20; ++i) {  // many ticks, one plan after the assignment
        o = s.step(r11In(315.81 + 0.2 * i, false, 315.81));
        EXPECT_FALSE(o.give_back);
        if (i == 0) EXPECT_TRUE(has(o, "unmatched_after_assignment"));
        else EXPECT_FALSE(has(o, "unmatched_after_assignment"));
        ASSERT_TRUE(o.target);
        EXPECT_DOUBLE_EQ(o.target_xy.x(), -5.20) << "while unmatched: the agreed centre";
    }
    o = s.step(r11In(320.9, false, 320.81));
    EXPECT_FALSE(o.give_back) << "two plans";
    o = s.step(r11In(325.9, false, 325.81));
    EXPECT_TRUE(o.give_back);
    EXPECT_EQ(o.reason, "consumed");
}

TEST(CoopSteer, ConsumedConfirmOnNoProgressStillApplies)
{
    // the confirm count never holds a lost region for long: a robot standing with no way to it gives it back as
    // no_progress after no_progress_s (60 s), as before the switch (and before the way_progress deadline 417.54 s)
    Steer s(run11Params(1000));
    std::string why;
    double at = 0;
    for (int k = 0; k < 1500; ++k) {
        const double t = 311.81 + 0.2 * k;
        const double plan_t = 310.81 + 5.0 * std::floor((t - 310.81) / 5.0 + 1e-6);
        SteerOutput o = s.step(r11In(t, plan_t < 311.0, plan_t));  // standing, region lost
        if (o.give_back) { why = o.reason; at = t; break; }
    }
    EXPECT_EQ(why, "no_progress");
    EXPECT_NEAR(at, 311.81 + 60.0, 0.3);
}
