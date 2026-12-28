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

// SKID_COOP_IGNORE_EMPTY_OK: the mine's Scout, 930 to 989 s: "ok" (no goal, no path) and "none" by turns, every 1 to 3 s
TEST(NavFeed, EmptyOk)
{
    const std::vector<std::pair<double, bool>> seen{{930.78, false}, {931.52, true}, {932.32, false}, {935.61, true},
        {936.75, false}, {940.07, true}, {941.26, false}, {944.52, true}, {945.67, false}, {948.99, true}, {950.17, false}};
    for (const bool on : {false, true}) {
        NavFeed f;
        f.ignoreEmptyOk(on);
        double longest = 0;
        for (const auto& [t, ok] : seen) {
            f.plannerStatus(t, ok);
            longest = std::max(longest, f.noPathS(t + 1.0));
        }
        if (on) EXPECT_NEAR(f.noPathS(950.78), 20.0, 1e-9);  // from the first "none"
        else EXPECT_LT(longest, 4.0);                        // never the 20 s of "frontier_exhausted"
        f.plannerPath({});                                   // nothing, one point, two at its own place: no path
        f.plannerPath({{1, 2, 3}});
        f.plannerPath({{1, 2, 3}, {1.03, 2, 3}});
        EXPECT_NEAR(f.noPathS(951.0), on ? 951.0 - 930.78 : 951.0 - 950.17, 1e-9);
        f.plannerPath({{0, 0, 0}, {1.2, 0, 0}, {2.4, 0, 0}});   // a path ends it, with and without the switch
        EXPECT_EQ(f.noPathS(960.0), 0.0);
        f.plannerStatus(961.0, true);
        EXPECT_EQ(f.noPathS(970.0), 0.0);
        f.plannerStatus(971.0, false);
        EXPECT_NEAR(f.noPathS(975.0), 4.0, 1e-9);
        f.plannerPath({{5, 5, 2}, {5, 5, 3.5}});             // straight up: a path for the drone
        EXPECT_EQ(f.noPathS(976.0), 0.0);
        f.plannerStatus(977.0, false);
        f.plannerPath({{5, 5, 3.5}, {5, 5, 2}});             // straight down
        EXPECT_EQ(f.noPathS(990.0), 0.0);
    }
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

// ---- SKID_COOP_CONTINUE_REKEY (Params::continue_rekey) -----------------------------------------------------------
// Run 13 Cpx2cg drone (coop_cbba_robot3.jsonl): robot3:4:10 assigned at 360.2 s (centre (19.6, -13.2), agreed gain
// 5215.74 m3), near at 453.8 s, then "continued" as robot3:5:15 (547.9 s), 6:14 (662.9 s), 7:13 (702.9 s), centre
// (20.4, -18.8); the node tracked the cells under robot3:4:10 only, so seen_m3 was -1 from 548 s on and only
// go_to_P:deadline (798.3 s) ended the region. Here the node is modelled by HeldRegion (what coop_node.cpp keeps):
// re-keyed on "continued" with the switch, not without it.
namespace {
Params run13Params(bool rekey)
{
    Params P;  // run 13 (start line of coop_cbba_robot3.jsonl): keep, way_progress, continue_deadline, agreed_region
    P.keep_while_progressing = true;
    P.way_progress = true;
    P.continue_deadline = true;
    P.agreed_region = true;
    P.consumed_confirm_plans = 3;
    P.continue_rekey = rekey;
    return P;
}
// A synthetic hold on the run-13 pattern, t = 0 at the assignment (agreed gain `held_gain`): driving in from 15 m,
// near (<= 10 m of the agreed centre) from 20 s; "continued" under a new key with the centre moved 5.6 m at 100 s and
// 200 s; the re-planned gain number swings by +-300 m3 around a slow fall (a new low, far more than a cell below the
// last, every other 5 s plan: the old rule's progress, as the logged numbers 5400-6500 m3 gave it); the seen part
// of the assignment's cells is seen(t) (0 before the first plan). Returns the steer's events "<event>@<t>" up to
// the first give-back (or `until`), and the seen_m3 fed at every tick into *fed.
std::vector<std::string> rekeyHold(bool rekey, double held_gain, double (*seen)(double), double until,
                                   std::vector<double>* fed = nullptr, SteerOutput* last = nullptr,
                                   double t_meet = std::numeric_limits<double>::infinity())
{
    Params P = run13Params(rekey);
    if (std::isfinite(t_meet)) P.meet_mode = "periodic";  // apart, P 50 m away at 0.5 m/s: go-to-P at t_meet - 160 s
    Steer s(P);
    HeldRegion held;
    std::vector<std::string> ev;
    double cur_seen = -1;  // the node's cur_seen_: computed once per plan from the held cells
    for (int k = 0;; ++k) {
        const double t = 0.2 * k;
        if (t > until) break;
        const int round = t < 100 ? 4 : t < 200 ? 5 : 6;
        const std::string key = "robot3:" + std::to_string(round) + ":10";
        SteerInput in = freeIn(t, 0, 0, key);
        in.region = round == 4 ? Eigen::Vector2d(19.6, -13.2) : Eigen::Vector2d(20.4, -18.8);
        in.pos = t < 20 ? Eigen::Vector2d(19.6, 1.8 - 0.4 * t) : Eigen::Vector2d(18.0, -12.0);  // 15 m -> 7 m
        in.way_m = t < 20 ? 19.7 - 0.6 * t : 8.0;
        in.ahead = in.region;
        in.speed_mps = 0.5;
        const int plan = int(std::floor(t / 5.0));
        in.gain_m3 = 6500 - 2.0 * in.plan_t + (plan % 2 ? -300 : 300);  // re-plans: a new low every other plan
        in.plan_t = 5.0 * plan;
        in.agreed_gain_m3 = round == 4 ? held_gain : 6400;  // the new round's region is bigger (moving frontier)
        if (std::fabs(t - in.plan_t) < 1e-9 && !held.key.empty() && !held.gain_pts.empty())
            cur_seen = seen(t);  // replan(): seenOf(cur_.gain_pts)
        in.seen_m3 = held.seenFor(key, cur_seen);
        if (std::isfinite(t_meet)) {
            in.meet_apart = true;
            in.meet_epoch = 1;
            in.t_meet = t_meet;
            in.meet_way_m = 50;
            in.meet_ahead = {60, 0};
        }
        if (fed) fed->push_back(in.seen_m3);
        const SteerOutput o = s.step(in);
        for (const auto& e : o.events) {
            if (e == "assigned" || e == "changed") {
                held = HeldRegion{key, t, in.way_m, in.gain_m3, 0, {Eigen::Vector3d(19.6, -13.2, 1.0)}};
                cur_seen = -1;
            } else if (e == "continued" && rekey) {
                held.rekey(key);
            }
            ev.push_back(e + "@" + std::to_string(int(std::lround(t))));
        }
        if (o.give_back) {
            if (last) *last = o;
            break;
        }
    }
    return ev;
}
// 400 m3 by 150 s, then less than a coop cell (0.512 m3) more in all
double seenFlatFrom150(double t) { return t < 150 ? 400.0 * t / 150.0 : 400.0 + 0.4 * (1 - std::exp(-(t - 150) / 50)); }
double seenSteady(double t) { return 3.0 * t; }                                            // 15 m3 a plan
double seenToLow(double t) { return std::min(900.0, 8.0 * t); }                            // 1000 - 900 < 300 at 88 s
bool hasEvent(const std::vector<std::string>& ev, const std::string& prefix)
{
    for (const auto& e : ev)
        if (e.rfind(prefix, 0) == 0) return true;
    return false;
}
}  // namespace

TEST(CoopSteer, HeldRegionRekeyKeepsTheAssignmentCells)
{
    HeldRegion h{"robot3:4:10", 360.2, 19.7, 5215.74, 39.4, {Eigen::Vector3d(1, 2, 3), Eigen::Vector3d(4, 5, 6)}};
    EXPECT_EQ(h.seenFor("robot3:4:10", 394.24), 394.24);
    EXPECT_EQ(h.seenFor("robot3:5:15", 394.24), -1.0) << "without re-keying: the old behaviour";
    EXPECT_TRUE(h.rekey("robot3:5:15"));
    EXPECT_EQ(h.key, "robot3:5:15");
    ASSERT_EQ(h.gain_pts.size(), 2u);
    EXPECT_EQ(h.gain_pts[1], Eigen::Vector3d(4, 5, 6));
    EXPECT_EQ(h.t0, 360.2);
    EXPECT_EQ(h.gain_m3, 5215.74);
    EXPECT_EQ(h.seenFor("robot3:5:15", 427.0), 427.0);
    HeldRegion none;
    EXPECT_FALSE(none.rekey("robot3:5:15"));
    EXPECT_EQ(none.seenFor("", 1.0), -1.0);
}

TEST(CoopSteer, ContinueRekeyKeepsSeenKnownAcrossContinuedRounds)
{
    std::vector<double> fed_on, fed_off;
    const auto on = rekeyHold(true, 5215.74, seenSteady, 300, &fed_on);
    const auto off = rekeyHold(false, 5215.74, seenSteady, 300, &fed_off);
    EXPECT_TRUE(hasEvent(on, "continued@100"));
    EXPECT_TRUE(hasEvent(on, "continued@200"));
    EXPECT_FALSE(hasEvent(on, "give_back")) << "the seen part keeps growing: the region is kept";
    // from the first plan after the assignment on, seen_m3 stays >= 0 with the switch (the continued tick itself
    // still carries the old key's value: the re-key happens on that tick's event)
    ASSERT_GT(fed_on.size(), 1400u);
    for (std::size_t k = 26; k < fed_on.size(); ++k)
        if (k != 500 && k != 1000) EXPECT_GE(fed_on[k], 0.0) << "tick " << k;  // 100 s, 200 s: the continued ticks
    EXPECT_LT(fed_off[600], 0.0) << "off: -1 after the first continued (120 s)";
    EXPECT_FALSE(hasEvent(off, "give_back"));
}

TEST(CoopSteer, ContinueRekeyStalledNearIgnoresReplannedGainNumbers)
{
    SteerOutput o;
    const auto ev = rekeyHold(true, 5215.74, seenFlatFrom150, 500, nullptr, &o);
    // seen last grew by a cell at the 150 s plan (400 m3); flat (+0.1 m3 a plan) after: given back after 60 s more,
    // although every plan's gain number swung by 600 m3 to a new low every other plan meanwhile (the old no-progress rule's reset)
    EXPECT_TRUE(hasEvent(ev, "continued@100"));
    EXPECT_FALSE(hasEvent(ev, "give_back:no_progress"));
    ASSERT_TRUE(o.give_back);
    EXPECT_EQ(o.reason, "stalled_near");
    EXPECT_EQ(ev.back(), "give_back:stalled_near@210");
    EXPECT_TRUE(o.avoid);
    EXPECT_NEAR(o.avoid_xy.x(), 20.4, 1e-9) << "the held region's latest agreed centre";
    EXPECT_NEAR(o.avoid_radius_m, Params().match_radius_m, 1e-9) << "at least the same-region radius";
}

TEST(CoopSteer, ContinueRekeyOffKeepsTheOldBehaviourWhenStalled)
{
    // off: seen -1 after "continued", re-planned gain numbers keep the no-progress timer fresh: never given back
    const auto ev = rekeyHold(false, 5215.74, seenFlatFrom150, 500);
    EXPECT_TRUE(hasEvent(ev, "continued@100"));
    EXPECT_TRUE(hasEvent(ev, "continued@200"));
    EXPECT_FALSE(hasEvent(ev, "give_back"));
}

TEST(CoopSteer, ContinueRekeyLowRemainingFiresAfterArrival)
{
    SteerOutput o;
    const auto ev = rekeyHold(true, 1000, seenToLow, 500, nullptr, &o);
    ASSERT_TRUE(o.give_back);
    EXPECT_EQ(o.reason, "low_remaining");
    EXPECT_EQ(ev.back(), "give_back:low_remaining@90");  // 8 x 90 = 720 > 700 at the 90 s plan
    EXPECT_TRUE(o.avoid);
    // off, the same seen: the existing "done" (agreed gain 1000 of the first round) fires at the same plan, no zone
    SteerOutput f;
    const auto ev_off = rekeyHold(false, 1000, seenToLow, 500, nullptr, &f);
    ASSERT_TRUE(f.give_back);
    EXPECT_EQ(f.reason, "done");
    EXPECT_FALSE(f.avoid);
}

TEST(CoopSteer, ContinueRekeyLowRemainingAfterContinuedUsesTheHeldGain)
{
    // the first round's region (1000 m3), continued at 100 s as a 6400 m3 region: with the switch the held gain
    // (1000) decides; seen reaches 720 (rest 280 < 300) after the continued round
    SteerOutput o;
    const auto ev = rekeyHold(true, 1000, [](double t) { return std::min(900.0, 6.0 * t); }, 500, nullptr, &o);
    EXPECT_TRUE(hasEvent(ev, "continued@100"));
    ASSERT_TRUE(o.give_back);
    EXPECT_EQ(ev.back(), "give_back:low_remaining@120");
    // off: seen -1 after continued, and the new round's 6400 m3 would not be "done" anyway
    const auto ev_off = rekeyHold(false, 1000, [](double t) { return std::min(900.0, 6.0 * t); }, 500);
    EXPECT_FALSE(hasEvent(ev_off, "give_back"));
}

TEST(CoopSteer, ContinueRekeyNoGiveBackBeforeArrival)
{
    // never near: neither low_remaining nor stalled_near (the arrival rules decide before arrival)
    Params P = run13Params(true);
    P.way_progress = false;
    Steer s(P);
    for (int k = 0; k <= 500; ++k) {
        const double t = 0.2 * k;
        SteerInput in = freeIn(t, 40, 2000, "robot3:4:10");
        in.pos = {-30, 0};
        in.agreed_gain_m3 = 2000;
        in.seen_m3 = 10.0;
        in.way_m = 40 - 0.1 * t;  // way progress keeps it
        const SteerOutput o = s.step(in);
        ASSERT_FALSE(o.give_back) << o.reason << " at " << t;
    }
}

TEST(CoopSteer, ContinueRekeyCannotFinishBeforeTheMeeting)
{
    // t_meet 600 s: the robot must leave for P at 600 - 50 / 0.5 - 60 = 440 s. Seen grows 3 m3/s (15 m3 a plan):
    // the first full no_progress_s window after the arrival (13 s) ends at 73 s; the rest 5215.74 - 3 x 70 = 5006 m3
    // takes 1669 s at that rate > the 367 s left: given back at once, with the zone
    SteerOutput o;
    const auto ev = rekeyHold(true, 5215.74, seenSteady, 500, nullptr, &o, 600);
    ASSERT_TRUE(o.give_back);
    EXPECT_EQ(o.reason, "cannot_finish");
    EXPECT_EQ(ev.back(), "give_back:cannot_finish@73");
    EXPECT_TRUE(o.avoid);
    // off: the region is held to the go-to-P deadline (no give-back; seen -1 after "continued")
    const auto off = rekeyHold(false, 5215.74, seenSteady, 500, nullptr, nullptr, 600);
    EXPECT_FALSE(hasEvent(off, "give_back"));
    EXPECT_TRUE(hasEvent(off, "go_to_P:deadline@440"));
}

TEST(CoopSteer, ContinueRekeyCannotFinishKeepsARegionThatFitsTheTimeLeft)
{
    // 1000 m3 seen at 8 m3/s: the rest (1000 - 8 t) always fits the time left to 440 s; low_remaining ends it at
    // 90 s as without a meeting
    SteerOutput o;
    const auto ev = rekeyHold(true, 1000, seenToLow, 500, nullptr, &o, 600);
    ASSERT_TRUE(o.give_back);
    EXPECT_EQ(o.reason, "low_remaining");
    EXPECT_EQ(ev.back(), "give_back:low_remaining@90");
}

TEST(CoopSteer, ContinueRekeyCannotFinishNeedsAMeeting)
{
    // no meeting: no deadline, no cannot_finish (the steady hold of ContinueRekeyKeepsSeenKnownAcrossContinuedRounds)
    const auto ev = rekeyHold(true, 5215.74, seenSteady, 300);
    EXPECT_FALSE(hasEvent(ev, "give_back"));
}

// ---- release on arrival (SKID_COOP_RELEASE_ON_ARRIVAL) -------------------------------------------------------------

namespace {
Params releaseParams(double timer_s = 0)
{
    Params P;
    P.release_on_arrival = true;
    P.free_explore_s = timer_s;
    return P;
}
int countPrefix(const SteerOutput& o, const std::string& p)
{
    int n = 0;
    for (const auto& e : o.events) n += e.rfind(p, 0) == 0;
    return n;
}
// drives to the region (way 40 -> 8 m), returns the step that arrived; the map grows by `grow` cells per second after
struct Released
{
    Steer s;
    SteerOutput arrive;
    std::size_t cells = 1000;
    explicit Released(double timer_s = 0) : s(releaseParams(timer_s))
    {
        SteerOutput o = s.step(in(0, 40));
        EXPECT_TRUE(has(o, "assigned"));
        EXPECT_TRUE(has(o, "phase:assigned_travel:assigned"));
        EXPECT_TRUE(o.target);
        s.step(in(5, 20));
        arrive = s.step(in(10, 8));
    }
    SteerInput in(double now, double way, const std::string& key = "robot1:1:0") const
    {
        SteerInput i = freeIn(now, way, 2000, key);
        i.map_cells = cells;
        return i;
    }
};
}  // namespace

TEST(CoopSteerRelease, ArrivalReleasesTheTargetWithoutARound)
{
    Released R;
    EXPECT_TRUE(has(R.arrive, "near"));
    EXPECT_TRUE(has(R.arrive, "phase:free_explore:arrival"));
    EXPECT_TRUE(R.arrive.release);
    EXPECT_FALSE(R.arrive.target) << "the steering target is cleared";
    EXPECT_FALSE(R.arrive.assigned_rule) << "new space is not tied to the old region";
    EXPECT_FALSE(R.arrive.give_back) << "no round at arrival";
    EXPECT_FALSE(R.arrive.auction) << "no re-auction right at arrival";
    EXPECT_TRUE(R.s.key().empty()) << "the held region is dropped";
    EXPECT_EQ(R.s.phase(), Steer::Phase::kFreeExplore);
    // the agreement still names the old region (and the robot walks 30 m off): nothing steers it back
    for (double t = 11; t < 60; t += 1) {
        ++R.cells;
        SteerOutput o = R.s.step(R.in(t, 30));
        EXPECT_FALSE(o.target || o.assigned_rule || o.give_back || o.auction || o.release) << t;
        EXPECT_TRUE(o.events.empty()) << t;
    }
}

TEST(CoopSteerRelease, OffHoldsTheRegionAsBefore)
{
    Steer s;  // option off
    s.step(freeIn(0, 40));
    SteerOutput o = s.step(freeIn(10, 8));
    EXPECT_TRUE(has(o, "near"));
    EXPECT_FALSE(o.release);
    EXPECT_TRUE(o.assigned_rule);
    EXPECT_EQ(s.key(), "robot1:1:0");
    EXPECT_EQ(countPrefix(o, "phase:"), 0);
    EXPECT_EQ(s.phase(), Steer::Phase::kNone);
}

TEST(CoopSteerRelease, TimerFiresOnceAndTheNewRoundIsTheNextAssignment)
{
    Released R(120);
    int auctions = 0;
    double fired = -1;
    for (double t = 11; t < 400; t += 1) {
        ++R.cells;  // the map keeps growing: no stall
        SteerOutput o = R.s.step(R.in(t, 30));
        if (o.auction) {
            ++auctions;
            fired = t;
            EXPECT_EQ(o.auction_reason, "timer");
            EXPECT_TRUE(has(o, "phase:auction_pending:timer"));
        }
        EXPECT_FALSE(o.target) << "the old round's key never steers again";
    }
    EXPECT_EQ(auctions, 1) << "one auction per event, also while the round has not answered";
    EXPECT_NEAR(fired, 10 + 120, 1.0);
    EXPECT_EQ(R.s.phase(), Steer::Phase::kAuctionPending);
    // the new round's key: a new assignment, driven to
    SteerOutput o = R.s.step(R.in(400, 35, "robot1:2:0"));
    EXPECT_TRUE(has(o, "assigned"));
    EXPECT_TRUE(has(o, "phase:assigned_travel:assigned"));
    EXPECT_TRUE(o.target);
}

TEST(CoopSteerRelease, FusionSchedulesExactlyOneAuctionAndAddsNoRound)
{
    Released R;
    SteerInput in = R.in(30, 30);
    in.fusion = true;  // the node already started the fusion's round
    SteerOutput o = R.s.step(in);
    EXPECT_TRUE(has(o, "phase:auction_pending:fusion"));
    EXPECT_FALSE(o.auction) << "no second round beside the fusion's";
    int extra = 0;
    for (double t = 31; t < 300; t += 1) {
        SteerOutput q = R.s.step(R.in(t, 30));  // still the old key
        extra += q.auction || q.give_back;
        EXPECT_FALSE(q.target);
    }
    EXPECT_EQ(extra, 0);
    EXPECT_TRUE(has(R.s.step(R.in(300, 25, "robot1:2:3")), "assigned"));
}

TEST(CoopSteerRelease, StallAndFrontierExhaustionEachAskOnce)
{
    {
        Released R;  // the map does not grow
        int n = 0;
        double fired = -1;
        for (double t = 11; t < 110; t += 1) {
            SteerOutput o = R.s.step(R.in(t, 30));
            if (o.auction) { ++n; fired = t; EXPECT_EQ(o.auction_reason, "stall"); }
        }
        EXPECT_EQ(n, 1);
        EXPECT_NEAR(fired, 10 + Params().no_progress_s, 1.0);
    }
    {
        Released R;
        int n = 0;
        double fired = -1;
        for (double t = 11; t < 110; t += 1) {
            ++R.cells;
            SteerInput in = R.in(t, 30);
            in.no_path_s = 500;  // no path since long before the arrival: counted from the arrival only
            SteerOutput o = R.s.step(in);
            if (o.auction) { ++n; fired = t; EXPECT_EQ(o.auction_reason, "frontier_exhausted"); }
        }
        EXPECT_EQ(n, 1);
        EXPECT_NEAR(fired, 10 + Params().free_exhausted_s, 1.0) << "not right at arrival";
    }
}

TEST(CoopSteerRelease, NeverArrivingKeepsTheStallExitOfAssignedTravel)
{
    Steer s(releaseParams());
    s.step(freeIn(0, 40));
    SteerOutput o;
    double t = 1;
    for (; t < 200 && !o.give_back; t += 1) o = s.step(freeIn(t, 40));  // the way never shrinks
    EXPECT_TRUE(o.give_back);
    EXPECT_EQ(o.reason, "no_progress");
    EXPECT_TRUE(has(o, "phase:auction_pending:no_progress"));
    EXPECT_FALSE(o.auction) << "the give-back is the one auction";
    EXPECT_FALSE(o.release);
}

TEST(CoopSteerRelease, NoFixedSecondMeetingIsCreated)
{
    // meetings off (as after the first fusion): no go-to-P, no gather, the owner is never the meeting
    Released R;
    for (double t = 11; t < 500; t += 1) {
        ++R.cells;
        SteerOutput o = R.s.step(R.in(t, 30, t < 200 ? "robot1:1:0" : "robot1:2:0"));
        EXPECT_NE(o.owner, SteerOutput::Owner::kMeet) << t;
        EXPECT_EQ(countPrefix(o, "go_to_P"), 0) << t;
        EXPECT_FALSE(has(o, "gather")) << t;
    }
    EXPECT_FALSE(R.s.goingToP());
}

TEST(CoopSteerRelease, NoAuctionWithoutAnEventTheTimerIsOffByDefault)
{
    Released R;  // free_explore_s = 0
    EXPECT_EQ(Params().free_explore_s, 0.0);
    for (double t = 11; t < 700; t += 1) {
        ++R.cells;  // exploring: the map grows, the planner has paths
        SteerOutput o = R.s.step(R.in(t, 30));
        EXPECT_FALSE(o.auction || o.give_back || o.target) << t;
    }
    EXPECT_EQ(R.s.phase(), Steer::Phase::kFreeExplore);
}

TEST(CoopFusionAuction, OneAuctionAfterThePoseUpdateAndAFreshMap)
{
    FusionAuction g(30);
    EXPECT_EQ(g.poll(0), "");
    g.fusion(100, "T0", 5);
    g.teamMap(6);                       // a teammate map from before the pose update does not count
    EXPECT_EQ(g.poll(101), "");
    g.poseToken("T0");                  // the same transforms: no update yet
    EXPECT_EQ(g.poll(102), "");
    g.poseToken("T1");                  // the pose graph moved
    EXPECT_EQ(g.poll(103), "") << "still the old teammate map";
    g.teamMap(7);
    EXPECT_EQ(g.poll(104), "map_ready");
    EXPECT_EQ(g.poll(105), "") << "exactly one auction per meeting";
    g.teamMap(8);
    g.poseToken("T2");
    EXPECT_EQ(g.poll(200), "");
    EXPECT_FALSE(g.pending());
}

TEST(CoopFusionAuction, TheBoundedWaitExpiresOnceAndCleanly)
{
    FusionAuction g(30);
    g.fusion(100, "T0", 5);
    for (double t = 100; t < 130; t += 1) EXPECT_EQ(g.poll(t), "") << t;  // nothing arrives (a lost message)
    EXPECT_EQ(g.poll(130), "timeout");
    EXPECT_EQ(g.poll(131), "");
    g.fusion(300, "T0", 5);             // the next meeting starts a new wait
    g.poseToken("T3");
    g.teamMap(6);
    EXPECT_EQ(g.poll(301), "map_ready");
}

TEST(CoopSteerRelease, AuctionMinGapHoldsStallButNotAMeeting)
{
    Params P = releaseParams();
    P.auction_min_gap_s = 60;
    {
        Released R;
        R.s = Steer(P);
        R.s.step(R.in(0, 40));
        R.s.step(R.in(10, 8));  // arrival
        int n = 0;
        double fired = -1;
        for (double t = 11; t < 200; t += 1) {
            SteerInput i = R.in(t, 30);
            i.since_round_s = t - 100;  // the team's last round was at 100 s
            if (t < 100) i.since_round_s = t + 1000;
            if (t < 100) i.map_cells = 1000 + std::size_t(t);  // growing until then: no stall before the round
            SteerOutput o = R.s.step(i);
            if (o.auction) { ++n; fired = t; EXPECT_EQ(o.auction_reason, "stall"); }
        }
        EXPECT_EQ(n, 1);
        EXPECT_NEAR(fired, 160, 1.0);  // stalled since 99 s (due at 159 s), held until 60 s after the round
    }
    {
        Released R;
        R.s = Steer(P);
        R.s.step(R.in(0, 40));
        R.s.step(R.in(10, 8));
        SteerInput i = R.in(12, 30);
        i.since_round_s = 1;
        i.fusion = true;  // the node holds a meeting's round itself; once it starts, the steer follows
        SteerOutput o = R.s.step(i);
        EXPECT_TRUE(has(o, "phase:auction_pending:fusion"));
    }
}


// ---- SKID_COOP_GIVEBACK_ZONE, SKID_COOP_CONSUMED_SEEN --------------------------------------------------------------

TEST(CoopGivebackZone, NotReachedInTimeGivesAZoneOnlyWithTheSwitch)
{
    for (bool on : {false, true})
        for (bool way : {true, false}) {  // past_predicted_arrival | no_progress
            Params P = releaseParams();
            P.way_progress = way;
            P.giveback_zone = on;
            Released R;
            R.s = Steer(P);
            R.s.step(R.in(0, 40));
            SteerOutput o;
            double t = 1;
            for (; t < 1000 && !o.give_back; t += 1) {
                // way_progress: the way keeps changing (progress), but the robot never arrives
                o = R.s.step(R.in(t, way ? 40 - std::fmod(t, 25) : 40));
            }
            ASSERT_TRUE(o.give_back);
            EXPECT_EQ(o.reason, way ? "past_predicted_arrival" : "no_progress");
            EXPECT_EQ(o.avoid, on);
            if (on) EXPECT_GE(o.avoid_radius_m, P.match_radius_m);
        }
}

TEST(CoopGivebackZone, WithoutARegionLeftTheRobotExploresFreelyAndAsksAgain)
{
    for (bool on : {false, true}) {
        Params P = releaseParams();
        P.giveback_zone = on;
        Released R;
        R.s = Steer(P);
        R.s.step(R.in(0, 40));
        double t = 1;
        SteerOutput o;
        for (; t < 400 && !o.give_back; t += 1) o = R.s.step(R.in(t, 40));
        ASSERT_TRUE(o.give_back);
        const double t_give = t - 1;
        bool free_seen = false;
        double free_at = -1, asked = -1;
        for (; t < t_give + 200 && asked < 0; t += 1) {
            SteerInput i = R.in(t, 40);
            i.assigned = false;  // every region of this robot lies in its zones
            i.key.clear();
            i.since_round_s = t - t_give;
            o = R.s.step(i);
            EXPECT_FALSE(o.target) << "no steering target: the planner explores by itself";
            EXPECT_FALSE(o.owner == SteerOutput::Owner::kRendezvous);
            if (has(o, "phase:free_explore:no_region")) { free_seen = true; free_at = t; }
            if (o.auction) asked = t;
        }
        EXPECT_EQ(free_seen, on);
        if (on) {
            EXPECT_NEAR(free_at - t_give, 2 * P.start_after_s, 1.5);
            EXPECT_NEAR(asked - free_at, P.no_progress_s, 1.5) << "its map did not grow: the next auction";
        } else EXPECT_LT(asked, 0);
    }
}

TEST(CoopConsumedSeen, ARegionOfWhichNothingWasSeenIsKept)
{
    for (bool on : {false, true})
        for (double seen : {0.0, 500.0}) {
            Params P = releaseParams();
            P.agreed_region = true;
            P.consumed_confirm_plans = 3;
            P.consumed_seen = on;
            Released R;
            R.s = Steer(P);
            SteerInput i = R.in(0, 40);
            i.agreed_gain_m3 = 7948;
            i.seen_m3 = 0;
            i.region = {40, 0};
            i.plan_t = -1;
            R.s.step(i);
            SteerOutput last;
            bool consumed = false;
            for (double t = 1; t <= 13; t += 1) {  // a plan every 4 s without a region within 15 m of the centre
                SteerInput k = i;
                k.now = t;
                k.matched = t < 4;
                k.way_m = k.matched ? 40 : std::numeric_limits<double>::infinity();
                k.plan_t = 4 * std::floor(t / 4);
                k.seen_m3 = seen;
                last = R.s.step(k);
                consumed = consumed || last.reason == "consumed";
                if (consumed) break;
            }
            EXPECT_EQ(consumed, !(on && seen <= 0)) << "on " << on << " seen " << seen;
            if (!consumed) {
                EXPECT_TRUE(last.target);
                EXPECT_LT((last.target_xy - i.region).norm(), 1e-9) << "steered to the agreed centre";
            }
        }
}

// no_motion_giveback (Params, SKID_COOP_NO_MOTION_GIVEBACK). Mine, Scout: from 772 s on it stands 29 m from
// its region (centre 16.4, 2.0); its planned way is re-planned to 23.3 (770 s), 20.66 (795), 23.53 (805), 25.06 (810),
// 23.86 (815) and 25.39 m (830); each fall starts no_progress's 60 s again, the region goes back at 868.4 s (deadline).
namespace {
double way108(double t)
{
    return t < 760 ? 26.53 : t < 765 ? 24.76 : t < 770 ? 23.23 : t < 775 ? 23.3 : t < 795 ? 23.53 : t < 805 ? 20.66
           : t < 810 ? 23.53 : t < 815 ? 25.06 : t < 830 ? 23.86 : 25.39;
}
SteerInput still108(double t, Eigen::Vector2d pos = {45.35, -1.56})
{
    SteerInput in = freeIn(t, way108(t), 1557, "robot3:5:6");
    in.region = {16.4, 2.0};
    in.pos = pos;
    in.speed_mps = 0.4;
    return in;
}
}  // namespace

TEST(CoopSteer, NoMotionOffAPlannedWayThatFallsKeepsTheStandingRobot)
{
    Params P;
    P.way_progress = true;
    Steer s(P);
    std::string why;
    for (double t = 755; t < 874 && why.empty(); t += 1) {
        const SteerOutput o = s.step(still108(t));
        if (o.give_back) why = o.reason + "@" + std::to_string(int(t));
    }
    EXPECT_EQ(why, "");   // 119 s standing: neither no_progress nor the deadline
}

TEST(CoopSteer, NoMotionOnGivesBackSixtySecondsAfterTheLastMove)
{
    Params P;
    P.way_progress = P.no_motion_giveback = P.giveback_zone = true;
    Steer s(P);
    std::string why;
    SteerOutput o;
    for (double t = 755; t < 900 && why.empty(); t += 1) {
        o = s.step(still108(t, t < 772 ? Eigen::Vector2d(48.0 - 0.15 * (t - 755), -1.56) : Eigen::Vector2d(45.35, -1.56)));
        if (o.give_back) why = o.reason + "@" + std::to_string(int(t));
    }
    // it leaves the place it was at last (1 m) at 769 s; 60 s later the region goes back
    EXPECT_EQ(why, "no_motion@830");
    EXPECT_TRUE(o.avoid);
}

TEST(CoopSteer, NoMotionIsNotJudgedForASlowRobotNorNearTheRegion)
{
    Params P;
    P.way_progress = P.no_motion_giveback = true;
    Steer s(P);
    for (double t = 755; t < 1000; t += 1)   // 2 cm/s: 1.2 m in 60 s
        ASSERT_NE(s.step([&] { SteerInput in = still108(t, {45.35 - 0.02 * (t - 755), -1.56}); in.way_m = 40 - 0.02 * (t - 755); return in; }()).reason, "no_motion");
    Steer near(P);
    for (double t = 700; t < 900; t += 1) {   // at its region it maps: standing there is the other rules' business
        SteerInput in = still108(t, {16.4, 2.0});
        in.way_m = 0.5;
        ASSERT_NE(near.step(in).reason, "no_motion");
    }
}

// SKID_AERIAL_ESCAPE_BY_TIME: "stuck" gives the region back once, asks for nothing, and ends in free exploration
TEST(CoopSteer, StuckGivesTheRegionBackOnceAndAsksForNothing)
{
    Params P;
    P.way_progress = P.no_motion_giveback = P.giveback_zone = P.release_on_arrival = true;
    Steer s(P);
    int gives = 0, auctions = 0;
    for (double t = 755; t < 1300; t += 1) {
        SteerInput in = still108(t);
        in.stuck = t >= 760 && t < 1200;
        if (t > 761) in.assigned = false;    // the node's round without this robot's bids
        const SteerOutput o = s.step(in);
        if (o.give_back) { ++gives; EXPECT_EQ(o.reason, "stuck"); EXPECT_FALSE(o.avoid); EXPECT_EQ(t, 760); }
        if (o.auction) ++auctions;
        if (in.stuck) { EXPECT_FALSE(o.target); EXPECT_TRUE(s.key().empty()); EXPECT_EQ(auctions, 0); }
        if (t == 1200) EXPECT_EQ(s.phase(), Steer::Phase::kFreeExplore);
    }
    EXPECT_EQ(gives, 1);
    EXPECT_EQ(auctions, 1);   // 60 s of free exploration without a new map cell, counted from the end of "stuck"
}
TEST(CoopSteer, StuckBeforeTheFirstAuctionOnlyWaits)
{
    Params P;
    P.release_on_arrival = true;
    Steer s(P);
    for (double t = 0; t < 100; t += 1) {
        SteerInput in = still108(t);
        in.assigned = false;
        in.key.clear();
        in.stuck = t < 50;
        const SteerOutput o = s.step(in);
        EXPECT_FALSE(o.give_back || o.auction || o.target);
        EXPECT_EQ(s.phase(), Steer::Phase::kNone);
    }
}

// no_route_giveback (Params, SKID_ROUTE_RECHECK): the planner's word that no way to the region is left.
namespace {
std::string noRoute(Params P, double word, double no_path_from, double move_mps, bool at_region, double* when)
{
    P.way_progress = P.giveback_zone = true;
    Steer s(P);
    for (double t = 755; t < 850; t += 1) {
        SteerInput in = still108(t, {45.35 - move_mps * (t - 755), -1.56});
        if (at_region) { in.pos = in.region; in.way_m = 0.5; }
        if (t >= word) in.no_route_t = word;
        if (t >= no_path_from) in.no_path_s = t - no_path_from;
        const SteerOutput o = s.step(in);
        if (!o.give_back) continue;
        *when = t;
        return o.reason + (o.avoid && (o.avoid_xy - in.region).norm() < 1e-9 && o.avoid_radius_m >= P.match_radius_m ? "+zone" : "");
    }
    return "";
}
}  // namespace

TEST(CoopSteer, NoRouteWordGivesTheRegionBackAtOnceWithItsZone)
{
    Params P;
    double at = 0;
    EXPECT_EQ(noRoute(P, 775, 1e9, 0, false, &at), "");   // off: the word is not heard
    P.no_route_giveback = true;
    EXPECT_EQ(noRoute(P, 1e9, 1e9, 0, false, &at), "");   // on, but the planner has a way
    EXPECT_EQ(noRoute(P, 775, 1e9, 0, false, &at), "no_route+zone");
    EXPECT_DOUBLE_EQ(at, 775);
}

TEST(CoopSteer, NoRouteWordFromBeforeTheAssignmentOrAtTheRegionDoesNotCount)
{
    Params P;
    P.no_route_giveback = true;
    double at = 0;
    EXPECT_EQ(noRoute(P, 750, 1e9, 0, false, &at), "");
    EXPECT_NE(noRoute(P, 775, 1e9, 0, true, &at).substr(0, 8), "no_route");
}

TEST(CoopSteer, NoPathGivesBackOnlyARobotThatStands)
{
    Params P;
    P.no_route_giveback = true;
    double at = 0;
    EXPECT_EQ(noRoute(P, 1e9, 775, 0, false, &at), "no_route+zone");
    EXPECT_DOUBLE_EQ(at, 786);                            // 10 s without any path
    EXPECT_EQ(noRoute(P, 1e9, 775, 0.2, false, &at), ""); // it drives on
}

// HERCULES town, Husky: its planner is in homing for good, the robot does not move and its planned way does not
// fall. no_progress gives the region back after 60.2 s (1575.6 -> 1635.8 s) already; no_motion changes the name of the
// reason, not the time, and cannot get such a planner to drive.
TEST(CoopSteer, NoMotionDoesNotActEarlierWhereNoProgressAlreadyDoes)
{
    for (const bool on : {false, true}) {
        Params P;
        P.way_progress = true;
        P.no_motion_giveback = on;
        Steer s(P);
        double at = -1;
        for (double t = 1575.6; t < 1700 && at < 0; t += 1) {
            SteerInput in = freeIn(t, t < 1580 ? 25.73 : 37.2, 1905, "robot1:2:13");
            in.region = {121.2, 166.0};
            in.pos = {83.1, 168.33};
            in.speed_mps = 0.48;
            if (s.step(in).give_back) at = t;
        }
        EXPECT_NEAR(at, 1636.6, 1.01) << on;
    }
}
