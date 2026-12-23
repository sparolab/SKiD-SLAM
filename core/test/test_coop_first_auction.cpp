// SKID_COOP_FIRST_AUCTION_WHOLE_TEAM (skid_coop/first_auction.hpp): the gate alone, then the gathering as coop_node runs
// it -- the coordinator's fusion events, the gate, FusionAuction, the 60 s gap and the real CBBA agents -- for teams of
// three and four whose robots join one after another.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "coop_synthetic.hpp"
#include "skid_coop/first_auction.hpp"
#include "skid_coop/meeting_coordinator.hpp"
#include "skid_slam/coop/steer.hpp"

using namespace skid_slam::coop;
using skid_coop::FirstAuctionGate;
using Frames = std::map<std::string, Eigen::Matrix4d>;

namespace {

const Eigen::Matrix4d I4 = Eigen::Matrix4d::Identity();

// ---- the gate
TEST(FirstAuctionGate, OffSaysYesToEverything)
{
    for (FirstAuctionGate g : {FirstAuctionGate(), FirstAuctionGate(false, {"robot1", "robot2", "robot3"})}) {
        EXPECT_TRUE(g.ask("robot1", Frames{}));     // nobody aligned, no frame: as before
        EXPECT_TRUE(g.keep("robot1", Frames{}));
        EXPECT_FALSE(g.due("robot1", Frames{}));
        EXPECT_FALSE(g.held());
    }
}

TEST(FirstAuctionGate, WholeIsTheAlignedSetAndAFrameOfEveryTeammate)
{
    FirstAuctionGate g(true, {"robot1", "robot2", "robot3"});
    Frames f{{"robot2", I4}, {"robot3", I4}};
    EXPECT_FALSE(g.ask("robot1", f)) << "frames alone: the merge says nothing yet";
    g.aligned({"robot1", "robot2"});
    EXPECT_FALSE(g.due("robot1", f)) << "an old frame of robot3 is not a connection";
    EXPECT_EQ(g.missing("robot1", f), std::set<std::string>{"robot3"});
    g.aligned({"robot1", "robot2", "robot3"});
    EXPECT_FALSE(g.due("robot1", Frames{{"robot2", I4}})) << "aligned, robot3's frame has not come";
    EXPECT_TRUE(g.due("robot1", f));
    EXPECT_FALSE(g.due("robot1", f)) << "once";
}

TEST(FirstAuctionGate, ATeammateThatGoesBeforeTheRoundHoldsItAgainAndAfterItNoMore)
{
    FirstAuctionGate g(true, {"robot1", "robot2", "robot3"});
    const Frames f{{"robot2", I4}, {"robot3", I4}};
    g.aligned({"robot1", "robot2", "robot3"});
    EXPECT_TRUE(g.ask("robot1", f));
    g.aligned({"robot1", "robot2"});                 // robot3 is gone while the auction is pending
    EXPECT_FALSE(g.keep("robot1", f));
    EXPECT_FALSE(g.due("robot1", f));
    g.aligned({"robot1", "robot2", "robot3"});       // and back
    EXPECT_TRUE(g.due("robot1", f));
    EXPECT_TRUE(g.keep("robot1", f));
    g.begun();
    g.aligned({"robot1", "robot2"});                 // after the first auction: as without the option
    EXPECT_TRUE(g.ask("robot1", f));
    EXPECT_TRUE(g.keep("robot1", f));
    EXPECT_FALSE(g.held());
}

// ---- the gathering
// coop_node's order in one robot: merge state -> coordinator and gate; tick -> events, due, the pending auction, poll.
struct Robot
{
    std::string name;
    std::vector<std::string> mates;
    Params P;
    skid_coop::MeetingCoordinator coordinator;
    FirstAuctionGate gate;
    FusionAuction fusion{30.0};
    std::unique_ptr<Agent> agent;
    Frames frames;
    bool pending = false, cbba = false;
    std::string mate, token;
    std::uint64_t serial = 0;
    std::vector<std::pair<double, std::uint32_t>> started;   // rounds this robot started
    std::vector<std::pair<double, std::uint32_t>> entered;   // rounds it was in
    std::vector<std::string> log;

    bool allowed()
    {
        if (gate.keep(name, frames)) return true;
        pending = false;
        log.push_back("held");
        return false;
    }
    void merge(double now, const std::vector<std::string>& aligned, const std::string& tok)
    {
        token = tok;
        gate.aligned(aligned);
        fusion.poseToken(token);
        coordinator.mapState(aligned.size() - 1, aligned, token, Eigen::Vector3d::Zero(), now);
    }
    void hear(double now, const AuctionMsg& a)
    {
        if (pending && a.sender == mate && a.round > agent->round() && allowed()) {
            gate.begun();
            pending = false;
            fusion.cancel();
            cbba = true;
            agent->setTeam(now, frames, false);
            agent->join(a, now);
        } else if (cbba) agent->receive(a, now);
    }
    std::optional<AuctionMsg> tick(double now)
    {
        if (cbba && !frames.empty()) agent->setTeam(now, frames);
        for (const auto& e : coordinator.takeEvents())
            if (e.name == "fusion_complete") {
                pending = gate.ask(name, frames);
                if (!pending) log.push_back("held");
                mate = e.mate;
                fusion.fusion(now, token, serial);
                cbba = false;
            }
        if (gate.due(name, frames)) { pending = true; log.push_back("open"); }
        if (pending && now - agent->roundStart() >= P.auction_min_gap_s && allowed()) {
            if (!fusion.poll(now).empty()) {
                gate.begun();
                pending = false;
                cbba = true;
                agent->setTeam(now, frames, !P.free_local);
                agent->trigger(now, "fusion_complete");
                started.push_back({now, agent->round()});
            }
        }
        if (!cbba) return std::nullopt;
        if (entered.empty() || entered.back().second != agent->round()) entered.push_back({now, agent->round()});
        return agent->poll(now);
    }
};

struct Team
{
    std::vector<Robot> r;
    std::map<double, std::vector<std::vector<int>>> joins;   // time -> the connected groups from then on
    double now = 0;
    int revision = 0, step = 0;

    Team(int n, bool option, std::map<double, std::vector<std::vector<int>>> j) : r(n), joins(std::move(j))
    {
        const synth::World W = synth::grid(12, 3, n);
        for (int i = 0; i < n; ++i) {
            Robot& x = r[i];
            x.name = synth::name(i);
            std::set<std::string> team;
            for (int k = 0; k < n; ++k) {
                team.insert(synth::name(k));
                if (k != i) x.mates.push_back(synth::name(k));
            }
            x.P.release_on_arrival = x.P.free_local = x.P.keep_target = true;
            x.P.auction_min_gap_s = 60;
            x.coordinator = skid_coop::MeetingCoordinator(x.name);
            x.coordinator.setMateProximity(30);
            x.gate = FirstAuctionGate(option, team);
            x.agent = synth::agent(W, i, x.P);
        }
    }
    // every 0.2 s; the merge publishes its state again with new poses every second, the teammates' maps every 2 s
    void run(double until)
    {
        for (; now < until; now = ++step / 5.0) {   // 0.2 s steps without adding up rounding (200 s is 200.0)
            const bool second = std::fmod(now + 1e-6, 1.0) < 0.2, map = std::fmod(now + 1e-6, 2.0) < 0.2;
            const std::vector<std::vector<int>>* groups = nullptr;
            for (const auto& kv : joins)
                if (kv.first <= now + 1e-6) groups = &kv.second;
            if (second) ++revision;
            for (auto& x : r) {
                std::vector<std::string> aligned;
                if (groups)
                    for (const auto& g : *groups) {
                        std::vector<std::string> names;
                        for (int i : g) names.push_back(synth::name(i));
                        if (std::count(names.begin(), names.end(), x.name)) aligned = names;
                    }
                if (second && !aligned.empty()) x.merge(now, aligned, std::to_string(revision));
                if (second)
                    for (const auto& a : aligned)
                        if (a != x.name) x.frames[a] = I4;       // never taken away: as coop_node keeps them
                if (map && aligned.size() > 1) x.fusion.teamMap(++x.serial);
            }
            for (auto& x : r)
                if (auto m = x.tick(now))
                    for (auto& y : r)
                        if (&y != &x) y.hear(now, *m);
        }
    }
    std::set<std::uint32_t> rounds() const
    {
        std::set<std::uint32_t> s;
        for (const auto& x : r)
            for (const auto& e : x.entered) s.insert(e.second);
        return s;
    }
    double first(int i) const { return r[i].entered.empty() ? -1 : r[i].entered.front().first; }
};

// robots 0-1 join at 100 s, robot 2 at 130 s
const std::map<double, std::vector<std::vector<int>>> kThree{{100, {{0, 1}}}, {130, {{0, 1, 2}}}};
// ... and robot 3 at 150 s
const std::map<double, std::vector<std::vector<int>>> kFour{{100, {{0, 1}}}, {130, {{0, 1, 2}}}, {150, {{0, 1, 2, 3}}}};

TEST(FirstAuctionTeam, ThreeRobotsByDefaultAuctionAtTheFirstJoinAndWaitForTheGap)
{
    Team t(3, false, kThree);
    t.run(200);
    // the behaviour before: two robots hold a round right after their join, the whole team's waits 60 s from it
    EXPECT_LT(t.first(0), 105);
    EXPECT_LT(t.first(1), 105);
    EXPECT_GE(t.rounds().size(), 2u);
    ASSERT_GE(t.r[0].entered.size(), 2u);
    EXPECT_GE(t.r[0].entered[1].first, t.first(0) + 59.9);
    for (const auto& x : t.r) EXPECT_TRUE(x.log.empty()) << x.name;
}

TEST(FirstAuctionTeam, ThreeRobotsWithTheOptionAuctionOnceWhenTheLastJoins)
{
    Team t(3, true, kThree);
    t.run(200);
    EXPECT_EQ(t.rounds(), std::set<std::uint32_t>{1});
    for (int i = 0; i < 3; ++i) {
        EXPECT_GE(t.first(i), 130) << i;
        EXPECT_LE(t.first(i), 135) << i << ": no 60 s after a suppressed partial auction";
    }
}

TEST(FirstAuctionTeam, FourRobotsAuctionOnceWhenTheLastJoins)
{
    Team t(4, true, kFour);
    t.run(300);
    EXPECT_EQ(t.rounds(), std::set<std::uint32_t>{1}) << "one round number: one auction";
    for (int i = 0; i < 4; ++i) {
        EXPECT_GE(t.first(i), 150) << i;
        EXPECT_LE(t.first(i), 155) << i;
        EXPECT_EQ(t.r[i].agent->round(), 1u);
        EXPECT_LE(t.r[i].started.size(), 1u);
    }
}

TEST(FirstAuctionTeam, TwoPairsThatMeetHoldNoAuctionBeforeTheyAreOneTeam)
{
    Team t(4, true, {{100, {{0, 1}, {2, 3}}}, {180, {{0, 1, 2, 3}}}});
    t.run(179.9);
    EXPECT_TRUE(t.rounds().empty());
    t.run(260);
    EXPECT_EQ(t.rounds(), std::set<std::uint32_t>{1});
    for (int i = 0; i < 4; ++i) EXPECT_LE(t.first(i), 185) << i;
}

TEST(FirstAuctionTeam, ATeamThatNeverCompletesHoldsNoAuction)
{
    Team t(4, true, kThree);
    t.run(400);
    EXPECT_TRUE(t.rounds().empty());
}

TEST(FirstAuctionTeam, ATeammateGoneBeforeTheAuctionIsWaitedForAgain)
{
    // the fourth is in the merge at 150 s for one state only, out until 200 s, then back
    Team t(4, true, {{100, {{0, 1, 2}}}, {150, {{0, 1, 2, 3}}}, {151, {{0, 1, 2}, {3}}}, {200, {{0, 1, 2, 3}}}});
    t.run(199.9);
    EXPECT_TRUE(t.rounds().empty());
    t.run(280);
    EXPECT_EQ(t.rounds(), std::set<std::uint32_t>{1});
    for (int i = 0; i < 4; ++i) {
        EXPECT_GE(t.first(i), 200) << i;
        EXPECT_LE(t.first(i), 205) << i;
    }
}

TEST(FirstAuctionTeam, AfterTheFirstAuctionTheOptionChangesNothing)
{
    // the same team, whole at 100 s; the fourth goes at 170 s and returns at 180 s: with and without the option alike
    const std::map<double, std::vector<std::vector<int>>> j{{100, {{0, 1, 2, 3}}}, {170, {{0, 1, 2}, {3}}}, {180, {{0, 1, 2, 3}}}};
    Team on(4, true, j), off(4, false, j);
    on.run(300);
    off.run(300);
    for (int i = 0; i < 4; ++i) EXPECT_EQ(on.r[i].entered, off.r[i].entered) << i;
}

}  // namespace
