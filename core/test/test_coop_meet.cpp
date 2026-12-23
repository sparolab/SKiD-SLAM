// Planned meetings (meet.hpp): the P / t_meet agreement, the deadline in the bundle value, and going to P.
#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "coop_synthetic.hpp"
#include "skid_slam/coop/meet.hpp"
#include "skid_slam/coop/regions.hpp"
#include "skid_slam/coop/steer.hpp"
#include "skid_slam/coop/wire.hpp"

using namespace skid_slam::coop;

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

Params meetParams()
{
    Params P;
    P.meet_mode = "periodic";
    return P;
}

// Three robots, one frame (identity transforms) unless `offset` moves robot2's frame. Every message goes through the
// wire and reaches the robots whose link to the sender is up at the next step. Ways are straight distances.
struct Team
{
    Params P = meetParams();
    std::vector<std::string> names{"robot1", "robot2", "robot3"};
    std::map<std::string, Eigen::Vector3d> pos;   // world
    std::map<std::string, double> speed{{"robot1", 0.4}, {"robot2", 0.2}, {"robot3", 0.5}};
    std::vector<Eigen::Vector3d> candidates;      // world
    std::vector<Eigen::Vector3d> blocked;         // world: no way to a point within 1 m of these
    Eigen::Vector3d offset = Eigen::Vector3d::Zero();  // robot2's frame = world - offset
    std::function<bool(const std::string&, const std::string&, const MeetMsg&)> link =
        [](const std::string&, const std::string&, const MeetMsg&) { return true; };
    std::map<std::string, std::unique_ptr<Meeting>> m;
    std::vector<std::pair<std::string, MeetMsg>> wire;  // (sender, message) sent last step
    std::map<std::string, std::vector<Meeting::Event>> log;
    bool joined = true, released = true;

    Eigen::Vector3d toOwn(const std::string& r, const Eigen::Vector3d& w) const { return r == "robot2" ? Eigen::Vector3d(w - offset) : w; }
    Eigen::Vector3d toWorld(const std::string& r, const Eigen::Vector3d& p) const { return r == "robot2" ? Eigen::Vector3d(p + offset) : p; }

    void make()
    {
        for (const auto& n : names) {
            pos.emplace(n, Eigen::Vector3d::Zero());
            Meeting::Hooks h;
            h.candidates = [this, n]() {
                std::vector<Eigen::Vector3d> c;
                for (const auto& w : candidates) c.push_back(toOwn(n, w));
                return c;
            };
            h.ways = [this, n](const std::vector<Eigen::Vector3d>& pts) {
                std::vector<double> w;
                for (const auto& p : pts) {
                    bool no = false;
                    for (const auto& q : blocked) no = no || (toWorld(n, p) - q).head<2>().norm() < 1.0;
                    w.push_back(no ? kInf : (toWorld(n, p) - pos[n]).head<2>().norm());
                }
                return w;
            };
            h.frame = [this, n](const std::string& other, Eigen::Matrix4d& T) {
                // own <- other: points of `other` in world, then into own
                T = Eigen::Matrix4d::Identity();
                Eigen::Vector3d t = Eigen::Vector3d::Zero();
                if (other == "robot2") t += offset;
                if (n == "robot2") t -= offset;
                T.block<3, 1>(0, 3) = t;
                return true;
            };
            m[n] = std::make_unique<Meeting>(n, names, P, h);
        }
    }
    void step(double t)
    {
        std::vector<std::pair<std::string, MeetMsg>> next;
        for (const auto& [from, msg] : wire)
            for (const auto& n : names)
                if (n != from && link(from, n, msg)) m[n]->receive(decodeMeet(encodeMeet(msg)), t);
        for (const auto& n : names) {
            Meeting::Tick in;
            in.now = t;
            in.pos = toOwn(n, pos[n]);
            in.speed = speed[n];
            in.team_joined = joined;
            in.released = released;
            for (const auto& msg : m[n]->step(in)) next.emplace_back(n, msg);
            for (auto& e : m[n]->takeEvents()) log[n].push_back(e);
        }
        wire.swap(next);
    }
    // heartbeats (coop_auction) between robots whose link is up
    void hear(double t, const std::function<bool(const std::string&, const std::string&)>& up)
    {
        for (const auto& a : names)
            for (const auto& b : names)
                if (a != b && up(a, b)) m[b]->heard(a, t);
    }
    void run(double t0, double t1, const std::function<bool(const std::string&, const std::string&)>& up =
                                       [](const std::string&, const std::string&) { return true; })
    {
        for (double t = t0; t < t1; t += 0.2) {
            hear(t, up);
            step(t);
        }
    }
    bool sameMeeting() const
    {
        const auto& a = m.at("robot1")->record();
        for (const auto& n : names) {
            const auto& r = m.at(n)->record();
            if (r.epoch != a.epoch || std::fabs(r.t_meet - a.t_meet) > 1e-6) return false;
            if ((toWorld(n, r.P) - toWorld("robot1", a.P)).norm() > 1e-6) return false;
        }
        return true;
    }
    std::string last(const std::string& robot, const std::string& event) const
    {
        std::string j;
        auto it = log.find(robot);
        if (it != log.end())
            for (const auto& e : it->second)
                if (e.name == event) j = e.json;
        return j;
    }
    int count(const std::string& robot, const std::string& event) const
    {
        int c = 0;
        auto it = log.find(robot);
        if (it == log.end()) return 0;
        for (const auto& e : it->second) c += e.name == event;
        return c;
    }
};

}  // namespace

// ---- the protocol -------------------------------------------------------------------------------------------------

TEST(CoopMeet, ProposerIsTheLowestNameHeard)
{
    Params P = meetParams();
    Meeting::Hooks h;
    h.candidates = []() { return std::vector<Eigen::Vector3d>{}; };
    h.ways = [](const std::vector<Eigen::Vector3d>& p) { return std::vector<double>(p.size(), 0.0); };
    h.frame = [](const std::string&, Eigen::Matrix4d& T) { T.setIdentity(); return true; };
    Meeting m("robot2", {"robot1", "robot2", "robot3"}, P, h);
    EXPECT_EQ(m.proposer(0), "robot2") << "nobody heard: itself";
    m.heard("robot3", 0);
    EXPECT_EQ(m.proposer(0), "robot2");
    m.heard("robot1", 0);
    EXPECT_EQ(m.proposer(1), "robot1");
    EXPECT_EQ(m.proposer(0 + P.heard_s + 0.1), "robot2") << "robot1 silent for more than heard_s: the next one";
}

TEST(CoopMeet, OffSendsNothing)
{
    Team T;
    T.P.meet_mode = "off";
    T.make();
    T.run(0, 30);
    for (const auto& n : T.names) {
        EXPECT_EQ(T.m[n]->phase(), Meeting::Phase::kIdle);
        EXPECT_TRUE(T.log[n].empty());
    }
}

TEST(CoopMeet, WholeTeamCommitsOneMeetingAndParts)
{
    Team T;
    T.offset = {5, -3, 0};  // robot2 sees the world in its own frame: P must arrive moved
    T.pos = {{"robot1", {0, 0, 0}}, {"robot2", {2, 0, 0}}, {"robot3", {0, 2, 0}}};
    // candidate 0 is far for the slow robot2; candidate 1 is the best largest travel time
    T.candidates = {{80, 0, 0}, {20, 20, 0}, {-60, -60, 0}};
    T.make();
    T.run(0, 20);
    for (const auto& n : T.names) {
        EXPECT_EQ(T.m[n]->phase(), Meeting::Phase::kApart) << n;
        EXPECT_EQ(T.m[n]->record().how, "full_ack") << n;
        EXPECT_EQ(T.m[n]->record().epoch, 1u);
        EXPECT_NE(T.m[n]->record().hash, 0u);
    }
    EXPECT_TRUE(T.sameMeeting());
    EXPECT_NEAR((T.toWorld("robot2", T.m["robot2"]->record().P) - Eigen::Vector3d(20, 20, 0)).norm(), 0, 1e-9);
    EXPECT_EQ(T.count("robot1", "commit"), 1) << "robot1, the lowest name, proposes and commits";
    EXPECT_EQ(T.count("robot2", "commit"), 0);
    // periodic: t_meet = the commit time + max_gap_s
    const double t = T.m["robot1"]->record().t_meet;
    EXPECT_GT(t, T.P.max_gap_s);
    EXPECT_LT(t, T.P.max_gap_s + 5);
}

TEST(CoopMeet, NoCommitBeforeEveryTeammateIsHeard)
{
    Team T;
    T.candidates = {{20, 0, 0}};
    T.make();
    auto up = [](const std::string& a, const std::string& b) { return a != "robot3" && b != "robot3"; };
    T.link = [](const std::string& a, const std::string& b, const MeetMsg&) { return a != "robot3" && b != "robot3"; };
    T.run(0, 100, up);
    for (const auto& n : T.names) {
        EXPECT_EQ(T.m[n]->phase(), Meeting::Phase::kGather) << n << ": still gathering";
        EXPECT_EQ(T.count(n, "commit"), 0);
    }
}

TEST(CoopMeet, PartialTeamAndAbsentRobotTakeTheSameDefault)
{
    Team T;
    T.candidates = {{20, 0, 0}};
    T.make();
    T.run(0, 20);  // meeting 0: everyone commits meeting 1 at (20, 0)
    ASSERT_TRUE(T.sameMeeting());
    const MeetRecord first = T.m["robot1"]->record();
    // robots 1 and 2 are at P by t_meet; robot3 is far away and out of range
    T.pos["robot1"] = {20, 1, 0};
    T.pos["robot2"] = {19, 0, 0};
    T.pos["robot3"] = {300, 0, 0};
    auto up = [](const std::string& a, const std::string& b) { return a != "robot3" && b != "robot3"; };
    T.link = [](const std::string& a, const std::string& b, const MeetMsg&) { return a != "robot3" && b != "robot3"; };
    T.run(first.t_meet - 10, first.t_meet + T.P.meet_wait_s + 5, up);
    for (const auto& n : T.names) {
        EXPECT_EQ(T.m[n]->record().epoch, 2u) << n;
        EXPECT_EQ(T.m[n]->record().hash, 0u) << n << ": no COMMIT, the default";
        EXPECT_NEAR((T.m[n]->record().P - first.P).norm(), 0, 1e-9) << n << ": same P";
        EXPECT_NEAR(T.m[n]->record().t_meet, first.t_meet + T.P.max_gap_s, 1e-9) << n;
    }
    EXPECT_EQ(T.m["robot1"]->record().how, "default");
    EXPECT_EQ(T.m["robot3"]->record().how, "missed");
    EXPECT_EQ(T.count("robot1", "commit"), 1) << "only meeting 0's";
}

TEST(CoopMeet, LostAcksPartWithTheCommitAtTheTimeout)
{
    Team T;
    T.candidates = {{20, 0, 0}};
    T.make();
    T.link = [](const std::string&, const std::string&, const MeetMsg& m) { return m.kind != MeetMsg::kAck; };
    T.run(0, 50);
    for (const auto& n : T.names) {
        EXPECT_EQ(T.m[n]->phase(), Meeting::Phase::kGather) << n << ": no full ACK yet";
    }
    T.run(50, T.P.meet_wait_s + 2);
    for (const auto& n : T.names) {
        EXPECT_EQ(T.m[n]->phase(), Meeting::Phase::kApart) << n;
        EXPECT_EQ(T.m[n]->record().how, "ack_timeout") << n;
    }
    EXPECT_TRUE(T.sameMeeting()) << "the same COMMIT everywhere";
}

TEST(CoopMeet, ChanceMeetingKeepsPAndTMeet)
{
    Team T;
    T.candidates = {{20, 0, 0}};
    T.make();
    T.run(0, 20);
    const MeetRecord before = T.m["robot2"]->record();
    // apart: robots 1 and 2 meet far from P and hear each other; a stray PROPOSE and COMMIT of the next meeting from
    // robot1 (as if it gathered) must not move robot2's meeting
    T.pos["robot1"] = {-100, 0, 0};
    T.pos["robot2"] = {-101, 0, 0};
    T.pos["robot3"] = {200, 0, 0};
    T.run(20, 100);
    MeetMsg p;
    p.sender = "robot1";
    p.epoch = before.epoch + 1;
    p.kind = MeetMsg::kCommit;
    p.frame = "robot1";
    p.points = {{-100, 0, 0}};
    p.t_meet = 150;
    p.hash = meetHash(p.epoch, p.frame, p.points[0], p.t_meet);
    T.m["robot2"]->receive(p, 100);
    T.run(100, 120);
    EXPECT_EQ(T.m["robot2"]->phase(), Meeting::Phase::kApart);
    EXPECT_EQ(T.m["robot2"]->record().hash, before.hash);
    EXPECT_NEAR(T.m["robot2"]->record().t_meet, before.t_meet, 1e-9);
    EXPECT_NEAR((T.m["robot2"]->record().P - before.P).norm(), 0, 1e-9);
}

TEST(CoopMeet, NextMeetingWaitsForTheStandAtP)
{
    Team T;
    T.candidates = {{20, 0, 0}};
    T.make();
    T.run(0, 20);
    const MeetRecord first = T.m["robot1"]->record();
    // everyone back at P early
    T.pos = {{"robot1", {20, 0, 0}}, {"robot2", {21, 0, 0}}, {"robot3", {20, 1, 0}}};
    T.candidates = {{60, 0, 0}};
    const double t0 = first.t_meet - 100;
    T.run(t0, t0 + T.P.meet_stand_s - 1);
    for (const auto& n : T.names) EXPECT_EQ(T.m[n]->phase(), Meeting::Phase::kGather) << n << ": standing at P";
    T.run(t0 + T.P.meet_stand_s - 1, t0 + T.P.meet_stand_s + 10);
    for (const auto& n : T.names) {
        EXPECT_EQ(T.m[n]->record().epoch, 2u) << n;
        EXPECT_EQ(T.m[n]->record().how, "full_ack") << n;
    }
    EXPECT_TRUE(T.sameMeeting());
    EXPECT_NEAR(T.m["robot3"]->record().P.x(), 60, 1e-9);
}

TEST(CoopMeet, NoReachableCandidateStaysAndMeetsAgainAtTMeetNotAtOnce)
{
    // the replay's re-meeting loop (dNyG2D, t = 517 s on): no candidate reachable -> the same P, and the robots,
    // already at P, gathered again right after parting (every 27.5 s). Now: the stay, and the next gathering at t_meet.
    Team T;
    T.candidates = {{40, 0, 0}};
    T.blocked = {{40, 0, 0}};
    T.make();
    T.run(0, 20);
    for (const auto& n : T.names) {
        EXPECT_EQ(T.m[n]->phase(), Meeting::Phase::kApart) << n;
        EXPECT_EQ(T.m[n]->record().how, "full_ack") << n;
    }
    EXPECT_TRUE(T.sameMeeting());
    EXPECT_NE(T.last("robot1", "commit").find("\"why\":\"stay\""), std::string::npos) << T.last("robot1", "commit");
    EXPECT_NEAR(T.m["robot1"]->record().P.norm(), 0, 1e-9) << "the stay: the proposer's position at meeting 0";
    const double t_meet = T.m["robot1"]->record().t_meet;
    // nobody leaves P: no gathering before t_meet
    T.run(20, t_meet - 1);
    for (const auto& n : T.names) {
        EXPECT_EQ(T.m[n]->phase(), Meeting::Phase::kApart) << n << ": no re-meeting right after parting";
        EXPECT_EQ(T.count(n, "gather"), 1) << n << ": meeting 0's only";
    }
    // at t_meet they gather, stand, and agree meeting 2 (a reachable candidate now)
    T.blocked.clear();
    T.run(t_meet - 1, t_meet + T.P.meet_stand_s + 10);
    for (const auto& n : T.names) {
        EXPECT_EQ(T.count(n, "arrive"), 1) << n;
        EXPECT_EQ(T.m[n]->record().epoch, 2u) << n;
        EXPECT_EQ(T.m[n]->record().how, "full_ack") << n;
    }
    EXPECT_NE(T.last("robot1", "commit").find("\"why\":\"new\""), std::string::npos) << T.last("robot1", "commit");
    EXPECT_TRUE(T.sameMeeting());
}

TEST(CoopMeet, NoPlaceTheSlowestCannotReachInTime)
{
    // F9YENK meeting 3: the chosen P was 388 s away for the ANYmal (0.22 m/s) with t_meet 359 s ahead
    Team T;
    // robot2 (0.2 m/s): (70, 0) is 350 s away, + 60 s margin > 360 s; (40, 0) is 200 s away
    T.candidates = {{70, 0, 0}, {40, 0, 0}};
    T.make();
    T.run(0, 20);
    ASSERT_TRUE(T.sameMeeting());
    EXPECT_NEAR(T.m["robot1"]->record().P.x(), 40, 1e-9);
    // nothing in time: the stay
    Team U;
    U.candidates = {{70, 0, 0}};
    U.make();
    U.run(0, 20);
    ASSERT_TRUE(U.sameMeeting());
    EXPECT_NEAR(U.m["robot1"]->record().P.norm(), 0, 1e-9);
    EXPECT_NE(U.last("robot1", "commit").find("\"why\":\"stay\""), std::string::npos) << U.last("robot1", "commit");
}

TEST(CoopMeet, UnplannedStayIsStillOneMeetingForTheTeam)
{
    // the proposer cannot plan to anything, not even its own position (the replay: off its passable grid)
    Team T;
    T.candidates = {{40, 0, 0}};
    T.blocked = {{40, 0, 0}, {0, 0, 0}};
    T.make();
    T.run(0, 20);
    for (const auto& n : T.names) EXPECT_EQ(T.m[n]->phase(), Meeting::Phase::kApart) << n;
    EXPECT_TRUE(T.sameMeeting()) << "one P for every robot, no per-robot fallback";
    EXPECT_NE(T.last("robot1", "commit").find("\"why\":\"stay_unplanned\""), std::string::npos)
        << T.last("robot1", "commit");
}

TEST(CoopMeet, ArrivalNeedsLeavingPOrTMeet)
{
    Team T;
    T.candidates = {{5, 0, 0}};  // within near_region_m of where the team parts
    T.make();
    T.run(0, 20);
    ASSERT_TRUE(T.sameMeeting());
    const double t_meet = T.m["robot1"]->record().t_meet;
    T.run(20, 100);
    for (const auto& n : T.names) EXPECT_EQ(T.m[n]->phase(), Meeting::Phase::kApart) << n << ": has not left P";
    // robot3 goes beyond match_radius_m and comes back: it arrives at once; the others wait for t_meet
    T.pos["robot3"] = {40, 0, 0};
    T.run(100, 110);
    T.pos["robot3"] = {5, 1, 0};
    T.run(110, 120);
    EXPECT_EQ(T.m["robot3"]->phase(), Meeting::Phase::kGather);
    EXPECT_EQ(T.m["robot1"]->phase(), Meeting::Phase::kApart);
    EXPECT_EQ(T.m["robot2"]->phase(), Meeting::Phase::kApart);
    T.run(120, t_meet + 1);
    for (const auto& n : T.names) EXPECT_EQ(T.m[n]->phase(), Meeting::Phase::kGather) << n << ": t_meet";
}

TEST(CoopMeet, EarlyArrivalLeavesForARegionAndComesBack)
{
    Team T;
    T.candidates = {{20, 0, 0}};
    T.make();
    T.run(0, 20);
    ASSERT_TRUE(T.sameMeeting());
    const double t_meet = T.m["robot1"]->record().t_meet;
    T.pos["robot1"] = {20, 0, 0};  // robot1 early at P, the others far away and out of range
    T.pos["robot2"] = {200, 0, 0};
    T.pos["robot3"] = {200, 5, 0};
    auto up = [](const std::string& a, const std::string& b) { return a == b; };
    T.link = [](const std::string&, const std::string&, const MeetMsg&) { return false; };
    T.run(20, 60, up);
    ASSERT_EQ(T.m["robot1"]->phase(), Meeting::Phase::kGather);
    T.pos["robot1"] = {60, 0, 0};  // off to a region
    T.run(60, 70, up);
    EXPECT_EQ(T.m["robot1"]->phase(), Meeting::Phase::kApart);
    EXPECT_EQ(T.count("robot1", "leave"), 1);
    EXPECT_EQ(T.m["robot1"]->record().epoch, 1u) << "the same meeting";
    T.pos["robot1"] = {21, 0, 0};  // back: gathers at once (it has left P)
    T.run(70, 80, up);
    EXPECT_EQ(T.m["robot1"]->phase(), Meeting::Phase::kGather);
    EXPECT_LT(80, t_meet);
}

TEST(CoopMeet, WireRoundTripAndBrokenMessages)
{
    MeetMsg m;
    m.sender = "robot3";
    m.epoch = 7;
    m.kind = MeetMsg::kCost;
    m.stamp = 123.5;
    m.frame = "robot1";
    m.points = {{1, 2, 3}, {-4, 5.25, 6}};
    m.way_m = {12.5, kInf};
    m.speed = 0.41;
    m.t_meet = 999.25;
    m.hash = 0x0123456789abcdefull;
    auto b = encodeMeet(m);
    MeetMsg d = decodeMeet(b);
    EXPECT_EQ(d.sender, m.sender);
    EXPECT_EQ(d.epoch, 7u);
    EXPECT_EQ(d.kind, MeetMsg::kCost);
    EXPECT_EQ(d.frame, "robot1");
    ASSERT_EQ(d.points.size(), 2u);
    EXPECT_EQ(d.points[1], m.points[1]);
    ASSERT_EQ(d.way_m.size(), 2u);
    EXPECT_TRUE(std::isinf(d.way_m[1]));
    EXPECT_DOUBLE_EQ(d.speed, 0.41);
    EXPECT_DOUBLE_EQ(d.t_meet, 999.25);
    EXPECT_EQ(d.hash, m.hash);
    auto cut = b;
    cut.pop_back();
    EXPECT_THROW(decodeMeet(cut), std::runtime_error);
    auto bad = b;
    bad[4 + 1 + 6 + 4] = 9;  // magic, name length, "robot3", epoch: the kind byte
    EXPECT_THROW(decodeMeet(bad), std::runtime_error);
    EXPECT_THROW(decodeAuction(b), std::runtime_error) << "not an auction message";
}

// ---- the deadline in the bundle value -----------------------------------------------------------------------------

TEST(CoopMeetDeadline, NoBundleThatCannotBeBackAtPInTime)
{
    Params P;
    RoundResult r;
    r.regions.resize(2);
    r.regions[0].gain_cells = {1, 2, 3, 4, 5};
    r.regions[0].gain_m3 = 5 * 0.512;
    r.regions[0].way_m = 12;                     // 40 s at 0.3 m/s, then 5 s mapping
    r.regions[1].gain_cells = {6, 7, 8};
    r.regions[1].gain_m3 = 3 * 0.512;
    r.regions[1].way_m = 60;
    r.between_m = {{0, 6}, {6, 0}};
    r.place_way_m = {9};                          // robot -> P: 30 s
    r.region_place_m = {{15}, {90}};              // region 0 -> P 50 s, region 1 -> P 300 s
    const RobotConfig cfg = readRobotConfig(SKID_COOP_CONFIG_DIR "/coop/scout.yaml");
    BundleValue free(P, cfg, r, 0.3, 0.512);
    BundleValue v(P, cfg, r, 0.3, 0.512);
    v.setDeadline(200, 0, 60);                    // 200 s left, margin 60 s
    // {0}: 40 + 5 + 50 + 60 = 155 <= 200: as without deadline
    EXPECT_DOUBLE_EQ(v({0}), free({0}));
    EXPECT_NEAR(v.returnTime({0}), 95, 1e-9);
    // {1}: 200 + 3 + 300 > 200; {0, 1}: 40 + 5 + 20 + 3 + 300 > 200
    EXPECT_TRUE(std::isinf(v({1})) && v({1}) < 0);
    EXPECT_TRUE(std::isinf(v({0, 1})) && v({0, 1}) < 0);
    EXPECT_TRUE(std::isfinite(free({0, 1})));
    EXPECT_EQ(v({}), 0) << "nothing to do: always possible";
    // no way back to P: nothing is possible
    r.region_place_m = {{kInf}, {kInf}};
    BundleValue n(P, cfg, r, 0.3, 0.512);
    n.setDeadline(1e6, 0, 0);
    EXPECT_TRUE(std::isinf(n({0})));
    // place < 0: no deadline
    BundleValue o(P, cfg, r, 0.3, 0.512);
    o.setDeadline(1, -1, 0);
    EXPECT_DOUBLE_EQ(o({0, 1}), free({0, 1}));
}

TEST(CoopMeetDeadline, CbbaBundlesAllReachPInTime)
{
    // three synthetic robots, 12 regions over 120 x 120 m; P at the origin; 300 s left, margin 60 s
    synth::World W = synth::grid(12, 3);
    Params P;
    const Eigen::Vector2d Pm(0, 0);
    const double t_left = 300, margin = 60;
    auto timeOf = [&](int r, const std::vector<Eigen::Vector2d>& cs) {
        double t = 0;
        Eigen::Vector2d p = W.robots[r].pos;
        for (const auto& c : cs) {
            t += (c - p).norm() / W.robots[r].speed;
            p = c;
        }
        return t + (Pm - p).norm() / W.robots[r].speed;  // mapping time left out of both: the same rule as below
    };
    struct Loop
    {
        std::vector<std::unique_ptr<Agent>> ag;
    } L;
    for (int r = 0; r < 3; ++r) {
        const synth::Robot R = W.robots[r];
        auto list = std::make_shared<std::vector<synth::Reg>>(W.regions);
        L.ag.push_back(std::make_unique<Agent>(synth::name(r), P, Body(), [=]() {
            OwnRegions o;
            for (const auto& x : *list) { o.centre.push_back(x.c); o.gain_m3.push_back(x.gain); }
            o.value = [=](const std::vector<int>& path) {
                double t = 0, v = 0;
                Eigen::Vector2d p = R.pos;
                for (int i : path) {
                    t += ((*list)[i].c - p).norm() / R.speed;
                    v += (*list)[i].gain * std::exp(-t / P.tau_s);
                    p = (*list)[i].c;
                }
                if (!path.empty() && t + (Pm - p).norm() / R.speed + margin > t_left) return -kInf;
                return v;
            };
            return o;
        }));
    }
    synth::joinAll(L.ag, 0.0);
    for (double t = 0; t < 10; t += 0.05) {
        std::vector<AuctionMsg> q;
        for (auto& a : L.ag)
            if (auto m = a->poll(t)) q.push_back(*m);
        for (const auto& m : q)
            for (auto& a : L.ag) a->receive(m, t);
        for (auto& a : L.ag) a->target(t);
    }
    int held = 0;
    for (int r = 0; r < 3; ++r) {
        std::vector<Eigen::Vector2d> cs;
        for (const auto& k : L.ag[r]->path()) {
            auto c = L.ag[r]->keyCentre(k);
            ASSERT_TRUE(c.has_value());
            cs.push_back(*c);
        }
        held += int(cs.size());
        EXPECT_LE(timeOf(r, cs) + margin, t_left + 1e-6) << synth::name(r) << " holds a bundle it cannot bring back to P";
    }
    EXPECT_GT(held, 0) << "some regions are still within reach";
    auto rep = synth::check(L.ag);
    EXPECT_TRUE(rep.ok) << rep.text;
}

// ---- going to P -------------------------------------------------------------------------------------------------

namespace {
SteerInput apartIn(double now, double way_to_p, double t_meet)
{
    SteerInput in;
    in.now = now;
    in.option = true;
    in.joined = true;
    in.assigned = true;
    in.key = "robot1:3:0";
    in.region = {40, 0};
    in.ahead = {15, 0};
    in.way_m = 40;
    in.gain_m3 = 2000;
    in.speed_mps = 0.5;
    in.meet_apart = true;
    in.meet_epoch = 1;
    in.t_meet = t_meet;
    in.meet_way_m = way_to_p;
    in.meet_ahead = {-15, 0};
    return in;
}
bool hasEvent(const SteerOutput& o, const std::string& e)
{
    for (const auto& x : o.events)
        if (x == e) return true;
    return false;
}
}  // namespace

TEST(CoopMeetSteer, GoesToPAtTheDeadlineAndStaysOnIt)
{
    Steer s(meetParams());
    // way 50 m at 0.5 m/s = 100 s, margin 60 s: due at t_meet - 160
    SteerOutput o = s.step(apartIn(0, 50, 400));
    EXPECT_EQ(o.owner, SteerOutput::Owner::kCoop) << "regions first";
    o = s.step(apartIn(239, 50, 400));
    EXPECT_NE(o.owner, SteerOutput::Owner::kMeet) << "not due yet (the region itself may be given back meanwhile)";
    o = s.step(apartIn(240, 50, 400));
    EXPECT_EQ(o.owner, SteerOutput::Owner::kMeet);
    EXPECT_TRUE(hasEvent(o, "go_to_P:deadline"));
    ASSERT_TRUE(o.target);
    EXPECT_DOUBLE_EQ(o.target_xy.x(), -15);
    o = s.step(apartIn(250, 70, 400));  // a longer way later: still going (latched)
    EXPECT_EQ(o.owner, SteerOutput::Owner::kMeet);
    o = s.step(apartIn(300, 8, 400));   // within near_region_m: local planning to the gather
    EXPECT_EQ(o.owner, SteerOutput::Owner::kMeet);
    EXPECT_FALSE(o.target);
    SteerInput next = apartIn(500, 50, 900);  // the next meeting: the latch is per meeting
    next.meet_epoch = 2;
    o = s.step(next);
    EXPECT_NE(o.owner, SteerOutput::Owner::kMeet);
    EXPECT_FALSE(s.goingToP());
}

TEST(CoopMeetSteer, GoesToPWhenNoRegionIsLeft)
{
    Steer s(meetParams());
    SteerInput in = apartIn(0, 50, 1000);
    in.assigned = false;
    in.key.clear();
    in.no_region_s = 9;
    EXPECT_NE(s.step(in).owner, SteerOutput::Owner::kMeet);
    in.now = 1;
    in.no_region_s = 10;
    SteerOutput o = s.step(in);
    EXPECT_EQ(o.owner, SteerOutput::Owner::kMeet);
    EXPECT_TRUE(hasEvent(o, "go_to_P:no_region"));
}

TEST(CoopMeetSteer, GatherOwnsTheRobotAndOffChangesNothing)
{
    Steer s(meetParams());
    SteerInput in = apartIn(0, 5, 100);
    in.meet_apart = false;
    in.meet_gather = true;
    in.meet_busy = true;  // the next meeting is being agreed: the region waits
    SteerOutput o = s.step(in);
    EXPECT_EQ(o.owner, SteerOutput::Owner::kMeet);
    EXPECT_TRUE(hasEvent(o, "gather"));
    EXPECT_FALSE(o.target);
    in.meet_goal = true;
    in.meet_goal_xy = {3, 4};
    o = s.step(in);
    ASSERT_TRUE(o.target);
    EXPECT_DOUBLE_EQ(o.target_xy.y(), 4);

    Steer off;  // meet_mode off: the meeting inputs are ignored
    SteerInput a = apartIn(240, 50, 400);
    EXPECT_EQ(off.step(a).owner, SteerOutput::Owner::kCoop);
    a.meet_gather = true;
    EXPECT_EQ(off.step(a).owner, SteerOutput::Owner::kCoop);
}

TEST(CoopMeetSteer, NoRegionGoIsReleasedByANewAssignmentTheDeadlineGoIsNot)
{
    // dNyG2D: robots went to P for want of a region and stayed on it although later rounds had regions for them
    Steer s(meetParams());
    SteerInput in = apartIn(0, 50, 1000);
    in.assigned = false;
    in.key.clear();
    in.no_region_s = 10;
    ASSERT_EQ(s.step(in).owner, SteerOutput::Owner::kMeet);
    SteerInput again = apartIn(20, 50, 1000);  // a new round assigns a region
    SteerOutput o = s.step(again);
    EXPECT_TRUE(hasEvent(o, "go_to_P:released"));
    EXPECT_NE(o.owner, SteerOutput::Owner::kMeet);
    EXPECT_FALSE(s.goingToP());

    Steer d(meetParams());
    ASSERT_TRUE(hasEvent(d.step(apartIn(240, 50, 400)), "go_to_P:deadline"));
    o = d.step(apartIn(245, 50, 400));  // still assigned: the deadline go stays
    EXPECT_EQ(o.owner, SteerOutput::Owner::kMeet);
    EXPECT_FALSE(hasEvent(o, "go_to_P:released"));
}

TEST(CoopMeetSteer, EarlyAtPARegionTheDeadlineAllowsComesFirst)
{
    Steer s(meetParams());
    SteerInput in = apartIn(0, 5, 400);
    in.meet_apart = false;
    in.meet_gather = true;
    EXPECT_NE(s.step(in).owner, SteerOutput::Owner::kMeet) << "nothing agreed yet, 400 s left: explore";
    in.now = 345;  // within meet_margin_s of t_meet: stay
    EXPECT_EQ(s.step(in).owner, SteerOutput::Owner::kMeet);
    Steer b(meetParams());
    in.now = 0;
    in.meet_busy = true;
    EXPECT_EQ(b.step(in).owner, SteerOutput::Owner::kMeet) << "being agreed: stay";
    Steer n(meetParams());
    in.meet_busy = false;
    in.assigned = false;
    in.key.clear();
    EXPECT_EQ(n.step(in).owner, SteerOutput::Owner::kMeet) << "no region: wait at P";
}

// ---- idle round (SKID_COOP_IDLE_ROUND) ------------------------------------------------------------------------------

TEST(CoopIdleRound, GrownMapGivesOneRoundNoGrowthNoneAndTheRateLimitHolds)
{
    Params P = meetParams();
    P.idle_round = true;  // start_after_s 5: idle for 10 s first, then at most one per 5 s
    IdleRound g(P);
    const double inf = -std::numeric_limits<double>::infinity();
    g.roundStarted(0, 100);
    int fired = 0;
    for (double t = 0; t < 30; t += 0.5) fired += g.due(t, false, 100, inf);  // idle, map unchanged
    EXPECT_EQ(fired, 0) << "no growth: no round";
    EXPECT_TRUE(g.due(30, false, 120, inf)) << "idle 30 s, map grew: a round";
    g.roundStarted(30, 120);
    fired = 0;
    for (double t = 30.5; t < 34.9; t += 0.5) fired += g.due(t, false, 200, inf);
    EXPECT_EQ(fired, 0) << "within start_after_s of the last round: rate limit";
    EXPECT_TRUE(g.due(35.5, false, 200, inf));
    g.roundStarted(35.5, 200);
    fired = 0;
    for (double t = 36; t < 100; t += 0.5) fired += g.due(t, false, 200 + int(t), inf);  // grows all the time
    EXPECT_LE(fired, int((100 - 36) / P.start_after_s) + 1) << "no storm: at most one per start_after_s";
    EXPECT_GE(fired, 1);
}

TEST(CoopIdleRound, IdleGapKeepsTheAuctionGapFromAnyRoundAndFromTheLastIdleRound)
{
    Params P = meetParams();
    P.idle_round = true;
    P.auction_min_gap_s = 60;
    const double inf = -std::numeric_limits<double>::infinity();
    auto count = [&](bool gap) {   // a robot idle for 300 s whose map grows all the time; rounds restart the clock
        Params Q = P;
        Q.idle_gap = gap;
        IdleRound g(Q);
        g.roundStarted(0, 100);
        std::vector<double> at;
        for (double t = 0; t < 300; t += 0.5)
            if (g.due(t, false, 100 + int(4 * t), inf)) { at.push_back(t); g.roundStarted(t, 100 + int(4 * t)); }
        return at;
    };
    const auto off = count(false), on = count(true);
    EXPECT_GE(off.size(), 40u) << "switch off: one per start_after_s, as before";
    ASSERT_GE(on.size(), 3u);
    EXPECT_LE(on.size(), 5u);
    EXPECT_GE(on.front(), 60.0) << "not within the gap of the round at 0";
    for (std::size_t i = 1; i < on.size(); ++i) EXPECT_GE(on[i] - on[i - 1], 60.0);
    // a teammate's round at 100 s also restarts the gap
    Params Q = P;
    Q.idle_gap = true;
    IdleRound g(Q);
    g.roundStarted(100, 100);
    int fired = 0;
    for (double t = 100; t < 159.9; t += 0.5) fired += g.due(t, false, 100 + int(4 * t), inf);
    EXPECT_EQ(fired, 0);
    EXPECT_TRUE(g.due(160.5, false, 5000, inf));
}

TEST(CoopIdleRound, AssignedOrNotYetIdleLongEnoughOrOffNeverFires)
{
    Params P = meetParams();
    P.idle_round = true;
    IdleRound g(P);
    const double inf = -std::numeric_limits<double>::infinity();
    g.roundStarted(0, 10);
    EXPECT_FALSE(g.due(20, true, 999, inf)) << "assigned";
    EXPECT_FALSE(g.due(21, false, 999, inf)) << "idle only 0 s";
    EXPECT_FALSE(g.due(30, false, 999, inf)) << "idle 9 s < 2 x start_after_s";
    EXPECT_TRUE(g.due(31.5, false, 999, inf));
    Params off = meetParams();
    IdleRound o(off);
    o.roundStarted(0, 10);
    for (double t = 0; t < 60; t += 1) EXPECT_FALSE(o.due(t, false, 1000 + int(t), inf)) << "off: old behaviour";
}

// ---- meeting rules R1-R4 (run 12 plan item 9; params.hpp) --------------------------------------------------------

TEST(CoopMeetRules, R1WaysOnlyFeasibilityKeepsTheValue)
{
    RoundResult r;
    r.regions.resize(1);
    for (int c = 0; c < 400; ++c) r.regions[0].gain_cells.push_back(c);  // 204.8 m3: 400 s mapping at 0.512 m3/s
    r.regions[0].gain_m3 = 400 * 0.512;
    r.regions[0].way_m = 12;                     // 40 s at 0.3 m/s
    r.between_m = {{0}};
    r.place_way_m = {9};
    r.region_place_m = {{15}};                   // back 50 s
    const RobotConfig cfg = readRobotConfig(SKID_COOP_CONFIG_DIR "/coop/scout.yaml");
    Params old;
    BundleValue a(old, cfg, r, 0.3, 0.512), free(old, cfg, r, 0.3, 0.512);
    a.setDeadline(200, 0, 60);
    EXPECT_TRUE(std::isinf(a({0}))) << "off: 40 + 400 + 50 + 60 > 200";
    Params R1;
    R1.meet_ways_only = true;
    BundleValue b(R1, cfg, r, 0.3, 0.512);
    b.setDeadline(200, 0, 60);
    EXPECT_DOUBLE_EQ(b({0}), free({0})) << "R1: 40 + 50 + 60 = 150 <= 200, the value as without deadline";
    b.setDeadline(149, 0, 60);
    EXPECT_TRUE(std::isinf(b({0}))) << "R1: the ways and the margin must still fit";
}

TEST(CoopMeetRules, R2TimeboxLeavesOnlyAtTheLatestDeparture)
{
    Params P = meetParams();
    P.meet_timebox = true;
    Steer s(P);
    SteerInput in = apartIn(0, 50, 1000);
    in.assigned = false;
    in.key.clear();
    for (double t = 0; t < 839; t += 1) {
        in.now = t;
        in.no_region_s = t;
        EXPECT_NE(s.step(in).owner, SteerOutput::Owner::kMeet) << t << ": an empty bundle does not send it to P";
    }
    in.now = 840;  // 1000 - 50 / 0.5 - 60
    SteerOutput o = s.step(in);
    EXPECT_EQ(o.owner, SteerOutput::Owner::kMeet);
    EXPECT_TRUE(hasEvent(o, "go_to_P:deadline"));
    // with a region held, the latest departure still cuts it off
    Steer h(P);
    EXPECT_EQ(h.step(apartIn(839, 50, 1000)).owner, SteerOutput::Owner::kCoop);
    EXPECT_EQ(h.step(apartIn(840, 50, 1000)).owner, SteerOutput::Owner::kMeet) << "unfinished region left";
}

TEST(CoopMeetRules, R3RefillStartsRoundsWhileTimeIsLeft)
{
    Params P = meetParams();
    P.meet_refill = true;  // idle_round off
    IdleRound g(P);
    const double inf = -std::numeric_limits<double>::infinity();
    g.roundStarted(0, 100);
    for (double t = 0; t < 9.9; t += 0.5) EXPECT_FALSE(g.due(t, false, 100, inf, true)) << "idle < 2 x start_after_s";
    EXPECT_TRUE(g.due(10, false, 100, inf, true)) << "time left, no map growth needed";
    g.roundStarted(10, 100);
    int fired = 0;
    for (double t = 10.5; t < 39.9; t += 0.5) fired += g.due(t, false, 100, inf, true);
    EXPECT_EQ(fired, 0) << "no growth: at most one per meet_refill_period_s";
    EXPECT_TRUE(g.due(40, false, 100, inf, true));
    IdleRound n(P);
    n.roundStarted(0, 100);
    for (double t = 0; t < 100; t += 1) EXPECT_FALSE(n.due(t, false, 100 + int(t), inf, false)) << "going to P / no meeting";
    Params off = meetParams();
    IdleRound o(off);
    o.roundStarted(0, 100);
    for (double t = 0; t < 100; t += 1) EXPECT_FALSE(o.due(t, false, 100 + int(t), inf, true)) << "off: old behaviour";
}

TEST(CoopMeetRules, R4ArrivalCountsOnlyInTheWindow)
{
    for (bool window : {false, true}) {
        Team T;
        T.P.meet_window = window;
        T.candidates = {{30, 0, 0}};
        T.make();
        T.run(0, 20);
        ASSERT_TRUE(T.sameMeeting());
        const double t_meet = T.m["robot1"]->record().t_meet;
        // everyone drives to P at once (as with an empty bundle) and passes within near_region_m of it
        for (const auto& n : T.names) T.pos[n] = {25, 0, 0};
        T.run(20, 21);
        for (const auto& n : T.names) {
            if (!window) {
                EXPECT_EQ(T.m[n]->phase(), Meeting::Phase::kGather) << n << ": off counts the pass, 340 s early";
                continue;
            }
            EXPECT_EQ(T.m[n]->phase(), Meeting::Phase::kApart) << n;
        }
        if (!window) continue;
        T.run(21, t_meet - T.P.meet_window_s - 0.5);
        for (const auto& n : T.names) EXPECT_EQ(T.m[n]->phase(), Meeting::Phase::kApart) << n << ": before the window";
        T.run(t_meet - T.P.meet_window_s - 0.5, t_meet - T.P.meet_window_s + 0.5);
        for (const auto& n : T.names) {
            EXPECT_EQ(T.m[n]->phase(), Meeting::Phase::kGather) << n << ": in the window";
            const std::string a = T.last(n, "arrive");
            ASSERT_FALSE(a.empty());
            EXPECT_LE(std::stod(a.substr(a.find("early_s") + 9)), T.P.meet_window_s + 1e-6) << n;
        }
    }
}

TEST(CoopMeetRules, R4GatheringRobotFarFromPIsSteeredBack)
{
    SteerInput in = apartIn(0, 30, 1000);
    in.meet_apart = false;
    in.meet_gather = true;
    in.meet_busy = true;
    in.assigned = false;
    in.key.clear();
    Steer off(meetParams());
    SteerOutput o = off.step(in);
    EXPECT_EQ(o.owner, SteerOutput::Owner::kMeet);
    EXPECT_FALSE(o.target) << "off: local planning (the 46 m wander of run 11)";
    Params P = meetParams();
    P.meet_window = true;
    Steer s(P);
    o = s.step(in);
    ASSERT_TRUE(o.target);
    EXPECT_DOUBLE_EQ(o.target_xy.x(), -15);
    EXPECT_TRUE(hasEvent(o, "gather_pull_back"));
    in.meet_way_m = 5;  // back within match_radius_m: local planning at P
    EXPECT_FALSE(s.step(in).target);
}

// R5 meet_near (SKID_MEET_NEAR): ZyEzh4 189 s, every kept candidate was 62-80 m away and the ANYmal (0.19 m/s) could
// reach none in time, so the meeting stayed at P. The helper adds the centres nearest to P that the cut left out.
TEST(CoopMeetNear, AddsTheNearestMissingCentresToP)
{
    const Eigen::Vector2d P(0, 0);
    std::vector<Eigen::Vector2d> keep{{60, 0}, {0, 70}, {-80, 0}};
    const std::vector<Eigen::Vector2d> pool{{60, 0}, {0, 70}, {-80, 0}, {16, 0}, {0, -20}, {30, 30}};
    EXPECT_EQ(addNearCandidates(keep, pool, P, 2), 2);
    ASSERT_EQ(keep.size(), 5u);
    EXPECT_EQ(keep[3], Eigen::Vector2d(16, 0));
    EXPECT_EQ(keep[4], Eigen::Vector2d(0, -20));
}

TEST(CoopMeetNear, NoDuplicateWhenTheNearestIsAlreadyKept)
{
    std::vector<Eigen::Vector2d> keep{{16, 0}};
    const std::vector<Eigen::Vector2d> pool{{16, 0}, {0, -20}, {60, 0}};
    EXPECT_EQ(addNearCandidates(keep, pool, Eigen::Vector2d(0, 0), 2), 1);
    ASSERT_EQ(keep.size(), 2u);
    EXPECT_EQ(keep[1], Eigen::Vector2d(0, -20));
}

TEST(CoopMeetNear, EmptyPoolOrZeroAddsNothing)
{
    std::vector<Eigen::Vector2d> keep{{60, 0}};
    EXPECT_EQ(addNearCandidates(keep, {}, Eigen::Vector2d(0, 0), 2), 0);
    EXPECT_EQ(addNearCandidates(keep, {{16, 0}}, Eigen::Vector2d(0, 0), 0), 0);
    EXPECT_EQ(keep.size(), 1u);
}

TEST(CoopMeetNear, OffByDefault)
{
    Params p;
    EXPECT_FALSE(p.meet_near);
    EXPECT_EQ(p.meet_near_n, 2);
}

// ---- meeting co-presence (SKID_MEET_COPRESENCE, run12_plan row 20) -----------------------------------------------

namespace {
// The team meets at P = (20, 0) (meeting 1), all arrive early; then robot1 wanders 12 m off while the next meeting is
// agreed. Returns the epoch robot2 holds when robot1 is still away, and after robot1 is back at P.
std::pair<std::uint32_t, std::uint32_t> wanderWhileAgreeing(bool copresence, std::string* how_after)
{
    Team T;
    T.P.meet_copresence = copresence;
    T.candidates = {{20, 0, 0}};
    T.make();
    T.run(0, 20);
    const MeetRecord first = T.m["robot1"]->record();
    T.pos = {{"robot1", {20, 0, 0}}, {"robot2", {21, 0, 0}}, {"robot3", {20, 1, 0}}};
    T.candidates = {{60, 0, 0}};
    const double t0 = first.t_meet - 100;
    T.run(t0, t0 + 2);                                 // all arrive: gathering
    T.pos["robot1"] = {32, 0, 0};                      // 12 m off: beyond near_region_m, within match_radius_m
    T.run(t0 + 2, t0 + T.P.meet_stand_s + 20);
    const std::uint32_t away = T.m["robot2"]->record().epoch;
    T.pos["robot1"] = {20, 0, 0};                      // and comes back
    T.run(t0 + T.P.meet_stand_s + 20, t0 + T.P.meet_stand_s + 40);
    if (how_after) *how_after = T.m["robot2"]->record().how;
    EXPECT_TRUE(T.sameMeeting());
    return {away, T.m["robot2"]->record().epoch};
}
}  // namespace

TEST(CoopMeetCopresence, NoPartWhileARobotIsAwayFromP)
{
    std::string how;
    const auto [away, back] = wanderWhileAgreeing(true, &how);
    EXPECT_EQ(away, 1u) << "the team must not part while robot1 is 12 m from P";
    EXPECT_EQ(back, 2u) << "parts once every robot is at P at the same time";
    EXPECT_EQ(how, "full_ack");
}

TEST(CoopMeetCopresence, OffPartsWithARobotAway)
{
    const auto [away, back] = wanderWhileAgreeing(false, nullptr);
    EXPECT_EQ(away, 2u) << "old behaviour: acknowledgements are message-only";
    EXPECT_EQ(back, 2u);
}

TEST(CoopMeetCopresence, GatherPullsBackBeyondNearRegionNotMatchRadius)
{
    Params P = meetParams();
    P.meet_window = true;
    P.meet_copresence = true;
    Steer s(P);
    SteerInput in = apartIn(1000, 12.0, 1100);   // way to P 12 m: beyond near_region_m (10), within match_radius_m (15)
    in.meet_apart = false;
    in.meet_gather = true;
    in.assigned = false;                        // nothing to yield to: the meeting owns the robot
    in.key.clear();
    in.meet_ahead = {5, 5};
    const SteerOutput o = s.step(in);
    EXPECT_TRUE(o.target);
    EXPECT_TRUE(hasEvent(o, "gather_pull_back"));
    P.meet_copresence = false;
    Steer s2(P);
    EXPECT_FALSE(hasEvent(s2.step(in), "gather_pull_back")) << "off: only beyond match_radius_m";
}
