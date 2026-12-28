// Cooperative exploration, part B: the CBBA receive rule (Choi, Brunet, How 2009, Table 1), the message encoding and
// the agent in a synchronous loop.
#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "coop_synthetic.hpp"
#include "skid_slam/coop/cbba.hpp"
#include "skid_slam/coop/wire.hpp"

using namespace skid_slam::coop;

namespace {
// i = receiver "r1", k = sender "r2", m = "r3", n = "r4"
const std::string I = "r1", K = "r2", M = "r3", N = "r4", NONE = "";
Action act(const std::string& zk, double yk, const std::string& zi, double yi, Stamps sk = {}, Stamps si = {})
{
    return decide(K, I, zk, yk, zi, yi, sk, si);
}
const Stamps newer3{{M, 5}}, older3{{M, 1}};  // k's stamp of m: 5 or 1; i's: 3
const Stamps i3{{M, 3}, {N, 3}};
}  // namespace

TEST(CoopCbbaRule, SenderThinksItWins)
{
    EXPECT_EQ(act(K, 10, I, 5), Action::Update);
    EXPECT_EQ(act(K, 5, I, 10), Action::Leave);
    EXPECT_EQ(act(K, 5, I, 5), Action::Leave);  // tie: "r1" < "r2", i keeps it
    EXPECT_EQ(act(K, 5, K, 9), Action::Update);
    EXPECT_EQ(act(K, 5, NONE, 0), Action::Update);
    EXPECT_EQ(act(K, 5, M, 9, newer3, i3), Action::Update);  // newer about m
    EXPECT_EQ(act(K, 10, M, 9, older3, i3), Action::Update); // higher bid
    EXPECT_EQ(act(K, 5, M, 9, older3, i3), Action::Leave);
}

TEST(CoopCbbaRule, SenderThinksReceiverWins)
{
    EXPECT_EQ(act(I, 5, I, 5), Action::Leave);
    EXPECT_EQ(act(I, 5, K, 5), Action::Reset);
    EXPECT_EQ(act(I, 5, M, 5, newer3, i3), Action::Reset);
    EXPECT_EQ(act(I, 5, M, 5, older3, i3), Action::Leave);
    EXPECT_EQ(act(I, 5, NONE, 0), Action::Leave);
}

TEST(CoopCbbaRule, SenderThinksAThirdWins)
{
    EXPECT_EQ(act(M, 10, I, 5, newer3, i3), Action::Update);
    EXPECT_EQ(act(M, 4, I, 5, newer3, i3), Action::Leave);   // newer but lower
    EXPECT_EQ(act(M, 10, I, 5, older3, i3), Action::Leave);  // higher but older
    EXPECT_EQ(act(M, 5, K, 5, newer3, i3), Action::Update);
    EXPECT_EQ(act(M, 5, K, 5, older3, i3), Action::Reset);
    EXPECT_EQ(act(M, 5, M, 3, newer3, i3), Action::Update);
    EXPECT_EQ(act(M, 5, M, 3, older3, i3), Action::Leave);
    EXPECT_EQ(act(M, 5, NONE, 0, newer3, i3), Action::Update);
    EXPECT_EQ(act(M, 5, NONE, 0, older3, i3), Action::Leave);
    // receiver thinks a fourth robot n wins
    EXPECT_EQ(act(M, 1, N, 9, {{M, 5}, {N, 5}}, i3), Action::Update);  // newer about m and n
    EXPECT_EQ(act(M, 9, N, 1, {{M, 5}, {N, 1}}, i3), Action::Update);  // newer about m and higher
    EXPECT_EQ(act(M, 1, N, 9, {{M, 5}, {N, 1}}, i3), Action::Leave);
    // newer about n, i newer about m: reset (the case feas2x.py's table misses)
    EXPECT_EQ(act(M, 1, N, 9, {{M, 1}, {N, 5}}, i3), Action::Reset);
    EXPECT_EQ(act(M, 1, N, 9, {{M, 1}, {N, 1}}, i3), Action::Leave);
}

TEST(CoopCbbaRule, SenderThinksNobodyWins)
{
    EXPECT_EQ(act(NONE, 0, I, 5), Action::Leave);
    EXPECT_EQ(act(NONE, 0, K, 5), Action::Update);
    EXPECT_EQ(act(NONE, 0, M, 5, newer3, i3), Action::Update);
    EXPECT_EQ(act(NONE, 0, M, 5, older3, i3), Action::Leave);
    EXPECT_EQ(act(NONE, 0, NONE, 0), Action::Leave);
}

TEST(CoopCbbaWire, AuctionRoundTrip)
{
    AuctionMsg m;
    m.sender = "robot2";
    m.round = 7;
    m.stamp = 123.25;
    m.body.step_m = 0.1;
    m.body.along_deg = 12;
    m.body.across_deg = 10;
    m.stamps = {{"robot1", 120.5}, {"robot2", 123.25}};
    m.ads = {{"robot2:7:0", {1.5, -2.25}, 812.5}, {"robot2:7:1", {30, 4}, 400}};
    m.bids = {{"robot2:7:0", 512.25, "robot2"}, {"robot1:7:3", 0, ""}};
    m.path = {"robot2:7:0"};
    auto b = encodeAuction(m);
    AuctionMsg d = decodeAuction(b);
    EXPECT_EQ(d.sender, m.sender);
    EXPECT_EQ(d.round, 7u);
    EXPECT_DOUBLE_EQ(d.stamp, 123.25);
    EXPECT_FLOAT_EQ(float(d.body.across_deg), 10.f);
    EXPECT_EQ(d.stamps, m.stamps);
    ASSERT_EQ(d.ads.size(), 2u);
    EXPECT_EQ(d.ads[1].key, "robot2:7:1");
    EXPECT_FLOAT_EQ(float(d.ads[0].centre.y()), -2.25f);
    ASSERT_EQ(d.bids.size(), 2u);
    EXPECT_EQ(d.bids[0].z, "robot2");
    EXPECT_DOUBLE_EQ(d.bids[0].y, 512.25);
    EXPECT_EQ(d.path, m.path);
    b.resize(b.size() - 3);
    EXPECT_THROW(decodeAuction(b), std::runtime_error);
}

// ---- agents in a synchronous loop: every message reaches everyone at the next step ----
namespace {
struct Loop
{
    std::vector<std::unique_ptr<Agent>> ag;
    void step(double t)
    {
        std::vector<AuctionMsg> q;
        for (auto& a : ag)
            if (auto m = a->poll(t)) q.push_back(decodeAuction(encodeAuction(*m)));
        for (const auto& m : q)
            for (auto& a : ag) a->receive(m, t);
        for (auto& a : ag) a->target(t);
    }
};
}  // namespace

TEST(CoopCbbaAgent, ThreeRobotsAgreeWithoutConflicts)
{
    synth::World W = synth::grid(12, 1);
    Loop L;
    for (int r = 0; r < 3; ++r) L.ag.push_back(synth::agent(W, r, Params()));
    synth::joinAll(L.ag, 0.0);
    for (double t = 0; t < 10; t += 0.05) L.step(t);
    auto rep = synth::check(L.ag);
    EXPECT_TRUE(rep.ok) << rep.text;
    for (auto& a : L.ag) {
        auto t = a->target(10);
        if (t) std::printf("%s first %s (%.1f %.1f) path %zu\n", a->name().c_str(), t->key.c_str(), t->centre.x(), t->centre.y(), a->path().size());
    }
    EXPECT_EQ(rep.robots_with_target, 3);
    EXPECT_EQ(rep.dup_place, 0);
    // close to the best assignment of the same bundle values
    EXPECT_GT(synth::teamValue(W, L.ag, Params()), 0.9 * synth::greedyTeamValue(W, Params()));
}

TEST(CoopCbbaAgent, BusyRobotsKeepTheirFirstRegionInANewRound)
{
    synth::World W = synth::grid(12, 2);
    Loop L;
    for (int r = 0; r < 3; ++r) L.ag.push_back(synth::agent(W, r, Params()));
    synth::joinAll(L.ag, 0.0);
    for (double t = 0; t < 10; t += 0.05) L.step(t);
    auto c1 = L.ag[1]->target(10.0)->centre, c2 = L.ag[2]->target(10.0)->centre;
    L.ag[0]->trigger(10.0, "region done");
    for (double t = 10; t < 20; t += 0.05) L.step(t);
    EXPECT_EQ(L.ag[1]->round(), L.ag[0]->round());
    EXPECT_LT((L.ag[1]->target(20.0)->centre - c1).norm(), 1e-6);
    EXPECT_LT((L.ag[2]->target(20.0)->centre - c2).norm(), 1e-6);
    EXPECT_TRUE(synth::check(L.ag).ok);
}

TEST(CoopCbbaAgent, DrivesAfterFiveSecondsWithoutAnAnswer)
{
    synth::World W = synth::grid(6, 3);
    auto a = synth::agent(W, 0, Params());
    a->setTeam(0.0, {{"robot2", Eigen::Matrix4d::Identity()}});
    EXPECT_FALSE(a->target(4.9).has_value());
    auto t = a->target(5.0);
    ASSERT_TRUE(t.has_value());
    EXPECT_FALSE(t->agreed);
}

TEST(CoopCbbaAgent, FirstRegionLimitIsLiftedWhenTheRobotGetsNone)
{
    // one region only, near the Scout, 100 s away for the ANYmal-like robot 1 (limit 60 s here): the Scout wins it;
    // the other robot lifts its limit 5 s into the round and bids on the rest
    synth::World W;
    W.robots = {{{0, 0}, 1.0, false}, {{0, 0}, 0.25, true}};
    W.regions = {{{20, 0}, 3000}, {{-40, 0}, 900}};
    Params P;
    P.first_limit_s = 60;
    P.bundle_max = 1;
    Loop L;
    for (int r = 0; r < 2; ++r) L.ag.push_back(synth::agent(W, r, P));
    synth::joinAll(L.ag, 0.0);
    for (double t = 0; t < 10; t += 0.05) L.step(t);
    ASSERT_TRUE(L.ag[0]->target(10).has_value());
    ASSERT_TRUE(L.ag[1]->target(10).has_value()) << "the limit was lifted";
    EXPECT_NE(L.ag[0]->target(10)->key, L.ag[1]->target(10)->key);
}

TEST(CoopCbbaAgent, OneToOneMatchingNeverPutsTwoOwnRegionsUnderOneKey)
{
    // the default matching rule (Params::match_one_to_one): different lists per robot, still one agreement
    Params P;
    EXPECT_TRUE(P.match_one_to_one);
    synth::World W = synth::grid(12, 3);
    Loop L;
    for (int r = 0; r < 3; ++r) L.ag.push_back(synth::agent(W, r, P, 7));
    synth::joinAll(L.ag, 0.0);
    for (double t = 0; t < 10; t += 0.05) L.step(t);
    auto rep = synth::check(L.ag);
    EXPECT_TRUE(rep.ok) << rep.text;
    for (auto& a : L.ag) {
        std::set<std::string> seen;
        for (const auto& k : a->ownKeys()) {
            if (k.empty()) continue;
            EXPECT_TRUE(seen.insert(k).second) << a->name() << ": two own regions under " << k;
        }
    }
    // the first rule merges pieces of one list when they are within 15 m
    Params D;
    D.match_one_to_one = false;
    Loop L2;
    for (int r = 0; r < 3; ++r) L2.ag.push_back(synth::agent(W, r, D, 7));
    synth::joinAll(L2.ag, 0.0);
    for (double t = 0; t < 10; t += 0.05) L2.step(t);
    int shared = 0;
    for (auto& a : L2.ag) {
        std::map<std::string, int> c;
        for (const auto& k : a->ownKeys())
            if (!k.empty() && ++c[k] == 2) ++shared;
    }
    std::printf("first rule: %d keys hold two or more regions of one robot\n", shared);
}

TEST(CoopCbbaAgent, TwoPiecesOfOneRobotKeepTheirOwnKeys)
{
    // three pieces of one robot within 15 m of each other (a region split at 15 m): the first rule puts them under one
    // key (only the largest is bid on); one to one gives each piece its own key
    for (bool one : {false, true}) {
        Params P;
        P.match_one_to_one = one;
        synth::World W;
        W.robots = {{Eigen::Vector2d(0, 0), 0.5, false}, {Eigen::Vector2d(40, 0), 0.5, false}};
        W.regions = {{Eigen::Vector2d(10, 0), 3000}, {Eigen::Vector2d(20, 0), 2000}, {Eigen::Vector2d(15, 1), 2500}};
        Loop L;
        for (int r = 0; r < 2; ++r) L.ag.push_back(synth::agent(W, r, P));  // both see the same three pieces
        synth::joinAll(L.ag, 0.0);
        for (double t = 0; t < 2; t += 0.05) L.step(t);
        std::set<std::string> k(L.ag[0]->ownKeys().begin(), L.ag[0]->ownKeys().end());
        k.erase("");
        EXPECT_EQ(k.size(), one ? 3u : 1u) << (one ? "one to one" : "first rule");
    }
}

// Pin fix (Params::no_exhausted_pin, SKID_COOP_NO_EXHAUSTED_PIN): the 2FQ3AA drone case. It gave back (58.8, 5.2) as
// exhausted, drove to (73.2, 2.8), and a join while driving pinned it back to (58.8, 5.2), 14.6 m from its target.
namespace {
std::string pinAfterExhausted(bool fix)
{
    Params P;
    P.no_exhausted_pin = fix;
    auto regions = std::make_shared<std::vector<Eigen::Vector2d>>();
    Agent a("robot3", P, skid_slam::coop::Body(), [regions]() {
        OwnRegions o;
        for (const auto& c : *regions) { o.centre.push_back(c); o.gain_m3.push_back(1500); }
        o.value = [regions](const std::vector<int>& path) {
            double v = 0;
            for (int i : path) v += 1000.0 / (1.0 + (*regions)[i].norm() / 100.0);
            return v;
        };
        return o;
    });
    std::map<std::string, Eigen::Matrix4d> team{{"robot1", Eigen::Matrix4d::Identity()}};
    *regions = {{58.8, 5.2}};
    a.setTeam(0.0, team);                       // round 1
    auto t = a.target(10.0);                    // start_after_s passed: drives to (58.8, 5.2)
    EXPECT_TRUE(t && (t->centre - Eigen::Vector2d(58.8, 5.2)).norm() < 1e-3);
    *regions = {{73.2, 2.8}};
    a.trigger(20.0, "exhausted");               // round 2
    t = a.target(30.0);
    EXPECT_TRUE(t && (t->centre - Eigen::Vector2d(73.2, 2.8)).norm() < 1e-3);
    *regions = {{58.8, 5.2}, {120.0, 40.0}};    // the next round: only the spent spot is within 15 m of the target
    team["robot2"] = Eigen::Matrix4d::Identity();
    a.setTeam(40.0, team);                      // a join while driving: busy, pin
    return a.pinned();
}
}  // namespace

TEST(CoopCbbaAgent, PinFixNeverPinsBackToAnExhaustedRegion)
{
    EXPECT_EQ(pinAfterExhausted(false), "robot3:3:0") << "as in 2FQ3AA: pinned back to the exhausted spot";
    EXPECT_EQ(pinAfterExhausted(true), "") << "fix: not pinned";
}

TEST(CoopCbbaAgent, PinFixStillPinsTheRegionAtTheTarget)
{
    Params P;
    P.no_exhausted_pin = true;
    auto regions = std::make_shared<std::vector<Eigen::Vector2d>>();
    Agent a("robot3", P, skid_slam::coop::Body(), [regions]() {
        OwnRegions o;
        for (const auto& c : *regions) { o.centre.push_back(c); o.gain_m3.push_back(1500); }
        o.value = [](const std::vector<int>& path) { return 100.0 * path.size(); };
        return o;
    });
    std::map<std::string, Eigen::Matrix4d> team{{"robot1", Eigen::Matrix4d::Identity()}};
    *regions = {{58.8, 5.2}};
    a.setTeam(0.0, team);
    a.target(10.0);
    *regions = {{73.2, 2.8}};
    a.trigger(20.0, "exhausted");
    a.target(30.0);
    *regions = {{58.8, 5.2}, {72.0, 3.5}};      // the target's region moved 1.4 m: still pinned
    team["robot2"] = Eigen::Matrix4d::Identity();
    a.setTeam(40.0, team);
    EXPECT_EQ(a.pinned(), "robot3:3:1");
}

// Unreachable give-back (Params::unreachable_giveback): after the steer gave a region back as unreachable the node
// calls avoid(centre, R, now + unreachable_block_s), R = that region's extent + unreachable_margin_m; the robot bids on
// none of its regions whose centre lies within R of it until then, and is not pinned there.
namespace {
std::unique_ptr<Agent> twoRegionAgent(const Params& P, std::shared_ptr<std::vector<Eigen::Vector2d>> regions)
{
    return std::make_unique<Agent>("robot2", P, skid_slam::coop::Body(), [regions]() {
        OwnRegions o;
        for (const auto& c : *regions) { o.centre.push_back(c); o.gain_m3.push_back(1500); }
        o.value = [regions](const std::vector<int>& path) {   // nearer regions are worth more
            double v = 0;
            for (int i : path) v += 1000.0 / (1.0 + (*regions)[i].norm() / 10.0);
            return v;
        };
        return o;
    });
}
}  // namespace

TEST(CoopCbbaAgent, UnreachableZoneKeepsTheRobotOffForBlockTime)
{
    Params P;
    P.unreachable_giveback = true;
    P.bundle_max = 1;
    auto regions = std::make_shared<std::vector<Eigen::Vector2d>>();
    auto a = twoRegionAgent(P, regions);
    std::map<std::string, Eigen::Matrix4d> team{{"robot1", Eigen::Matrix4d::Identity()}};
    // GY0ilI-like: the region at the fall slope (74.8, -9.2) is nearer than the other one
    const Eigen::Vector2d slope(74.8, -9.2), on(100.0, 60.0), beside(74.8, -12.4);  // beside: 3.2 m away
    *regions = {slope, on};
    a->setTeam(0.0, team);
    auto t = a->target(10.0);
    ASSERT_TRUE(t.has_value());
    EXPECT_NEAR((t->centre - slope).norm(), 0.0, 1e-3) << "without a zone: the nearer region";
    a->avoid(slope, 9.07, 725.0 + 300.0);                // GY0ilI: extent 8.62 + 0.45 m
    *regions = {beside, on};
    a->trigger(725.0, "unreachable");
    t = a->target(735.0);
    ASSERT_TRUE(t.has_value());
    EXPECT_NEAR((t->centre - on).norm(), 0.0, 1e-3) << "within R of the zone: not bid on";
    EXPECT_TRUE(a->avoided(beside));
    EXPECT_FALSE(a->avoided(on));
    a->trigger(1026.0, "no_progress");                 // 301 s later: the zone has expired
    t = a->target(1036.0);
    ASSERT_TRUE(t.has_value());
    EXPECT_NEAR((t->centre - beside).norm(), 0.0, 1e-3);
    EXPECT_FALSE(a->avoided(beside));
}

TEST(CoopCbbaAgent, UnreachableZoneIsNotPinnedByABusyRobot)
{
    Params P;
    P.unreachable_giveback = true;
    auto regions = std::make_shared<std::vector<Eigen::Vector2d>>();
    auto a = twoRegionAgent(P, regions);
    std::map<std::string, Eigen::Matrix4d> team{{"robot1", Eigen::Matrix4d::Identity()}};
    const Eigen::Vector2d slope(74.8, -9.2);
    *regions = {slope};
    a->setTeam(0.0, team);
    ASSERT_TRUE(a->target(10.0).has_value());          // driving to the slope region
    a->avoid(slope, 9.07, 500.0);                      // (as if the steer gave it back; no new round yet)
    team["robot3"] = Eigen::Matrix4d::Identity();
    a->setTeam(20.0, team);                            // a join while driving: busy, would pin the region
    EXPECT_EQ(a->pinned(), "");
    EXPECT_FALSE(a->target(30.0).has_value()) << "its only region lies in the zone";
}

TEST(CoopCbbaAgent, UnreachableZoneRadiusIsPerRegion)
{
    Params P;
    P.unreachable_giveback = true;
    auto regions = std::make_shared<std::vector<Eigen::Vector2d>>();
    auto a = twoRegionAgent(P, regions);
    const Eigen::Vector2d small(0.0, 0.0), big(50.0, 0.0);
    a->avoid(small, 1.45, 100.0);                      // a small region: extent 1.0 + 0.45 m
    a->avoid(big, 9.07, 100.0);                        // the GY0ilI region: 8.62 + 0.45 m
    EXPECT_TRUE(a->avoided({1.4, 0.0}));
    EXPECT_FALSE(a->avoided({3.2, 0.0})) << "3.2 m from a small region's centre: outside its own R";
    EXPECT_TRUE(a->avoided({53.2, 0.0}));
    EXPECT_TRUE(a->avoided({59.0, 0.0}));
    EXPECT_FALSE(a->avoided({59.2, 0.0}));
}

TEST(CoopCbbaAgent, ZonesWithoutAnEndStayUntilTheyAreEnded)
{
    Params P;
    auto regions = std::make_shared<std::vector<Eigen::Vector2d>>();
    auto a = twoRegionAgent(P, regions);
    a->avoid({0, 0}, 5.0, std::numeric_limits<double>::infinity());   // no_route_giveback: until the planner's word ends
    a->avoid({50, 0}, 5.0, 1000.0);                                   // another give-back's zone, with its own end
    a->trigger(900.0, "no_progress");
    EXPECT_TRUE(a->avoided({1, 0}));
    a->endAvoids();
    EXPECT_FALSE(a->avoided({1, 0}));
    EXPECT_TRUE(a->avoided({51, 0}));
}

// ---- keep_target (SKID_COOP_KEEP_TARGET) -----------------------------------------------------------------------------
namespace {
// the Scout (robot1) and an ANYmal-like robot2 whose only region left is outside its first-region limit: it holds A
// after lifting the limit; then the Scout starts a round
struct KeepWorld
{
    Loop L;
    Eigen::Vector2d a;
    explicit KeepWorld(bool keep)
    {
        synth::World W;
        W.robots = {{{0, 0}, 1.0, false}, {{0, 0}, 0.25, true}};
        W.regions = {{{20, 0}, 3000}, {{-40, 0}, 900}};
        Params P;
        P.first_limit_s = 60;
        P.keep_target = keep;
        for (int r = 0; r < 2; ++r) L.ag.push_back(synth::agent(W, r, P));
        synth::joinAll(L.ag, 0.0);
        for (double t = 0; t < 10; t += 0.05) L.step(t);
        a = L.ag[1]->target(10)->centre;
    }
};
}  // namespace

TEST(CoopCbbaAgent, KeepTargetHoldsTheRegionThroughATeammatesRound)
{
    for (const char* reason : {"free_stall", "fusion_complete_map_ready"}) {
        KeepWorld K(true);
        K.L.ag[1]->hold(K.a);
        K.L.ag[0]->trigger(10.0, reason);
        for (double t = 10; t < 20; t += 0.05) {
            K.L.step(t);
            if (K.L.ag[1]->round() == K.L.ag[0]->round()) {  // in the teammate's round: the same region at every step
                auto tg = K.L.ag[1]->target(t);
                ASSERT_TRUE(tg.has_value()) << reason << " t=" << t;
                EXPECT_LT((tg->centre - K.a).norm(), 1e-6) << reason << " t=" << t;
                EXPECT_FALSE(K.L.ag[1]->pinned().empty());
            }
        }
        // the teammate that started the round did not win the held region
        auto t0 = K.L.ag[0]->target(20.0);
        ASSERT_TRUE(t0.has_value());
        EXPECT_GT((t0->centre - K.a).norm(), 1.0);
        EXPECT_NE(t0->key, K.L.ag[1]->target(20.0)->key);
        EXPECT_TRUE(synth::check(K.L.ag).ok);
    }
}

// free_local: robot 1 explores freely at the origin; robot 0 starts a round. Regions: one 5 m from robot 1 (inside
// near_region_m), one 20 m and one 40 m away.
namespace
{
struct FreeWorld
{
    Loop L;
    explicit FreeWorld(bool local)
    {
        synth::World W;
        W.robots = {{{30, 0}, 1.0, false}, {{0, 0}, 1.0, false}};
        W.regions = {{{5, 0}, 3000}, {{-20, 0}, 2000}, {{-40, 0}, 900}};
        Params P;
        P.free_local = local;
        for (int r = 0; r < 2; ++r) L.ag.push_back(synth::agent(W, r, P));
        synth::joinAll(L.ag, 0.0);
        for (double t = 0; t < 10; t += 0.05) L.step(t);
    }
    void round(const char* reason, int starter)
    {
        L.ag[starter]->trigger(10.0, reason);
        for (double t = 10; t < 20; t += 0.05) L.step(t);
    }
};
}  // namespace

TEST(CoopCbbaAgent, FreeLocalAFreeExplorerWinsNothingFartherThanNear)
{
    FreeWorld F(true);
    F.L.ag[1]->freeAt(Eigen::Vector2d(0, 0));
    F.round("fusion_complete_map_ready", 0);
    ASSERT_EQ(F.L.ag[1]->round(), F.L.ag[0]->round());
    EXPECT_TRUE(F.L.ag[1]->localOnly());
    EXPECT_FALSE(F.L.ag[0]->localOnly());  // the robot that started the round bids as before
    for (const auto& k : F.L.ag[1]->path()) {
        auto c = F.L.ag[1]->centreOf(k);
        ASSERT_TRUE(c.has_value());
        EXPECT_LE(c->norm(), 10.0) << k;
    }
    EXPECT_EQ(F.L.ag[1]->path().size(), 1u);  // only the region 5 m away
    EXPECT_TRUE(synth::check(F.L.ag).ok);
}

TEST(CoopCbbaAgent, FreeLocalATeammateDoesNotWinAroundTheFreeExplorer)
{
    FreeWorld F(true);
    F.L.ag[1]->freeAt(Eigen::Vector2d(0, 0));
    F.round("free_stall", 0);
    for (const auto& k : F.L.ag[0]->path()) {
        auto c = F.L.ag[0]->centreOf(k);
        ASSERT_TRUE(c.has_value());
        EXPECT_GT(c->norm(), 10.0) << k;  // not the region 5 m from the free explorer
    }
    EXPECT_EQ(F.L.ag[0]->path().size(), 2u);  // the two far regions go to the robot that will travel
    EXPECT_TRUE(synth::check(F.L.ag).ok);
}

TEST(CoopCbbaAgent, FreeLocalEndsWithTheRoundAndNotInItsOwnRound)
{
    FreeWorld F(true);
    F.L.ag[1]->freeAt(Eigen::Vector2d(0, 0));
    F.round("free_stall", 0);
    ASSERT_TRUE(F.L.ag[1]->localOnly());
    F.L.ag[1]->trigger(20.0, "fusion_complete_map_ready");  // its own meeting: it bids on everything again
    for (double t = 20; t < 30; t += 0.05) F.L.step(t);
    EXPECT_FALSE(F.L.ag[1]->localOnly());
    EXPECT_FALSE(F.L.ag[0]->localOnly());
    // the same result as a team that never had the switch: nothing is left over from the claim
    FreeWorld G(false);
    G.round("free_stall", 0);
    G.L.ag[1]->trigger(20.0, "fusion_complete_map_ready");
    for (double t = 20; t < 30; t += 0.05) G.L.step(t);
    for (int r = 0; r < 2; ++r) {
        ASSERT_EQ(F.L.ag[r]->path().size(), G.L.ag[r]->path().size());
        for (std::size_t i = 0; i < F.L.ag[r]->path().size(); ++i)
            EXPECT_LT((*F.L.ag[r]->centreOf(F.L.ag[r]->path()[i]) - *G.L.ag[r]->centreOf(G.L.ag[r]->path()[i])).norm(), 1e-6);
    }
    EXPECT_TRUE(synth::check(F.L.ag).ok);
}

// SKID_AERIAL_ESCAPE_BY_TIME: a robot that is stuck gives back what it holds in one round and bids on nothing until it is free
TEST(CoopCbbaAgent, AStuckRobotHoldsNothingAndTheOthersTakeItsRegions)
{
    FreeWorld F(false);
    auto& stuck = *F.L.ag[1];
    ASSERT_FALSE(stuck.bundle().empty());
    const auto held = *stuck.keyCentre(stuck.bundle()[0]);
    stuck.sitOut(true);
    EXPECT_FALSE(stuck.bundle().empty());   // dropped by a round, so that everybody hears of it
    stuck.trigger(10.0, "stuck");
    double t = 10;
    for (; t < 30; t += 0.05) {
        F.L.step(t);
        ASSERT_TRUE(stuck.bundle().empty()) << t;
        ASSERT_FALSE(stuck.target(t).has_value()) << t;
    }
    bool taken = false;
    for (const auto& k : F.L.ag[0]->bundle()) taken = taken || (*F.L.ag[0]->keyCentre(k) - held).norm() < 1e-3;
    EXPECT_TRUE(taken);
    ASSERT_TRUE(F.L.ag[0]->target(t).has_value());
    F.L.ag[0]->trigger(t, "free_stall");   // a teammate's round: still no bid
    for (; t < 45; t += 0.05) { F.L.step(t); ASSERT_TRUE(stuck.bundle().empty()) << t; }
    stuck.sitOut(false);                    // free: not in the round that runs, but in the next
    for (; t < 60; t += 0.05) { F.L.step(t); ASSERT_TRUE(stuck.bundle().empty()) << t; }
    stuck.trigger(t, "free_stall");
    for (; t < 75; t += 0.05) F.L.step(t);
    EXPECT_FALSE(stuck.bundle().empty());
    EXPECT_TRUE(synth::check(F.L.ag).ok);
}

TEST(CoopCbbaAgent, FreeLocalNotAppliedWhileTravellingOrWithTheSwitchOff)
{
    FreeWorld A(true);  // not in free exploration (freeAt never set): as before
    A.round("free_stall", 0);
    EXPECT_FALSE(A.L.ag[1]->localOnly());
    FreeWorld B(false);  // switch off: freeAt has no effect
    B.L.ag[1]->freeAt(Eigen::Vector2d(0, 0));
    B.round("free_stall", 0);
    EXPECT_FALSE(B.L.ag[1]->localOnly());
    ASSERT_EQ(A.L.ag[1]->path(), B.L.ag[1]->path());
    ASSERT_EQ(A.L.ag[0]->path(), B.L.ag[0]->path());
}

TEST(CoopCbbaAgent, AMeetingIsOneAuctionBothRobotsTakePartIn)
{
    // robots 0 and 1 meet while robot 1 explores freely; robot 0 starts the meeting's round and robot 1 joins it
    FreeWorld F(true);
    F.L.ag[1]->freeAt(Eigen::Vector2d(0, 0));
    const std::uint32_t before = F.L.ag[1]->round();
    F.L.ag[0]->trigger(10.0, "fusion_complete_map_ready");
    auto m = F.L.ag[0]->poll(10.0);
    ASSERT_TRUE(m.has_value());
    F.L.ag[1]->join(decodeAuction(encodeAuction(*m)), 10.0);
    for (double t = 10; t < 20; t += 0.05) F.L.step(t);
    EXPECT_EQ(F.L.ag[0]->round(), before + 1);  // one round for the meeting
    EXPECT_EQ(F.L.ag[1]->round(), before + 1);
    EXPECT_EQ(F.L.ag[0]->role(), "starter");
    EXPECT_EQ(F.L.ag[1]->role(), "participant");
    EXPECT_EQ(F.L.ag[1]->heardFrom(), F.L.ag[0]->name());
    EXPECT_FALSE(F.L.ag[1]->localOnly());  // not a free explorer's local claim
    ASSERT_TRUE(F.L.ag[0]->target(20.0).has_value());  // both travel
    ASSERT_TRUE(F.L.ag[1]->target(20.0).has_value());
    EXPECT_NE(F.L.ag[0]->target(20.0)->key, F.L.ag[1]->target(20.0)->key);
    // the same assignment as when robot 1 had started the meeting's round itself
    FreeWorld G(true);
    G.round("fusion_complete_map_ready", 1);
    for (int r = 0; r < 2; ++r)
        EXPECT_LT((F.L.ag[r]->target(20.0)->centre - G.L.ag[r]->target(20.0)->centre).norm(), 1e-6) << r;
    EXPECT_TRUE(synth::check(F.L.ag).ok);
}

TEST(CoopCbbaAgent, RolesOfARound)
{
    FreeWorld F(true);
    F.L.ag[1]->freeAt(Eigen::Vector2d(0, 0));
    F.round("free_stall", 0);
    EXPECT_EQ(F.L.ag[0]->role(), "starter");
    EXPECT_EQ(F.L.ag[1]->role(), "free_local");
    KeepWorld K(true);
    K.L.ag[1]->hold(K.a);
    K.L.ag[0]->trigger(10.0, "free_stall");
    for (double t = 10; t < 20; t += 0.05) K.L.step(t);
    EXPECT_EQ(K.L.ag[1]->role(), "traveller_kept");
    KeepWorld A(false);
    A.L.ag[0]->trigger(10.0, "free_stall");
    for (double t = 10; t < 20; t += 0.05) A.L.step(t);
    EXPECT_EQ(A.L.ag[1]->role(), "adopt");
}

TEST(CoopCbbaAgent, WithoutKeepTargetTheLimitDropsThePin)
{
    KeepWorld K(false);  // the p3WO9U behaviour, unchanged with the switch off: the pin ends when the key changes
    K.L.ag[1]->hold(K.a);
    K.L.ag[0]->trigger(10.0, "free_stall");
    bool unpinned = false;
    for (double t = 10; t < 14; t += 0.05) {
        K.L.step(t);
        if (K.L.ag[1]->round() == K.L.ag[0]->round() && K.L.ag[1]->pinned().empty()) unpinned = true;
    }
    EXPECT_TRUE(unpinned);
}

TEST(CoopCbbaAgent, KeepTargetOwnTriggerReAuctions)
{
    KeepWorld K(true);
    K.L.ag[1]->hold(K.a);
    K.L.ag[1]->trigger(10.0, "fusion_complete_map_ready");  // its own meeting, or its own give-back
    EXPECT_TRUE(K.L.ag[1]->pinned().empty());
    for (double t = 10; t < 20; t += 0.05) K.L.step(t);
    EXPECT_TRUE(synth::check(K.L.ag).ok);
}

TEST(CoopCbbaAgent, KeepTargetDoesNotHoldARegionThatIsGone)
{
    KeepWorld K(true);
    K.L.ag[1]->hold(Eigen::Vector2d(500, 500));  // consumed: no own region within match_radius_m of it
    K.L.ag[0]->trigger(10.0, "free_stall");
    for (double t = 10; t < 20; t += 0.05) K.L.step(t);
    EXPECT_TRUE(K.L.ag[1]->pinned().empty());
    EXPECT_TRUE(synth::check(K.L.ag).ok);
}

TEST(CoopCbbaAgent, KeepTargetReleasedAfterArrivalIsNotPinnedByHold)
{
    KeepWorld K(true);
    K.L.ag[1]->hold(std::nullopt);  // arrived, free exploration
    K.L.ag[1]->trigger(10.0, "free_stall");
    EXPECT_TRUE(K.L.ag[1]->pinned().empty());
}

TEST(CoopCbbaAgent, ANewTeammateWithoutAJoinRoundLeavesTheRoundToTheCaller)
{
    synth::World W = synth::grid(6, 3);
    auto a = synth::agent(W, 0, Params());
    auto b = synth::agent(W, 0, Params());
    const std::map<std::string, Eigen::Matrix4d> team{{"robot2", Eigen::Matrix4d::Identity()}};
    a->setTeam(0.0, team);                    // as before: the newcomer starts a "join" round
    EXPECT_EQ(a->round(), 1);
    a->trigger(0.02, "fusion_complete_map_ready");
    EXPECT_EQ(a->round(), 2) << "the double seen in a run";
    b->setTeam(0.0, team, false);             // the caller starts the meeting's round itself
    EXPECT_EQ(b->round(), 0);
    b->trigger(0.02, "fusion_complete_map_ready");
    EXPECT_EQ(b->round(), 1);
    EXPECT_EQ(b->role(), "starter");
}

// ---- SKID_COOP_TARGET_SPACING, SKID_COOP_HEARD_ONLY -----------------------------------------------------------------
namespace {
// synth::World with an own region list per robot (KjRWlU, 351.7 s: the drone saw two regions where the others saw one)
std::unique_ptr<Agent> agentWith(const synth::World& W, int r, const std::vector<synth::Reg>& list, const Params& P)
{
    synth::World own = W;
    own.regions = list;
    return synth::agent(own, r, P);
}
// two first targets within match_radius_m
int samePlace(std::vector<std::unique_ptr<Agent>>& ag, double now) { return synth::check(ag, now).dup_place; }
}  // namespace

TEST(CoopTargetSpacing, AThirdRobotsTwoRegionsNoLongerHideOnePlace)
{
    for (bool on : {false, true}) {
        Params P;
        P.target_spacing = on;
        synth::World W;
        W.robots = {{{-19, 0}, 0.45, false}, {{23, 0}, 0.45, false}, {{0, 60}, 0.5, false}};
        Loop L;
        // robots 1 and 2 see one region each, 3 m apart; the drone two pieces, each nearest to one of them
        L.ag.push_back(agentWith(W, 0, {{{0, 0}, 4755}, {{-60, 0}, 900}}, P));
        L.ag.push_back(agentWith(W, 1, {{{3, 0}, 5035}, {{60, 0}, 900}}, P));
        L.ag.push_back(agentWith(W, 2, {{{-1.5, 0}, 1822}, {{4.5, 0}, 1065}, {{0, 70}, 7000}}, P));
        synth::joinAll(L.ag, 0.0);
        for (double t = 0; t < 10; t += 0.05) L.step(t);
        auto rep = synth::check(L.ag);
        EXPECT_TRUE(rep.ok) << rep.text;
        EXPECT_EQ(rep.dup_place, on ? 0 : 1);
        EXPECT_EQ(rep.robots_with_target, 3) << "the robot that yields takes its other region";
    }
}

// random worlds, different region lists, some worlds with regions closer than match_radius_m, lost messages: the
// agreement settles, no key is held twice, and no two robots hold regions within match_radius_m of each other
TEST(CoopTargetSpacing, SettlesWithoutConflictsAlsoWithLossAndDifferentLists)
{
    int off_same = 0, off_targets = 0, on_targets = 0;
    for (unsigned seed = 0; seed < 300; ++seed) {
        for (bool on : {false, true}) {
            std::mt19937 g(1000 + seed);
            std::uniform_real_distribution<double> u(-40, 40), gg(400, 5000), p01(0, 1);
            synth::World W;
            const int robots = 2 + int(seed % 3);
            for (int r = 0; r < robots; ++r) W.robots.push_back({{u(g), u(g)}, 0.25 + 0.1 * r, false});
            for (int i = 0; i < 14; ++i) W.regions.push_back({{u(g), u(g)}, gg(g)});  // many closer than 15 m
            Params P;
            P.target_spacing = on;
            Loop L;
            for (int r = 0; r < robots; ++r) L.ag.push_back(synth::agent(W, r, P, int(seed)));
            synth::joinAll(L.ag, 0.0);
            const double loss = (seed % 4) * 0.2;  // 0, 20, 40, 60 % of the messages, per receiver
            double settled = -1;
            for (double t = 0; t < 60; t += 0.1) {
                std::vector<AuctionMsg> q;
                for (auto& a : L.ag)
                    if (auto m = a->poll(t)) q.push_back(decodeAuction(encodeAuction(*m)));
                for (const auto& m : q)
                    for (auto& a : L.ag)
                        if (p01(g) >= loss) a->receive(m, t);
                double c = 0;
                for (auto& a : L.ag) c = std::max(c, a->changedAt());
                settled = c;
            }
            auto rep = synth::check(L.ag, 60.0);
            ASSERT_TRUE(rep.ok) << "seed " << seed << " on " << on << ": " << rep.text;
            EXPECT_LT(settled, 45.0) << "seed " << seed << " on " << on << ": still changing";
            if (!on) { off_same += rep.dup_place; off_targets += rep.robots_with_target; continue; }
            on_targets += rep.robots_with_target;
            EXPECT_EQ(rep.dup_place, 0) << "seed " << seed;
            for (std::size_t a = 0; a < L.ag.size(); ++a)
                for (std::size_t b = a + 1; b < L.ag.size(); ++b)
                    for (const auto& ka : L.ag[a]->bundle())
                        for (const auto& kb : L.ag[b]->bundle())
                            EXPECT_GT((*L.ag[a]->centreOf(ka) - *L.ag[b]->centreOf(kb)).norm(), P.match_radius_m)
                                << "seed " << seed << " " << ka << " " << kb;
        }
    }
    std::printf("same-place first targets with the switch off: %d; robots with a target off %d, on %d\n", off_same,
                off_targets, on_targets);
    EXPECT_GT(off_same, 0) << "the test worlds must contain the problem";
}

TEST(CoopHeardOnly, ATeammateOutOfReachIsNotWaitedFor)
{
    for (bool on : {false, true}) {
        Params P;
        P.heard_only = on;
        synth::World W = synth::grid(12, 1);
        Loop L;
        for (int r = 0; r < 3; ++r) L.ag.push_back(synth::agent(W, r, P));
        synth::joinAll(L.ag, 0.0);
        for (double t = 0; t < 10; t += 0.05) L.step(t);
        // robot3 leaves the radio range at 10 s; robot1 starts a round at 20 s
        auto gone = std::move(L.ag[2]);
        L.ag.pop_back();
        for (double t = 10; t < 20; t += 0.05) L.step(t);
        L.ag[0]->trigger(20.0, "past_predicted_arrival");
        double first = -1;
        bool agreed = false;
        for (double t = 20; t < 30 && first < 0; t += 0.05) {
            L.step(t);
            if (auto x = L.ag[0]->target(t)) { first = t; agreed = x->agreed; }
        }
        EXPECT_EQ(agreed, on);
        if (on) EXPECT_LT(first, 21.0);
        else EXPECT_GE(first, 25.0 - 1e-6);
    }
}

TEST(CoopHeardOnly, ATeammateStillInReachOrNotHeardYetIsWaitedFor)
{
    Params P;
    P.heard_only = true;
    synth::World W = synth::grid(6, 3);
    auto a = synth::agent(W, 0, P);
    a->setTeam(0.0, {{"robot2", Eigen::Matrix4d::Identity()}});
    EXPECT_FALSE(a->target(4.9).has_value()) << "never heard: up to start_after_s, as before";
    ASSERT_TRUE(a->target(5.0).has_value());
    EXPECT_FALSE(a->target(5.0)->agreed);
    // heard 1 s before the round: waited for until 3 s after that message
    auto b = synth::agent(W, 1, P);
    b->setTeam(6.0, {{"robot1", Eigen::Matrix4d::Identity()}});
    for (double t = 6; t < 6.3; t += 0.1) if (auto m = b->poll(t)) a->receive(*m, 9.0);
    a->trigger(10.0, "no_progress");
    EXPECT_FALSE(a->target(11.9).has_value());
    ASSERT_TRUE(a->target(12.1).has_value());
    EXPECT_FALSE(a->target(12.1)->agreed) << "nobody in reach: driving alone is not an agreement";
}

// SKID_COOP_GIVEBACK_ZONE: the zone holds for this robot only
TEST(CoopGivebackZone, AnotherRobotStillTakesTheRegion)
{
    synth::World W;
    W.robots = {{{0, 0}, 0.45, false}, {{60, 0}, 0.45, false}};
    W.regions = {{{10, 0}, 4000}};
    Loop L;
    for (int r = 0; r < 2; ++r) L.ag.push_back(synth::agent(W, r, Params()));
    synth::joinAll(L.ag, 0.0);
    for (double t = 0; t < 8; t += 0.05) L.step(t);
    ASSERT_TRUE(L.ag[0]->target(8).has_value());
    L.ag[0]->avoid({10, 0}, 15, 308);
    L.ag[0]->trigger(8, "past_predicted_arrival");
    for (double t = 8; t < 20; t += 0.05) L.step(t);
    EXPECT_FALSE(L.ag[0]->target(20).has_value());
    EXPECT_TRUE(L.ag[1]->target(20).has_value());
}

// a recorded auction (four robots, 351.7 s): the regions each robot saw, in the world frame, with their gain and the
// robot's own value of each as a first region (-1: outside the ANYmal's first-region limit). robot3 starts the round,
// robot2 and robot4 keep the region they travel to. Before: robot1 and robot2 both hold the place near (0, 6).
TEST(CoopTargetSpacing, RecordedAuctionOfFourRobots)
{
    struct Rec { Eigen::Vector2d c; double gain, value; };
    static const std::vector<std::vector<Rec>> kRec{
    {  // robot1
        {{-32.4, -35.5}, 1733, 896}, {{-40.4, -32.3}, 3839, 1674}, {{-2.2, 5.5}, 4755, 3320},
        {{-15.8, 3.0}, 2505, 1499}, {{-34.8, -17.1}, 2292, 1113}, {{-31.7, -8.3}, 2078, 1125},
        {{-25.3, -1.9}, 1528, 881}, {{19.5, -16.0}, 1916, 1434}, {{17.1, -5.6}, 4589, 3257}},
    {  // robot2
        {{-34.8, -30.7}, 5058, -1}, {{-30.8, -13.3}, 4271, -1}, {{-24.9, -4.7}, 5092, -1},
        {{-21.6, -40.9}, 4783, -1}, {{-18.9, -33.8}, 2329, -1}, {{1.2, 6.2}, 5036, 2932},
        {{21.6, -5.1}, 6222, 3056}},
    {  // robot3
        {{22.7, -5.8}, 7445, 5462}, {{16.0, 2.7}, 2403, 1792}, {{8.5, 5.6}, 1582, 1157},
        {{-14.7, -27.0}, 2081, 1205}, {{-9.9, 8.2}, 626, 405}, {{3.1, 7.1}, 1065, 738},
        {{-4.3, 7.5}, 1822, 1237}, {{-16.9, 10.1}, 3153, 1770}, {{-21.0, -22.8}, 3966, 2309},
        {{-33.8, -15.1}, 6266, 2963}, {{-37.3, -0.8}, 6107, 2612}, {{-29.5, 9.5}, 4368, 2075}},
    {  // robot4
        {{45.9, -31.4}, 6778, 2624}, {{-16.4, -7.9}, 4142, 2943}, {{-14.9, -20.0}, 4233, 3307},
        {{67.6, 4.5}, 3845, 1102}, {{64.4, -9.1}, 4111, 1351}, {{0.4, 8.8}, 5804, 4013},
        {{55.7, 19.0}, 2841, 817}},
    };
    for (bool on : {false, true}) {
        Params P;
        P.keep_target = P.release_on_arrival = true;
        P.target_spacing = on;
        P.bundle_max = 1;
        Loop L;
        for (std::size_t r = 0; r < kRec.size(); ++r)
            L.ag.push_back(std::make_unique<Agent>(synth::name(int(r)), P, Body(), [r]() {
                OwnRegions o;
                for (const auto& x : kRec[r]) { o.centre.push_back(x.c); o.gain_m3.push_back(x.gain); }
                o.value = [r](const std::vector<int>& p) {
                    if (p.empty()) return 0.0;
                    const double v = kRec[r][p[0]].value;
                    return v < 0 ? -std::numeric_limits<double>::infinity() : v;
                };
                return o;
            }));
        // everyone is in one team before the round
        for (auto& a : L.ag) {
            std::map<std::string, Eigen::Matrix4d> team;
            for (auto& b : L.ag)
                if (b != a) team[b->name()] = Eigen::Matrix4d::Identity();
            a->setTeam(0, team, false);
        }
        for (double t = 0; t < 10; t += 0.05) L.step(t);
        L.ag[1]->hold(Eigen::Vector2d(1.2, 6.2));
        L.ag[3]->hold(Eigen::Vector2d(45.9, -31.4));
        L.ag[2]->trigger(10, "consumed");
        for (double t = 10; t < 20; t += 0.05) L.step(t);
        auto rep = synth::check(L.ag, 20);
        EXPECT_TRUE(rep.ok) << rep.text;
        EXPECT_EQ(rep.robots_with_target, 4);
        EXPECT_EQ(rep.dup_place, on ? 0 : 1);
        EXPECT_LT((L.ag[1]->target(20)->centre - Eigen::Vector2d(1.2, 6.2)).norm(), 1e-6) << "the traveller keeps its region";
        const Eigen::Vector2d c = L.ag[0]->target(20)->centre;
        if (!on) EXPECT_LT((c - Eigen::Vector2d(-2.2, 5.5)).norm(), 1e-6) << "as recorded";
        else EXPECT_GT((c - Eigen::Vector2d(1.2, 6.2)).norm(), P.match_radius_m);
    }
}
