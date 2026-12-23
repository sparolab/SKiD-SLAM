// Cooperative exploration, check B: CBBA agreement between three (or four) robots, each in its own thread, over a lossy and
// delayed message bus (bytes encoded as on the link). Late and lost messages, one robot joining late, different region
// lists per robot, a new round while robots are busy, and no answer at all.
//
// Time: simulated seconds = real seconds x kSpeedup (the agents only see `now`).
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <mutex>
#include <thread>

#include "coop_synthetic.hpp"
#include "skid_slam/coop/wire.hpp"

using namespace skid_slam::coop;

namespace {

constexpr double kSpeedup = 5.0;

class Bus
{
public:
    Bus(double loss, double max_delay, unsigned seed) : loss_(loss), delay_(max_delay), g_(seed) {}
    void send(int from, int n, const std::vector<std::uint8_t>& b, double now)
    {
        std::lock_guard<std::mutex> l(m_);
        std::uniform_real_distribution<double> u(0, 1);
        for (int to = 0; to < n; ++to) {
            if (to == from) continue;
            ++sent;
            bytes += b.size();
            if (u(g_) < loss_) { ++lost; continue; }
            q_.push_back({now + u(g_) * delay_, to, b});
        }
    }
    std::vector<std::vector<std::uint8_t>> take(int to, double now)
    {
        std::lock_guard<std::mutex> l(m_);
        std::vector<std::vector<std::uint8_t>> out;
        for (auto it = q_.begin(); it != q_.end();) {
            if (it->to == to && it->at <= now) { out.push_back(std::move(it->b)); it = q_.erase(it); }
            else ++it;
        }
        return out;
    }
    std::size_t sent = 0, lost = 0, bytes = 0;

private:
    struct P { double at; int to; std::vector<std::uint8_t> b; };
    std::mutex m_;
    double loss_, delay_;
    std::mt19937 g_;
    std::vector<P> q_;
};

struct Scenario
{
    double loss = 0, max_delay = 0, duration = 40;
    std::vector<double> join_at = {0, 0, 0};   // when each robot is merged with the others (one entry per robot)
    int perturb_seed = -1;                     // different region lists
    double trigger_at = -1;                    // robot1 reports "region done"
    unsigned seed = 1;
};

struct Outcome
{
    synth::Report rep;
    double value = 0, greedy = 0;
    std::vector<double> first_drive;             // simulated time of the first target per robot (-1 none)
    std::vector<int> agreed;                     // target agreed by every teammate at the end
    std::vector<Eigen::Vector2d> before_trigger; // first targets just before the trigger
    std::vector<Eigen::Vector2d> end_target;
    std::size_t sent = 0, lost = 0, bytes = 0;
    double last_change = 0;
};

Outcome runScenario(const Scenario& S)
{
    const int n = int(S.join_at.size());
    synth::World W = synth::grid(12, S.seed, n);
    Params P;
    std::vector<std::unique_ptr<Agent>> ag;
    for (int r = 0; r < n; ++r) ag.push_back(synth::agent(W, r, P, S.perturb_seed));
    Bus bus(S.loss, S.max_delay, S.seed);
    Outcome o;
    o.first_drive.assign(n, -1);
    o.agreed.assign(n, 0);
    o.before_trigger.assign(n, Eigen::Vector2d::Constant(NAN));
    o.end_target.assign(n, Eigen::Vector2d::Constant(NAN));
    const auto t0 = std::chrono::steady_clock::now();
    auto now = [&]() { return kSpeedup * std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
    std::atomic<bool> trig_done{false};
    std::mutex om;
    auto body = [&](int r) {
        std::set<int> team;
        while (true) {
            const double t = now();
            if (t > S.duration) break;
            // merged: with every robot whose own join time has come (both sides see the join)
            std::set<int> want;
            if (t >= S.join_at[r])
                for (int m = 0; m < n; ++m)
                    if (m != r && t >= S.join_at[m]) want.insert(m);
            if (want != team) {
                team = want;
                std::map<std::string, Eigen::Matrix4d> T;
                for (int m : team) T[synth::name(m)] = Eigen::Matrix4d::Identity();
                ag[r]->setTeam(t, T);
            }
            for (auto& b : bus.take(r, t)) ag[r]->receive(decodeAuction(b), t);
            if (auto m = ag[r]->poll(t)) bus.send(r, n, encodeAuction(*m), t);
            if (r == 0 && S.trigger_at > 0 && t >= S.trigger_at && !trig_done) {
                trig_done = true;
                ag[0]->trigger(t, "region done");
            }
            auto tg = ag[r]->target(t);
            {
                std::lock_guard<std::mutex> l(om);
                if (tg && o.first_drive[r] < 0) o.first_drive[r] = t;
                if (tg && S.trigger_at > 0 && t < S.trigger_at) o.before_trigger[r] = tg->centre;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    };
    std::vector<std::thread> th;
    for (int r = 0; r < n; ++r) th.emplace_back(body, r);
    for (auto& t : th) t.join();
    o.rep = synth::check(ag, S.duration);
    for (int r = 0; r < n; ++r) {
        auto t = ag[r]->target(S.duration);
        if (t) { o.end_target[r] = t->centre; o.agreed[r] = t->agreed; }
        o.last_change = std::max(o.last_change, ag[r]->changedAt());
    }
    o.value = synth::teamValue(W, ag, P, S.perturb_seed);
    o.greedy = synth::greedyTeamValue(W, P);
    o.sent = bus.sent;
    o.lost = bus.lost;
    o.bytes = bus.bytes;
    std::ostringstream first, agreed;
    for (int r = 0; r < n; ++r) {
        char t[32];
        std::snprintf(t, sizeof(t), "%s%.1f", r ? " " : "", o.first_drive[r]);
        first << t;
        agreed << (r ? " " : "") << o.agreed[r];
    }
    std::printf("[harness] ok=%d %s targets=%d dup_key=%d dup_place=%d value/greedy=%.3f last_change=%.1fs "
                "first_drive=[%s] agreed=[%s] msgs=%zu lost=%zu bytes=%zu\n",
                int(o.rep.ok), o.rep.text.c_str(), o.rep.robots_with_target, o.rep.dup_key, o.rep.dup_place,
                o.value / std::max(o.greedy, 1e-9), o.last_change, first.str().c_str(), agreed.str().c_str(), o.sent,
                o.lost, o.bytes);
    return o;
}

}  // namespace

TEST(CoopHarness, IdealLink)
{
    Scenario S;
    S.duration = 20;
    Outcome o = runScenario(S);
    EXPECT_TRUE(o.rep.ok) << o.rep.text;
    EXPECT_EQ(o.rep.robots_with_target, 3);
    EXPECT_EQ(o.rep.dup_place, 0);
    EXPECT_GT(o.value, 0.9 * o.greedy);
    for (int r = 0; r < 3; ++r) {
        EXPECT_LT(o.first_drive[r], 5.0) << "every teammate answered: no need to wait 5 s";
        EXPECT_TRUE(o.agreed[r]);
    }
}

TEST(CoopHarness, LateAndLostMessages)
{
    for (unsigned seed : {1u, 2u, 3u}) {
        Scenario S;
        S.loss = 0.3;
        S.max_delay = 2.0;
        S.seed = seed;
        Outcome o = runScenario(S);
        EXPECT_TRUE(o.rep.ok) << "seed " << seed << ": " << o.rep.text;
        EXPECT_EQ(o.rep.robots_with_target, 3);
        EXPECT_EQ(o.rep.dup_key, 0);
        EXPECT_GT(o.value, 0.9 * o.greedy) << "seed " << seed;
    }
}

TEST(CoopHarness, OneRobotJoinsLate)
{
    Scenario S;
    S.loss = 0.3;
    S.max_delay = 2.0;
    S.join_at = {0, 0, 12};
    S.duration = 45;
    Outcome o = runScenario(S);
    EXPECT_TRUE(o.rep.ok) << o.rep.text;
    EXPECT_EQ(o.rep.robots_with_target, 3);
    EXPECT_GE(o.first_drive[2], 12.0);
    EXPECT_LT(o.first_drive[0], 12.0) << "the first two did not wait for the third";
}

TEST(CoopHarness, DifferentRegionLists)
{
    for (int seed : {4, 5, 6}) {
        Scenario S;
        S.loss = 0.3;
        S.max_delay = 2.0;
        S.perturb_seed = seed;
        S.join_at = {0, 0, 8};
        S.duration = 45;
        S.seed = unsigned(seed);
        Outcome o = runScenario(S);
        EXPECT_TRUE(o.rep.ok) << "seed " << seed << ": " << o.rep.text;
        EXPECT_EQ(o.rep.dup_key, 0);
        EXPECT_EQ(o.rep.dup_place, 0) << "the same place under two keys";
        EXPECT_EQ(o.rep.robots_with_target, 3);
    }
}

TEST(CoopHarness, NewRoundKeepsBusyRobotsFirstRegion)
{
    Scenario S;
    S.loss = 0.3;
    S.max_delay = 2.0;
    S.trigger_at = 20;
    S.duration = 45;
    Outcome o = runScenario(S);
    EXPECT_TRUE(o.rep.ok) << o.rep.text;
    for (int r = 1; r < 3; ++r)
        EXPECT_LT((o.end_target[r] - o.before_trigger[r]).norm(), 1e-6) << "robot " << r + 1 << " was busy";
}

TEST(CoopHarness, NoAnswerAtAll)
{
    Scenario S;
    S.loss = 1.0;
    S.duration = 12;
    Outcome o = runScenario(S);
    for (int r = 0; r < 3; ++r) {
        EXPECT_GE(o.first_drive[r], 5.0) << "waited for an answer";
        EXPECT_LT(o.first_drive[r], 6.0) << "drove 5 s after the round started";
        EXPECT_FALSE(o.agreed[r]);
    }
}

// ---- the same with four robots (threads, real time; the 3 / 4 comparison under equal conditions is test_coop_four.cpp)

TEST(CoopHarness, FourRobotsIdealLink)
{
    Scenario S;
    S.join_at = {0, 0, 0, 0};
    S.duration = 20;
    Outcome o = runScenario(S);
    EXPECT_TRUE(o.rep.ok) << o.rep.text;
    EXPECT_EQ(o.rep.robots_with_target, 4);
    EXPECT_EQ(o.rep.dup_place, 0);
    for (int r = 0; r < 4; ++r) {
        EXPECT_LT(o.first_drive[r], 5.0) << "every teammate answered: no need to wait 5 s";
        EXPECT_TRUE(o.agreed[r]);
    }
}

TEST(CoopHarness, FourRobotsLateAndLostMessages)
{
    for (unsigned seed : {1u, 2u, 3u}) {
        Scenario S;
        S.join_at = {0, 0, 0, 0};
        S.loss = 0.3;
        S.max_delay = 2.0;
        S.seed = seed;
        Outcome o = runScenario(S);
        EXPECT_TRUE(o.rep.ok) << "seed " << seed << ": " << o.rep.text;
        EXPECT_EQ(o.rep.robots_with_target, 4);
        EXPECT_EQ(o.rep.dup_key, 0);
    }
}
