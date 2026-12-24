// Cooperative exploration with FOUR robots against the same with three: the CBBA agreement (cbba.cpp) in a simulated
// clock (no threads), under the same regions, the same first three robots and the same draw for the n-th message of a
// directed link, whatever the team size.
//
// These tests document what the code does now, weaknesses included; an expectation here is not a requirement. What
// they read out per condition (one [four] line each):
//   conflict-free   at the end: one winner per key in every view, no region in two bundles, first targets not within
//                   15 m of each other (over the robots named by the test)
//   agreed / 5 s    how each robot started driving: every teammate had answered, or Params::start_after_s passed
//   consensus       the time from which the views agree and no path changes any more (-1: never)
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <functional>

#include "coop_synthetic.hpp"
#include "skid_slam/coop/wire.hpp"

using namespace skid_slam::coop;

namespace {

constexpr double kDt = 0.05;

// a number in [0, 1) from its arguments only (splitmix64)
double draw(std::uint64_t seed, int from, int to, std::uint64_t n, int what)
{
    std::uint64_t x = seed * 1000003ull + from * 10007ull + to * 101ull + what * 13ull + n * 0x9E3779B97F4A7C15ull;
    x += 0x9E3779B97F4A7C15ull;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
    return double((x ^ (x >> 31)) >> 11) / 9007199254740992.0;
}

struct Condition
{
    double loss = 0, max_delay = 0, duration = 30;
    unsigned seed = 1;
    int perturb_seed = -1;                                                    // each robot its own region list
    std::function<bool(int, int, double)> up = [](int, int, double) { return true; };  // robots 0.., time
    double trigger_at = -1;                                                   // robot 0 reports "region done"
};

struct Result
{
    std::vector<std::unique_ptr<Agent>> ag;
    std::vector<double> first_drive;   // -1: none
    std::vector<int> agreed;           // at the first target
    double consensus = -1;             // of the robots in `among`
    synth::Report rep;                 // the same robots, at the end
    double together = 0;               // seconds two of all robots drove to one place (first targets within 15 m)
    int byAgreement() const { return int(std::count(agreed.begin(), agreed.end(), 1)); }
};

// check() of some robots only
synth::Report checkAmong(std::vector<std::unique_ptr<Agent>>& ag, const std::vector<int>& among, double t)
{
    std::vector<std::unique_ptr<Agent>> part;
    for (int r : among) part.push_back(std::move(ag[r]));
    const synth::Report rep = synth::check(part, t);
    for (std::size_t i = 0; i < among.size(); ++i) ag[among[i]] = std::move(part[i]);
    return rep;
}

Result run(int n, const Condition& C, std::vector<int> among = {})
{
    if (among.empty())
        for (int r = 0; r < n; ++r) among.push_back(r);
    const synth::World W = synth::grid(12, C.seed, n);
    Result R;
    for (int r = 0; r < n; ++r) R.ag.push_back(synth::agent(W, r, Params(), C.perturb_seed));
    synth::joinAll(R.ag, 0.0);
    R.first_drive.assign(n, -1);
    R.agreed.assign(n, 0);
    struct Msg { double at; int to; std::vector<std::uint8_t> b; };
    std::vector<Msg> q;
    std::map<std::pair<int, int>, std::uint64_t> sent;
    std::map<int, std::vector<std::string>> path;
    bool triggered = false;
    for (int k = 0; k * kDt < C.duration; ++k) {
        const double t = k * kDt;
        for (std::size_t i = 0; i < q.size();) {
            if (q[i].at > t + 1e-9) { ++i; continue; }
            R.ag[q[i].to]->receive(decodeAuction(q[i].b), t);
            q.erase(q.begin() + i);
        }
        if (C.trigger_at >= 0 && !triggered && t >= C.trigger_at) {
            triggered = true;
            R.ag[0]->trigger(t, "region done");
        }
        for (int r = 0; r < n; ++r) {
            const auto m = R.ag[r]->poll(t);
            if (!m) continue;
            const auto bytes = encodeAuction(*m);
            for (int to = 0; to < n; ++to) {
                if (to == r) continue;
                const std::uint64_t i = sent[{r, to}]++;
                if (!C.up(r, to, t) || draw(C.seed, r, to, i, 0) < C.loss) continue;
                q.push_back({t + kDt + draw(C.seed, r, to, i, 1) * C.max_delay, to, bytes});  // next step at the earliest
            }
        }
        std::vector<Eigen::Vector2d> goals;
        for (int r = 0; r < n; ++r) {
            const auto g = R.ag[r]->target(t);
            if (!g) continue;
            if (R.first_drive[r] < 0) { R.first_drive[r] = t; R.agreed[r] = g->agreed; }
            goals.push_back(g->centre);
        }
        bool together = false;
        for (std::size_t i = 0; i < goals.size(); ++i)
            for (std::size_t j = i + 1; j < goals.size(); ++j) together = together || (goals[i] - goals[j]).norm() < 15;
        R.together += together ? kDt : 0;
        bool still = checkAmong(R.ag, among, t).ok;
        for (int r : among) {
            if (path[r] != R.ag[r]->path()) still = false;
            path[r] = R.ag[r]->path();
        }
        if (!still) R.consensus = -1;
        else if (R.consensus < 0) R.consensus = t;
    }
    R.rep = checkAmong(R.ag, among, C.duration);
    return R;
}

void say(const char* what, int n, const Result& R)
{
    std::printf("[four] %-28s N=%d conflict-free=%d (dup_key %d, dup_place %d) targets=%d consensus=%.2fs together=%.1fs drive:",
                what, n, int(R.rep.ok && !R.rep.dup_place), R.rep.dup_key, R.rep.dup_place, R.rep.robots_with_target,
                R.consensus, R.together);
    for (int r = 0; r < n; ++r) std::printf(" %.2f%s", R.first_drive[r], R.agreed[r] ? "(agreed)" : "(5 s)");
    std::printf(" %s\n", R.rep.text.c_str());
}

double median(std::vector<double> v)
{
    std::sort(v.begin(), v.end());
    return v.empty() ? -1 : v[v.size() / 2];
}

// many seeds of one condition: how many end conflict-free, how many robots start by agreement, consensus times
struct Many
{
    int runs = 0, clean = 0, agreed = 0, robots = 0;
    std::vector<double> consensus;
};
Many many(const char* what, int n, Condition C, int seeds)
{
    Many M;
    double together = 0;
    for (int s = 1; s <= seeds; ++s) {
        C.seed = unsigned(s);
        const Result R = run(n, C);
        ++M.runs;
        M.clean += R.rep.ok && !R.rep.dup_place;
        M.agreed += R.byAgreement();
        M.robots += n;
        if (R.consensus >= 0) M.consensus.push_back(R.consensus);
        together += R.together;
    }
    std::printf("[four] %-28s N=%d %d seeds: conflict-free %d, robots started by agreement %d of %d, consensus in %zu "
                "(median %.2f s, max %.2f s), two robots to one place %.1f s in all\n",
                what, n, M.runs, M.clean, M.agreed, M.robots, M.consensus.size(), median(M.consensus),
                M.consensus.empty() ? -1 : *std::max_element(M.consensus.begin(), M.consensus.end()), together);
    return M;
}

}  // namespace

TEST(CoopFour, NoLoss)
{
    const Many a = many("no loss", 3, {}, 20), b = many("no loss", 4, {}, 20);
    for (const Many* m : {&a, &b}) {
        EXPECT_EQ(m->clean, m->runs);
        EXPECT_EQ(m->agreed, m->robots) << "every robot drove before the 5 s passed";
        EXPECT_EQ(m->consensus.size(), std::size_t(m->runs));
    }
}

TEST(CoopFour, NoLossDifferentRegionLists)
{
    Condition C;
    C.perturb_seed = 7;
    for (int n : {3, 4}) {
        const Many m = many("own region lists", n, C, 20);
        EXPECT_EQ(m.consensus.size(), std::size_t(m.runs));
    }
}

TEST(CoopFour, LossAndDelay)
{
    Condition C;
    C.loss = 0.3;
    C.max_delay = 2.0;
    C.duration = 60;
    for (int n : {3, 4}) {
        const Many m = many("30 % loss, 0-2 s delay", n, C, 20);
        EXPECT_EQ(m.clean, m.runs);
        EXPECT_EQ(m.consensus.size(), std::size_t(m.runs));
    }
}

TEST(CoopFour, OneLinkDown)
{
    // robots 2 and 3 never hear each other, robot 1 (and 4) hears everyone: the same broken link in both teams
    Condition C;
    C.up = [](int a, int b, double) { return !((a == 1 && b == 2) || (a == 2 && b == 1)); };
    for (int n : {3, 4}) {
        const Result R = run(n, C);
        say("link 2-3 down", n, R);
        // "agreed" needs a message from every teammate itself: nothing is relayed
        for (int r : {1, 2}) {
            EXPECT_FALSE(R.agreed[r]);
            EXPECT_NEAR(R.first_drive[r], 5.0, 0.11);
        }
        EXPECT_TRUE(R.agreed[0]);
    }
}

TEST(CoopFour, Chain)
{
    // 1-2-3(-4): only neighbours hear each other. In a chain of four nobody hears all three teammates.
    Condition C;
    C.up = [](int a, int b, double) { return std::abs(a - b) == 1; };
    const Result three = run(3, C), four = run(4, C);
    say("chain", 3, three);
    say("chain", 4, four);
    EXPECT_EQ(three.byAgreement(), 1) << "the middle robot";
    EXPECT_EQ(four.byAgreement(), 0) << "every robot waits the 5 s out";
    for (int r = 0; r < 4; ++r) EXPECT_NEAR(four.first_drive[r], 5.0, 0.11);
    many("chain", 3, C, 20);
    many("chain", 4, C, 20);
}

TEST(CoopFour, OneRobotOutOfLinkTheWholeRound)
{
    // the last robot was merged earlier (it is in every team list; the node never takes a robot off it) but is out of
    // range: the others agree among themselves, but cannot know it, and all wait 5 s
    for (int n : {3, 4}) {
        const int out = n - 1;
        Condition C;
        C.up = [out](int a, int b, double) { return a != out && b != out; };
        std::vector<int> in;
        for (int r = 0; r < out; ++r) in.push_back(r);
        const Result R = run(n, C, in);
        say("last robot out of link", n, R);
        EXPECT_TRUE(R.rep.ok) << R.rep.text;
        EXPECT_EQ(R.rep.dup_place, 0) << "among the robots in link";
        EXPECT_GE(R.consensus, 0);
        EXPECT_EQ(R.byAgreement(), 0);
        for (int r = 0; r < n; ++r) EXPECT_NEAR(R.first_drive[r], 5.0, 0.11);
    }
}

TEST(CoopFour, OneRobotLeavesMidRound)
{
    for (int n : {3, 4})
        for (double leave : {0.1, 0.3, 1.0}) {
            const int out = n - 1;
            Condition C;
            C.max_delay = 0.5;
            C.up = [out, leave](int a, int b, double t) { return t < leave || (a != out && b != out); };
            std::vector<int> in;
            for (int r = 0; r < out; ++r) in.push_back(r);
            const Result R = run(n, C, in);
            char what[64];
            std::snprintf(what, sizeof(what), "last robot leaves at %.1f s", leave);
            say(what, n, R);
            EXPECT_TRUE(R.rep.ok) << R.rep.text;
            EXPECT_GE(R.consensus, 0) << "the robots that stay agree among themselves";
            for (int r = 0; r < n; ++r) EXPECT_GE(R.first_drive[r], 0) << "nobody is left waiting";
        }
}

TEST(CoopFour, ANewRoundWhileOneRobotIsOutOfLink)
{
    // agreed at first; then the last robot drives out of range and robot 1 starts a round. A round begins with empty
    // bids, so what the absent robot holds is not known in it. Read out: do two robots head for one place?
    for (int n : {3, 4}) {
        int runs_together = 0;
        const int out = n - 1;
        for (unsigned seed = 1; seed <= 20; ++seed) {
            Condition C;
            C.seed = seed;
            C.duration = 40;
            C.trigger_at = 20;
            C.up = [out](int a, int b, double t) { return t < 15 || (a != out && b != out); };
            std::vector<int> in;
            for (int r = 0; r < out; ++r) in.push_back(r);
            const Result R = run(n, C, in);
            runs_together += R.together > 1.0;
            EXPECT_TRUE(R.rep.ok) << R.rep.text;
            EXPECT_LT(R.ag[out]->round(), R.ag[0]->round()) << "the absent robot is still in the old round";
        }
        std::printf("[four] %-28s N=%d 20 seeds: %d with two robots heading for one place\n", "new round, last robot out", n,
                    runs_together);
    }
}
