// Synthetic robots and regions for the CBBA tests and the 3- / 4-robot harness: straight-line ways, gain * exp(-t / tau)
// with mapping time, optional first-region limit, and per-robot perturbed region lists.
#pragma once

#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "skid_slam/coop/cbba.hpp"

namespace synth {

using skid_slam::coop::Agent;
using skid_slam::coop::OwnRegions;
using skid_slam::coop::Params;

struct Robot
{
    Eigen::Vector2d pos;
    double speed;
    bool limit;  // first region within Params::first_limit_s
};
struct Reg
{
    Eigen::Vector2d c;
    double gain;
};
struct World
{
    std::vector<Robot> robots;
    std::vector<Reg> regions;
};

inline std::string name(int r) { return "robot" + std::to_string(r + 1); }

// n regions spread over 120 x 120 m (at least 20 m apart), three robots (Scout-, ANYmal-, drone-like speeds); with
// robots = 4 a second Scout-like one is added, the regions and the first three robots stay the same
inline World grid(int n, unsigned seed, int robots = 3)
{
    std::mt19937 g(seed);
    std::uniform_real_distribution<double> u(-60, 60), gg(400, 4000);
    World W;
    W.robots = {{{-5, 0}, 0.45, false}, {{0, 5}, 0.24, true}, {{5, 0}, 0.5, false}};
    if (robots > 3) W.robots.push_back({{0, -5}, 0.45, false});
    int guard = 0;
    while (int(W.regions.size()) < n && guard++ < 10000) {
        Eigen::Vector2d c(u(g), u(g));
        bool ok = true;
        for (const auto& r : W.regions) ok = ok && (r.c - c).norm() > 20;
        if (ok) W.regions.push_back({c, gg(g)});
    }
    return W;
}

// robot r's own region list: the world's, or (perturb) positions moved up to 2 m, gains x 0.7..1.3, 20 % missing
inline std::vector<Reg> listOf(const World& W, int r, int perturb_seed)
{
    if (perturb_seed < 0) return W.regions;
    std::mt19937 g(perturb_seed * 31 + r);
    std::uniform_real_distribution<double> d(-2, 2), s(0.7, 1.3), p(0, 1);
    std::vector<Reg> out;
    for (const auto& x : W.regions) {
        if (p(g) < 0.2) continue;
        out.push_back({x.c + Eigen::Vector2d(d(g), d(g)), x.gain * s(g)});
    }
    return out;
}

inline std::unique_ptr<Agent> agent(const World& W, int r, const Params& P, int perturb_seed = -1)
{
    auto list = std::make_shared<std::vector<Reg>>(listOf(W, r, perturb_seed));
    auto lifted = std::make_shared<bool>(false);
    const Robot R = W.robots[r];
    skid_slam::coop::Body body;
    return std::make_unique<Agent>(name(r), P, body, [list, lifted, R, P]() {
        OwnRegions o;
        for (const auto& x : *list) { o.centre.push_back(x.c); o.gain_m3.push_back(x.gain); }
        o.value = [list, lifted, R, P](const std::vector<int>& path) {
            double t = 0, v = 0;
            Eigen::Vector2d p = R.pos;
            for (std::size_t n = 0; n < path.size(); ++n) {
                const Reg& x = (*list)[path[n]];
                t += (x.c - p).norm() / R.speed;
                if (n == 0 && R.limit && !*lifted && t > P.first_limit_s) return -std::numeric_limits<double>::infinity();
                v += x.gain * std::exp(-t / P.tau_s);
                t += x.gain / 50.0;
                p = x.c;
            }
            return v;
        };
        o.lift = [lifted, R]() {
            if (!R.limit || *lifted) return false;
            *lifted = true;
            return true;
        };
        return o;
    });
}

inline void joinAll(std::vector<std::unique_ptr<Agent>>& ag, double t)
{
    for (auto& a : ag) {
        std::map<std::string, Eigen::Matrix4d> team;
        for (auto& b : ag)
            if (b->name() != a->name()) team[b->name()] = Eigen::Matrix4d::Identity();
        a->setTeam(t, team);
    }
}

struct Report
{
    bool ok = true;
    std::string text;
    int robots_with_target = 0;
    int dup_key = 0, dup_place = 0;
};

// the same round everywhere, one winner per key in every view, no key in two bundles, first targets not within
// 15 m of each other (the same place under different keys)
inline Report check(std::vector<std::unique_ptr<Agent>>& ag, double now = 1e9)
{
    Report rep;
    std::ostringstream s;
    for (auto& a : ag)
        if (a->round() != ag[0]->round()) { rep.ok = false; s << a->name() << " in round " << a->round() << "; "; }
    std::set<std::string> keys;
    for (auto& a : ag)
        for (auto& k : a->keys()) keys.insert(k);
    for (const auto& k : keys) {
        std::set<std::string> w;
        for (auto& a : ag) w.insert(a->winner(k));
        if (w.size() > 1) { rep.ok = false; s << "winners differ on " << k << "; "; }
    }
    std::map<std::string, int> held;
    for (auto& a : ag)
        for (auto& k : a->bundle()) held[k]++;
    for (auto& kv : held)
        if (kv.second > 1) { rep.ok = false; rep.dup_key++; s << kv.first << " held twice; "; }
    std::vector<Eigen::Vector2d> first;
    for (auto& a : ag) {
        auto t = a->target(now);
        if (!t) continue;
        rep.robots_with_target++;
        first.push_back(t->centre);
    }
    for (std::size_t i = 0; i < first.size(); ++i)
        for (std::size_t j = i + 1; j < first.size(); ++j)
            if ((first[i] - first[j]).norm() < 15) rep.dup_place++;
    rep.text = s.str();
    return rep;
}

// centralised sequential greedy with the same values (what CBBA reaches with full information)
inline double greedyTeamValue(const World& W, const Params& P)
{
    std::vector<OwnRegions> own;
    for (int r = 0; r < int(W.robots.size()); ++r) {
        // build the value function through an agent's compute
        std::vector<Reg> list = W.regions;
        auto lp = std::make_shared<std::vector<Reg>>(list);
        const Robot R = W.robots[r];
        OwnRegions o;
        o.value = [lp, R, P](const std::vector<int>& path) {
            double t = 0, v = 0;
            Eigen::Vector2d p = R.pos;
            for (std::size_t n = 0; n < path.size(); ++n) {
                const Reg& x = (*lp)[path[n]];
                t += (x.c - p).norm() / R.speed;
                if (n == 0 && R.limit && t > P.first_limit_s) return -std::numeric_limits<double>::infinity();
                v += x.gain * std::exp(-t / P.tau_s);
                t += x.gain / 50.0;
                p = x.c;
            }
            return v;
        };
        own.push_back(o);
    }
    std::vector<std::vector<int>> path(W.robots.size());
    std::set<int> taken;
    while (true) {
        double bg = 1.0;
        int br = -1, bj = -1;
        std::size_t bp = 0;
        for (std::size_t r = 0; r < path.size(); ++r) {
            if (int(path[r].size()) >= P.bundle_max) continue;
            double base = own[r].value(path[r]);
            for (int j = 0; j < int(W.regions.size()); ++j) {
                if (taken.count(j)) continue;
                for (std::size_t pos = 0; pos <= path[r].size(); ++pos) {
                    auto q = path[r];
                    q.insert(q.begin() + pos, j);
                    double g = own[r].value(q) - base;
                    if (g > bg) { bg = g; br = int(r); bj = j; bp = pos; }
                }
            }
        }
        if (br < 0) break;
        path[br].insert(path[br].begin() + bp, bj);
        taken.insert(bj);
    }
    double v = 0;
    for (std::size_t r = 0; r < path.size(); ++r) v += own[r].value(path[r]);
    return v;
}

// the team's value of what the agents hold (each robot's own valuation of its own path)
inline double teamValue(const World& W, std::vector<std::unique_ptr<Agent>>& ag, const Params& P, int perturb_seed = -1)
{
    double v = 0;
    for (std::size_t r = 0; r < ag.size(); ++r) {
        auto list = listOf(W, int(r), perturb_seed);
        double t = 0;
        Eigen::Vector2d p = W.robots[r].pos;
        for (const auto& k : ag[r]->path()) {
            int i = ag[r]->ownRegionOf(k);
            if (i < 0) continue;
            t += (list[i].c - p).norm() / W.robots[r].speed;
            v += list[i].gain * std::exp(-t / P.tau_s);
            t += list[i].gain / 50.0;
            p = list[i].c;
        }
    }
    return v;
}

}  // namespace synth
