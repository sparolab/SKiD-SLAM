// Offline check of SKID_COOP_CONTINUE_REKEY on a stored run: the held region's gain cells re-planned at its
// assignment (as region_extent_replay: approximate, no terrain layers are logged), their seen part over time from the
// team's logged coop_known announcements (own + teammates through the given transforms), and the Steer driven by the
// robot's logged state lines (position, way, gain, key, agreed centre) with that seen part, as the node would feed it
// with the switch on and off. At the first give-back the regions the robot would plan then (with P as the meeting
// place) are listed with the zone it avoids and the R1 (meet_ways_only) check: (way + way from the region to P) /
// speed + meet_margin_s <= t_meet - t. Not replayed: the auction (which region the team gives the robot), the
// robot's motion after the give-back, the meeting.
//
//   rekey_replay <t_assign> <t_end> <rows.txt> <cx> <cy> <config dir> <own platform> <own coop_known.bin>
//                <own track.txt> [<mate> <platform> <mate coop_known.bin> <mate track.txt> <16 numbers own <- mate>]...
// rows.txt: "t x y way gain key acx acy t_meet Px Py logged_seen way_to_P" from the robot's coop_cbba state lines (own
// frame). SKID_COOP_GAIN_ENVELOPE=on: the region is planned with Params::gain_envelope.
// (cx, cy): the agreed centre at the assignment; the held region is the re-planned region nearest it.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

#include <Eigen/LU>

#include "skid_slam/coop/regions.hpp"
#include "skid_slam/coop/steer.hpp"

using namespace skid_slam::coop;

namespace {
struct Stamped
{
    double t;
    KnownCell c;
};
std::vector<Stamped> readKnownAll(const std::string& path, const Eigen::Matrix4d& T)
{
    std::vector<Stamped> out;
    std::ifstream f(path, std::ios::binary);
    while (f) {
        double stamp = 0;
        std::uint32_t n = 0;
        if (!f.read(reinterpret_cast<char*>(&stamp), 8) || !f.read(reinterpret_cast<char*>(&n), 4)) break;
        std::vector<KnownCell> c(n);
        if (!f.read(reinterpret_cast<char*>(c.data()), std::streamsize(n) * 16)) break;
        for (auto k : c) {
            const Eigen::Vector4d p = T * Eigen::Vector4d(k.x, k.y, k.z, 1);
            k.x = float(p.x()), k.y = float(p.y()), k.z = float(p.z());
            out.push_back({stamp, k});
        }
    }
    return out;
}
std::vector<KnownCell> upTo(const std::vector<Stamped>& all, double t, bool own_frame_cells,
                            const Eigen::Matrix4d& T_inv)
{
    std::vector<KnownCell> out;
    for (const auto& s : all) {
        if (s.t > t) continue;
        KnownCell k = s.c;
        if (!own_frame_cells) {  // the planner moves teammates' cells itself: give them back in their own frame
            const Eigen::Vector4d p = T_inv * Eigen::Vector4d(k.x, k.y, k.z, 1);
            k.x = float(p.x()), k.y = float(p.y()), k.z = float(p.z());
        }
        out.push_back(k);
    }
    return out;
}
Track readTrack(const std::string& path, double t, const Eigen::Matrix4d& T = Eigen::Matrix4d::Identity())
{
    Track tr;
    std::ifstream f(path);
    double s, x, y;
    while (f >> s >> x >> y)
        if (s <= t) tr.p.push_back((T * Eigen::Vector4d(x, y, 0, 1)).head<3>());
    return tr;
}
std::int64_t cellKey3(double x, double y, double z, double c)  // as coop_node.cpp
{
    const std::int64_t a = std::int64_t(std::floor(x / c)) & 0x1fffff, b = std::int64_t(std::floor(y / c)) & 0x1fffff,
                       d = std::int64_t(std::floor(z / c)) & 0x1fffff;
    return (a << 42) | (b << 21) | d;
}
struct Row
{
    double t, x, y, way, gain, acx, acy, t_meet, px, py, logged_seen, way_to_p;
    std::string key;
};
struct MateIn
{
    std::string name, platform, known, track;
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
};
}  // namespace

int main(int argc, char** argv)
{
    if (argc < 10 || (argc - 10) % 20 != 0) {
        std::cerr << "usage: see the head of rekey_replay.cpp\n";
        return 2;
    }
    const double t0 = std::atof(argv[1]), t_end = std::atof(argv[2]);
    const Eigen::Vector2d agreed(std::atof(argv[4]), std::atof(argv[5]));
    const std::string dir = argv[6];
    Params P;  // the recorded run's options (start line of coop_cbba_<robot>.jsonl)
    P.terrain_fit = readRobotConfig(dir + "/anymal_c.yaml").fit;
    P.keep_while_progressing = P.way_progress = P.continue_deadline = P.agreed_region = true;
    P.consumed_confirm_plans = 3;
    P.unreachable_giveback = true;
    P.meet_mode = "periodic";
    P.meet_ways_only = P.meet_timebox = P.meet_window = true;
    if (const char* e = std::getenv("SKID_COOP_GAIN_ENVELOPE")) P.gain_envelope = std::string(e) == "on";
    const RobotConfig cfg = readRobotConfig(dir + "/" + std::string(argv[7]) + ".yaml");
    if (cfg.body.air) P.air_band_top_m = 5.0;  // SKID_COOP_AIR_BAND=on
    std::vector<Row> rows;
    {
        std::ifstream f(argv[3]);
        std::string line;
        while (std::getline(f, line)) {
            std::istringstream s(line);
            Row r;
            std::string way;
            std::string wp;
            s >> r.t >> r.x >> r.y >> way >> r.gain >> r.key >> r.acx >> r.acy >> r.t_meet >> r.px >> r.py >> r.logged_seen >> wp;
            r.way_to_p = wp == "inf" || wp == "nan" || wp == "None" ? std::numeric_limits<double>::infinity() : std::stod(wp);
            r.way = way == "inf" || way == "nan" ? std::numeric_limits<double>::infinity() : std::stod(way);
            if (s) rows.push_back(r);
        }
    }
    const std::string own_known = argv[8], own_track = argv[9];
    std::vector<MateIn> mates;
    for (int a = 10; a < argc; a += 20) {
        MateIn m{argv[a], argv[a + 1], argv[a + 2], argv[a + 3]};
        for (int i = 0; i < 16; ++i) m.T(i / 4, i % 4) = std::atof(argv[a + 4 + i]);
        mates.push_back(m);
    }
    // every known cell of the team, own frame, with its stamp
    std::vector<Stamped> own_all = readKnownAll(own_known, Eigen::Matrix4d::Identity());
    std::vector<std::vector<Stamped>> mate_all;
    for (const auto& m : mates) mate_all.push_back(readKnownAll(m.known, m.T));

    auto planAt = [&](double t, RegionPlanner& pl, const Eigen::Vector2d* place) {
        static std::vector<KnownCell> own;
        static std::vector<std::vector<KnownCell>> mc;
        own = upTo(own_all, t, true, Eigen::Matrix4d::Identity());
        mc.assign(mates.size(), {});
        Snapshot s;
        s.own_cells = &own;
        s.own_track = readTrack(own_track, t);
        if (!s.own_track.p.empty()) s.pos = s.own_track.p.back();
        s.speed = 0.5;
        for (std::size_t i = 0; i < mates.size(); ++i) {
            Mate m;
            m.name = mates[i].name;
            m.body = readRobotConfig(dir + "/" + mates[i].platform + ".yaml").body;
            m.T_own_mate = mates[i].T;
            mc[i] = upTo(mate_all[i], t, false, mates[i].T.inverse());
            m.cells = &mc[i];
            m.track = readTrack(mates[i].track, t, mates[i].T);
            s.mates.push_back(m);
        }
        if (place) s.places.push_back(*place);
        return pl.plan(s);
    };

    // the held region, re-planned at the assignment
    RegionPlanner pl0(P, cfg);
    const RoundResult r0 = planAt(t0, pl0, nullptr);
    int best = -1;
    double bd = 1e9;
    for (std::size_t i = 0; i < r0.regions.size(); ++i) {
        const double d = (r0.regions[i].centre - agreed).norm();
        if (d < bd) { bd = d; best = int(i); }
    }
    if (best < 0) { std::cerr << "no region planned at " << t0 << "\n"; return 1; }
    const Region& held = r0.regions[best];
    const double c = P.cell_m;
    std::vector<std::int64_t> gain_keys;
    for (int v : held.gain_cells) {
        const Eigen::Vector3d p = pl0.voxelCentre(v);
        gain_keys.push_back(cellKey3(p.x(), p.y(), p.z(), c));
    }
    const double extent = regionExtent(held, pl0);
    std::printf("held region at %.2f: centre %.2f %.2f (%.2f m from the agreed one) gain %.1f m3 (%zu cells) extent "
                "%.2f way %.2f, %zu regions\n", t0, held.centre.x(), held.centre.y(), bd, held.gain_m3,
                held.gain_cells.size(), extent, held.way_m, r0.regions.size());

    // the seen part of those cells over time
    std::vector<Stamped> team = own_all;
    for (const auto& m : mate_all) team.insert(team.end(), m.begin(), m.end());
    std::sort(team.begin(), team.end(), [](const Stamped& a, const Stamped& b) { return a.t < b.t; });
    const std::unordered_set<std::int64_t> want(gain_keys.begin(), gain_keys.end());
    std::unordered_set<std::int64_t> seen_keys;
    std::size_t ti = 0;
    auto seenAt = [&](double t) {
        while (ti < team.size() && team[ti].t <= t) {
            const auto& k = team[ti++].c;
            const std::int64_t key = cellKey3(k.x, k.y, k.z, c);
            if (want.count(key)) seen_keys.insert(key);
        }
        return double(seen_keys.size()) * c * c * c;
    };

    double t_give = -1;
    Eigen::Vector2d zone_c = Eigen::Vector2d::Zero(), place = Eigen::Vector2d::Zero();
    double zone_r = 0, t_meet = 0;
    for (int pass = 0; pass < 2; ++pass) {
        const bool rekey = pass == 0;
        Params Q = P;
        Q.continue_rekey = rekey;
        Steer steer(Q);
        HeldRegion h;
        double cur_seen = -1, next_plan = t0;
        seen_keys.clear();
        ti = 0;
        double last_print = -1e9;
        std::printf("--- SKID_COOP_CONTINUE_REKEY=%s\n", rekey ? "on" : "off");
        for (const Row& r : rows) {
            if (r.t < t0 - 1e-6 || r.t > t_end) continue;
            const double seen = seenAt(r.t);
            if (r.t >= next_plan) {  // replan(): once per 5 s plan
                next_plan += 5.0;
                if (!h.key.empty()) cur_seen = seen;
            }
            SteerInput in;
            in.now = r.t;
            in.pos = {r.x, r.y};
            in.option = in.joined = in.assigned = true;
            in.key = r.key;
            in.region = {r.acx, r.acy};
            in.ahead = in.region;
            in.way_m = r.way;
            in.gain_m3 = r.gain;
            in.speed_mps = 0.48;  // the logged speed (round lines, go_to_P:deadline)
            in.matched = true;
            in.agreed_gain_m3 = h.key.empty() ? held.gain_m3 : r.gain;
            in.seen_m3 = h.seenFor(r.key, cur_seen);
            in.region_extent_m = extent;
            in.meet_apart = true;  // apart from the meeting the whole hold (the log: meet "apart")
            in.meet_epoch = 1;
            in.t_meet = r.t_meet;
            in.meet_way_m = r.way_to_p;
            in.meet_ahead = {r.px, r.py};
            const SteerOutput o = steer.step(in);
            for (const auto& e : o.events) {
                if (e == "assigned" || e == "changed") h = HeldRegion{r.key, r.t, r.way, r.gain, 0, {}}, cur_seen = -1;
                else if (e == "continued" && rekey) h.rekey(r.key);
                std::printf("%.1f steer %s key %s seen_fed %.1f\n", r.t, e.c_str(), r.key.c_str(), in.seen_m3);
            }
            if (r.t - last_print >= 10.0) {
                last_print = r.t;
                std::printf("%.1f pos %.1f %.1f dist %.1f key %s seen_cells %.1f seen_fed %.1f logged_seen %.1f gain %.0f\n",
                            r.t, r.x, r.y, (in.pos - in.region).norm(), r.key.c_str(), seen, in.seen_m3,
                            r.logged_seen, r.gain);
            }
            if (o.give_back) {
                std::printf("%.1f GIVE BACK %s (avoid %d centre %.2f %.2f r %.2f) -> new round \"%s\"\n", r.t,
                            o.reason.c_str(), int(o.avoid), o.avoid_xy.x(), o.avoid_xy.y(), o.avoid_radius_m,
                            o.reason.c_str());
                if (rekey && t_give < 0) {
                    t_give = r.t;
                    zone_c = o.avoid_xy;
                    zone_r = o.avoid_radius_m;
                    place = {r.px, r.py};
                    t_meet = r.t_meet;
                }
                break;
            }
        }
    }
    if (t_give < 0) return 0;
    // the regions it could bid on right after
    RegionPlanner pl1(P, cfg);
    const RoundResult r1 = planAt(t_give, pl1, &place);
    const double left = t_meet - t_give;
    std::printf("plan at %.1f (t_meet %.1f, %.1f s left, P %.2f %.2f, way to P %.2f): %zu regions\n", t_give, t_meet,
                left, place.x(), place.y(), r1.place_way_m.empty() ? -1.0 : r1.place_way_m[0], r1.regions.size());
    int feasible = 0;
    for (std::size_t i = 0; i < r1.regions.size(); ++i) {
        const Region& g = r1.regions[i];
        const bool in_zone = (g.centre - zone_c).norm() <= zone_r;
        const double back = r1.region_place_m.empty() ? std::numeric_limits<double>::infinity() : r1.region_place_m[i][0];
        const double need = (g.way_m + back) / 0.48 + P.meet_margin_s;
        const bool ok = !in_zone && std::isfinite(need) && need <= left;
        feasible += ok;
        std::printf("  region %zu centre %.2f %.2f gain %.0f way %.2f value %.0f back %.2f need %.0f s %s%s\n", i,
                    g.centre.x(), g.centre.y(), g.gain_m3, g.way_m, g.gain_m3 * std::exp(-g.way_m / 0.48 / P.tau_s), back,
                    need, in_zone ? "IN ZONE " : "", ok ? "FEASIBLE" : "");
    }
    std::printf("feasible regions outside the zone: %d\n", feasible);
    return 0;
}
