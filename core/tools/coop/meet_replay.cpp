// Offline check of the planned meetings (SKID_MEET=periodic) on a stored run: the coop inputs at the merge (the same
// prep and files as coop_replay: announced cells, terrain layers from the keyframes, achieved speed, mapping rate,
// estimated and true transforms), then the three robots' coop stack as the node runs it (Agent, BundleValue with
// the deadline, Meeting, Steer) on a kinematic world:
//   - the map is the team's map at the merge, fixed; a region is explored by standing within near_region_m of it for
//     its mapping time (gain / own rate), then it is done for the whole team (left out of every later plan);
//   - a robot drives along its planner way (wayTo / wayToPlace) at its achieved speed; with no target it stands;
//     going to P with no planned way it backs off along its own trail (never a straight line off the grid)
//     (no local planner); at P it stands (the wait's trips are not simulated);
//   - messages (coop_auction, coop_epoch) go through the wire encoding and are delivered at the next step when the
//     link is up: the free-space RSSI of the robots' TRUE antenna positions (base + 0.8 m) >= -70 dBm (LinkModel).
// What it shows: the bundles each robot holds, t_meet and P of every meeting, the go-to-P switch, the slack
// (t_meet - now - the bundle's return time), arrivals and the next agreement. Not what the simulator would explore.
//
//   meet_replay <prep.txt> <run dir> <coop config dir> <out.jsonl> [max_gap_s=360] [duration_s=900] [threshold_dbm=-70]
// Output lines: {"type":"state"|"event"|"map"|"setup", ...}; tools/coop/meet_figure.py draws them.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "skid_slam/coop/cbba.hpp"
#include "skid_slam/coop/meet.hpp"
#include "skid_slam/coop/regions.hpp"
#include "skid_slam/coop/steer.hpp"
#include "skid_slam/coop/terrain.hpp"
#include "skid_slam/coop/wire.hpp"
#include "skid_slam/link/link_model.hpp"

using namespace skid_slam::coop;
using Eigen::Matrix4d;
using Eigen::Vector2d;
using Eigen::Vector3d;

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

struct Kf
{
    double stamp;
    Matrix4d T;
    std::vector<Eigen::Vector3f> P;
};

struct Input
{
    std::string name, platform, speed_src;
    double speed = 0, rate = 0;
    Matrix4d Test = Matrix4d::Identity(), Ttrue = Matrix4d::Identity();
    std::vector<std::pair<double, Vector3d>> track;  // own frame
    std::vector<KnownCell> cells_tj;
    RobotConfig cfg;
    std::vector<Kf> kfs;
};

// keyframes as coop_replay reads them (KFD1 records)
std::vector<Kf> readKfdump(const std::string& path)
{
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot open " + path);
    std::vector<char> b((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    std::vector<Kf> out;
    std::size_t o = 0;
    auto need = [&](std::size_t n) { return o + n <= b.size(); };
    while (need(4)) {
        if (std::memcmp(b.data() + o, "KFD1", 4) != 0) throw std::runtime_error("bad kfdump magic in " + path);
        if (!need(4 + 28 + 128 + 128 + 4)) break;
        std::size_t q = o + 4;
        Kf k;
        std::memcpy(&k.stamp, b.data() + q + 8, 8);
        q += 24;
        double T[16];
        std::memcpy(T, b.data() + q, 128);
        q += 256;
        for (int i = 0; i < 16; ++i) k.T(i / 4, i % 4) = T[i];
        std::uint32_t K;
        std::memcpy(&K, b.data() + q, 4);
        q += 4 + 8ull * K + 24ull * K;
        if (q + 4 > b.size()) break;
        std::uint32_t N;
        std::memcpy(&N, b.data() + q, 4);
        q += 4;
        if (q + 12ull * N > b.size()) break;
        k.P.resize(N);
        std::memcpy(k.P.data(), b.data() + q, 12ull * N);
        q += 12ull * N;
        out.push_back(std::move(k));
        o = q;
    }
    return out;
}

Vector3d at(const Input& r, double t)
{
    auto it = std::lower_bound(r.track.begin(), r.track.end(), t, [](const auto& a, double v) { return a.first < v; });
    if (it == r.track.end()) return r.track.back().second;
    return it->second;
}

std::string num(double v)
{
    if (!std::isfinite(v)) return "null";
    char b[64];
    std::snprintf(b, sizeof b, "%.3f", v);
    return b;
}
std::string xy(const Vector2d& v) { return "[" + num(v.x()) + "," + num(v.y()) + "]"; }

Vector2d apply(const Matrix4d& T, const Vector2d& p, double z = 0)
{
    return (T * Eigen::Vector4d(p.x(), p.y(), z, 1)).head<2>();
}

// A RoundResult without the regions in `drop` (rows and columns of the ways kept consistent), and the map from the
// new indices to the old ones.
RoundResult without(const RoundResult& r, const std::vector<char>& drop, std::vector<int>* old_of)
{
    RoundResult o;
    old_of->clear();
    for (std::size_t i = 0; i < r.regions.size(); ++i)
        if (!drop[i]) old_of->push_back(int(i));
    const std::size_t n = old_of->size();
    for (int i : *old_of) o.regions.push_back(r.regions[i]);
    o.between_m.assign(n, std::vector<double>(n, kInf));
    o.region_place_m.assign(n, {});
    for (std::size_t a = 0; a < n; ++a) {
        for (std::size_t b = 0; b < n; ++b) o.between_m[a][b] = r.between_m[(*old_of)[a]][(*old_of)[b]];
        if (!r.region_place_m.empty()) o.region_place_m[a] = r.region_place_m[(*old_of)[a]];
    }
    o.place_way_m = r.place_way_m;
    return o;
}

struct Robot
{
    Input in;
    int idx = 0;
    Vector3d pos = Vector3d::Zero();  // own frame
    std::unique_ptr<Agent> agent;
    std::unique_ptr<Meeting> meet;
    Steer steer;
    IdleRound idle;  // SKID_COOP_IDLE_ROUND (env, default off); the replay's map size = regions done by the team
    // the round's plan (what the agent bids with) and the latest plan (what the robot steers by)
    std::unique_ptr<RegionPlanner> round_pl, fresh_pl;
    std::shared_ptr<RoundResult> round_res, fresh_res;
    std::vector<int> round_old, fresh_old;  // filtered -> planner indices
    std::shared_ptr<BundleValue> value;
    double plan_t = -1e9, last_target_t = 0, mapping_since = -1;
    std::string mapping_key;
    std::map<std::string, double> seen_by_key;  // seen volume per region key (mapping time x own rate, <= gain)
    double seen_m3 = 0;
    std::vector<Vector3d> track;  // world
    std::vector<Vector2d> trail;  // own frame: where it drove (every 0.4 m), to back off when no way to P is planned
};

}  // namespace

int main(int argc, char** argv)
{
    if (argc < 5) {
        std::cerr << "usage: meet_replay <prep.txt> <run dir> <coop config dir> <out.jsonl> [max_gap_s] [duration_s] "
                     "[threshold_dbm]\n";
        return 2;
    }
    const std::string prep = argv[1], run = argv[2], cfgdir = argv[3], outp = argv[4];
    Params P;
    P.meet_mode = "periodic";
    if (const char* e = std::getenv("SKID_COOP_IDLE_ROUND")) P.idle_round = std::string(e) == "on";
    // meeting rules R1-R4 (params.hpp), as the node reads them
    auto on = [](const char* v) { const char* e = std::getenv(v); return e && std::string(e) == "on"; };
    P.meet_ways_only = on("SKID_MEET_WAYS_ONLY");
    P.meet_timebox = on("SKID_MEET_TIMEBOX");
    P.meet_refill = on("SKID_MEET_REFILL");
    P.meet_window = on("SKID_MEET_WINDOW");
    P.meet_copresence = on("SKID_MEET_COPRESENCE");
    P.meet_near = on("SKID_MEET_NEAR");
    // coop-fixes switches, as the launch sets them (defaults off = as before)
    if (const char* e = std::getenv("SKID_COOP_AIR_BAND")) P.air_band_top_m = std::string(e) == "on" ? 5.0 : 0.0;
    if (const char* e = std::getenv("SKID_COOP_CONSUMED_CONFIRM")) P.consumed_confirm_plans = std::string(e) == "on" ? 3 : 1;
    P.gain_envelope = on("SKID_COOP_GAIN_ENVELOPE");
    if (argc > 5) P.max_gap_s = std::atof(argv[5]);
    const double duration = argc > 6 ? std::atof(argv[6]) : 900.0;
    const double threshold = argc > 7 ? std::atof(argv[7]) : -70.0;
    const double dt = 0.5;

    // ---- inputs (coop_replay's prep and files) ----
    double tj = 0;
    std::vector<Input> I;
    {
        std::ifstream f(prep);
        if (!f) { std::cerr << "cannot open " << prep << "\n"; return 1; }
        std::string w;
        while (f >> w) {
            if (w == "tj") f >> tj;
            else if (w == "robot") { I.emplace_back(); f >> I.back().name >> I.back().platform >> I.back().speed >> I.back().rate >> I.back().speed_src; }
            else if (w == "Test" || w == "Ttrue") {
                std::string n;
                f >> n;
                Matrix4d T;
                for (int i = 0; i < 16; ++i) f >> T(i / 4, i % 4);
                for (auto& r : I)
                    if (r.name == n) (w == "Test" ? r.Test : r.Ttrue) = T;
            } else if (w == "track") {
                std::string n;
                int k;
                f >> n >> k;
                Input* r = nullptr;
                for (auto& x : I)
                    if (x.name == n) r = &x;
                for (int i = 0; i < k; ++i) {
                    double t, x, y, z;
                    f >> t >> x >> y >> z;
                    if (r) r->track.push_back({t, {x, y, z}});
                }
            } else { std::cerr << "prep: unknown entry " << w << "\n"; return 1; }
        }
    }
    if (I.size() != 3 || tj <= 0) { std::cerr << "prep: need 3 robots and tj\n"; return 1; }
    for (auto& r : I) {
        r.cfg = readRobotConfig(cfgdir + "/" + r.platform + ".yaml");
        std::ifstream f(run + "/coop_known_" + r.name + ".bin", std::ios::binary);
        if (!f) { std::cerr << "no coop_known of " << r.name << "\n"; return 1; }
        while (true) {
            double t;
            std::uint32_t n;
            if (!f.read(reinterpret_cast<char*>(&t), 8) || !f.read(reinterpret_cast<char*>(&n), 4)) break;
            std::vector<KnownCell> c(n);
            if (!f.read(reinterpret_cast<char*>(c.data()), 16ull * n)) break;
            if (t <= tj) r.cells_tj.insert(r.cells_tj.end(), c.begin(), c.end());
        }
        r.kfs = readKfdump(run + "/keyframes/" + r.name + ".kfdump");
        if (r.cells_tj.empty() || r.track.empty()) { std::cerr << "empty input of " << r.name << "\n"; return 1; }
        if (r.cfg.fit.radius_m > 0) P.terrain_fit = r.cfg.fit;
    }
    const int n = 3;
    auto Test = [&](int a, int b) { return Matrix4d(I[a].Test.inverse() * I[b].Test); };  // a <- b
    // terrain layers at tj, as sent (coop_replay's "layer" mode)
    std::vector<TerrainCells> layer(n);
    for (int r = 0; r < n; ++r) {
        TerrainLayer L(P);
        for (const auto& k : I[r].kfs) {
            if (k.stamp > tj) break;
            std::vector<Eigen::Vector3f> W(k.P.size());
            for (std::size_t i = 0; i < k.P.size(); ++i) W[i] = (k.T * k.P[i].cast<double>().homogeneous()).head<3>().cast<float>();
            std::vector<Vector2d> bodies;
            for (int m = 0; m < n; ++m) bodies.push_back(apply(Test(r, m), at(I[m], k.stamp).head<2>()));
            L.addScan(W, k.T.block<3, 1>(0, 3), bodies);
        }
        L.update();
        layer[r] = decodeTerrain(encodeTerrain(I[r].name, tj, L.cells()));
        I[r].kfs.clear();
    }

    std::ofstream out(outp);
    if (!out) { std::cerr << "cannot write " << outp << "\n"; return 1; }
    // the team map at tj (world frame, true transforms; 0.8 m cells: free / surface) for the figure
    {
        std::set<std::pair<long, long>> fr, su;
        for (int r = 0; r < n; ++r)
            for (const auto& c : I[r].cells_tj) {
                Vector2d w = apply(I[r].Ttrue, Vector2d(c.x, c.y), c.z);
                auto key = std::make_pair(std::lround(std::floor(w.x() / 0.8)), std::lround(std::floor(w.y() / 0.8)));
                (c.k > 0 ? fr : su).insert(key);
            }
        out << "{\"type\":\"map\",\"cell\":0.8,\"free\":[";
        bool first = true;
        for (const auto& k : fr) { out << (first ? "" : ",") << "[" << k.first << "," << k.second << "]"; first = false; }
        out << "],\"surface\":[";
        first = true;
        for (const auto& k : su) { out << (first ? "" : ",") << "[" << k.first << "," << k.second << "]"; first = false; }
        out << "]}\n";
    }
    out << "{\"type\":\"setup\",\"tj\":" << num(tj) << ",\"idle_round\":" << (P.idle_round ? "true" : "false")
        << ",\"rules\":{\"ways_only\":" << P.meet_ways_only << ",\"timebox\":" << P.meet_timebox << ",\"refill\":"
        << P.meet_refill << ",\"window\":" << P.meet_window << ",\"window_s\":" << num(P.meet_window_s) << ",\"near\":" << P.meet_near
        << ",\"refill_period_s\":" << num(P.meet_refill_period_s) << "},\"near_region_m\":" << num(P.near_region_m) << ",\"max_gap_s\":" << num(P.max_gap_s) << ",\"meet_wait_s\":"
        << num(P.meet_wait_s) << ",\"meet_margin_s\":" << num(P.meet_margin_s) << ",\"threshold_dbm\":" << num(threshold)
        << ",\"duration_s\":" << num(duration) << ",\"robots\":[";
    for (int r = 0; r < n; ++r)
        out << (r ? "," : "") << "{\"name\":\"" << I[r].name << "\",\"platform\":\"" << I[r].platform << "\",\"speed\":"
            << num(I[r].speed) << ",\"rate\":" << num(I[r].rate) << "}";
    out << "]}\n";

    // ---- the robots ----
    std::vector<Vector2d> done;  // world: centres of explored regions (the whole team's)
    std::vector<Robot> R(n);
    double now = 0;  // seconds since tj
    auto world = [&](int r) { return Vector3d((I[r].Ttrue * R[r].pos.homogeneous()).head<3>()); };
    auto event = [&](int r, const std::string& what, const std::string& json) {
        out << "{\"type\":\"event\",\"t\":" << num(now) << ",\"robot\":\"" << I[r].name << "\",\"what\":\"" << what
            << "\",\"data\":" << json << "}\n";
    };
    auto snapshotOf = [&](int r) {
        Snapshot s;
        s.pos = R[r].pos;
        s.speed = I[r].speed;
        s.rate = I[r].rate;
        s.own_cells = &I[r].cells_tj;
        s.own_terrain = &layer[r];
        for (int m = 0; m < n; ++m) {
            if (m == r) continue;
            Mate mt;
            mt.name = I[m].name;
            mt.T_own_mate = Test(r, m);
            mt.cells = &I[m].cells_tj;
            mt.terrain = &layer[m];
            mt.body = I[m].cfg.body;
            s.mates.push_back(mt);
        }
        if (R[r].meet && R[r].meet->record().valid()) s.places = {R[r].meet->record().P.head<2>()};
        return s;
    };
    // a plan without the explored regions
    auto plan = [&](int r, std::unique_ptr<RegionPlanner>& pl, std::shared_ptr<RoundResult>& res, std::vector<int>& old) {
        pl = std::make_unique<RegionPlanner>(P, I[r].cfg);
        RoundResult full = pl->plan(snapshotOf(r));
        std::vector<char> drop(full.regions.size(), 0);
        for (std::size_t i = 0; i < full.regions.size(); ++i) {
            const Vector2d w = apply(I[r].Ttrue, full.regions[i].centre);
            for (const auto& d : done)
                if ((w - d).norm() <= P.near_region_m) drop[i] = 1;
        }
        res = std::make_shared<RoundResult>(without(full, drop, &old));
    };
    for (int r = 0; r < n; ++r) {
        R[r].in = I[r];
        R[r].idx = r;
        R[r].pos = at(I[r], tj);
        R[r].steer = Steer(P);
        R[r].idle = IdleRound(P);
        R[r].agent = std::make_unique<Agent>(I[r].name, P, I[r].cfg.body, [&, r]() {
            Robot& x = R[r];
            plan(r, x.round_pl, x.round_res, x.round_old);
            x.idle.roundStarted(now, done.size());
            x.value = std::make_shared<BundleValue>(P, I[r].cfg, *x.round_res, I[r].speed, I[r].rate);
            double t_left = std::numeric_limits<double>::quiet_NaN();
            if (x.meet && x.meet->phase() != Meeting::Phase::kIdle && x.meet->record().valid() &&
                x.meet->record().t_meet > now) {  // apart, or at P early (it may leave for a region again)
                t_left = x.meet->record().t_meet - now;
                x.value->setDeadline(t_left, 0, P.meet_margin_s);
            }
            OwnRegions o;
            for (const auto& g : x.round_res->regions) { o.centre.push_back(g.centre); o.gain_m3.push_back(g.gain_m3); }
            auto v = x.value;
            o.value = [v](const std::vector<int>& p) { return (*v)(p); };
            o.lift = [v]() { return v->lift(); };
            event(r, "round", "{\"round\":" + std::to_string(x.agent ? x.agent->round() : 0) + ",\"regions\":" +
                                  std::to_string(x.round_res->regions.size()) + ",\"t_left\":" + num(t_left) + "}");
            return o;
        });
        std::vector<std::string> team;
        for (const auto& x : I) team.push_back(x.name);
        Meeting::Hooks h;
        h.candidates = [&, r]() {
            // as coop_node: the team's region centres away from the current P, the 8 nearest (structure test left
            // out: the replay has no surface count per candidate worth the time; logged as such)
            std::vector<Eigen::Vector3d> c;
            const bool have = R[r].meet->record().valid();
            for (const auto& k : R[r].agent->keys())
                if (auto p = R[r].agent->keyCentre(k))
                    if (!have || (*p - R[r].meet->record().P.head<2>()).norm() >= P.match_radius_m) c.emplace_back(p->x(), p->y(), R[r].pos.z());
            std::sort(c.begin(), c.end(), [&](const Eigen::Vector3d& a, const Eigen::Vector3d& b) {
                return (a - R[r].pos).head<2>().norm() < (b - R[r].pos).head<2>().norm();
            });
            std::vector<Eigen::Vector2d> pool;
            for (const auto& p : c) pool.push_back(p.head<2>());
            if (c.size() > 8) c.resize(8);
            if (P.meet_near && have) {  // R5 as coop_node
                std::vector<Eigen::Vector2d> keep;
                for (const auto& p : c) keep.push_back(p.head<2>());
                addNearCandidates(keep, pool, R[r].meet->record().P.head<2>(), P.meet_near_n);
                for (std::size_t i = c.size(); i < keep.size(); ++i) c.emplace_back(keep[i].x(), keep[i].y(), R[r].pos.z());
            }
            return c;
        };
        h.ways = [&, r](const std::vector<Eigen::Vector3d>& pts) {
            RegionPlanner pl(P, I[r].cfg);
            Snapshot s = snapshotOf(r);
            s.places.clear();
            for (const auto& p : pts) s.places.push_back(p.head<2>());
            return pl.plan(s).place_way_m;
        };
        h.frame = [&, r](const std::string& other, Matrix4d& T) {
            for (int m = 0; m < n; ++m)
                if (I[m].name == other) { T = Test(r, m); return true; }
            return false;
        };
        R[r].meet = std::make_unique<Meeting>(I[r].name, team, P, h);
    }
    for (int r = 0; r < n; ++r) {
        std::map<std::string, Matrix4d> team;
        for (int m = 0; m < n; ++m)
            if (m != r) team[I[m].name] = Test(r, m);
        R[r].agent->setTeam(0.0, team);
    }

    skid_slam::link::LinkConfig lc;
    lc.threshold_dbm = threshold;
    auto up = [&](int a, int b) {
        Vector3d pa = world(a), pb = world(b);
        pa.z() += 0.8;
        pb.z() += 0.8;
        return skid_slam::link::freeSpaceRssiDbm((pa - pb).norm(), lc.frequency_hz, lc.tx_power_dbm, lc.distance_min_m) >= lc.threshold_dbm;
    };
    std::vector<std::pair<int, AuctionMsg>> auctions;
    std::vector<std::pair<int, MeetMsg>> meets;
    std::map<std::pair<int, int>, bool> link_state;
    double state_t = -1e9;

    // ---- the loop ----
    for (now = 0; now <= duration; now += dt) {
        // deliveries of the last step's messages
        for (const auto& [from, m] : auctions)
            for (int b = 0; b < n; ++b)
                if (b != from && up(from, b)) {
                    R[b].agent->receive(decodeAuction(encodeAuction(m)), now);
                    R[b].meet->heard(I[from].name, now);
                }
        for (const auto& [from, m] : meets)
            for (int b = 0; b < n; ++b)
                if (b != from && up(from, b)) R[b].meet->receive(decodeMeet(encodeMeet(m)), now);
        auctions.clear();
        meets.clear();
        for (int a = 0; a < n; ++a)
            for (int b = a + 1; b < n; ++b) {
                const bool u = up(a, b);
                auto it = link_state.find({a, b});
                if (it == link_state.end() || it->second != u) {
                    link_state[{a, b}] = u;
                    out << "{\"type\":\"link\",\"t\":" << num(now) << ",\"a\":\"" << I[a].name << "\",\"b\":\"" << I[b].name
                        << "\",\"up\":" << (u ? 1 : 0) << "}\n";
                }
            }

        const bool emit = now - state_t >= 1.0 - 1e-9;
        if (emit) state_t = now;
        for (int r = 0; r < n; ++r) {
            Robot& x = R[r];
            if (now - x.plan_t >= 5.0) {
                x.plan_t = now;
                plan(r, x.fresh_pl, x.fresh_res, x.fresh_old);
            }
            if (auto m = x.agent->poll(now)) auctions.push_back({r, *m});
            // the meeting
            Meeting::Tick mt;
            mt.now = now;
            mt.pos = x.pos;
            mt.speed = I[r].speed;
            mt.team_joined = true;
            mt.released = true;  // the replay starts at the merge
            const auto before = x.meet->phase();
            const auto before_epoch = x.meet->record().epoch;
            for (const auto& m : x.meet->step(mt)) meets.push_back({r, m});
            for (const auto& e : x.meet->takeEvents()) event(r, "meet_" + e.name, e.json);
            if (x.meet->phase() == Meeting::Phase::kApart &&
                (before != Meeting::Phase::kApart || x.meet->record().epoch != before_epoch)) {
                x.last_target_t = now;
                x.plan_t = -1e9;
                x.agent->trigger(now, "meet_part");
                plan(r, x.fresh_pl, x.fresh_res, x.fresh_old);
                x.plan_t = now;
            }
            // who steers (as coop_node)
            SteerInput in;
            in.now = now;
            in.pos = x.pos.head<2>();
            in.option = true;
            in.joined = true;
            in.speed_mps = I[r].speed;
            auto t = x.agent->target(now);
            int fr = -1;
            if (t) {
                x.last_target_t = now;
                in.assigned = true;
                in.key = t->key;
                in.region = t->centre;
                double bd = P.match_radius_m;
                for (std::size_t i = 0; i < x.fresh_res->regions.size(); ++i) {
                    const double d = (x.fresh_res->regions[i].centre - t->centre).norm();
                    if (d <= bd) { bd = d; fr = int(i); }
                }
                in.exhausted = fr < 0;
                if (fr >= 0) {
                    in.way_m = x.fresh_res->regions[fr].way_m;
                    in.gain_m3 = x.fresh_res->regions[fr].gain_m3;
                }
            }
            std::vector<Vector2d> to_p;
            if (x.meet->record().valid()) {
                in.meet_apart = x.meet->phase() == Meeting::Phase::kApart;
                in.meet_gather = x.meet->phase() == Meeting::Phase::kGather;
                in.meet_busy = x.meet->busy();
                in.meet_epoch = x.meet->record().epoch;
                in.t_meet = x.meet->record().t_meet;
                if (!x.fresh_res->place_way_m.empty() && std::isfinite(x.fresh_res->place_way_m[0])) {
                    in.meet_way_m = x.fresh_res->place_way_m[0];
                    to_p = x.fresh_pl->wayToPlace(0);
                } else {
                    // no planned way: the estimate is the straight line x sqrt(2) (as the node), but the robot does
                    // not drive it (a straight line leaves the passable grid); it stands until a plan has a way
                    in.meet_way_m = std::sqrt(2.0) * (x.meet->record().P - x.pos).head<2>().norm();
                }
                in.no_region_s = t ? 0.0 : now - x.last_target_t;
            }
            SteerOutput o = x.steer.step(in);
            for (const auto& e : o.events) {
                std::ostringstream s;
                s << "{\"what\":\"" << e << "\",\"key\":\"" << in.key << "\",\"t_left\":" << num(in.t_meet - now)
                  << ",\"way_to_P\":" << num(in.meet_way_m) << ",\"bundle_left\":" << x.agent->path().size() << "}";
                event(r, "steer", s.str());
            }
            if (o.give_back) x.agent->trigger(now, o.reason);
            else if (x.idle.due(now, bool(t), done.size(), -kInf,
                                x.meet->phase() == Meeting::Phase::kApart && x.meet->record().valid() &&
                                    !x.steer.goingToP())) {
                event(r, "idle_round", "{\"idle_s\":" + num(x.idle.idleS(now)) + ",\"done\":" + std::to_string(done.size()) + "}");
                x.agent->trigger(now, "idle");
            }
            // motion
            std::vector<Vector2d> route;
            std::string mode = "idle";
            if (o.owner == SteerOutput::Owner::kMeet) {
                mode = in.meet_gather ? "at_P" : "to_P";
                // the steer leaves the last near_region_m to the local planner (no target); the replay has none, so it
                // keeps driving the planned way until the straight distance (the Meeting's arrival test) is within
                // 0.8 x near_region_m (else a robot can stop at 10.09 m with a 10.0 m way and miss the meeting)
                const double d_p = (x.meet->record().P.head<2>() - x.pos.head<2>()).norm();
                if (!in.meet_gather && (o.target || d_p > 0.8 * P.near_region_m)) route = to_p;
                if (!in.meet_gather && to_p.empty()) {
                    // no planned way to P from here: back off along its own trail (driven, so passable) until a plan
                    // has a way again (GBPlanner would plan on its own map; the replay has only the region planner)
                    while (!x.trail.empty() && (x.trail.back() - x.pos.head<2>()).norm() < 0.3) x.trail.pop_back();
                    if (!x.trail.empty()) {
                        route = {x.pos.head<2>(), x.trail.back()};
                        mode = "to_P_back";
                    }
                }
            } else if (o.owner == SteerOutput::Owner::kCoop && fr >= 0) {
                mode = "region";
                const int planner_idx = x.fresh_old[fr];
                if (in.way_m > P.near_region_m) {
                    route = x.fresh_pl->wayTo(planner_idx);
                    x.mapping_since = -1;
                } else {
                    // at the region: mapping for gain / rate, then it is done for the team
                    mode = "mapping";
                    if (x.mapping_since < 0 || x.mapping_key != in.key) { x.mapping_since = now; x.mapping_key = in.key; }
                    // seen volume: own rate while mapping, at most the region's gain (counted once per region key)
                    double& sk = x.seen_by_key[in.key];
                    const double add = std::min(I[r].rate * dt, std::max(0.0, in.gain_m3 - sk));
                    sk += add;
                    x.seen_m3 += add;
                    if (now - x.mapping_since >= in.gain_m3 / std::max(1.0, I[r].rate)) {
                        done.push_back(apply(I[r].Ttrue, x.fresh_res->regions[fr].centre));
                        event(r, "region_done", "{\"key\":\"" + in.key + "\",\"centre\":" + xy(done.back()) + "}");
                        x.mapping_since = -1;
                        x.plan_t = -1e9;  // replan at once: the region is gone
                    }
                }
            }
            if (route.size() >= 2) {
                // The route is replanned every 5 s from the position at that time, so start from the closest point
                // on it (the last of equal ones) instead of driving back to route[1] every tick.
                double left = I[r].speed * dt;
                Vector2d p = x.pos.head<2>();
                std::size_t from = 1;
                double best = kInf;
                Vector2d on = p;
                for (std::size_t i = 1; i < route.size(); ++i) {
                    const Vector2d a = route[i - 1], d = route[i] - a;
                    const double L2 = d.squaredNorm();
                    const double u = L2 > 0 ? std::clamp((p - a).dot(d) / L2, 0.0, 1.0) : 0.0;
                    const Vector2d q = a + u * d;
                    const double e = (q - p).norm();
                    if (e <= best + 1e-9) { best = e; from = i; on = q; }
                }
                p = on;
                for (std::size_t i = from; i < route.size() && left > 0; ++i) {
                    const Vector2d d = route[i] - p;
                    const double L = d.norm();
                    if (L <= left) { p = route[i]; left -= L; }
                    else { p += d * (left / L); left = 0; }
                }
                x.pos.head<2>() = p;
            }
            if (mode != "to_P_back" && (x.trail.empty() || (x.trail.back() - x.pos.head<2>()).norm() >= 0.4))
                x.trail.push_back(x.pos.head<2>());
            // state, once a second
            if (emit) {
                const Vector3d w = world(r);
                std::vector<int> path;
                for (const auto& k : x.agent->path()) {
                    const int i = x.agent->ownRegionOf(k);
                    if (i >= 0) path.push_back(i);
                }
                const double ret = x.value ? x.value->returnTime(path) : kInf;
                out << "{\"type\":\"state\",\"t\":" << num(now) << ",\"robot\":\"" << I[r].name << "\",\"pos\":"
                    << xy(w.head<2>()) << ",\"mode\":\"" << mode << "\",\"key\":\"" << in.key << "\",\"bundle\":[";
                for (std::size_t i = 0; i < path.size(); ++i)
                    out << (i ? "," : "") << xy(apply(I[r].Ttrue, x.round_res->regions[path[i]].centre));
                out << "],\"meet\":\"" << Meeting::name(x.meet->phase()) << "\",\"epoch\":" << x.meet->record().epoch
                    << ",\"t_meet\":" << num(x.meet->record().valid() ? x.meet->record().t_meet : kInf) << ",\"P\":"
                    << (x.meet->record().valid() ? xy(apply(I[r].Ttrue, x.meet->record().P.head<2>())) : "null")
                    << ",\"going\":" << (x.steer.goingToP() ? 1 : 0) << ",\"slack\":"
                    << num(x.meet->record().valid() && x.value && x.value->hasDeadline() ? x.meet->record().t_meet - now - ret : kInf)
                    << ",\"in_range\":" << x.meet->inRange(now).size() << ",\"seen_m3\":" << num(x.seen_m3)
                    << ",\"regions_held\":" << x.seen_by_key.size() << "}\n";
            }
        }
    }
    std::cerr << "meet_replay: " << duration << " s, " << done.size() << " regions done\n";
    return 0;
}
