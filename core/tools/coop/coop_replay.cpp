// Check A of the cooperative exploration on a stored exploration run (DESIGN.md section 5 A and "Terrain layer between
// robots"): every robot's regions, bids and CBBA agreement at the merge, with three sources for the ground only
// teammates have seen:
//   raw     the teammates' raw clouds, placed with the TRUE relative transforms, terrain computed per robot (reference)
//   layer   the teammates' terrain layers (0.4 m, ground + step, quantised as on the wire), placed with the ESTIMATED
//           transforms (the measured merge error applies)
//   coarse  no teammate terrain: the coarse rule on the announced cells
//   layer_true     as layer, placed with the TRUE transforms (rotation and quantisation only, no merge error)
//   layer_notrack  as layer, without the teammates' driven tracks (is the track rule redundant?)
// The announced cells (coop_known) are placed with the estimated transforms in every mode.
//
//   coop_replay <prep.txt> <run dir> <coop config dir> <out.json>
// prep.txt: meet_replay_prep_skid.py. Output: one JSON object (regions, ways, assignments, bytes, times).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "skid_slam/coop/cbba.hpp"
#include "skid_slam/coop/regions.hpp"
#include "skid_slam/coop/terrain.hpp"
#include "skid_slam/coop/wire.hpp"

using namespace skid_slam::coop;
using Eigen::Matrix4d;
using Eigen::Vector2d;
using Eigen::Vector3d;

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

struct Robot
{
    std::string name, platform, speed_src;
    double speed = 0, rate = 0;
    Matrix4d Test, Ttrue;
    std::vector<std::pair<double, Vector3d>> track;  // own frame
    std::vector<KnownCell> cells_tj;                 // announced up to tj
    std::uint64_t known_bytes_total = 0, known_bytes_tj = 0;
    RobotConfig cfg;
    struct Kf { double stamp; Matrix4d T; std::vector<Eigen::Vector3f> P; };
    std::vector<Kf> kfs;
};

std::vector<Robot::Kf> readKfdump(const std::string& path)
{
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot open " + path);
    std::vector<char> b((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    std::vector<Robot::Kf> out;
    std::size_t o = 0;
    auto need = [&](std::size_t n) { return o + n <= b.size(); };
    while (need(4)) {
        if (std::memcmp(b.data() + o, "KFD1", 4) != 0) throw std::runtime_error("bad kfdump magic in " + path);
        if (!need(4 + 28 + 128 + 128 + 4)) break;
        std::size_t q = o + 4;
        Robot::Kf k;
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

Vector3d at(const Robot& r, double t)
{
    auto it = std::lower_bound(r.track.begin(), r.track.end(), t, [](const auto& a, double v) { return a.first < v; });
    if (it == r.track.end()) return r.track.back().second;
    return it->second;
}

std::string num(double v)
{
    if (!std::isfinite(v)) return "null";
    char b[64];
    std::snprintf(b, sizeof b, "%.4g", v);
    return b;
}
std::string vec2(const Vector2d& v) { return "[" + num(v.x()) + "," + num(v.y()) + "]"; }

// key of a common-frame 0.8 m voxel
std::int64_t ckey(const Vector3d& p)
{
    std::int64_t x = std::int64_t(std::floor(p.x() / 0.8)) + (1 << 20), y = std::int64_t(std::floor(p.y() / 0.8)) + (1 << 20),
                 z = std::int64_t(std::floor(p.z() / 0.8)) + (1 << 10);
    return (x << 32) | (y << 11) | z;
}

struct ModeOut
{
    std::string mode;
    // per robot
    std::map<std::string, RoundResult> res;
    std::map<std::string, std::vector<std::set<std::int64_t>>> common_cells;  // per region
    std::map<std::string, std::vector<Vector2d>> common_centre;
    std::map<std::string, std::vector<std::vector<int>>> frontier;
    std::map<std::string, std::vector<int>> path;  // own region indices
    std::map<std::string, bool> lifted;
    std::map<std::string, double> value;
    double cbba_ms = 0;
    int cbba_msgs = 0;
    double cbba_settle_s = 0;
    std::string cbba_check;
    // the agreement as robot r saw it: key of each own region, its bundle (keys in bid order), winners of all keys
    std::map<std::string, std::vector<std::string>> own_key, bundle, pathk;
    std::map<std::string, std::string> winner;
};

}  // namespace

int main(int argc, char** argv)
{
    if (argc != 5) {
        std::cerr << "usage: coop_replay <prep.txt> <run dir> <coop config dir> <out.json>\n";
        return 2;
    }
    const std::string prep = argv[1], run = argv[2], cfgdir = argv[3], outp = argv[4];
    using clk = std::chrono::steady_clock;
    auto msf = [](clk::time_point a) { return std::chrono::duration<double, std::milli>(clk::now() - a).count(); };
    Params P;
    double tj = 0;
    std::vector<Robot> R;
    {
        std::ifstream f(prep);
        if (!f) { std::cerr << "cannot open " << prep << "\n"; return 1; }
        std::string w;
        while (f >> w) {
            if (w == "tj") f >> tj;
            else if (w == "robot") { R.emplace_back(); f >> R.back().name >> R.back().platform >> R.back().speed >> R.back().rate >> R.back().speed_src; }
            else if (w == "Test" || w == "Ttrue") {
                std::string n;
                f >> n;
                Matrix4d T;
                for (int i = 0; i < 16; ++i) f >> T(i / 4, i % 4);
                for (auto& r : R)
                    if (r.name == n) (w == "Test" ? r.Test : r.Ttrue) = T;
            } else if (w == "track") {
                std::string n;
                int k;
                f >> n >> k;
                Robot* r = nullptr;
                for (auto& x : R)
                    if (x.name == n) r = &x;
                for (int i = 0; i < k; ++i) {
                    double t, x, y, z;
                    f >> t >> x >> y >> z;
                    r->track.push_back({t, {x, y, z}});
                }
            } else { std::cerr << "prep: unknown entry " << w << "\n"; return 1; }
        }
    }
    if (R.size() != 3 || tj <= 0) { std::cerr << "prep: need 3 robots and tj\n"; return 1; }
    for (auto& r : R) {
        r.cfg = readRobotConfig(cfgdir + "/" + r.platform + ".yaml");
        std::ifstream f(run + "/coop_known_" + r.name + ".bin", std::ios::binary);
        if (!f) { std::cerr << "no coop_known of " << r.name << "\n"; return 1; }
        while (true) {
            double t;
            std::uint32_t n;
            if (!f.read(reinterpret_cast<char*>(&t), 8) || !f.read(reinterpret_cast<char*>(&n), 4)) break;
            std::vector<KnownCell> c(n);
            if (!f.read(reinterpret_cast<char*>(c.data()), 16ull * n)) break;
            r.known_bytes_total += 12 + 16ull * n;
            if (t <= tj) {
                r.known_bytes_tj += 12 + 16ull * n;
                r.cells_tj.insert(r.cells_tj.end(), c.begin(), c.end());
            }
        }
        r.kfs = readKfdump(run + "/keyframes/" + r.name + ".kfdump");
        if (r.cells_tj.empty() || r.kfs.empty() || r.track.empty()) { std::cerr << "empty input of " << r.name << "\n"; return 1; }
    }
    if (const char* m = std::getenv("COOP_MATCH")) P.match_one_to_one = std::string(m) == "one2one";
    // the terrain plane every robot fits and sends: the one the ANYmal's limits are defined on
    for (auto& r : R)
        if (r.cfg.fit.radius_m > 0) P.terrain_fit = r.cfg.fit;
    const int n = 3;
    auto Test = [&](int a, int b) { Matrix4d T = R[a].Test.inverse() * R[b].Test; return T; };    // a <- b
    auto Ttrue = [&](int a, int b) { Matrix4d T = R[a].Ttrue.inverse() * R[b].Ttrue; return T; };
    // merge error at tj: teammates' positions through the estimated vs the true transform
    std::vector<double> merr;
    for (int a = 0; a < n; ++a)
        for (int b = 0; b < n; ++b)
            if (a != b) {
                Vector3d p = at(R[b], tj);
                merr.push_back(((Test(a, b) - Ttrue(a, b)) * Eigen::Vector4d(p.x(), p.y(), p.z(), 1)).head<3>().norm());
            }
    auto robots_xy = [&](int frame, double t, bool truth) {
        std::vector<Vector2d> v;
        for (int m = 0; m < n; ++m) {
            Vector3d p = at(R[m], t);
            Matrix4d T = truth ? Ttrue(frame, m) : Test(frame, m);
            v.push_back((T * Eigen::Vector4d(p.x(), p.y(), p.z(), 1)).head<2>());
        }
        return v;
    };

    // ---- own layers: bytes as sent every 2 s, the layer at tj, and to the end of the run ----
    std::vector<TerrainCells> layer_tj(n);
    std::vector<TerrainLayer> layer_obj_tj(n, TerrainLayer(P));  // with the 0.2 m samples (slope check analysis)
    std::vector<std::uint64_t> bytes_tj(n, 0), bytes_run(n, 0), bytes_full_tj(n, 0), msgs_run(n, 0);
    std::vector<double> upd_ms(n, 0);
    std::vector<int> upd_calls(n, 0);
    double run_end = 0;
    for (int r = 0; r < n; ++r) {
        TerrainLayer L(P);
        double next = 2.0;
        bool snap = false;
        auto flush = [&](double t) {
            auto t0 = clk::now();
            TerrainCells ch = L.update();
            upd_ms[r] += msf(t0);
            upd_calls[r]++;
            if (ch.empty()) return;
            std::uint64_t b = encodeTerrain(R[r].name, t, ch).size();
            bytes_run[r] += b;
            msgs_run[r]++;
            if (t <= tj) bytes_tj[r] += b;
        };
        for (const auto& k : R[r].kfs) {
            while (k.stamp >= next) { flush(next); next += 2.0; }
            if (!snap && k.stamp > tj) {
                flush(tj);
                layer_tj[r] = L.cells();
                layer_obj_tj[r] = L;
                snap = true;
            }
            std::vector<Eigen::Vector3f> W(k.P.size());
            for (std::size_t i = 0; i < k.P.size(); ++i) W[i] = (k.T * k.P[i].cast<double>().homogeneous()).head<3>().cast<float>();
            L.addScan(W, k.T.block<3, 1>(0, 3), robots_xy(r, k.stamp, false));
            run_end = std::max(run_end, k.stamp);
        }
        flush(next);
        if (!snap) { layer_tj[r] = L.cells(); layer_obj_tj[r] = L; }
        // the layer at tj as received: through the wire
        auto enc = encodeTerrain(R[r].name, tj, layer_tj[r]);
        bytes_full_tj[r] = enc.size();
        layer_tj[r] = decodeTerrain(enc);
    }
    // ---- raw reference layers: teammate m's raw clouds in robot r's frame with the true transform ----
    std::vector<std::vector<TerrainCells>> raw(n, std::vector<TerrainCells>(n));
    for (int r = 0; r < n; ++r)
        for (int m = 0; m < n; ++m) {
            if (m == r) continue;
            TerrainLayer L(P);
            Matrix4d T = Ttrue(r, m);
            for (const auto& k : R[m].kfs) {
                if (k.stamp > tj) break;
                Matrix4d TT = T * k.T;
                std::vector<Eigen::Vector3f> W(k.P.size());
                for (std::size_t i = 0; i < k.P.size(); ++i) W[i] = (TT * k.P[i].cast<double>().homogeneous()).head<3>().cast<float>();
                L.addScan(W, TT.block<3, 1>(0, 3), robots_xy(r, k.stamp, true));
            }
            L.update();
            raw[r][m] = L.cells();
        }

    // ---- the ANYmal's slope check: the edges that close its ways ----
    // Ways planned without the slope check; a region whose way with it is gone or > 1.2 x + 5 m is "closed"; every
    // edge of the slope-free way the check refuses is reported with (a) the layer plane used (5 x 5 cells of 0.4 m),
    // (b) ART's plane over 0.75 m on the source robot's 0.2 m cells, (b4) the same on its 0.4 m layer cells; the true
    // slope (c) is added offline from the world mesh (coop_slope_truth.py) at p_world.
    std::string slope_json = "null";
    auto slopeAnalysis = [&](int r, const Snapshot& s, const RegionPlanner& pl, const RoundResult& res) -> std::string {
        RobotConfig flat = R[r].cfg;
        flat.body.along_deg = flat.body.across_deg = 89.0;
        RegionPlanner ns(P, flat);
        RoundResult rn = ns.plan(s);
        const double fit_r = 0.75, off_plane = 0.10, min_r = (1.30 + 0.90) / 4;  // robot.launch; ART torso 1.30 x 0.90
        auto angles = [&](double gx, double gy, const Vector2d& d) {
            double al = gx * d.x() + gy * d.y(), ac = -gx * d.y() + gy * d.x();
            return std::make_pair(std::atan(std::fabs(al)) * 180 / M_PI, std::atan(std::fabs(ac)) * 180 / M_PI);
        };
        auto srcFrame = [&](int src, Matrix4d& T_own_src, int& m) {  // source robot index and own <- source
            m = r;
            T_own_src = Matrix4d::Identity();
            if (src <= 0) return;
            int j = 0;
            for (int q = 0; q < n; ++q) {
                if (q == r) continue;
                if (++j == src) { m = q; T_own_src = Test(r, q); }
            }
        };
        std::ostringstream o;
        int closed = 0, total = int(rn.regions.size());
        std::set<std::pair<int, int>> seen;
        o << "{\"regions\":" << total << ",\"edges\":[";
        bool first = true;
        const double h = P.path_cell_m;
        for (std::size_t j = 0; j < rn.regions.size(); ++j) {
            double wl = pl.wayToColumns(rn.regions[j].frontier);
            if (std::isfinite(wl) && wl <= 1.2 * rn.regions[j].way_m + 5) continue;
            ++closed;
            auto way = ns.wayTo(int(j));
            for (std::size_t i = 1; i < way.size(); ++i) {
                const Vector2d a = way[i - 1], b = way[i];
                if (pl.edgeSlopeOk(a, b)) continue;
                auto key = std::make_pair(int(std::floor(a.x() / h)) * 100000 + int(std::floor(a.y() / h)),
                                          int(std::floor(b.x() / h)) * 100000 + int(std::floor(b.y() / h)));
                if (!seen.insert(key).second) continue;
                const Vector2d d = (b - a).normalized();
                const bool diag = std::fabs(d.x()) > 0.1 && std::fabs(d.y()) > 0.1;
                bool detour = false;
                if (diag) {
                    for (const Vector2d& c : {Vector2d(b.x(), a.y()), Vector2d(a.x(), b.y())})
                        if ((pl.nodeAt(c) & 1) && pl.edgeSlopeOk(a, c) && pl.edgeSlopeOk(c, b)) detour = true;
                }
                // the endpoint that fails (the larger excess)
                Vector2d P_ = a;
                double best = -1e9, ground = 0;
                std::pair<double, double> la(-1, -1);
                for (const Vector2d& q : {a, b}) {
                    double gx, gy, gz;
                    if (!pl.gradientAt(q, gx, gy, &gz)) continue;
                    auto an = angles(gx, gy, d);
                    double ex = std::max(an.first - R[r].cfg.body.along_deg, an.second - R[r].cfg.body.across_deg);
                    if (ex > best) { best = ex; P_ = q; la = an; ground = gz; }
                }
                const int src = pl.terrainSource(P_);
                Matrix4d Ts;
                int m;
                srcFrame(src, Ts, m);
                Eigen::Vector4d ps = Ts.inverse() * Eigen::Vector4d(P_.x(), P_.y(), ground, 1);
                const Eigen::Matrix2d Rot = Ts.block<2, 2>(0, 0);
                std::pair<double, double> fb(-1, -1), f4(-1, -1);
                double gx, gy;
                const TerrainLayer& Lm = layer_obj_tj[m];
                auto fine = [&](int i, int jj, float& z) { return Lm.fineGround(i, jj, z); };
                if (planeSlope(fine, 0.2, int(std::floor(ps.x() / 0.2)), int(std::floor(ps.y() / 0.2)), fit_r, off_plane, min_r, gx, gy)) {
                    Vector2d g = Rot * Vector2d(gx, gy);
                    fb = angles(g.x(), g.y(), d);
                }
                const TerrainCells& Cm = layer_tj[m];
                auto coarse4 = [&](int i, int jj, float& z) {
                    auto it = Cm.find(cellKey(i, jj));
                    if (it == Cm.end()) return false;
                    z = it->second.ground;
                    return true;
                };
                if (planeSlope(coarse4, 0.4, int(std::floor(ps.x() / 0.4)), int(std::floor(ps.y() / 0.4)), fit_r, off_plane, min_r, gx, gy)) {
                    Vector2d g = Rot * Vector2d(gx, gy);
                    f4 = angles(g.x(), g.y(), d);
                }
                Eigen::Vector4d pw = R[r].Ttrue * Eigen::Vector4d(P_.x(), P_.y(), ground, 1);
                Vector2d dw = R[r].Ttrue.block<2, 2>(0, 0) * d;
                o << (first ? "" : ",") << "{\"p_world\":[" << num(pw.x()) << "," << num(pw.y()) << "," << num(pw.z())
                  << "],\"dir_world\":[" << num(dw.x()) << "," << num(dw.y()) << "],\"diag\":" << (diag ? 1 : 0)
                  << ",\"detour_ok\":" << (detour ? 1 : 0) << ",\"src\":" << src << ",\"a\":[" << num(la.first) << ","
                  << num(la.second) << "],\"b\":[" << num(fb.first) << "," << num(fb.second) << "],\"b4\":[" << num(f4.first)
                  << "," << num(f4.second) << "]}";
                first = false;
            }
        }
        o << "],\"closed\":" << closed << "}";
        return o.str();
    };

    // ---- plans per mode ----
    const std::vector<std::string> modes = {"raw", "layer", "layer_true", "coarse", "layer_notrack"};
    std::map<std::string, ModeOut> out;
    std::map<std::string, std::map<std::string, std::unique_ptr<RegionPlanner>>> planners;
    std::map<std::string, std::map<std::string, std::vector<double>>> plan_ms;
    for (const auto& mode : modes) {
        ModeOut& mo = out[mode];
        mo.mode = mode;
        for (int r = 0; r < n; ++r) {
            Snapshot s;
            s.pos = at(R[r], tj);
            s.speed = R[r].speed;
            s.rate = R[r].rate;
            s.own_cells = &R[r].cells_tj;
            s.own_terrain = &layer_tj[r];
            for (const auto& p : R[r].track)
                if (p.first <= tj) s.own_track.p.push_back(p.second);
            for (int m = 0; m < n; ++m) {
                if (m == r) continue;
                Mate mt;
                mt.name = R[m].name;
                mt.T_own_mate = Test(r, m);
                mt.cells = &R[m].cells_tj;
                mt.body = R[m].cfg.body;
                if (mode == "layer" || mode == "layer_notrack" || mode == "layer_true") mt.terrain = &layer_tj[m];
                if (mode != "layer_notrack")
                    for (const auto& p : R[m].track)
                        if (p.first <= tj) mt.track.p.push_back((mt.T_own_mate * p.second.homogeneous()).head<3>());
                s.mates.push_back(mt);
            }
            auto pl = std::make_unique<RegionPlanner>(P, R[r].cfg);
            RoundResult res;
            if (mode == "raw" || mode == "layer_true") {
                // one planner call with identity transforms for the terrain needs a separate Mate per source: the
                // announced cells keep the estimated transform, the terrain the identity
                Snapshot s3 = s;
                for (auto& mt : s3.mates) mt.terrain = nullptr;
                std::vector<Mate> extra;
                for (int m = 0; m < n; ++m) {
                    if (m == r) continue;
                    Mate t;
                    t.name = R[m].name + "_terrain";
                    t.T_own_mate = mode == "raw" ? Matrix4d::Identity() : Ttrue(r, m);
                    t.terrain = mode == "raw" ? &raw[r][m] : &layer_tj[m];
                    t.body = R[m].cfg.body;
                    extra.push_back(t);
                }
                s3.mates.insert(s3.mates.end(), extra.begin(), extra.end());
                res = pl->plan(s3);
            } else {
                res = pl->plan(s);
            }
            plan_ms[mode][R[r].name] = {res.timing.map_ms, res.timing.terrain_ms, res.timing.graph_ms, res.timing.regions_ms,
                                        res.timing.gain_ms, res.timing.ways_ms};
            auto& cc = mo.common_cells[R[r].name];
            auto& ce = mo.common_centre[R[r].name];
            for (const auto& g : res.regions) {
                std::set<std::int64_t> S;
                for (int v : g.gain_cells) S.insert(ckey((R[r].Test * pl->voxelCentre(v).homogeneous()).head<3>()));
                cc.push_back(std::move(S));
                ce.push_back((R[r].Test * Eigen::Vector4d(g.centre.x(), g.centre.y(), 0, 1)).head<2>());
                mo.frontier[R[r].name].push_back(g.frontier);
            }
            mo.res[R[r].name] = std::move(res);
            planners[mode][R[r].name] = std::move(pl);
        }
        // ---- CBBA among the three (event loop; ideal link) ----
        auto t0 = clk::now();
        std::vector<std::unique_ptr<Agent>> ag;
        std::vector<std::unique_ptr<BundleValue>> bv;
        for (int r = 0; r < n; ++r) {
            const RoundResult& rr = mo.res[R[r].name];
            bv.push_back(std::make_unique<BundleValue>(P, R[r].cfg, rr, R[r].speed, R[r].rate));
            BundleValue* vp = bv.back().get();
            const RoundResult* rp = &rr;
            ag.push_back(std::make_unique<Agent>(R[r].name, P, R[r].cfg.body, [vp, rp]() {
                OwnRegions o;
                for (const auto& g : rp->regions) { o.centre.push_back(g.centre); o.gain_m3.push_back(g.gain_m3); }
                o.value = [vp](const std::vector<int>& p) { return (*vp)(p); };
                o.lift = [vp]() { return vp->lift(); };
                return o;
            }));
        }
        for (int r = 0; r < n; ++r) {
            std::map<std::string, Matrix4d> team;
            for (int m = 0; m < n; ++m)
                if (m != r) team[R[m].name] = Test(r, m);
            ag[r]->setTeam(0.0, team);
        }
        double settle = 0;
        for (double t = 0; t < 30.0; t += 0.05) {
            std::vector<AuctionMsg> q;
            for (auto& a : ag)
                if (auto m = a->poll(t)) q.push_back(decodeAuction(encodeAuction(*m)));
            mo.cbba_msgs += int(q.size());
            for (const auto& m : q)
                for (auto& a : ag) a->receive(m, t);
            for (auto& a : ag) {
                a->target(t);  // drives (and lifts a first-region limit) as the node will
                settle = std::max(settle, a->changedAt());
            }
        }
        mo.cbba_ms = msf(t0);
        mo.cbba_settle_s = settle;
        // checks: same round, the same winner for every key in all three views
        std::ostringstream chk;
        for (int r = 1; r < n; ++r)
            if (ag[r]->round() != ag[0]->round()) chk << "round differs;";
        std::set<std::string> ks;
        for (auto& a : ag)
            for (auto& k : a->keys()) ks.insert(k);
        for (const auto& k : ks) {
            std::set<std::string> w;
            for (auto& a : ag) w.insert(a->winner(k));
            if (w.size() > 1) chk << "winner differs " << k << ";";
        }
        mo.cbba_check = chk.str().empty() ? "ok" : chk.str();
        for (int r = 0; r < n; ++r) {
            std::vector<int> p;
            for (const auto& k : ag[r]->path()) p.push_back(ag[r]->ownRegionOf(k));
            mo.path[R[r].name] = p;
            mo.value[R[r].name] = (*bv[r])(p);
            mo.lifted[R[r].name] = bv[r]->lifted();
            mo.own_key[R[r].name] = ag[r]->ownKeys();
            mo.bundle[R[r].name] = ag[r]->bundle();
            mo.pathk[R[r].name] = ag[r]->path();
        }
        for (const auto& k : ks) mo.winner[k] = ag[0]->winner(k);
    }

    // ---- team judge (var.py judge, on each mode's own regions; a cell counts once for the team) ----
    auto judge = [&](ModeOut& mo, const std::map<std::string, std::vector<int>>& paths, std::map<std::string, double>& v,
                     double& gap) {
        struct Ev { double t, e; const std::set<std::int64_t>* S; };
        std::vector<Ev> ev;
        for (int r = 0; r < n; ++r) {
            const auto& rr = mo.res[R[r].name];
            double t = 0;
            int pr = -1;
            for (int k : paths.at(R[r].name)) {
                double d = pr < 0 ? rr.regions[k].way_m : rr.between_m[pr][k];
                if (!std::isfinite(d)) continue;
                t += d / R[r].speed;
                double e = rr.regions[k].gain_m3 / R[r].rate;
                ev.push_back({t, e, &mo.common_cells[R[r].name][k]});
                t += e;
                pr = k;
            }
        }
        std::sort(ev.begin(), ev.end(), [](const Ev& a, const Ev& b) { return a.t < b.t; });
        std::set<std::int64_t> seen;
        v = {{"v120", 0}, {"v180", 0}, {"v300", 0}, {"disc", 0}};
        for (const auto& e : ev) {
            std::size_t nw = 0;
            for (auto k : *e.S)
                if (!seen.count(k)) ++nw;
            double g = nw * 0.512;
            v["disc"] += g * std::exp(-e.t / 120.0);
            for (auto T : {120, 180, 300}) v["v" + std::to_string(T)] += g * std::min(1.0, std::max(0.0, (T - e.t) / std::max(e.e, 1e-6)));
            seen.insert(e.S->begin(), e.S->end());
        }
        std::vector<Vector2d> f;
        for (int r = 0; r < n; ++r)
            if (!paths.at(R[r].name).empty()) f.push_back(mo.common_centre[R[r].name][paths.at(R[r].name)[0]]);
        gap = kInf;
        for (std::size_t a = 0; a < f.size(); ++a)
            for (std::size_t b = a + 1; b < f.size(); ++b) gap = std::min(gap, (f[a] - f[b]).norm());
    };

    // ---- output ----
    std::ofstream o(outp);
    o << "{\"tj\":" << num(tj) << ",\"merge_err_m\":[";
    for (std::size_t i = 0; i < merr.size(); ++i) o << (i ? "," : "") << num(merr[i]);
    o << "],\"run_end\":" << num(run_end) << ",\"robots\":{";
    for (int r = 0; r < n; ++r) {
        o << (r ? "," : "") << "\"" << R[r].name << "\":{\"platform\":\"" << R[r].platform << "\",\"speed\":" << num(R[r].speed)
          << ",\"rate\":" << num(R[r].rate) << ",\"terrain_cells_tj\":" << layer_tj[r].size()
          << ",\"terrain_bytes_full_tj\":" << bytes_full_tj[r] << ",\"terrain_bytes_sent_tj\":" << bytes_tj[r]
          << ",\"terrain_bytes_run\":" << bytes_run[r] << ",\"terrain_msgs_run\":" << msgs_run[r]
          << ",\"terrain_update_ms_mean\":" << num(upd_ms[r] / std::max(1, upd_calls[r]))
          << ",\"known_bytes_tj\":" << R[r].known_bytes_tj << ",\"known_bytes_run\":" << R[r].known_bytes_total << "}";
    }
    o << "},\"modes\":{";
    bool firstm = true;
    for (const auto& mode : modes) {
        ModeOut& mo = out[mode];
        std::map<std::string, double> v;
        double gap;
        judge(mo, mo.path, v, gap);
        // rule 2 (today's behaviour), as var.py old(): a region is this robot's when it arrives there first (straight
        // line / announced speed, teammates' positions through this robot's transforms); nearest of its own regions
        // first, then nearest from there, up to bundle_max; none of its own: all it can reach. Same regions, ways,
        // speeds and volume count as the CBBA plan.
        std::map<std::string, std::vector<int>> oldp;
        for (int r = 0; r < n; ++r) {
            const auto& rr = mo.res[R[r].name];
            std::vector<int> mine, all;
            for (std::size_t k = 0; k < rr.regions.size(); ++k) {
                if (!std::isfinite(rr.regions[k].way_m)) continue;
                all.push_back(int(k));
                const Vector2d c = rr.regions[k].centre;
                const double me = (c - at(R[r], tj).head<2>()).norm() / R[r].speed;
                bool first = true;
                for (int m = 0; m < n; ++m) {
                    if (m == r) continue;
                    Vector3d q = at(R[m], tj);
                    Vector2d qm = (Test(r, m) * q.homogeneous()).head<2>();
                    if ((c - qm).norm() / R[m].speed < me) first = false;
                }
                if (first) mine.push_back(int(k));
            }
            if (mine.empty()) mine = all;
            std::vector<int> L;
            int pr = -1;
            while (!mine.empty() && int(L.size()) < P.bundle_max) {
                auto it = std::min_element(mine.begin(), mine.end(), [&](int a, int b) {
                    double da = pr < 0 ? rr.regions[a].way_m : rr.between_m[pr][a];
                    double db = pr < 0 ? rr.regions[b].way_m : rr.between_m[pr][b];
                    return da < db;
                });
                L.push_back(*it);
                pr = *it;
                mine.erase(it);
            }
            oldp[R[r].name] = L;
        }
        std::map<std::string, double> vo;
        double gapo;
        judge(mo, oldp, vo, gapo);
        // old rule without the limit of 3 (ext.py oldx of the offline test): all its own regions, nearest first
        std::map<std::string, std::vector<int>> olda;
        {
            Params Pa = P;
            for (int r = 0; r < n; ++r) {
                const auto& rr = mo.res[R[r].name];
                std::vector<int> mine, all;
                for (std::size_t k = 0; k < rr.regions.size(); ++k) {
                    if (!std::isfinite(rr.regions[k].way_m)) continue;
                    all.push_back(int(k));
                    const Vector2d c = rr.regions[k].centre;
                    const double me = (c - at(R[r], tj).head<2>()).norm() / R[r].speed;
                    bool first = true;
                    for (int m = 0; m < n; ++m) {
                        if (m == r) continue;
                        Vector2d qm = (Test(r, m) * at(R[m], tj).homogeneous()).head<2>();
                        if ((c - qm).norm() / R[m].speed < me) first = false;
                    }
                    if (first) mine.push_back(int(k));
                }
                if (mine.empty()) mine = all;
                std::vector<int> L;
                int pr = -1;
                while (!mine.empty()) {
                    auto it = std::min_element(mine.begin(), mine.end(), [&](int a, int b) {
                        double da = pr < 0 ? rr.regions[a].way_m : rr.between_m[pr][a];
                        double db = pr < 0 ? rr.regions[b].way_m : rr.between_m[pr][b];
                        return da < db;
                    });
                    L.push_back(*it);
                    pr = *it;
                    mine.erase(it);
                }
                olda[R[r].name] = L;
            }
            (void)Pa;
        }
        // continuation (ext.py ext of the offline test, the same for both rules): the robot that finishes first goes on to the
        // nearest region nobody holds, until 300 s. A region of robot r is held when half or more of its cells
        // (common frame) are in regions already on someone's list (robots' region lists differ; no keys here).
        auto extend = [&](std::map<std::string, std::vector<int>> p) {
            std::set<std::int64_t> heldc;
            for (int r = 0; r < n; ++r)
                for (int k : p[R[r].name]) heldc.insert(mo.common_cells[R[r].name][k].begin(), mo.common_cells[R[r].name][k].end());
            auto held = [&](int r, int k) {
                const auto& S = mo.common_cells[R[r].name][k];
                if (S.empty()) return true;
                std::size_t c = 0;
                for (auto x : S) c += heldc.count(x);
                return 2 * c >= S.size();
            };
            while (true) {
                double bt = kInf, btr = kInf;
                int br = -1, bk = -1;
                for (int r = 0; r < n; ++r) {
                    const auto& rr = mo.res[R[r].name];
                    double t = 0;
                    int pr = -1;
                    for (int k : p[R[r].name]) {
                        double d = pr < 0 ? rr.regions[k].way_m : rr.between_m[pr][k];
                        if (!std::isfinite(d)) continue;
                        t += d / R[r].speed + rr.regions[k].gain_m3 / R[r].rate;
                        pr = k;
                    }
                    if (t >= 300) continue;
                    for (std::size_t k = 0; k < rr.regions.size(); ++k) {
                        if (std::find(p[R[r].name].begin(), p[R[r].name].end(), int(k)) != p[R[r].name].end()) continue;
                        if (held(r, int(k))) continue;
                        double d = pr < 0 ? rr.regions[k].way_m : rr.between_m[pr][k];
                        if (!std::isfinite(d)) continue;
                        double tr = d / R[r].speed;
                        if (t < bt - 1e-9 || (std::fabs(t - bt) <= 1e-9 && tr < btr)) { bt = t; btr = tr; br = r; bk = int(k); }
                    }
                }
                if (br < 0) break;
                p[R[br].name].push_back(bk);
                const auto& S = mo.common_cells[R[br].name][bk];
                heldc.insert(S.begin(), S.end());
            }
            return p;
        };
        std::map<std::string, std::map<std::string, double>> vx;
        for (const auto& np : std::vector<std::pair<std::string, std::map<std::string, std::vector<int>>>>{
                 {"cbba_cont", extend(mo.path)}, {"old_cont", extend(oldp)}, {"old_all", olda}}) {
            double g;
            judge(mo, np.second, vx[np.first], g);
        }
        o << (firstm ? "" : ",") << "\"" << mode << "\":{\"cbba_ms\":" << num(mo.cbba_ms) << ",\"cbba_msgs\":" << mo.cbba_msgs
          << ",\"cbba_settle_s\":" << num(mo.cbba_settle_s) << ",\"cbba_check\":\"" << mo.cbba_check << "\",\"gap\":" << num(gap);
        for (const auto& kv : v) o << ",\"" << kv.first << "\":" << num(kv.second);
        o << ",\"old\":{\"gap\":" << num(gapo);
        for (const auto& kv : vo) o << ",\"" << kv.first << "\":" << num(kv.second);
        o << "}";
        for (const auto& kv : vx) {
            o << ",\"" << kv.first << "\":{\"v120\":" << num(kv.second.at("v120")) << ",\"v180\":" << num(kv.second.at("v180"))
              << ",\"v300\":" << num(kv.second.at("v300")) << "}";
        }
        o << ",\"winner\":{";
        {
            bool f = true;
            for (const auto& kv : mo.winner) { o << (f ? "" : ",") << "\"" << kv.first << "\":\"" << kv.second << "\""; f = false; }
        }
        o << "}";
        // the 120 s analysis: the team value with one robot on its old-rule list and the others on CBBA's
        o << ",\"swap_old\":{";
        for (int r = 0; r < n; ++r) {
            auto mix = mo.path;
            mix[R[r].name] = oldp[R[r].name];
            std::map<std::string, double> vm;
            double gm;
            judge(mo, mix, vm, gm);
            o << (r ? "," : "") << "\"" << R[r].name << "\":{\"v120\":" << num(vm["v120"]) << ",\"v180\":" << num(vm["v180"])
              << ",\"v300\":" << num(vm["v300"]) << "}";
        }
        o << "}";
        o << ",\"robots\":{";
        firstm = false;
        for (int r = 0; r < n; ++r) {
            const std::string& nm = R[r].name;
            const RoundResult& rr = mo.res[nm];
            const auto& ms = plan_ms[mode][nm];
            o << (r ? "," : "") << "\"" << nm << "\":{\"plan_ms\":[";
            for (std::size_t i = 0; i < ms.size(); ++i) o << (i ? "," : "") << num(ms[i]);
            // the robot's own track after the merge (300 s): share of its path nodes judged from terrain that are
            // passable / reached (ter.py's check)
            {
                int nt = 0, np_ = 0, nr = 0, na = 0;
                std::set<int> seen;
                for (const auto& q : R[r].track) {
                    if (q.first <= tj || q.first > tj + 300) continue;
                    int f = planners[mode][nm]->nodeAt(q.second.head<2>());
                    if (f < 0) continue;
                    int key = int(std::floor(q.second.x() / 0.4)) * 100000 + int(std::floor(q.second.y() / 0.4));
                    if (!seen.insert(key).second) continue;
                    ++na;
                    if (!(f & 4)) continue;
                    ++nt;
                    np_ += f & 1;
                    nr += (f & 2) ? 1 : 0;
                }
                o << "],\"future_track\":[" << na << "," << nt << "," << np_ << "," << nr;
            }
            o << "],\"groups\":" << rr.frontier_groups << ",\"parts\":" << rr.split_regions << ",\"dropped\":" << rr.dropped
              << ",\"lifted\":" << (mo.lifted[nm] ? "true" : "false") << ",\"value\":" << num(mo.value[nm]) << ",\"path\":[";
            for (std::size_t i = 0; i < mo.path[nm].size(); ++i) o << (i ? "," : "") << mo.path[nm][i];
            o << "],\"old_path\":[";
            for (std::size_t i = 0; i < oldp[nm].size(); ++i) o << (i ? "," : "") << oldp[nm][i];
            o << "],\"pos\":" << vec2(at(R[r], tj).head<2>()) << ",\"own_key\":[";
            for (std::size_t i = 0; i < mo.own_key[nm].size(); ++i) o << (i ? "," : "") << "\"" << mo.own_key[nm][i] << "\"";
            o << "],\"bundle\":[";
            for (std::size_t i = 0; i < mo.bundle[nm].size(); ++i) o << (i ? "," : "") << "\"" << mo.bundle[nm][i] << "\"";
            o << "],\"pathk\":[";
            for (std::size_t i = 0; i < mo.pathk[nm].size(); ++i) o << (i ? "," : "") << "\"" << mo.pathk[nm][i] << "\"";
            // overlap of each region's cells with every teammate region (common frame): [robot, region, shared cells]
            o << "],\"ncells\":[";
            for (std::size_t g = 0; g < mo.common_cells[nm].size(); ++g) o << (g ? "," : "") << mo.common_cells[nm][g].size();
            o << "],\"overlap\":[";
            {
                bool f = true;
                for (std::size_t g = 0; g < mo.common_cells[nm].size(); ++g)
                    for (int m = 0; m < n; ++m) {
                        if (m == r) continue;
                        const auto& Om = mo.common_cells[R[m].name];
                        for (std::size_t h2 = 0; h2 < Om.size(); ++h2) {
                            std::size_t c = 0;
                            for (auto x : mo.common_cells[nm][g]) c += Om[h2].count(x);
                            if (!c) continue;
                            o << (f ? "" : ",") << "[" << g << ",\"" << R[m].name << "\"," << h2 << "," << c << "]";
                            f = false;
                        }
                    }
            }
            o << "],\"regions\":[";
            for (std::size_t g = 0; g < rr.regions.size(); ++g) {
                const Region& G = rr.regions[g];
                o << (g ? "," : "") << "{\"c\":" << vec2(mo.common_centre[nm][g]) << ",\"c_own\":" << vec2(G.centre) << ",\"gain\":" << num(G.gain_m3)
                  << ",\"way\":" << num(G.way_m) << ",\"coarse\":" << (G.way_coarse ? 1 : 0) << ",\"mate_terrain\":" << (G.way_mate_terrain ? 1 : 0);
                // ways to this region's frontier under every mode (the same grid)
                o << ",\"way_in\":{";
                bool f1 = true;
                for (const auto& m2 : modes) {
                    int cr = 0;
                    double d = planners[m2][nm]->wayToColumns(G.frontier, &cr);
                    o << (f1 ? "" : ",") << "\"" << m2 << "\":[" << num(d) << "," << cr << "]";
                    f1 = false;
                }
                o << "}}";
            }
            o << "]}";
        }
        o << "}}";
    }
    o << "}}\n";
    if (!o) { std::cerr << "cannot write " << outp << "\n"; return 1; }
    return 0;
}
