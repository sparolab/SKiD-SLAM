// One robot's regions and bids on its own merged map. See regions.hpp.
#include "skid_slam/coop/regions.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <functional>
#include <limits>
#include <numeric>
#include <queue>
#include <tuple>
#include <stdexcept>

#include <Eigen/Eigenvalues>

namespace skid_slam {
namespace coop {

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr float kInfF = std::numeric_limits<float>::infinity();

double ms(std::chrono::steady_clock::time_point a)
{
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count();
}

// voxel flags
enum : std::uint8_t { kFree = 1, kSurf = 2, kExact = 4, kOwn = 8 };

// 2D labelling of mask (4- or 8-connected); returns labels (0 = none) and the count
int label2(const std::vector<std::uint8_t>& m, int nx, int ny, bool eight, std::vector<int>& L)
{
    L.assign(m.size(), 0);
    int n = 0;
    std::vector<int> st;
    for (int s = 0; s < nx * ny; ++s) {
        if (!m[s] || L[s]) continue;
        L[s] = ++n;
        st.assign(1, s);
        while (!st.empty()) {
            int k = st.back();
            st.pop_back();
            int x = k / ny, y = k % ny;
            for (int dx = -1; dx <= 1; ++dx)
                for (int dy = -1; dy <= 1; ++dy) {
                    if ((!dx && !dy) || (!eight && dx && dy)) continue;
                    int u = x + dx, v = y + dy;
                    if (u < 0 || v < 0 || u >= nx || v >= ny) continue;
                    int q = u * ny + v;
                    if (m[q] && !L[q]) { L[q] = n; st.push_back(q); }
                }
        }
    }
    return n;
}

std::vector<std::uint8_t> dilate2(const std::vector<std::uint8_t>& m, int nx, int ny, bool eight)
{
    std::vector<std::uint8_t> o(m);
    for (int x = 0; x < nx; ++x)
        for (int y = 0; y < ny; ++y) {
            if (!m[x * ny + y]) continue;
            for (int dx = -1; dx <= 1; ++dx)
                for (int dy = -1; dy <= 1; ++dy) {
                    if (!eight && dx && dy) continue;
                    int u = x + dx, v = y + dy;
                    if (u >= 0 && v >= 0 && u < nx && v < ny) o[u * ny + v] = 1;
                }
        }
    return o;
}

// Exact Euclidean nearest feature (Felzenszwalb & Huttenlocher): for every cell the index of the nearest cell with
// feature[c] set (-1 if none).
std::vector<int> nearestFeature(const std::vector<std::uint8_t>& feature, int nx, int ny)
{
    const double big = 1e20;
    // pass 1: along y within each x
    std::vector<int> fy(nx * ny, -1);
    for (int x = 0; x < nx; ++x) {
        int last = -1;
        for (int y = 0; y < ny; ++y) {
            if (feature[x * ny + y]) last = y;
            fy[x * ny + y] = last;
        }
        last = -1;
        for (int y = ny - 1; y >= 0; --y) {
            if (feature[x * ny + y]) last = y;
            int a = fy[x * ny + y];
            if (last >= 0 && (a < 0 || last - y < y - a)) fy[x * ny + y] = last;
        }
    }
    // pass 2: along x, lower envelope of parabolas
    std::vector<int> out(nx * ny, -1);
    std::vector<int> v(nx);
    std::vector<double> z(nx + 1), f(nx);
    for (int y = 0; y < ny; ++y) {
        for (int x = 0; x < nx; ++x) {
            int a = fy[x * ny + y];
            f[x] = a < 0 ? big : double(a - y) * double(a - y);
        }
        int k = 0;
        v[0] = 0;
        z[0] = -kInf;
        z[1] = kInf;
        for (int q = 1; q < nx; ++q) {
            double s;
            while (true) {
                s = ((f[q] + double(q) * q) - (f[v[k]] + double(v[k]) * v[k])) / (2.0 * q - 2.0 * v[k]);
                if (s <= z[k] && k > 0) --k;
                else break;
            }
            if (s <= z[k]) {  // k == 0
                v[0] = q;
                z[0] = -kInf;
                z[1] = kInf;
                continue;
            }
            ++k;
            v[k] = q;
            z[k] = s;
            z[k + 1] = kInf;
        }
        k = 0;
        for (int q = 0; q < nx; ++q) {
            while (z[k + 1] < q) ++k;
            int src = v[k];
            int a = fy[src * ny + y];
            out[q * ny + y] = (a < 0 || f[src] >= big) ? -1 : src * ny + a;
        }
    }
    return out;
}

struct Dij
{
    std::vector<float> d;
    std::vector<int> pred;
};

}  // namespace

// ---------------------------------------------------------------------------------------------------------------
struct RegionPlanner::World
{
    // map grid
    double c = 0.8;
    Eigen::Vector3d lo;
    int nx = 0, ny = 0, nz = 0;
    std::vector<std::uint8_t> vox;    // flags
    std::vector<float> ground;        // per column (z, m); NaN: none
    std::vector<int> gcell;           // per column, the voxel z index holding the ground
    // path grid (path_cell_m)
    int px = 0, py = 0;
    std::vector<std::uint8_t> pass, coarse, mate_terrain, slope_ok;
    std::vector<float> gx, gy;        // ground gradient (dz/dx, dz/dy) where own terrain is known
    Dij from_robot;
    int robot_node = -1;              // the robot's path node (snapped)
    std::vector<Dij> from_place;      // per Snapshot::places entry
    std::vector<float> Dc;            // way from the robot per column
    std::vector<std::uint8_t> has_terrain;
    std::vector<int> tsrc;
    std::vector<float> tg;
    double tan_along = 0, tan_across = 0;
    bool air = false;
    int pnode(const Eigen::Vector2d& p, double h) const
    {
        int x = int(std::floor((p.x() - lo.x()) / h)), y = int(std::floor((p.y() - lo.y()) / h));
        return (x < 0 || y < 0 || x >= px || y >= py) ? -1 : x * py + y;
    }
    Body::Slope slope_kind = Body::Slope::kEdge;
    double tan_start = 0, h_path = 0.4, start_free_m = 0;
    Eigen::Vector2d start = Eigen::Vector2d::Zero();
    std::vector<std::uint8_t> near_start;  // path nodes within start_free_m of the robot (kPlane)
    // dx, dy: the edge in path cells (8-connected neighbours)
    bool edgeOk(int a, int b, double dx, double dy) const
    {
        if (air) return true;
        double n = std::hypot(dx, dy);
        if (slope_kind == Body::Slope::kEdge) {
            // GBPlanner: rise over run between the ground points of the edge (spacing 2 x voxel = one path cell);
            // only between ground of the same robot (never a slope from two robots' heights)
            if (tsrc[a] < 0 || tsrc[a] != tsrc[b] || !std::isfinite(tg[a]) || !std::isfinite(tg[b])) return true;
            return std::fabs(tg[b] - tg[a]) <= tan_along * n * h_path + 1e-6;
        }
        dx /= n;
        dy /= n;
        for (int k : {a, b}) {
            if (!slope_ok[k]) continue;  // no plane (too few cells): the step check only
            const double ta = near_start[k] ? tan_start : tan_along, tc = near_start[k] ? tan_start : tan_across;
            double al = gx[k] * dx + gy[k] * dy, ac = -gx[k] * dy + gy[k] * dx;
            if (std::fabs(al) > ta || std::fabs(ac) > tc) return false;
        }
        return true;
    }
    std::vector<Region> regions;

    // what the way ending at path node k crosses: bit 1 coarse ground farther than near_m from its end (within it
    // the robot plans locally), bit 2 teammates' terrain cells, bit 4 coarse ground anywhere
    int crosses(const Dij& D, int k, double near_m) const
    {
        int f = 0;
        const float end = k >= 0 ? D.d[k] : 0.f;
        for (; k >= 0; k = D.pred[k]) {
            if (coarse[k]) f |= 4 | (end - D.d[k] > near_m ? 1 : 0);
            if (mate_terrain[k]) f |= 2;
        }
        return f;
    }
    int vi(int x, int y, int z) const { return (x * ny + y) * nz + z; }
    bool solid(int i) const { return (vox[i] & kExact) || ((vox[i] & kSurf) && !(vox[i] & kFree)); }
    bool known(int i) const { return vox[i] & (kFree | kSurf); }
};

RegionPlanner::RegionPlanner(const Params& P, const RobotConfig& cfg) : P_(P), cfg_(cfg) {}
RegionPlanner::~RegionPlanner() = default;

std::vector<Eigen::Vector2d> RegionPlanner::wayTo(int r) const
{
    std::vector<Eigen::Vector2d> out;
    if (!w_ || r < 0 || r >= int(w_->regions.size())) return out;
    const World& w = *w_;
    int best = -1;
    for (int col : w.regions[r].frontier) {
        int x = col / w.ny, y = col % w.ny;
        for (int a = 0; a < 2; ++a)
            for (int b = 0; b < 2; ++b) {
                int k = (2 * x + a) * w.py + 2 * y + b;
                if (std::isfinite(w.from_robot.d[k]) && (best < 0 || w.from_robot.d[k] < w.from_robot.d[best])) best = k;
            }
    }
    for (int k = best; k >= 0; k = w.from_robot.pred[k])
        out.push_back({w.lo.x() + (k / w.py + 0.5) * P_.path_cell_m, w.lo.y() + (k % w.py + 0.5) * P_.path_cell_m});
    std::reverse(out.begin(), out.end());
    return out;
}

std::vector<Eigen::Vector2d> RegionPlanner::wayToPlace(int i) const
{
    std::vector<Eigen::Vector2d> out;
    if (!w_ || i < 0 || i >= int(w_->from_place.size())) return out;
    const World& w = *w_;
    const Dij& D = w.from_place[i];
    // the search started at the place: follow its predecessors from the robot's node, which runs robot -> place
    for (int k = w.robot_node; k >= 0 && k < int(D.d.size()) && std::isfinite(D.d[k]); k = D.pred[k])
        out.push_back({w.lo.x() + (k / w.py + 0.5) * P_.path_cell_m, w.lo.y() + (k % w.py + 0.5) * P_.path_cell_m});
    return out;
}

double RegionPlanner::wayToColumns(const std::vector<int>& cols, int* crosses) const
{
    if (crosses) *crosses = 0;
    if (!w_) return kInf;
    const World& w = *w_;
    double best = kInf;
    int bcol = -1;
    for (int col : cols)
        if (col >= 0 && col < int(w.Dc.size()) && w.Dc[col] < best) { best = w.Dc[col]; bcol = col; }
    if (crosses && bcol >= 0) {  // the path node holding the column's distance (2 x 2 of it or its 3 x 3 neighbours)
        int x = bcol / w.ny, y = bcol % w.ny, bk = -1;
        for (int u = std::max(0, 2 * x - 2); u <= std::min(w.px - 1, 2 * x + 3); ++u)
            for (int v = std::max(0, 2 * y - 2); v <= std::min(w.py - 1, 2 * y + 3); ++v) {
                int k = u * w.py + v;
                if (std::isfinite(w.from_robot.d[k]) && (bk < 0 || w.from_robot.d[k] < w.from_robot.d[bk])) bk = k;
            }
        *crosses = w.crosses(w.from_robot, bk, P_.near_region_m);
    }
    return best;
}

int RegionPlanner::terrainSource(const Eigen::Vector2d& p) const
{
    if (!w_) return -1;
    int k = w_->pnode(p, P_.path_cell_m);
    return k < 0 ? -1 : w_->tsrc[k];
}

bool RegionPlanner::gradientAt(const Eigen::Vector2d& p, double& gx, double& gy, double* ground) const
{
    if (!w_) return false;
    int k = w_->pnode(p, P_.path_cell_m);
    if (k < 0 || !w_->slope_ok[k]) return false;
    gx = w_->gx[k];
    gy = w_->gy[k];
    if (ground) *ground = w_->tg[k];
    return true;
}

bool RegionPlanner::edgeSlopeOk(const Eigen::Vector2d& a, const Eigen::Vector2d& b) const
{
    if (!w_) return true;
    int ka = w_->pnode(a, P_.path_cell_m), kb = w_->pnode(b, P_.path_cell_m);
    if (ka < 0 || kb < 0) return true;
    int dx = kb / w_->py - ka / w_->py, dy = kb % w_->py - ka % w_->py;
    if (!dx && !dy) return true;
    return w_->edgeOk(ka, kb, dx, dy);
}

int RegionPlanner::nodeAt(const Eigen::Vector2d& p) const
{
    if (!w_) return -1;
    const World& w = *w_;
    int x = int(std::floor((p.x() - w.lo.x()) / P_.path_cell_m)), y = int(std::floor((p.y() - w.lo.y()) / P_.path_cell_m));
    if (x < 0 || y < 0 || x >= w.px || y >= w.py) return -1;
    int k = x * w.py + y;
    return (w.pass[k] ? 1 : 0) | (std::isfinite(w.from_robot.d[k]) ? 2 : 0) | (w.has_terrain[k] ? 4 : 0);
}

Eigen::Vector3d RegionPlanner::voxelCentre(int v) const
{
    const World& w = *w_;
    int z = v % w.nz, col = v / w.nz;
    return {w.lo.x() + (col / w.ny + 0.5) * w.c, w.lo.y() + (col % w.ny + 0.5) * w.c, w.lo.z() + (z + 0.5) * w.c};
}

Eigen::Vector2d RegionPlanner::columnCentre(int col) const
{
    const World& w = *w_;
    return {w.lo.x() + (col / w.ny + 0.5) * w.c, w.lo.y() + (col % w.ny + 0.5) * w.c};
}

double regionExtent(const Region& region, const RegionPlanner& pl)
{
    double e = 0;
    for (int col : region.frontier) e = std::max(e, (pl.columnCentre(col) - region.centre).norm());
    return e;
}

int DroppedLog::count(DroppedGroup::Why why) const
{
    return int(std::count_if(groups.begin(), groups.end(), [why](const DroppedGroup& g) { return g.why == why; }));
}

std::vector<DroppedGroup> DroppedLog::shown(std::size_t most) const
{
    std::vector<DroppedGroup> o = groups;
    std::sort(o.begin(), o.end(), [](const DroppedGroup& a, const DroppedGroup& b) {
        const auto key = [](const DroppedGroup& g) {  // the gain of few_cells is -1 in all of them
            return std::make_tuple(int(g.why), -g.gain_m3, -g.cells, g.at.x(), g.at.y(), g.way_m);
        };
        return key(a) < key(b);
    });
    if (o.size() > most) o.resize(most);
    return o;
}

RoundResult RegionPlanner::plan(const Snapshot& s, DroppedLog* dropped)
{
    using clk = std::chrono::steady_clock;
    RoundResult res;
    w_ = std::make_unique<World>();
    World& w = *w_;
    const double c = P_.cell_m;
    w.c = c;

    // ---- map ------------------------------------------------------------------------------------------------
    auto t0 = clk::now();
    struct Src { const std::vector<KnownCell>* cells; Eigen::Matrix4d T; bool own; };
    std::vector<Src> src;
    if (s.own_cells) src.push_back({s.own_cells, Eigen::Matrix4d::Identity(), true});
    for (const auto& m : s.mates)
        if (m.cells) src.push_back({m.cells, m.T_own_mate, false});
    Eigen::Vector3d mn = s.pos, mx = s.pos;
    for (const auto& sr : src)
        for (const auto& k : *sr.cells) {
            Eigen::Vector3d p = (sr.T * Eigen::Vector4d(k.x, k.y, k.z, 1)).head<3>();
            mn = mn.cwiseMin(p);
            mx = mx.cwiseMax(p);
        }
    // aligned to the robot's own cells (centres at (i + 0.5) c)
    w.lo.x() = std::floor((mn.x() - P_.pad_m) / c) * c;
    w.lo.y() = std::floor((mn.y() - P_.pad_m) / c) * c;
    w.lo.z() = std::floor(mn.z() / c) * c - 2 * c;
    w.nx = int(std::ceil((mx.x() + P_.pad_m - w.lo.x()) / c));
    w.ny = int(std::ceil((mx.y() + P_.pad_m - w.lo.y()) / c));
    w.nz = int(std::ceil((mx.z() + 6.0 - w.lo.z()) / c));
    const int nx = w.nx, ny = w.ny, nz = w.nz, n2 = nx * ny;
    w.vox.assign(std::size_t(n2) * nz, 0);
    auto vidx = [&](const Eigen::Vector3d& p) {
        int x = int(std::floor((p.x() - w.lo.x()) / c)), y = int(std::floor((p.y() - w.lo.y()) / c)),
            z = int(std::floor((p.z() - w.lo.z()) / c));
        return (x < 0 || y < 0 || z < 0 || x >= nx || y >= ny || z >= nz) ? -1 : w.vi(x, y, z);
    };
    for (const auto& sr : src)
        for (const auto& k : *sr.cells) {
            Eigen::Vector3d p = (sr.T * Eigen::Vector4d(k.x, k.y, k.z, 1)).head<3>();
            const bool fr = k.k > 0;
            int e = vidx(p);
            if (e >= 0 && !fr) w.vox[e] |= kExact;
            for (int o = 0; o < 8; ++o) {
                Eigen::Vector3d q = p + 0.25 * c * Eigen::Vector3d(o & 1 ? 1 : -1, o & 2 ? 1 : -1, o & 4 ? 1 : -1);
                int i = vidx(q);
                if (i < 0) continue;
                w.vox[i] |= (fr ? kFree : kSurf) | (sr.own ? kOwn : 0);
            }
        }
    res.timing.map_ms = ms(t0);

    // ---- terrain: own layer, teammates' layers (own cells win), coarse rule where none ------------------------
    t0 = clk::now();
    const double h = P_.path_cell_m;
    w.px = nx * 2;
    w.py = ny * 2;
    const int np = w.px * w.py;
    std::vector<float> tg(np, std::numeric_limits<float>::quiet_NaN()), tst(np, 0);
    std::vector<int> tsrc(np, -1);  // 0 own, m + 1 teammate m
    std::vector<float> tgx(np, std::numeric_limits<float>::quiet_NaN()), tgy = tgx;  // the sender's plane
    const int oxp = int(std::lround(w.lo.x() / h)), oyp = int(std::lround(w.lo.y() / h));
    if (s.own_terrain)
        for (const auto& kv : *s.own_terrain) {
            int x = cellX(kv.first) - oxp, y = cellY(kv.first) - oyp;
            if (x < 0 || y < 0 || x >= w.px || y >= w.py) continue;
            int k = x * w.py + y;
            tg[k] = kv.second.ground;
            tst[k] = kv.second.step;
            tsrc[k] = 0;
            tgx[k] = kv.second.gx;
            tgy[k] = kv.second.gy;
        }
    for (std::size_t m = 0; m < s.mates.size(); ++m) {
        const Mate& mt = s.mates[m];
        if (!mt.terrain) continue;
        const Eigen::Matrix4d& T = mt.T_own_mate;
        for (const auto& kv : *mt.terrain) {
            Eigen::Vector4d p = T * Eigen::Vector4d((cellX(kv.first) + 0.5) * h, (cellY(kv.first) + 0.5) * h, kv.second.ground, 1);
            // the cell's centre only (centre and quarter-cell corners lost and
            // wrongly opened more ways against the raw clouds); a rotated grid may leave a receiver cell empty
            int x = int(std::floor((p.x() - w.lo.x()) / h)), y = int(std::floor((p.y() - w.lo.y()) / h));
            if (x < 0 || y < 0 || x >= w.px || y >= w.py) continue;
            int k = x * w.py + y;
            if (tsrc[k] == 0) continue;  // own cells win
            // the gradient turns with the sender's frame: z = g_m . p_m = (R g_m) . p_own + c
            Eigen::Vector2d g = T.block<2, 2>(0, 0) * Eigen::Vector2d(kv.second.gx, kv.second.gy);
            if (tsrc[k] < 0) {
                tg[k] = float(p.z());
                tst[k] = kv.second.step;
                tsrc[k] = int(m) + 1;
                tgx[k] = float(g.x());
                tgy[k] = float(g.y());
            } else {
                // two cells of one sender (or of two) in one node: the steeper plane
                if (kv.second.hasGradient() &&
                    (!std::isfinite(tgx[k]) || g.squaredNorm() > double(tgx[k]) * tgx[k] + double(tgy[k]) * tgy[k])) {
                    tgx[k] = float(g.x());
                    tgy[k] = float(g.y());
                }
                tst[k] = std::max(tst[k], kv.second.step);  // steps only from senders, never from two heights
                if (tsrc[k] == int(m) + 1) tg[k] = std::min(tg[k], float(p.z()));
            }
        }
    }
    const Body& B = cfg_.body;
    const double obst = B.step_m + P_.terrain_cell_m * std::tan(B.along_deg * M_PI / 180.0);
    std::vector<std::uint8_t> blocked(np, 0);
    if (!B.air) {
        const int rr = int(std::ceil(B.half_width_m / h));
        for (int x = 0; x < w.px; ++x)
            for (int y = 0; y < w.py; ++y) {
                int k = x * w.py + y;
                if (tsrc[k] < 0 || tst[k] <= obst) continue;
                for (int a = -rr; a <= rr; ++a)
                    for (int b = -rr; b <= rr; ++b) {
                        if ((a * a + b * b) * h * h > B.half_width_m * B.half_width_m) continue;
                        int u = x + a, v = y + b;
                        if (u >= 0 && v >= 0 && u < w.px && v < w.py) blocked[u * w.py + v] = 1;
                    }
            }
    }
    // ground gradient: the sender's own plane (ART's fit on its 0.2 m cells, TerrainCell::gx/gy); none: step only
    w.gx.assign(np, 0);
    w.gy.assign(np, 0);
    w.slope_ok.assign(np, 0);
    w.near_start.assign(np, 0);
    if (!B.air)
        for (int k = 0; k < np; ++k) {
            if (tsrc[k] < 0 || !std::isfinite(tgx[k]) || !std::isfinite(tgy[k])) continue;
            w.gx[k] = tgx[k];
            w.gy[k] = tgy[k];
            w.slope_ok[k] = 1;
        }
    if (!B.air && B.slope == Body::Slope::kPlane && B.start_free_m > 0) {
        const int rr = int(std::ceil(B.start_free_m / h)) + 1;
        const int x0 = int(std::floor((s.pos.x() - w.lo.x()) / h)), y0 = int(std::floor((s.pos.y() - w.lo.y()) / h));
        for (int x = x0 - rr; x <= x0 + rr; ++x)
            for (int y = y0 - rr; y <= y0 + rr; ++y) {
                if (x < 0 || y < 0 || x >= w.px || y >= w.py) continue;
                Eigen::Vector2d c(w.lo.x() + (x + 0.5) * h, w.lo.y() + (y + 0.5) * h);
                if ((c - s.pos.head<2>()).norm() <= B.start_free_m) w.near_start[x * w.py + y] = 1;
            }
    }
    res.timing.terrain_ms = ms(t0);

    // ---- ground per column and band features ---------------------------------------------------------------
    t0 = clk::now();
    w.ground.assign(n2, std::numeric_limits<float>::quiet_NaN());
    w.gcell.assign(n2, -1);
    for (int x = 0; x < nx; ++x)
        for (int y = 0; y < ny; ++y) {
            std::vector<float> v;
            for (int a = 0; a < 2; ++a)
                for (int b = 0; b < 2; ++b) {
                    float g = tg[(2 * x + a) * w.py + 2 * y + b];
                    if (std::isfinite(g)) v.push_back(g);
                }
            int col = x * ny + y;
            if (!v.empty()) {
                std::sort(v.begin(), v.end());
                w.ground[col] = v[0];  // lowest: a 0.8 m column's band starts above all its ground
                continue;
            }
            for (int z = 0; z < nz; ++z)  // lowest surface cell of the column
                if (w.vox[w.vi(x, y, z)] & kExact) {
                    w.ground[col] = float(w.lo.z() + (z + 0.5) * c);
                    break;
                }
        }
    {  // columns without ground: the nearest column's ground
        std::vector<std::uint8_t> has(n2);
        for (int i = 0; i < n2; ++i) has[i] = std::isfinite(w.ground[i]);
        std::vector<int> nf = nearestFeature(has, nx, ny);
        for (int i = 0; i < n2; ++i)
            if (!has[i] && nf[i] >= 0) w.ground[i] = w.ground[nf[i]];
    }
    for (int i = 0; i < n2; ++i) {
        float g = std::isfinite(w.ground[i]) ? w.ground[i] : float(s.pos.z() - 0.5);
        w.ground[i] = g;
        w.gcell[i] = std::clamp(int(std::floor((g - w.lo.z()) / c)), 0, nz - 1);
    }
    const int nb = int(P_.band_cells);
    std::vector<std::uint8_t> f2(n2, 0), s2(n2, 0), unk(n2, 0), own_known_col(n2, 0), air_ok(n2, 0);
    for (int x = 0; x < nx; ++x)
        for (int y = 0; y < ny; ++y) {
            int col = x * ny + y, z0 = w.gcell[col] + 1, nfree = 0;
            bool any = false, sx = false, ownk = false, flyfree = true, flyknown = false;
            for (int z = z0; z < z0 + nb && z < nz; ++z) {
                int i = w.vi(x, y, z);
                if (w.vox[i] & kFree && !(w.vox[i] & kExact)) ++nfree;
                if (w.vox[i] & kExact) sx = true;
                if (w.known(i)) any = true;
                if ((w.vox[i] & kOwn)) ownk = true;
                if (z > z0) {
                    if (w.solid(i)) flyfree = false;
                    if (w.known(i)) flyknown = true;
                }
            }
            f2[col] = nfree >= 2;
            s2[col] = sx;
            unk[col] = !any;
            own_known_col[col] = ownk;
            air_ok[col] = flyfree && flyknown;
            if (B.air && P_.air_band_top_m > 0) {
                // air band fix: a known free cell anywhere from the old band's second cell up to air_band_top_m above
                // the ground; the drone climbs over what blocks the low band (Params::air_band_top_m)
                const int ztop = std::min(nz - 1, w.gcell[col] + int(std::ceil(P_.air_band_top_m / c)));
                bool fly = false;
                for (int z = z0 + 1; z <= ztop && !fly; ++z) {
                    const int i = w.vi(x, y, z);
                    fly = (w.vox[i] & kFree) && !w.solid(i);
                }
                air_ok[col] = fly;
            }
        }
    // unknown areas of at least min_unknown_area_m2, and the cells beside them
    std::vector<int> L;
    int nl = label2(unk, nx, ny, false, L);
    std::vector<int> area(nl + 1, 0);
    for (int i = 0; i < n2; ++i) area[L[i]]++;
    std::vector<std::uint8_t> big(n2, 0);
    const int min_cells = int(std::ceil(P_.min_unknown_area_m2 / (c * c)));
    for (int i = 0; i < n2; ++i) big[i] = L[i] && area[L[i]] >= min_cells;
    std::vector<std::uint8_t> ub = dilate2(big, nx, ny, false);

    // ---- path grid -------------------------------------------------------------------------------------------
    w.has_terrain.assign(np, 0);
    for (int k = 0; k < np; ++k) w.has_terrain[k] = tsrc[k] >= 0;
    w.tsrc = tsrc;
    w.tg = tg;
    w.pass.assign(np, 0);
    w.coarse.assign(np, 0);
    w.mate_terrain.assign(np, 0);
    for (int x = 0; x < w.px; ++x)
        for (int y = 0; y < w.py; ++y) {
            int k = x * w.py + y, col = (x / 2) * ny + (y / 2);
            if (B.air) {
                w.pass[k] = air_ok[col];
                w.coarse[k] = air_ok[col] && !own_known_col[col];
                continue;
            }
            const bool kn = f2[col] || s2[col];
            if (tsrc[k] >= 0) {
                w.pass[k] = kn && !blocked[k];
                w.mate_terrain[k] = w.pass[k] && tsrc[k] > 0;
            } else {
                w.pass[k] = f2[col] && !s2[col];  // coarse: no terrain cell, only announced cells
                w.coarse[k] = w.pass[k];
            }
        }
    auto pnode = [&](const Eigen::Vector2d& p) {
        int x = int(std::floor((p.x() - w.lo.x()) / h)), y = int(std::floor((p.y() - w.lo.y()) / h));
        return (x < 0 || y < 0 || x >= w.px || y >= w.py) ? -1 : x * w.py + y;
    };
    auto open_disc = [&](const Eigen::Vector2d& p, double r) {
        int x0 = int(std::floor((p.x() - r - w.lo.x()) / h)), x1 = int(std::floor((p.x() + r - w.lo.x()) / h));
        int y0 = int(std::floor((p.y() - r - w.lo.y()) / h)), y1 = int(std::floor((p.y() + r - w.lo.y()) / h));
        for (int x = std::max(0, x0); x <= std::min(w.px - 1, x1); ++x)
            for (int y = std::max(0, y0); y <= std::min(w.py - 1, y1); ++y) {
                Eigen::Vector2d q(w.lo.x() + (x + 0.5) * h, w.lo.y() + (y + 0.5) * h);
                if ((q - p).norm() <= r + 1e-9) {
                    w.pass[x * w.py + y] = 1;
                    w.coarse[x * w.py + y] = 0;
                }
            }
    };
    if (!B.air) {  // driven-over ground: own track and teammates with the same or stricter limits
        for (const auto& p : s.own_track.p) open_disc(p.head<2>(), P_.track_clear_m);
        for (const auto& m : s.mates)
            if (m.body.atLeastAsStrictAs(B))
                for (const auto& p : m.track.p) open_disc(p.head<2>(), P_.track_clear_m);
    }
    {  // around the robot itself (square, as the offline test's 7 x 7)
        int k = pnode(s.pos.head<2>());
        if (k >= 0) {
            int x = k / w.py, y = k % w.py, r = int(std::lround(P_.start_free_m / h)) - 0;
            for (int a = std::max(0, x - r); a <= std::min(w.px - 1, x + r); ++a)
                for (int b = std::max(0, y - r); b <= std::min(w.py - 1, y + r); ++b) {
                    w.pass[a * w.py + b] = 1;
                    w.coarse[a * w.py + b] = 0;
                }
        }
    }
    w.tan_along = std::tan(B.along_deg * M_PI / 180.0);
    w.tan_across = std::tan(std::min(B.across_deg, 89.9) * M_PI / 180.0);
    w.tan_start = std::tan(B.start_free_max_deg * M_PI / 180.0);
    w.slope_kind = B.slope;
    w.h_path = P_.path_cell_m;
    w.air = B.air;
    auto edge_ok = [&](int a, int b, double dx, double dy) { return w.edgeOk(a, b, dx, dy); };
    // edges between path nodes (8-connected); slope checked per edge
    auto dijkstra = [&](int s0) {
        Dij D;
        D.d.assign(np, kInfF);
        D.pred.assign(np, -1);
        if (s0 < 0) return D;
        using QE = std::pair<float, int>;
        std::priority_queue<QE, std::vector<QE>, std::greater<QE>> q;
        D.d[s0] = 0;
        q.push({0.f, s0});
        while (!q.empty()) {
            auto [d, k] = q.top();
            q.pop();
            if (d > D.d[k]) continue;
            int x = k / w.py, y = k % w.py;
            for (int dx = -1; dx <= 1; ++dx)
                for (int dy = -1; dy <= 1; ++dy) {
                    if (!dx && !dy) continue;
                    int u = x + dx, v = y + dy;
                    if (u < 0 || v < 0 || u >= w.px || v >= w.py) continue;
                    int j = u * w.py + v;
                    if (!w.pass[j] || !edge_ok(k, j, dx, dy)) continue;
                    float nd = d + float(h * ((dx && dy) ? M_SQRT2 : 1.0));
                    if (nd < D.d[j]) { D.d[j] = nd; D.pred[j] = k; q.push({nd, j}); }
                }
        }
        return D;
    };
    auto snap = [&](const Eigen::Vector2d& p) {
        int k = pnode(p);
        if (k < 0) return -1;
        int x = k / w.py, y = k % w.py, r = int(std::lround(P_.snap_m / h)), best = -1;
        double bd = kInf;
        for (int a = -r; a <= r; ++a)
            for (int b = -r; b <= r; ++b) {
                int u = x + a, v = y + b;
                if (u < 0 || v < 0 || u >= w.px || v >= w.py || !w.pass[u * w.py + v]) continue;
                double d = a * a + b * b;
                if (d < bd) { bd = d; best = u * w.py + v; }
            }
        return best;
    };
    // way to every column: min over its 2 x 2 path nodes, then min over 3 x 3 columns
    auto colDist = [&](const Dij& D) {
        std::vector<float> a(n2, kInfF), o(n2, kInfF);
        for (int x = 0; x < nx; ++x)
            for (int y = 0; y < ny; ++y)
                for (int u = 0; u < 2; ++u)
                    for (int v = 0; v < 2; ++v) a[x * ny + y] = std::min(a[x * ny + y], D.d[(2 * x + u) * w.py + 2 * y + v]);
        for (int x = 0; x < nx; ++x)
            for (int y = 0; y < ny; ++y) {
                float m = kInfF;
                for (int u = std::max(0, x - 1); u <= std::min(nx - 1, x + 1); ++u)
                    for (int v = std::max(0, y - 1); v <= std::min(ny - 1, y + 1); ++v) m = std::min(m, a[u * ny + v]);
                o[x * ny + y] = m;
            }
        return o;
    };
    w.robot_node = snap(s.pos.head<2>());
    w.from_robot = dijkstra(w.robot_node);
    w.Dc = colDist(w.from_robot);
    const std::vector<float>& Dc = w.Dc;
    res.timing.graph_ms = ms(t0);

    // ---- frontier and regions ---------------------------------------------------------------------------------
    t0 = clk::now();
    std::vector<std::uint8_t> fr(n2, 0);
    std::vector<std::uint8_t> fenced;  // Params::keep_in: the columns outside the test area (empty: no fence)
    if (P_.keep_in.size() >= 3) {
        fenced.assign(n2, 0);
        for (int i = 0; i < n2; ++i) {
            const Eigen::Vector2d p(w.lo.x() + (i / ny + 0.5) * c, w.lo.y() + (i % ny + 0.5) * c);
            bool in = false;  // even-odd rule
            for (std::size_t k = 0; k < P_.keep_in.size(); ++k) {
                const Eigen::Vector2d &a = P_.keep_in[k], &b = P_.keep_in[(k + 1) % P_.keep_in.size()];
                if ((a.y() > p.y()) != (b.y() > p.y()) && p.x() < a.x() + (p.y() - a.y()) / (b.y() - a.y()) * (b.x() - a.x()))
                    in = !in;
            }
            fenced[i] = !in;
        }
    }
    for (int i = 0; i < n2; ++i) fr[i] = ub[i] && std::isfinite(Dc[i]) && (fenced.empty() || !fenced[i]);
    if (dropped)
        for (int i = 0; i < n2; ++i)
            if (ub[i] && !fr[i]) ++(std::isfinite(Dc[i]) ? dropped->cells_fenced : dropped->cells_no_way);
    std::vector<int> Lf;
    int ng = label2(dilate2(fr, nx, ny, true), nx, ny, true, Lf);
    std::vector<std::vector<int>> groups(ng + 1);
    for (int i = 0; i < n2; ++i)
        if (fr[i]) groups[Lf[i]].push_back(i);
    std::vector<std::vector<int>> parts;
    std::function<void(std::vector<int>)> split = [&](std::vector<int> q) {
        Eigen::MatrixXd X(q.size(), 2);
        for (std::size_t j = 0; j < q.size(); ++j) X.row(j) << (q[j] / ny) * c, (q[j] % ny) * c;
        Eigen::RowVector2d m = X.colwise().mean();
        Eigen::MatrixXd E = X.rowwise() - m;
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(E.transpose() * E);
        Eigen::VectorXd t = E * es.eigenvectors().col(1);
        if (t.maxCoeff() - t.minCoeff() <= P_.split_length_m) { parts.push_back(std::move(q)); return; }
        std::vector<double> ts(t.data(), t.data() + t.size());
        std::nth_element(ts.begin(), ts.begin() + ts.size() / 2, ts.end());
        double med = ts[ts.size() / 2];
        if (ts.size() % 2 == 0) {  // numpy median of an even count: mean of the two middle values
            double lo2 = *std::max_element(ts.begin(), ts.begin() + ts.size() / 2);
            med = 0.5 * (med + lo2);
        }
        std::vector<int> a, b;
        for (std::size_t j = 0; j < q.size(); ++j) (t[j] > med ? a : b).push_back(q[j]);
        if (a.empty() || b.empty()) { parts.push_back(std::move(q)); return; }
        split(std::move(a));
        split(std::move(b));
    };
    for (int g = 1; g <= ng; ++g)
        if (int(groups[g].size()) >= P_.min_region_cells) {
            ++res.frontier_groups;
            split(groups[g]);
        } else if (dropped && !groups[g].empty()) {
            const int k = groups[g][0];
            dropped->groups.push_back({DroppedGroup::kFewCells, int(groups[g].size()), -1,
                                       {w.lo.x() + (k / ny + 0.5) * c, w.lo.y() + (k % ny + 0.5) * c}, double(Dc[k])});
        }
    res.split_regions = int(parts.size());
    // count once: every column belongs to the part with the nearest frontier cell
    std::vector<int> part_of(n2, -1);
    for (std::size_t p = 0; p < parts.size(); ++p)
        for (int col : parts[p]) part_of[col] = int(p);
    std::vector<std::uint8_t> feat(n2, 0);
    for (int i = 0; i < n2; ++i) feat[i] = part_of[i] >= 0;
    std::vector<int> nf = nearestFeature(feat, nx, ny);
    std::vector<int> owner(n2, -1);
    for (int i = 0; i < n2; ++i)
        if (nf[i] >= 0) owner[i] = part_of[nf[i]];
    res.timing.regions_ms = ms(t0);

    // ---- gain -------------------------------------------------------------------------------------------------
    t0 = clk::now();
    const SensorModel& S = cfg_.sensor;
    {
        int k = (int(std::floor((s.pos.x() - w.lo.x()) / c))) * ny + int(std::floor((s.pos.y() - w.lo.y()) / c));
        double gh = (k >= 0 && k < n2) ? s.pos.z() - w.ground[k] : 0.8;
        res.sensor_height_m = B.air ? std::clamp(gh, 1.5, 4.0) : std::clamp(gh, 0.3, 1.0);
    }
    // gain envelope (Params::gain_envelope; off: no cap): a voxel counts only up to its column's ground + the
    // highest sensor height the robot takes + the sensor's vertical reach within its range
    std::vector<int> zcap(n2, nz);  // voxels with z index >= zcap[col] do not count
    if (P_.gain_envelope) {
        const double h_top = B.air ? (P_.air_band_top_m > 0 ? P_.air_band_top_m : 4.0) : res.sensor_height_m;
        const double reach = h_top + S.range_m * std::sin(S.v_fov_deg / 2 * M_PI / 180);
        for (int col = 0; col < n2; ++col)
            zcap[col] = std::clamp(int(std::floor((w.ground[col] + reach - w.lo.z()) / c)) + 1, 0, nz);
    }
    std::vector<Eigen::Vector3d> dirs;
    {
        const double st = P_.ray_step_deg;
        for (double e = -S.v_fov_deg / 2; e <= S.v_fov_deg / 2 + 0.01; e += st)
            for (double a = S.full_circle() ? 0.0 : -S.h_fov_deg / 2; a < (S.full_circle() ? 360.0 : S.h_fov_deg / 2); a += st) {
                double ar = a * M_PI / 180, er = e * M_PI / 180;
                dirs.push_back({std::cos(er) * std::cos(ar), std::cos(er) * std::sin(ar), std::sin(er)});
            }
    }
    const int nh = S.full_circle() ? 1 : P_.headings_narrow;
    std::vector<int> stamp(std::size_t(n2) * nz, -1);
    int stamp_id = 0;
    auto rays = [&](const Eigen::Vector3d& o, double yaw, int part) {
        std::vector<int> J;
        ++stamp_id;
        const double cy = std::cos(yaw), sy = std::sin(yaw);
        const int steps = int(S.range_m / P_.ray_step_m);
        for (const auto& d0 : dirs) {
            Eigen::Vector3d d(cy * d0.x() - sy * d0.y(), sy * d0.x() + cy * d0.y(), d0.z());
            for (int j = 1; j < steps; ++j) {
                Eigen::Vector3d p = o + d * (j * P_.ray_step_m);
                int x = int(std::floor((p.x() - w.lo.x()) / c)), y = int(std::floor((p.y() - w.lo.y()) / c)),
                    z = int(std::floor((p.z() - w.lo.z()) / c));
                if (x < 0 || y < 0 || z < 0 || x >= nx || y >= ny || z >= nz) break;
                int i = w.vi(x, y, z);
                if (w.solid(i)) break;
                if (w.known(i) || stamp[i] == stamp_id) continue;
                int col = x * ny + y;
                if (z < w.gcell[col] || owner[col] != part) continue;  // below the ground; another region's
                if (z >= zcap[col]) continue;  // gain envelope: above the robot's reach (off: never)
                if (!fenced.empty() && fenced[col]) continue;  // outside the test area (no fence: never)
                stamp[i] = stamp_id;
                J.push_back(i);
            }
        }
        std::sort(J.begin(), J.end());
        return J;
    };
    std::vector<Region> regs;
    for (std::size_t p = 0; p < parts.size(); ++p) {
        std::vector<int> cand;
        for (int col : parts[p])
            if (std::isfinite(Dc[col])) cand.push_back(col);
        if (cand.empty()) continue;
        std::vector<int> pick;
        int stepc = std::max<int>(1, int(cand.size()) / P_.viewpoint_candidates);
        for (std::size_t j = 0; j < cand.size(); j += stepc) pick.push_back(cand[j]);
        std::vector<std::vector<int>> C;
        for (int col : pick) {
            Eigen::Vector3d o(w.lo.x() + (col / ny + 0.5) * c, w.lo.y() + (col % ny + 0.5) * c,
                              w.ground[col] + res.sensor_height_m);
            for (int hd = 0; hd < nh; ++hd) C.push_back(rays(o, hd * 2 * M_PI / nh, int(p)));
        }
        std::vector<int> got;
        for (int v = 0; v < P_.viewpoints_max && !C.empty(); ++v) {
            std::size_t best = 0;
            long bg = -1;
            for (std::size_t j = 0; j < C.size(); ++j) {
                std::vector<int> d;
                std::set_difference(C[j].begin(), C[j].end(), got.begin(), got.end(), std::back_inserter(d));
                if (long(d.size()) > bg) { bg = long(d.size()); best = j; }
            }
            if (v && bg * c * c * c < P_.viewpoint_min_new_m3) break;
            std::vector<int> u;
            std::set_union(got.begin(), got.end(), C[best].begin(), C[best].end(), std::back_inserter(u));
            got.swap(u);
        }
        Region r;
        r.frontier = parts[p];
        r.gain_cells = std::move(got);
        r.gain_m3 = r.gain_cells.size() * c * c * c;
        Eigen::Vector2d mean = Eigen::Vector2d::Zero();
        for (int col : parts[p]) mean += Eigen::Vector2d(col / ny, col % ny);
        mean /= double(parts[p].size());
        int cbest = parts[p][0];
        double cd = kInf;
        for (int col : parts[p]) {
            double d = (Eigen::Vector2d(col / ny, col % ny) - mean).squaredNorm();
            if (d < cd) { cd = d; cbest = col; }
        }
        r.centre = {w.lo.x() + (cbest / ny + 0.5) * c, w.lo.y() + (cbest % ny + 0.5) * c};
        r.way_m = kInf;
        for (int col : parts[p]) r.way_m = std::min(r.way_m, double(Dc[col]));
        if (r.gain_m3 < P_.min_gain_m3 || !std::isfinite(r.way_m)) {  // the way is finite: frontier cells without one are in no group
            ++res.dropped;
            if (dropped) dropped->groups.push_back({DroppedGroup::kSmallGain, int(r.frontier.size()), r.gain_m3, r.centre, r.way_m});
            continue;
        }
        regs.push_back(std::move(r));
    }
    res.timing.gain_ms = ms(t0);

    // ---- ways ---------------------------------------------------------------------------------------------------
    t0 = clk::now();
    auto bestNode = [&](const Dij& D, const Region& r) {
        int best = -1;
        for (int col : r.frontier) {  // the region's columns and their 3 x 3 neighbours (as the column distance)
            int x = col / ny, y = col % ny;
            for (int u = std::max(0, 2 * x - 2); u <= std::min(w.px - 1, 2 * x + 3); ++u)
                for (int v = std::max(0, 2 * y - 2); v <= std::min(w.py - 1, 2 * y + 3); ++v) {
                    int k = u * w.py + v;
                    if (std::isfinite(D.d[k]) && (best < 0 || D.d[k] < D.d[best])) best = k;
                }
        }
        return best;
    };
    auto crosses = [&](const Dij& D, int k) { return w.crosses(D, k, P_.near_region_m); };
    for (std::size_t i = 0; i < regs.size(); ++i) {
        regs[i].id = int(i);
        int f = crosses(w.from_robot, bestNode(w.from_robot, regs[i]));
        regs[i].way_coarse = f & 1;
        regs[i].way_mate_terrain = (f & 2) != 0;
    }
    const std::size_t R = regs.size();
    res.between_m.assign(R, std::vector<double>(R, kInf));
    res.between_coarse.assign(R, std::vector<char>(R, 0));
    for (std::size_t a = 0; a < R; ++a) {
        Dij D = dijkstra(snap(regs[a].centre));
        std::vector<float> Dca = colDist(D);
        for (std::size_t b = 0; b < R; ++b) {
            if (a == b) { res.between_m[a][b] = 0; continue; }
            double m = kInf;
            for (int col : regs[b].frontier) m = std::min(m, double(Dca[col]));
            res.between_m[a][b] = m;
            if (std::isfinite(m)) res.between_coarse[a][b] = crosses(D, bestNode(D, regs[b])) & 1;
        }
    }
    // ways to the places (planned meeting): one search from each place; edges are checked the same both ways
    res.place_way_m.assign(s.places.size(), kInf);
    res.region_place_m.assign(R, std::vector<double>(s.places.size(), kInf));
    w.from_place.clear();
    for (std::size_t i = 0; i < s.places.size(); ++i) {
        w.from_place.push_back(dijkstra(snap(s.places[i])));
        const Dij& D = w.from_place.back();
        if (w.robot_node >= 0 && std::isfinite(D.d[w.robot_node])) res.place_way_m[i] = D.d[w.robot_node];
        std::vector<float> Dca = colDist(D);
        for (std::size_t b = 0; b < R; ++b) {
            double m = kInf;
            for (int col : regs[b].frontier) m = std::min(m, double(Dca[col]));
            res.region_place_m[b][i] = m;
        }
    }
    res.timing.ways_ms = ms(t0);
    w.regions = regs;
    res.regions = std::move(regs);
    return res;
}

// ---------------------------------------------------------------------------------------------------------------
BundleValue::BundleValue(const Params& P, const RobotConfig& cfg, const RoundResult& r, double speed, double rate)
    : P_(P), r_(&r), speed_(std::max(speed, 1e-3)), rate_(std::max(rate, 1e-3)), limit_(kInf)
{
    if (cfg.limit_first_region) {
        bool any = false;
        for (const auto& g : r.regions)
            if (g.way_m / speed_ <= P_.first_limit_s) any = true;
        if (any) limit_ = P_.first_limit_s;
        else lifted_ = true;
    }
}

bool BundleValue::lift()
{
    if (!std::isfinite(limit_)) return false;
    limit_ = kInf;
    lifted_ = true;
    cache_.clear();
    return true;
}

void BundleValue::setDeadline(double t_left_s, int place, double margin_s)
{
    t_left_ = t_left_s;
    place_ = place;
    margin_ = margin_s;
    cache_.clear();
}

double BundleValue::pathTime(const std::vector<int>& path) const
{
    double t = 0;
    std::vector<int> seen;
    const double c3 = P_.cell_m * P_.cell_m * P_.cell_m;
    for (std::size_t n = 0; n < path.size(); ++n) {
        const Region& g = r_->regions[path[n]];
        t += (n == 0 ? g.way_m : r_->between_m[path[n - 1]][path[n]]) / speed_;
        std::vector<int> nw;
        std::set_difference(g.gain_cells.begin(), g.gain_cells.end(), seen.begin(), seen.end(), std::back_inserter(nw));
        t += nw.size() * c3 / rate_;
        std::vector<int> u;
        std::set_union(seen.begin(), seen.end(), g.gain_cells.begin(), g.gain_cells.end(), std::back_inserter(u));
        seen.swap(u);
    }
    return t;
}

double BundleValue::returnTime(const std::vector<int>& path) const
{
    if (place_ < 0) return 0;
    if (path.empty())
        return place_ < int(r_->place_way_m.size()) ? r_->place_way_m[place_] / speed_ : kInf;
    const auto& row = r_->region_place_m[path.back()];
    return pathTime(path) + (place_ < int(row.size()) ? row[place_] : kInf) / speed_;
}

double BundleValue::firstArrival(int region) const { return r_->regions[region].way_m / speed_; }

double BundleValue::operator()(const std::vector<int>& path) const
{
    if (path.empty()) return 0;
    auto it = cache_.find(path);
    if (it != cache_.end()) return it->second;
    double t = 0, v = 0, t_ways = 0;  // t_ways: the ways alone (R1 meet_ways_only)
    std::vector<int> seen;
    const double c3 = P_.cell_m * P_.cell_m * P_.cell_m;
    for (std::size_t n = 0; n < path.size(); ++n) {
        const Region& g = r_->regions[path[n]];
        double d = n == 0 ? g.way_m : r_->between_m[path[n - 1]][path[n]];
        t += d / speed_;
        t_ways += d / speed_;
        if (!std::isfinite(t) || (n == 0 && t > limit_)) { v = -kInf; break; }
        std::vector<int> nw;
        std::set_difference(g.gain_cells.begin(), g.gain_cells.end(), seen.begin(), seen.end(), std::back_inserter(nw));
        double gain = nw.size() * c3;
        v += gain * std::exp(-t / P_.tau_s);
        t += gain / rate_;  // mapping time at this region before the next
        std::vector<int> u;
        std::set_union(seen.begin(), seen.end(), g.gain_cells.begin(), g.gain_cells.end(), std::back_inserter(u));
        seen.swap(u);
    }
    // planned meeting: the regions and the way back to P within the time left (t holds ways and mapping time)
    if (place_ >= 0 && std::isfinite(v)) {
        const auto& row = r_->region_place_m[path.back()];
        const double back = place_ < int(row.size()) ? row[place_] : kInf;
        const double used = P_.meet_ways_only ? t_ways : t;  // R1: the mapping time is not counted
        if (!std::isfinite(back) || used + back / speed_ + margin_ > t_left_) v = -kInf;
    }
    cache_[path] = v;
    return v;
}

}  // namespace coop
}  // namespace skid_slam
