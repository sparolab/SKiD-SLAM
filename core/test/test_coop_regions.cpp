// Cooperative exploration, part A: config readers, terrain layer, regions, ways and bundle values on synthetic maps.
#include <gtest/gtest.h>

#include <cmath>
#include <set>

#include <Eigen/Geometry>

#include "skid_slam/coop/regions.hpp"
#include "skid_slam/coop/terrain.hpp"

using namespace skid_slam::coop;

namespace {

const std::string kCfg = SKID_COOP_CONFIG_DIR "/coop/";

RobotConfig scout() { return readRobotConfig(kCfg + "scout.yaml"); }
RobotConfig anymal() { return readRobotConfig(kCfg + "anymal_c.yaml"); }

// a known box of free cells (and the ground surface under it) from x0..x1, y0..y1 at z 0..3.2; the rest unknown
std::vector<KnownCell> knownBox(double x0, double x1, double y0, double y1)
{
    std::vector<KnownCell> v;
    for (double x = x0 + 0.4; x < x1; x += 0.8)
        for (double y = y0 + 0.4; y < y1; y += 0.8) {
            v.push_back({float(x), float(y), -0.4f, -0.8f});  // ground surface
            for (double z = 0.4; z < 3.2; z += 0.8) v.push_back({float(x), float(y), float(z), 0.8f});
        }
    return v;
}

// flat terrain layer (ground 0, step 0) over a box; cells in `bump` get the given step
TerrainCells flatLayer(double x0, double x1, double y0, double y1, double step = 0,
                       std::function<bool(double, double)> bump = nullptr, std::function<double(double, double)> z = nullptr)
{
    TerrainCells c;
    for (int ix = int(std::floor(x0 / 0.4)); (ix + 0.5) * 0.4 < x1; ++ix)
        for (int iy = int(std::floor(y0 / 0.4)); (iy + 0.5) * 0.4 < y1; ++iy) {
            double x = (ix + 0.5) * 0.4, y = (iy + 0.5) * 0.4;
            TerrainCell t;
            t.ground = z ? float(z(x, y)) : 0.f;
            t.step = (bump && bump(x, y)) ? float(step) : 0.f;
            c[cellKey(ix, iy)] = t;
        }
    return c;
}

}  // namespace

TEST(CoopConfig, ReadsTheRobotsSensorsAndLimits)
{
    RobotConfig s = scout(), a = anymal(), d = readRobotConfig(kCfg + "drone.yaml");
    EXPECT_NEAR(s.sensor.h_fov_deg, 360, 1e-6);
    EXPECT_NEAR(s.sensor.v_fov_deg, 45, 1e-6);
    EXPECT_NEAR(s.sensor.range_m, 20, 1e-6);
    EXPECT_NEAR(a.sensor.h_fov_deg, 70.4, 1e-6);
    EXPECT_NEAR(a.sensor.v_fov_deg, 77.2, 1e-6);
    EXPECT_NEAR(d.sensor.v_fov_deg, 104.4, 1e-6);
    EXPECT_NEAR(d.sensor.range_m, 16, 1e-6);
    EXPECT_TRUE(d.body.air);
    EXPECT_NEAR(a.body.step_m, 0.10, 1e-9);
    EXPECT_NEAR(a.body.along_deg, 12, 1e-9);
    EXPECT_NEAR(a.body.across_deg, 10, 1e-9);
    EXPECT_TRUE(a.limit_first_region);
    EXPECT_FALSE(s.limit_first_region);
    // the ANYmal's ground is the Scout's, not the reverse; the drone's never
    EXPECT_TRUE(a.body.atLeastAsStrictAs(s.body));
    EXPECT_FALSE(s.body.atLeastAsStrictAs(a.body));
    EXPECT_FALSE(s.body.atLeastAsStrictAs(d.body));
}

TEST(CoopTerrain, StepIsTheObstacleHeightAndSurvivesTheWire)
{
    Params P;
    TerrainLayer L(P);
    std::vector<Eigen::Vector3f> pts;
    for (double x = 0.02; x < 4; x += 0.05)
        for (double y = 0.02; y < 4; y += 0.05) {
            const bool kerb = x > 2.0 && x < 2.2 && y > 1 && y < 3;  // the top of a 0.30 m kerb, 0.2 m wide
            pts.push_back({float(x), float(y), kerb ? 0.30f : 0.f});
        }
    L.addScan(pts, {2, 2, 0.8}, {});
    TerrainCells ch = L.update();
    ASSERT_FALSE(ch.empty());
    const TerrainCell kerb = L.cells().at(cellKey(5, 5));  // x 2.0..2.4, y 2.0..2.4
    const TerrainCell flat = L.cells().at(cellKey(1, 5));
    EXPECT_NEAR(kerb.step, 0.30, 0.03);
    EXPECT_NEAR(flat.step, 0.0, 0.01);
    EXPECT_NEAR(flat.ground, 0.0, 0.01);
    EXPECT_TRUE(L.update().empty());  // nothing new: nothing to send
    std::string who;
    double t = 0;
    auto b = encodeTerrain("robot2", 12.5, ch);
    TerrainCells back = decodeTerrain(b, &who, &t);
    EXPECT_EQ(who, "robot2");
    EXPECT_DOUBLE_EQ(t, 12.5);
    ASSERT_EQ(back.size(), ch.size());
    for (const auto& kv : ch) {
        EXPECT_NEAR(back.at(kv.first).ground, kv.second.ground, 0.006);
        EXPECT_NEAR(back.at(kv.first).step, kv.second.step, 0.006);
    }
    EXPECT_LT(b.size(), 3.5 * ch.size() + 64);  // about 3 bytes a cell
    b.pop_back();
    EXPECT_THROW(decodeTerrain(b), std::runtime_error);
}

TEST(CoopTerrain, ResendComparesWithTheValueLastSent)
{
    // the ground of one cell creeps up 1 cm per update: nothing is sent until it is 3 cm from what was sent
    Params P;
    TerrainLayer L(P);
    auto scan = [&](float z) {
        std::vector<Eigen::Vector3f> pts;
        for (double x = 0.02; x < 0.4; x += 0.05)
            for (double y = 0.02; y < 0.4; y += 0.05) pts.push_back({float(x), float(y), z});
        return pts;
    };
    // each scan replaces the cell's samples by adding many more at the new height
    std::vector<int> sent_at;
    for (int i = 0; i <= 7; ++i) {
        const float z = 0.01f * i;
        for (int r = 0; r < 40; ++r) L.addScan(scan(z), {0.2, 0.2, 1.0}, {});
        TerrainCells ch = L.update();
        if (ch.count(cellKey(0, 0))) sent_at.push_back(i);
    }
    // the stored samples are capped and thinned, so the 10th percentile lags the new height a little; the rule:
    // every send is >= 3 cm from the previous send, and the current value is < 3 cm from the last sent one
    ASSERT_FALSE(sent_at.empty());
    EXPECT_EQ(sent_at.front(), 0);
    EXPECT_GE(sent_at.size(), 2u) << "a drift of 7 cm is sent at least once more";
    EXPECT_LT(sent_at.size(), 5u) << "not every 1 cm step";
    const float last_sent = L.sent().at(cellKey(0, 0)).ground, now = L.cells().at(cellKey(0, 0)).ground;
    EXPECT_LT(std::fabs(now - last_sent), 0.03f - 1e-4f);
}

TEST(CoopRegions, FrontierRegionsSplitCountOnceAndDrop)
{
    Params P;
    RobotConfig cfg = scout();
    auto cells = knownBox(0, 40, 0, 8);  // a 40 x 8 m strip; unknown all around
    TerrainCells own = flatLayer(0, 40, 0, 8);
    Snapshot s;
    s.pos = {4, 4, 0.8};
    s.own_cells = &cells;
    s.own_terrain = &own;
    RegionPlanner pl(P, cfg);
    RoundResult r = pl.plan(s);
    ASSERT_GE(r.regions.size(), 3u);
    EXPECT_GT(r.split_regions, r.frontier_groups);  // the long frontier was split
    std::set<int> all;
    std::size_t n = 0;
    for (const auto& g : r.regions) {
        EXPECT_GE(g.gain_m3, P.min_gain_m3);
        EXPECT_TRUE(std::isfinite(g.way_m));
        EXPECT_FALSE(g.way_coarse);
        all.insert(g.gain_cells.begin(), g.gain_cells.end());
        n += g.gain_cells.size();
        // a region is at most split_length_m long along its main axis (frontier cells within it)
        double lo = 1e9, hi = -1e9;
        for (int col : g.frontier) {
            Eigen::Vector2d c = pl.columnCentre(col);
            lo = std::min(lo, c.x());
            hi = std::max(hi, c.x());
        }
        EXPECT_LE(hi - lo, P.split_length_m + 2 * P.cell_m);
    }
    EXPECT_EQ(all.size(), n);  // count once: no unknown cell in two regions
    // the robot's own position is reached; a region's way is about the straight distance here
    for (const auto& g : r.regions) EXPECT_LT(g.way_m, (g.centre - s.pos.head<2>()).norm() * 1.3 + 3);
}

TEST(CoopRegions, TeammatesTerrainStepsMeetEachBodysOwnLimit)
{
    // own strip 0..10 m; a teammate's strip 10..40 m with a 0.16 m kerb across it at x 20 m (its own frame is
    // rotated by 90 deg and shifted, the receiver moves the cells)
    Params P;
    auto own_cells = knownBox(0, 10, 0, 8);
    TerrainCells own = flatLayer(0, 10, 0, 8);
    Eigen::Matrix4d T_own_mate = Eigen::Matrix4d::Identity();  // own <- mate: mate x = own y, mate y = -own x
    T_own_mate.block<3, 3>(0, 0) = Eigen::AngleAxisd(-M_PI / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    Eigen::Matrix4d T_mate_own = T_own_mate.inverse();
    std::vector<KnownCell> mate_cells;
    for (const auto& k : knownBox(10, 40, 0, 8)) {
        Eigen::Vector4d p = T_mate_own * Eigen::Vector4d(k.x, k.y, k.z, 1);
        mate_cells.push_back({float(p.x()), float(p.y()), float(p.z()), k.k});
    }
    // the mate's layer in its own frame: own x in 10..40 -> mate y in -40..-10, own y 0..8 -> mate x 0..8
    // own (x, y) = (mate y, -mate x): own x 10..40, y 0..8 is mate x -8..0, y 10..40; the kerb at own x = 20 m
    TerrainCells mate = flatLayer(-8, 0, 10, 40, 0.16, [](double, double y) { return y > 19.6 && y < 20.4; });
    for (const auto& who : {std::string("scout"), std::string("anymal")}) {
        RobotConfig cfg = who == "scout" ? scout() : anymal();
        Snapshot s;
        s.pos = {4, 4, 0.8};
        s.own_cells = &own_cells;
        s.own_terrain = &own;
        Mate m;
        m.name = "mate";
        m.T_own_mate = T_own_mate;
        m.cells = &mate_cells;
        m.terrain = &mate;
        m.body = anymal().body;
        s.mates.push_back(m);
        RegionPlanner pl(P, cfg);
        RoundResult r = pl.plan(s);
        bool beyond = false;
        for (const auto& g : r.regions)
            if (g.centre.x() > 22) beyond = true;
        if (who == "scout") EXPECT_TRUE(beyond) << "the Scout steps over 0.16 m (its limit 0.15 + 0.2 tan 25 deg)";
        else EXPECT_FALSE(beyond) << "0.16 m is above the ANYmal limit 0.10 + 0.2 tan 12 deg";
        EXPECT_EQ(pl.nodeAt({30, 4}) & 4, 4);  // the teammate's cells were placed
    }
}

namespace {
// a ramp rising `deg` along x from x = 8 m; does a body reach the top (x 30 m)?
bool reachesTop(const RobotConfig& cfg, double deg)
{
    Params P;
    const double t = std::tan(deg * M_PI / 180);
    auto rampz = [&](double x, double) { return x > 8 ? (x - 8) * t : 0.0; };
    std::vector<KnownCell> cells;
    for (double x = 0.4; x < 40; x += 0.8)
        for (double y = 0.4; y < 40; y += 0.8) {
            double g = rampz(x, y);
            cells.push_back({float(x), float(y), float(g - 0.4), -0.8f});
            for (double z = 0.4; z < 3.2; z += 0.8) cells.push_back({float(x), float(y), float(g + z), 0.8f});
        }
    TerrainCells own = flatLayer(0, 40, 0, 40, 0, nullptr, rampz);
    Snapshot s;
    s.pos = {4, 20, 0.8};
    s.own_cells = &cells;
    s.own_terrain = &own;
    RegionPlanner pl(P, cfg);
    pl.plan(s);
    return (pl.nodeAt({30, 20}) & 2) != 0;
}
}  // namespace

TEST(CoopRegions, SlopeIsCheckedAlongAndAcrossTheMotion)
{
    RobotConfig a = anymal();  // 12 along, 10 across
    EXPECT_TRUE(reachesTop(a, 11)) << "11 deg straight up";
    // 15 deg: straight up is 15 along; diagonally 10.7 along and 10.7 across, above the 10 deg across limit
    EXPECT_FALSE(reachesTop(a, 15));
    RobotConfig wide = a;
    wide.body.across_deg = 12;  // the same diagonal is within 12 / 12
    EXPECT_TRUE(reachesTop(wide, 15));
    EXPECT_TRUE(reachesTop(scout(), 20));
}

TEST(CoopRegions, BundleValueDiscountsArrivalAndMappingTime)
{
    Params P;
    RoundResult r;
    r.regions.resize(2);
    r.regions[0].gain_cells = {1, 2, 3, 4, 5};  // 5 cells
    r.regions[0].gain_m3 = 5 * 0.512;
    r.regions[0].way_m = 12;                    // 40 s at 0.3 m/s
    r.regions[1].gain_cells = {4, 5, 6};        // 1 new after region 0
    r.regions[1].gain_m3 = 3 * 0.512;
    r.regions[1].way_m = 60;
    r.between_m = {{0, 6}, {6, 0}};
    RobotConfig cfg = scout();
    BundleValue v(P, cfg, r, 0.3, 0.512);       // 1 cell per second of mapping
    const double g0 = 5 * 0.512, g1 = 1 * 0.512;
    EXPECT_NEAR(v({0}), g0 * std::exp(-40.0 / 120), 1e-9);
    // region 1 after region 0: 40 s + 5 s mapping + 20 s; cells 4 and 5 count once
    EXPECT_NEAR(v({0, 1}), g0 * std::exp(-40.0 / 120) + g1 * std::exp(-65.0 / 120), 1e-9);
    r.between_m[0][1] = std::numeric_limits<double>::infinity();
    BundleValue v2(P, cfg, r, 0.3, 0.512);
    EXPECT_TRUE(std::isinf(v2({0, 1})) && v2({0, 1}) < 0);  // no way: no bid
    // the ANYmal's first region must be within 120 s: region 1 is 200 s away
    RobotConfig a = anymal();
    BundleValue va(P, a, r, 0.3, 0.512);
    EXPECT_FALSE(va.lifted());
    EXPECT_TRUE(std::isinf(va({1})));
    EXPECT_TRUE(va.lift());
    EXPECT_TRUE(std::isfinite(va({1})));
}
