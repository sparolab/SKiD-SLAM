#include <algorithm>
// Cooperative exploration, part A: config readers, terrain layer, regions, ways and bundle values on synthetic maps.
#include <gtest/gtest.h>

#include <cmath>
#include <memory>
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
            // the sender's plane: the gradient of z (central difference over a cell)
            t.gx = z ? float((z(x + 0.2, y) - z(x - 0.2, y)) / 0.4) : 0.f;
            t.gy = z ? float((z(x, y + 0.2) - z(x, y - 0.2)) / 0.4) : 0.f;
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
    // read from robot.launch / art_planner.yaml / art_planner.patch, not from the coop file
    EXPECT_TRUE(a.body.slope == Body::Slope::kPlane);
    EXPECT_NEAR(a.fit.radius_m, 0.75, 1e-9);
    EXPECT_NEAR(a.fit.off_plane_m, 0.10, 1e-9);
    EXPECT_NEAR(a.fit.min_radius_m, (1.30 + 0.90) / 4, 1e-9);
    EXPECT_NEAR(a.body.start_free_m, 1.3, 1e-9);
    EXPECT_NEAR(a.body.start_free_max_deg, 15, 1e-9);
    // the Scout: GBPlanner's max_inclination along the edge, nothing across, points 2 x 0.2 m voxel apart
    EXPECT_TRUE(s.body.slope == Body::Slope::kEdge);
    EXPECT_NEAR(s.body.along_deg, 25, 1e-9);
    EXPECT_NEAR(s.body.across_deg, 90, 1e-9);
    EXPECT_NEAR(s.body.edge_spacing_m, 0.4, 1e-9);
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
    EXPECT_LT(b.size(), 5.5 * ch.size() + 64);  // about 5 bytes a cell (ground 2, step 1, gradient 2)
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

// SKID_COOP_LOG_DROPPED: what a plan leaves out is written down with the test that decided, and the plan stays the same
void expectSamePlan(const RoundResult& a, const RoundResult& b)
{
    EXPECT_EQ(a.frontier_groups, b.frontier_groups);
    EXPECT_EQ(a.split_regions, b.split_regions);
    EXPECT_EQ(a.dropped, b.dropped);
    ASSERT_EQ(a.regions.size(), b.regions.size());
    for (std::size_t i = 0; i < a.regions.size(); ++i) {
        EXPECT_EQ(a.regions[i].frontier, b.regions[i].frontier);
        EXPECT_EQ(a.regions[i].gain_cells, b.regions[i].gain_cells);
        EXPECT_EQ(a.regions[i].gain_m3, b.regions[i].gain_m3);
        EXPECT_EQ(a.regions[i].way_m, b.regions[i].way_m);
        EXPECT_TRUE(a.regions[i].centre == b.regions[i].centre);
    }
    EXPECT_EQ(a.between_m, b.between_m);
}

TEST(CoopRegions, DroppedGroupsAreLoggedWithTheirReasonAndChangeNothing)
{
    RobotConfig cfg = scout();
    auto cells = knownBox(0, 40, 0, 8);
    TerrainCells own = flatLayer(0, 40, 0, 8);
    Snapshot s;
    s.pos = {4, 4, 0.8};
    s.own_cells = &cells;
    s.own_terrain = &own;
    {   // the default limits: as many small_gain entries as the plan counts dropped regions
        Params P;
        DroppedLog d;
        const RoundResult r = RegionPlanner(P, cfg).plan(s, &d);
        expectSamePlan(RegionPlanner(P, cfg).plan(s), r);
        EXPECT_EQ(int(std::count_if(d.groups.begin(), d.groups.end(), [](const DroppedGroup& g) { return g.why == DroppedGroup::kSmallGain; })), r.dropped);
    }
    {   // small_gain: a limit that no region reaches
        Params P;
        P.min_gain_m3 = 1e6;
        DroppedLog d;
        const RoundResult r = RegionPlanner(P, cfg).plan(s, &d);
        expectSamePlan(RegionPlanner(P, cfg).plan(s), r);
        EXPECT_TRUE(r.regions.empty());
        ASSERT_GT(r.dropped, 0);
        int n = 0;
        for (const auto& g : d.groups) {
            if (g.why != DroppedGroup::kSmallGain) continue;
            ++n;
            EXPECT_GE(g.gain_m3, 0);
            EXPECT_LT(g.gain_m3, P.min_gain_m3);
            EXPECT_TRUE(std::isfinite(g.way_m));
        }
        EXPECT_EQ(n, r.dropped);
    }
    {   // few_cells: the same frontier with a limit above its size; decided before any gain
        Params P;
        P.min_region_cells = 100000;
        DroppedLog d;
        const RoundResult r = RegionPlanner(P, cfg).plan(s, &d);
        expectSamePlan(RegionPlanner(P, cfg).plan(s), r);
        EXPECT_EQ(r.frontier_groups, 0);
        EXPECT_EQ(r.dropped, 0);
        ASSERT_FALSE(d.groups.empty());
        for (const auto& g : d.groups) {
            EXPECT_EQ(g.why, DroppedGroup::kFewCells);
            EXPECT_GT(g.cells, 0);
            EXPECT_LT(g.gain_m3, 0);
        }
    }
    {   // no way: a second strip 20 m away that this robot cannot get to is counted, and is in no group
        Params P;
        auto two = cells;
        for (const auto& k : knownBox(0, 40, 28, 36)) two.push_back(k);
        TerrainCells both = own;
        for (const auto& kv : flatLayer(0, 40, 28, 36)) both[kv.first] = kv.second;
        Snapshot t = s;
        t.own_cells = &two;
        t.own_terrain = &both;
        DroppedLog one, d;
        RegionPlanner(P, cfg).plan(s, &one);
        const RoundResult r = RegionPlanner(P, cfg).plan(t, &d);
        expectSamePlan(RegionPlanner(P, cfg).plan(t), r);
        EXPECT_GT(d.cells_no_way, one.cells_no_way);
        for (const auto& g : d.groups) EXPECT_LT(g.at.y(), 20);
    }
    {   // outside the fence: counted apart
        Params P;
        P.keep_in = {{-30, -30}, {25, -30}, {25, 40}, {-30, 40}};
        DroppedLog d;
        const RoundResult r = RegionPlanner(P, cfg).plan(s, &d);
        expectSamePlan(RegionPlanner(P, cfg).plan(s), r);
        EXPECT_GT(d.cells_fenced, 0);
    }
}

TEST(CoopRegions, DroppedGroupsForTheLogTheLargestFirstAndTheFullCounts)
{
    using G = DroppedGroup;
    DroppedLog d;
    for (int i = 0; i < 50; ++i) d.groups.push_back({G::kFewCells, 1 + i % 4, -1, {double(50 - i), 0}, 10});  // as the plan does: these first
    for (int i = 0; i < 30; ++i) d.groups.push_back({G::kSmallGain, 5 + i, double((i * 7) % 30), {double(i), 1}, 20});
    d.groups.push_back({G::kSmallGain, 9, 29, {-5, 1}, 20});  // the same gain and cells as another one below: the place decides
    d.groups.push_back({G::kSmallGain, 9, 29, {-6, 1}, 20});
    const std::vector<G> before = d.groups;
    const std::vector<G> s = d.shown(60);
    ASSERT_EQ(s.size(), 60u);
    EXPECT_EQ(d.count(G::kSmallGain), 32);
    EXPECT_EQ(d.count(G::kFewCells), 50);
    for (int i = 0; i < 60; ++i) EXPECT_EQ(s[i].why, i < 32 ? G::kSmallGain : G::kFewCells) << i;
    for (int i = 1; i < 32; ++i) EXPECT_GE(s[i - 1].gain_m3, s[i].gain_m3) << i;
    for (int i = 33; i < 60; ++i) EXPECT_GE(s[i - 1].cells, s[i].cells) << i;
    EXPECT_EQ(s[32].cells, 4);
    EXPECT_GE(s[59].cells, 2);  // cut: only the smallest are missing
    int first = -1;
    for (int i = 0; i < 32 && first < 0; ++i)
        if (s[i].cells == 9 && s[i].gain_m3 == 29) first = i;
    ASSERT_GE(first, 0);
    EXPECT_EQ(s[first].at.x(), -6);
    EXPECT_EQ(s[first + 1].at.x(), -5);
    ASSERT_EQ(d.groups.size(), before.size());  // the record itself keeps its order
    for (std::size_t i = 0; i < before.size(); ++i) EXPECT_TRUE(d.groups[i].at == before[i].at && d.groups[i].cells == before[i].cells);
    std::vector<G> turned(before.rbegin(), before.rend());  // the same groups in another order: the same line
    DroppedLog r;
    r.groups = turned;
    const std::vector<G> t = r.shown(60);
    for (int i = 0; i < 60; ++i) EXPECT_TRUE(t[i].at == s[i].at && t[i].cells == s[i].cells && t[i].gain_m3 == s[i].gain_m3) << i;
}

// SKID_COOP_REGION_FENCE (Params::keep_in): the strip above with the test area ending at x = 25 m
TEST(CoopRegions, RegionFenceNoRegionAndNoGainOutside)
{
    RobotConfig cfg = scout();
    auto cells = knownBox(0, 40, 0, 8);
    TerrainCells own = flatLayer(0, 40, 0, 8);
    Snapshot s;
    s.pos = {4, 4, 0.8};
    s.own_cells = &cells;
    s.own_terrain = &own;
    Params P;
    RegionPlanner free_pl(P, cfg);
    const RoundResult before = free_pl.plan(s);
    P.keep_in = {{-30, -30}, {25, -30}, {25, 40}, {-30, 40}};
    RegionPlanner pl(P, cfg);
    const RoundResult r = pl.plan(s);
    ASSERT_FALSE(r.regions.empty());
    bool some_outside = false;
    for (const auto& g : before.regions) some_outside = some_outside || g.centre.x() > 25;
    EXPECT_TRUE(some_outside) << "without the fence there are regions outside it";
    for (const auto& g : r.regions) {
        for (int col : g.frontier) EXPECT_LE(pl.columnCentre(col).x(), 25);
        for (int v : g.gain_cells) EXPECT_LE(pl.voxelCentre(v).x(), 25);
    }
}

TEST(CoopRegions, RegionFenceWithADentAndEitherDirection)
{
    RobotConfig cfg = scout();
    auto cells = knownBox(0, 40, 0, 8);
    TerrainCells own = flatLayer(0, 40, 0, 8);
    Snapshot s;
    s.pos = {4, 4, 0.8};
    s.own_cells = &cells;
    s.own_terrain = &own;
    Params P;
    P.keep_in = {{-30, -30}, {60, -30}, {60, 40}, {30, 40}, {30, 2}, {20, 2}, {20, 40}, {-30, 40}};  // x 20..30 m is cut out above y = 2
    RegionPlanner pl(P, cfg);
    const RoundResult r = pl.plan(s);
    ASSERT_FALSE(r.regions.empty());
    for (const auto& g : r.regions)
        for (int v : g.gain_cells) {
            const auto p = pl.voxelCentre(v);
            EXPECT_FALSE(p.x() > 20 && p.x() < 30 && p.y() > 2);
        }
    std::reverse(P.keep_in.begin(), P.keep_in.end());
    const RoundResult b = RegionPlanner(P, cfg).plan(s);
    ASSERT_EQ(r.regions.size(), b.regions.size());
    for (std::size_t i = 0; i < r.regions.size(); ++i) EXPECT_EQ(r.regions[i].gain_cells, b.regions[i].gain_cells);
}

TEST(CoopRegions, RegionFenceAroundEverythingChangesNothing)
{
    RobotConfig cfg = scout();
    auto cells = knownBox(0, 40, 0, 8);
    TerrainCells own = flatLayer(0, 40, 0, 8);
    Snapshot s;
    s.pos = {4, 4, 0.8};
    s.own_cells = &cells;
    s.own_terrain = &own;
    Params P;
    const RoundResult a = RegionPlanner(P, cfg).plan(s);
    P.keep_in = {{-500, -500}, {500, -500}, {500, 500}, {-500, 500}};
    const RoundResult b = RegionPlanner(P, cfg).plan(s);
    ASSERT_EQ(a.regions.size(), b.regions.size());
    for (std::size_t i = 0; i < a.regions.size(); ++i) {
        EXPECT_EQ(a.regions[i].frontier, b.regions[i].frontier);
        EXPECT_EQ(a.regions[i].gain_cells, b.regions[i].gain_cells);
        EXPECT_DOUBLE_EQ(a.regions[i].way_m, b.regions[i].way_m);
    }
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
// ground z(x, y); does a body starting at (4, 20) reach x = 30 m?
bool reachesTop(const RobotConfig& cfg, std::function<double(double, double)> zf)
{
    Params P;
    std::vector<KnownCell> cells;
    for (double x = 0.4; x < 40; x += 0.8)
        for (double y = 0.4; y < 40; y += 0.8) {
            double g = zf(x, y);
            cells.push_back({float(x), float(y), float(g - 0.4), -0.8f});
            for (double z = 0.4; z < 3.2; z += 0.8) cells.push_back({float(x), float(y), float(g + z), 0.8f});
        }
    TerrainCells own = flatLayer(0, 40, 0, 40, 0, nullptr, zf);
    Snapshot s;
    s.pos = {4, 20, zf(4, 20) + 0.8};
    s.own_cells = &cells;
    s.own_terrain = &own;
    RegionPlanner pl(P, cfg);
    pl.plan(s);
    return (pl.nodeAt({30, 20}) & 2) != 0;
}
// a ramp rising `deg` along x from x = 8 m
bool reachesTop(const RobotConfig& cfg, double deg)
{
    const double t = std::tan(deg * M_PI / 180);
    return reachesTop(cfg, [t](double x, double) { return x > 8 ? (x - 8) * t : 0.0; });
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
}

TEST(CoopRegions, ScoutChecksTheRiseAlongTheEdgeOnly)
{
    RobotConfig s = scout();  // 25 deg along (GBPlanner max_inclination), nothing across
    EXPECT_TRUE(reachesTop(s, 20));
    // 30 deg: straight up rises 30 deg per edge, a diagonal edge 22.2 deg: GBPlanner's measure lets it zigzag
    EXPECT_TRUE(reachesTop(s, 30));
    // 40 deg: a diagonal still rises 30.6 deg
    EXPECT_FALSE(reachesTop(s, 40));
    // a side slope of 20 deg (rising in y) while driving along x: no rise along the edge, nothing checked across
    const double t20 = std::tan(20 * M_PI / 180);
    auto side = [t20](double, double y) { return y * t20; };
    EXPECT_TRUE(reachesTop(s, side));
    EXPECT_FALSE(reachesTop(anymal(), side)) << "the ANYmal's plane: 20 deg across > 10";
}

TEST(CoopTerrain, ArtPlaneFlatTiltedOutliersAndTooFewCells)
{
    const RobotConfig a = anymal();
    const double R = a.fit.radius_m, off = a.fit.off_plane_m, mr = a.fit.min_radius_m, res = 0.2;
    const double t10 = std::tan(10 * M_PI / 180);
    double gx, gy;
    // flat
    auto flat = [](int, int, float& z) { z = 0.5f; return true; };
    ASSERT_TRUE(planeSlopeAt(flat, res, 0.2, 0.2, R, off, mr, gx, gy));
    EXPECT_NEAR(gx, 0, 1e-9);
    EXPECT_NEAR(gy, 0, 1e-9);
    // a 10 deg plane rising along (1, 1) / sqrt 2
    auto tilt = [&](int i, int j, float& z) {
        z = float(((i + 0.5) * res + (j + 0.5) * res) / std::sqrt(2.0) * t10);
        return true;
    };
    ASSERT_TRUE(planeSlopeAt(tilt, res, 0.2, 0.2, R, off, mr, gx, gy));
    EXPECT_NEAR(std::atan(std::hypot(gx, gy)) * 180 / M_PI, 10.0, 0.01);
    EXPECT_NEAR(gx, gy, 1e-5);
    // outliers: three cells of a 0.4 m box on the plane are refitted out; without the refit they tilt the plane
    auto box = [&](int i, int j, float& z) {
        tilt(i, j, z);
        if ((i == 2 && j == 1) || (i == 2 && j == 2) || (i == 3 && j == 1)) z += 0.4f;
        return true;
    };
    ASSERT_TRUE(planeSlopeAt(box, res, 0.2, 0.2, R, off, mr, gx, gy));
    EXPECT_NEAR(std::atan(std::hypot(gx, gy)) * 180 / M_PI, 10.0, 0.05);
    double nx, ny;
    ASSERT_TRUE(planeSlopeAt(box, res, 0.2, 0.2, R, 0.0, mr, nx, ny));
    EXPECT_GT(std::fabs(std::atan(std::hypot(nx, ny)) * 180 / M_PI - 10.0), 1.0);
    // too few cells: ART's rule at 0.2 m, radius 0.75, footprint 0.55 m: max(4, min(21, 23)) = 21 cells
    auto firstN = [&](int n) {
        return [n, res](int i, int j, float& z) {
            z = 0;
            // count the disc cells in a fixed order and keep the first n
            int k = 0;
            for (int a = -4; a <= 4; ++a)
                for (int b = -4; b <= 4; ++b) {
                    const double x = (a + 0.5) * res - 0.2, y = (b + 0.5) * res - 0.2;
                    if (x * x + y * y > 0.75 * 0.75 + 1e-9) continue;
                    if (a == i && b == j) return k < n;
                    ++k;
                }
            return false;
        };
    };
    EXPECT_FALSE(planeSlopeAt(firstN(20), res, 0.2, 0.2, R, off, mr, gx, gy));
    EXPECT_TRUE(planeSlopeAt(firstN(21), res, 0.2, 0.2, R, off, mr, gx, gy));
}

TEST(CoopTerrain, LayerSendsTheSendersPlane)
{
    // scans of a 10 deg ramp (rising along x): the layer's gradient is the plane's and survives the wire; a lone
    // strip of ground has too few cells for a plane
    const RobotConfig a = anymal();
    Params P;
    P.terrain_fit = a.fit;
    TerrainLayer L(P);
    const double t10 = std::tan(10 * M_PI / 180);
    std::vector<Eigen::Vector3f> pts;
    for (double x = 0.02; x < 4; x += 0.05)
        for (double y = 0.02; y < 4; y += 0.05) pts.push_back({float(x), float(y), float(x * t10)});
    for (double x = 10.02; x < 10.4; x += 0.05) pts.push_back({float(x), 0.1f, 0.f});  // 2 cells
    L.addScan(pts, {2, 2, 1}, {});
    TerrainCells ch = L.update();
    const TerrainCell& c = ch.at(cellKey(5, 5));
    ASSERT_TRUE(c.hasGradient());
    EXPECT_NEAR(c.gx, t10, 0.011);
    EXPECT_NEAR(c.gy, 0, 0.011);
    EXPECT_FALSE(ch.at(cellKey(25, 0)).hasGradient());
    TerrainCells w = decodeTerrain(encodeTerrain("r1", 1.0, ch));
    EXPECT_NEAR(w.at(cellKey(5, 5)).gx, c.gx, 1e-6);
    EXPECT_FALSE(w.at(cellKey(25, 0)).hasGradient());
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

// ---- SKID_COOP_AIR_BAND (Params::air_band_top_m) --------------------------------------------------------------------
namespace {
// flat ground at 0 over 40 x 40 m, known free from 0 to 5.6 m; across x in [20, 20.8) a wall of surface cells up to
// wall_top_m (free above it); a body starting at (4, 20): is (30, 20) reached?
bool reachesPastWall(const RobotConfig& cfg, double band_top_m, double wall_top_m)
{
    Params P;
    P.air_band_top_m = band_top_m;
    std::vector<KnownCell> cells;
    for (double x = 0.4; x < 40; x += 0.8)
        for (double y = 0.4; y < 40; y += 0.8) {
            const bool wall = x > 20 && x < 20.8;
            cells.push_back({float(x), float(y), -0.4f, -0.8f});
            for (double z = 0.4; z < 5.6; z += 0.8)
                cells.push_back({float(x), float(y), float(z), (wall && z < wall_top_m) ? -0.8f : 0.8f});
        }
    TerrainCells own = flatLayer(0, 40, 0, 40);
    Snapshot s;
    s.pos = {4, 20, cfg.body.air ? 4.0 : 0.8};
    s.own_cells = &cells;
    s.own_terrain = &own;
    RegionPlanner pl(P, cfg);
    pl.plan(s);
    return (pl.nodeAt({30, 20}) & 2) != 0;
}
RobotConfig drone() { return readRobotConfig(kCfg + "drone.yaml"); }
}  // namespace

TEST(CoopRegions, AirBandOffAHedgeTheDroneFliesOverClosesItIn)
{
    // run 11 robot3 at 627.6 s: walled in by columns with a surface 1.6-3.2 m above their ground
    EXPECT_FALSE(reachesPastWall(drone(), 0.0, 2.4));
    EXPECT_TRUE(reachesPastWall(drone(), 0.0, 0.0)) << "no wall: open";
}

TEST(CoopRegions, AirBandOnFliesOverAHedgeButNotATallWall)
{
    EXPECT_TRUE(reachesPastWall(drone(), 5.0, 2.4)) << "free above the 2.4 m hedge, below 5 m";
    EXPECT_FALSE(reachesPastWall(drone(), 5.0, 5.6)) << "a wall up to 5.6 m leaves no free cell below 5 m";
}

TEST(CoopRegions, AirBandLeavesGroundRobotsUnchanged)
{
    for (double wall : {0.0, 0.8, 2.4})
        EXPECT_EQ(reachesPastWall(scout(), 0.0, wall), reachesPastWall(scout(), 5.0, wall)) << wall;
}

// ---- SKID_COOP_GAIN_ENVELOPE (Params::gain_envelope) -----------------------------------------------------------
namespace {
// the 40 x 8 m strip of FrontierRegionsSplitCountOnceAndDrop; with `roof`, its end x 32..40 has no known ground but
// a roof surface at 10 m with free space above it (a column's "ground" is then the roof), and beyond the strip
// (y 8..24) only the ground surface is known: as the Cpx2cg drone's frontier columns (lowest known surface 7.6 m
// above the ground the drone flew over) next to ground seen from afar
RoundResult stripPlan(const RobotConfig& cfg, bool envelope, bool roof, RegionPlanner** keep = nullptr)
{
    static std::vector<KnownCell> cells;
    static TerrainCells own;
    cells.clear();
    for (double x = 0.4; x < 40; x += 0.8)
        for (double y = 0.4; y < 8; y += 0.8) {
            if (roof && x > 32) {
                cells.push_back({float(x), float(y), 10.0f, -0.8f});
                for (double z = 10.8; z < 13.6; z += 0.8) cells.push_back({float(x), float(y), float(z), 0.8f});
                continue;
            }
            cells.push_back({float(x), float(y), -0.4f, -0.8f});
            for (double z = 0.4; z < (cfg.body.air ? 5.6 : 3.2); z += 0.8) cells.push_back({float(x), float(y), float(z), 0.8f});
        }
    if (roof)  // beyond the strip the ground is seen from afar (surface only), the space above it unknown
        for (double x = 0.4; x < 40; x += 0.8)
            for (double y = 8.4; y < 24; y += 0.8) cells.push_back({float(x), float(y), -0.4f, -0.8f});
    own = flatLayer(0, roof ? 32 : 40, 0, 8);
    Params P;
    P.gain_envelope = envelope;
    if (cfg.body.air) P.air_band_top_m = 5.0;
    Snapshot s;
    s.pos = {4, 4, cfg.body.air ? 2.4 : 0.8};
    s.own_cells = &cells;
    s.own_terrain = &own;
    static std::unique_ptr<RegionPlanner> pl;
    pl = std::make_unique<RegionPlanner>(P, cfg);
    if (keep) *keep = pl.get();
    return pl->plan(s);
}
double totalGain(const RoundResult& r)
{
    double g = 0;
    for (const auto& x : r.regions) g += x.gain_m3;
    return g;
}
}  // namespace

TEST(CoopRegions, GainEnvelopeOffCountsTheAirAboveARoofViewpoint)
{
    // off: from the roof (viewpoint 10 m + sensor height) the drone's rays count voxels far above anything it can
    // see from where it flies (ground -0.4 m + 5 m max AGL + 16 m x sin 52.2 deg = 17.2 m)
    RegionPlanner* pl = nullptr;
    const RoundResult r = stripPlan(drone(), false, true, &pl);
    double zmax = -1e9;  // off the roof
    for (const auto& g : r.regions)
        for (int v : g.gain_cells) {
            const Eigen::Vector3d p = pl->voxelCentre(v);
            if (!(p.x() > 32 && p.y() < 8)) zmax = std::max(zmax, p.z());
        }
    EXPECT_GT(zmax, -0.4 + 17.2 + 0.8);
}

TEST(CoopRegions, GainEnvelopeCapsTheDronesGainAtItsReach)
{
    const double off = totalGain(stripPlan(drone(), false, true));
    RegionPlanner* pl = nullptr;
    const RoundResult r = stripPlan(drone(), true, true, &pl);
    EXPECT_LT(totalGain(r), off);
    // every voxel counted lies below its column's ground + 5 m + 16 m x sin(52.2 deg) (one cell of rounding): the
    // roof's columns (x > 32, y < 8) 10 m, the rest -0.4 m
    const double reach = 5.0 + 16.0 * std::sin(52.2 * M_PI / 180);
    for (const auto& g : r.regions)
        for (int v : g.gain_cells) {
            const Eigen::Vector3d p = pl->voxelCentre(v);
            const bool on_roof = p.x() > 32 && p.y() < 8;
            EXPECT_LE(p.z(), (on_roof ? 10.4 : -0.4) + reach + 0.8) << p.transpose();
        }
}

TEST(CoopRegions, GainEnvelopeLeavesFlatGroundUnchanged)
{
    // on flat ground the rays from a viewpoint at the robot's sensor height reach no higher than the cap: the same
    // gain for every body
    for (const RobotConfig& cfg : {scout(), anymal(), drone()}) {
        const RoundResult off = stripPlan(cfg, false, false), on = stripPlan(cfg, true, false);
        ASSERT_EQ(off.regions.size(), on.regions.size()) << cfg.platform;
        for (std::size_t i = 0; i < off.regions.size(); ++i)
            EXPECT_EQ(off.regions[i].gain_cells, on.regions[i].gain_cells) << cfg.platform << " region " << i;
    }
}
