// One robot's regions and bids on its own merged map (ROS-free). DESIGN.md sections 1 and 2.
//
// Map: the robot's own announced cells (coop_known, 0.8 m, free / surface) plus the teammates' announced cells that
// have arrived, moved into this robot's frame with this robot's own transforms. The grid is aligned to the robot's own
// cells; a teammate's cell marks the cells its centre +-0.2 m falls in (a shifted grid would close narrow passages).
// Columns are judged on the 3 cells above the local ground (not on one height for the whole map).
//
// Terrain: the robot's own terrain layer plus the teammates' layers (terrain.hpp), own cells win; the receiver applies
// its own limits to the steps and computes slopes only within one sender's cells. Where no robot has a terrain cell,
// a column counts as passable when its 3 cells above the ground are mostly free and hold no surface (the coarse rule
// of the offline test); every way across such ground, or across teammates' cells, is counted.
// Ground that this robot, or a teammate with the same or stricter limits, has driven over is passable (tracks).
// Slope limits are checked per path edge: along and across the motion separately.
//
// Regions: frontier cells (reachable by this robot, beside a connected unknown area >= 30 m2), connected groups split
// along their main axis while longer than 15 m. Count once: every unknown column belongs to the region with the
// nearest frontier cell. Gain: rays of the robot's own LiDAR model from up to 3 viewpoints, unknown cells of the
// region only, stopped at mapped surfaces, cells below the ground left out. Regions with < 300 m3 are dropped.
//
// Origin: an offline test (feas2x.py, feas3x.py, ter.py, var.py; 2026-12-17), rewritten, not ported.
#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "skid_slam/coop/params.hpp"
#include "skid_slam/coop/terrain.hpp"

namespace skid_slam {
namespace coop {

// One announced cell: centre (x, y, z) in the announcing robot's frame and k = +cell size (free) or -cell size
// (surface), as in coop_known (N x 4 float32).
struct KnownCell
{
    float x, y, z, k;
};

struct Track
{
    std::vector<Eigen::Vector3d> p;  // positions in this robot's frame
};

struct Mate
{
    std::string name;
    Eigen::Matrix4d T_own_mate = Eigen::Matrix4d::Identity();  // this robot's frame <- the mate's frame
    const std::vector<KnownCell>* cells = nullptr;             // in the mate's frame (may be null)
    const TerrainCells* terrain = nullptr;                      // its terrain layer, in the mate's frame (may be null)
    Body body;                                                  // the mate's limits (announced)
    Track track;                                                // the mate's positions so far, this robot's frame
};

// Everything one round needs, in this robot's frame.
struct Snapshot
{
    Eigen::Vector3d pos = Eigen::Vector3d::Zero();
    double speed = 0.3;      // achieved speed (m/s), as announced in coop_status
    double rate = 50.0;      // own mapping rate (m3 per s of motion)
    const std::vector<KnownCell>* own_cells = nullptr;
    std::vector<Mate> mates;
    Track own_track;
    const TerrainCells* own_terrain = nullptr;  // this robot's own layer
    // places the ways are wanted to (planned meetings: P), this robot's frame (RoundResult::place_way_m,
    // region_place_m, RegionPlanner::wayToPlace); empty: none (the plan is unchanged)
    std::vector<Eigen::Vector2d> places;
};

struct Region
{
    int id = 0;
    Eigen::Vector2d centre = Eigen::Vector2d::Zero();  // the frontier cell nearest the mean of its frontier cells
    std::vector<int> frontier;                         // column indices of its frontier cells
    std::vector<int> gain_cells;                       // voxel indices, sorted
    double gain_m3 = 0;
    double way_m = 0;                                  // shortest way from the robot to the region
    bool way_coarse = false;                           // that way crosses ground with no terrain cell (coarse rule)
                                                       // farther than near_region_m from the region
    bool way_mate_terrain = false;                     // that way crosses teammates' terrain cells
};

struct RoundTiming
{
    double map_ms = 0, terrain_ms = 0, graph_ms = 0, regions_ms = 0, gain_ms = 0, ways_ms = 0;
    double total_ms() const { return map_ms + terrain_ms + graph_ms + regions_ms + gain_ms + ways_ms; }
};

// SKID_COOP_LOG_DROPPED, log only: what a plan left out before the auction, with the test that decided it. Everything in it is
// a value the plan had anyway; nothing reads it but the log
struct DroppedGroup
{
    enum Why { kSmallGain, kFewCells } why = kSmallGain;  // gain < min_gain_m3 | fewer frontier cells than min_region_cells
    int cells = 0;                                        // frontier cells
    double gain_m3 = -1;                                  // -1: decided before the gain was computed
    Eigen::Vector2d at = Eigen::Vector2d::Zero();         // kSmallGain: the region's centre; kFewCells: one of its cells
    double way_m = 0;                                     // from the robot; kFewCells: to that cell
};
struct DroppedLog
{
    std::vector<DroppedGroup> groups;
    int cells_no_way = 0;   // frontier cells the robot has no way to: they never enter a group
    int cells_fenced = 0;   // with a way, but outside Params::keep_in: the same
    int count(DroppedGroup::Why why) const;  // all groups with this reason, also those that shown() cuts
    // the groups for a log line, at most `most`: small gain first, the largest gain first, then few cells, the most cells
    // first; equal ones by place. A sorted copy: neither this record nor the plan is changed
    std::vector<DroppedGroup> shown(std::size_t most) const;
};

struct RoundResult
{
    std::vector<Region> regions;                       // kept (gain >= min_gain_m3, reachable)
    std::vector<std::vector<double>> between_m;        // way from region a's centre to region b (inf: none)
    std::vector<std::vector<char>> between_coarse;
    std::vector<double> place_way_m;                   // way from the robot to Snapshot::places[i] (inf: none)
    std::vector<std::vector<double>> region_place_m;   // [region][place]: way from the region to the place
    int frontier_groups = 0, split_regions = 0, dropped = 0;
    double sensor_height_m = 0;
    RoundTiming timing;
};

class RegionPlanner;
// The region's extent: the largest distance of its frontier cells' centres (pl: the planner whose plan holds it)
// from its centre (SKID_COOP_UNREACHABLE_GIVEBACK: Params::unreachableRadius)
double regionExtent(const Region& region, const RegionPlanner& pl);

class RegionPlanner
{
public:
    RegionPlanner(const Params& P, const RobotConfig& cfg);
    ~RegionPlanner();
    RoundResult plan(const Snapshot& s, DroppedLog* dropped = nullptr);  // dropped: filled for the log, the result is the same
    // the way (path-grid centres, this robot's frame) from the robot to region r of the last plan; empty if none
    std::vector<Eigen::Vector2d> wayTo(int region) const;
    // the way (path-grid centres, robot first) from the robot to Snapshot::places[i] of the last plan; empty if none
    std::vector<Eigen::Vector2d> wayToPlace(int place) const;
    // the shortest way of the last plan from the robot to any of these columns (map grid indices; inf: none), and
    // what it crosses (bit 1 coarse ground farther than near_region_m from the region, bit 2 teammates' terrain
    // cells, bit 4 coarse ground anywhere)
    double wayToColumns(const std::vector<int>& cols, int* crosses = nullptr) const;
    // the path node at p (this robot's frame) in the last plan: -1 outside, else bit 1 passable, bit 2 reached from
    // the robot, bit 4 judged from a terrain cell (not the coarse rule)
    int nodeAt(const Eigen::Vector2d& p) const;
    // the terrain at p in the last plan: the source of its terrain cell (-1 none, 0 own, m + 1 Snapshot::mates[m]),
    // its ground and the gradient used by the slope check (false: no gradient there)
    int terrainSource(const Eigen::Vector2d& p) const;
    bool gradientAt(const Eigen::Vector2d& p, double& gx, double& gy, double* ground = nullptr) const;
    // the slope check of the edge between two neighbouring path nodes (what the shortest-path search applies)
    bool edgeSlopeOk(const Eigen::Vector2d& a, const Eigen::Vector2d& b) const;
    // the map grid of the last plan
    Eigen::Vector3d voxelCentre(int voxel) const;
    Eigen::Vector2d columnCentre(int col) const;

private:
    struct World;
    Params P_;
    RobotConfig cfg_;
    std::unique_ptr<World> w_;
};

// Value of an ordered list of regions (indices into RoundResult::regions) for one robot: sum of gain *
// exp(-arrival / tau). Arrival at a later region includes the mapping time (gain / own rate) of the ones before it;
// a cell counts once along the list. No way: -inf. With limit_first_region the first region must be reached within
// first_limit_s, unless no region is (the limit is lifted).
class BundleValue
{
public:
    BundleValue(const Params& P, const RobotConfig& cfg, const RoundResult& r, double speed, double rate);
    double operator()(const std::vector<int>& path) const;
    bool lifted() const { return lifted_; }
    // lift the first-region limit (the robot got no region within it); false if there was none to lift
    bool lift();
    double firstArrival(int region) const;
    // Planned meeting: a path whose regions cannot all be covered (ways and mapping time) with the way from its last
    // region to place `place` (RoundResult::region_place_m) and margin_s still within t_left_s is not possible
    // (-inf). The empty path stays 0. place < 0: no deadline (the value before). Params::meet_ways_only (R1): the
    // ways alone count there, not the mapping time.
    void setDeadline(double t_left_s, int place, double margin_s);
    bool hasDeadline() const { return place_ >= 0; }
    // time the path takes up to the end of its last region (ways + mapping), and with the way back to the place
    double pathTime(const std::vector<int>& path) const;
    double returnTime(const std::vector<int>& path) const;

private:
    Params P_;
    const RoundResult* r_;
    double speed_, rate_, limit_;
    double t_left_ = 0, margin_ = 0;
    int place_ = -1;
    bool lifted_ = false;
    mutable std::map<std::vector<int>, double> cache_;
};

}  // namespace coop
}  // namespace skid_slam
