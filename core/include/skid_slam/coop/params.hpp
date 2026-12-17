// Cooperative exploration after the merge (ROS-free): fixed numbers, the robot's own abilities, config readers.
//
// Design: etc_ws/coauthor_manager/coop_feasibility_20261217/DESIGN.md (approved 2026-12-17). Every robot runs the
// same code on its own merged map: regions with the count-once rule (regions.hpp), bids from the robot's own LiDAR,
// terrain limits and achieved speed (bid.hpp), CBBA agreement over the link (cbba.hpp). Off by default; rule 2 is
// unchanged when it is off.
#pragma once

#include <string>

namespace skid_slam {
namespace coop {

// The design's fixed numbers (first guesses: keep them fixed, do not tune per scene; ask before changing) and the
// grid sizes of the offline feasibility test they were checked with.
struct Params
{
    // fixed by the design
    double match_radius_m = 15.0;      // regions matched between robots by position; also the split length
    double split_length_m = 15.0;      // a region longer than this along its main axis is split in two, repeatedly
    double near_region_m = 10.0;       // within this of the region: normal local planning (part C)
    double tau_s = 120.0;              // value = gain * exp(-arrival / tau)
    double first_limit_s = 120.0;      // a robot with limit_first_region: its first region within this
    double no_progress_s = 60.0;       // new round when the robot's region shows no progress this long (part C)
    double min_unknown_area_m2 = 30.0; // a frontier is beside a connected unknown area at least this large
    double min_gain_m3 = 300.0;        // regions with less gain (for this robot) are dropped
    double start_after_s = 5.0;        // drive after this long even without an answer
    int bundle_max = 3;                // ordered list of at most this many regions

    // grids of the offline test (feas2x.py / feas3x.py / ter.py)
    double cell_m = 0.8;               // coop_known cell (the planners' announced cells)
    double path_cell_m = 0.4;          // shortest-path grid
    double terrain_cell_m = 0.2;       // height grid of the robot's own clouds
    double terrain_resend_m = 0.03;    // a terrain cell is sent again when ground or step moved this far from the
                                       // value last sent (Coauthor Manager 2026-12-18)
    double pad_m = 24.0;               // the map grid reaches this far beyond the known cells
    double band_cells = 3;             // columns are judged on this many cells above the ground cell
    double terrain_radius_m = 12.0;    // own scan points used for terrain up to this range
    double body_clear_m = 1.1;         // scan points this close (xy) to a robot are the robot itself
    double ray_step_deg = 2.5;         // angular spacing of the gain rays (offline); the planners' 5 deg undercounts
    double ray_step_m = 0.4;           // sample spacing along a ray
    int viewpoints_max = 3;            // gain from up to this many viewpoints on the region
    int viewpoint_candidates = 6;      // candidate viewpoints tried per region
    double viewpoint_min_new_m3 = 100; // a 2nd / 3rd viewpoint must add at least this much
    int headings_narrow = 8;           // a sensor narrower than 360 deg: best of this many headings
    int min_region_cells = 5;          // frontier groups with fewer cells are ignored
    double snap_m = 2.0;               // a point snaps to the nearest passable path node within this
    double start_free_m = 1.2;         // around the robot's own position the path grid is passable
    double track_clear_m = 0.4;        // ground within this of a (same-or-stricter) robot's track is passable
    double min_bid = 1.0;              // marginal gains at or below this (m3) are no bid
};

// The planner's LiDAR model (gbplanner_config.yaml SensorParams of the platform's first sensor).
struct SensorModel
{
    double h_fov_deg = 360.0;
    double v_fov_deg = 45.0;
    double range_m = 20.0;
    bool full_circle() const { return h_fov_deg >= 359.9; }
};

// What ground the robot can take.
struct Body
{
    bool air = false;                   // drone: known free space at flight height
    double step_m = 0.15;               // highest step (obstacle height)
    double along_deg = 25.0;            // steepest slope along the motion
    double across_deg = 25.0;           // steepest slope across the motion
    double half_width_m = 0.47;         // obstacles are inflated by this
    // same or stricter limits than `o`: ground o has driven over is passable for this robot (never for a drone)
    bool atLeastAsStrictAs(const Body& o) const
    {
        return !air && !o.air && step_m <= o.step_m + 1e-9 && along_deg <= o.along_deg + 1e-9 &&
               across_deg <= o.across_deg + 1e-9;
    }
};

struct RobotConfig
{
    std::string platform;               // scout | anymal_c | drone
    SensorModel sensor;
    Body body;
    bool limit_first_region = false;    // ANYmal: first region within Params::first_limit_s (lifted if none)
};

// SensorParams of the first entry of sensor_list in a gbplanner_config.yaml (fov / max_range; rad(...) expressions of
// pi as the planner configs write them). Throws std::runtime_error when the file or the entries are missing.
SensorModel readGbplannerSensor(const std::string& path);

// A coop robot file (flat "key: value" lines, '#' comments):
//   platform, planner_config (path relative to this file), air, step_m, along_deg, across_deg, half_width_m,
//   limit_first_region. The sensor is read from planner_config. Throws std::runtime_error.
RobotConfig readRobotConfig(const std::string& path);

}  // namespace coop
}  // namespace skid_slam
