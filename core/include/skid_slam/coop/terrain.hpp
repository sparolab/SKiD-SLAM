// The terrain layer a robot shares with its teammates (ROS-free). DESIGN.md, "Terrain layer between robots"
// (approved 2026-12-17).
//
// Each robot computes, from its OWN scans on its own 0.2 m grid, per 0.4 m cell of its own frame:
//   ground  the ground height (median of the 10th-percentile heights of its 0.2 m cells)
//   step    the largest step inside the cell: per 0.2 m cell, the height above the lowest ground within 0.6 m that at
//           least max(3, 40 %) of its points under 1.2 m exceed (so a cell is an obstacle for a body exactly when
//           this step is above the body's obstacle height: the rule of the offline test, ter.py block()), the largest
//           of its four 0.2 m cells.
//   gx, gy  the ground gradient: ART's terrain plane (radius, outlier refit, minimum-cell rule of
//           art_planner.patch estimateSlope) over its 0.2 m ground cells around the cell's centre; none where too
//           few cells. The ANYmal's slope limits are defined on this plane.
// Numbers, not "passable": the receiver applies its own limits. A step is never derived by comparing heights of two
// robots (the merge error, 3-8 cm, is close to the ANYmal's 0.10 m). Unseen stays unseen. Only new cells and cells
// that changed by 3 cm or more since they were last sent are sent.
#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "skid_slam/coop/params.hpp"

namespace skid_slam {
namespace coop {

struct TerrainCell
{
    float ground = 0;  // m, in the owner's frame
    float step = 0;    // m
    // ground gradient dz/dx, dz/dy in the owner's frame: ART's plane (Params::terrain_fit) over the owner's 0.2 m
    // ground cells within the radius of this cell's centre; NaN: no plane (too few cells, or no fit configured)
    float gx = std::numeric_limits<float>::quiet_NaN();
    float gy = std::numeric_limits<float>::quiet_NaN();
    bool hasGradient() const { return std::isfinite(gx) && std::isfinite(gy); }
};
using CellKey = std::int64_t;  // (ix << 32) | iy of the 0.4 m cell, ix = floor(x / 0.4)
inline CellKey cellKey(int ix, int iy) { return (static_cast<std::int64_t>(ix) << 32) | static_cast<std::uint32_t>(iy); }
inline int cellX(CellKey k) { return int(k >> 32); }
inline int cellY(CellKey k) { return int(std::int32_t(k & 0xffffffff)); }
using TerrainCells = std::unordered_map<CellKey, TerrainCell>;

class TerrainLayer
{
public:
    explicit TerrainLayer(const Params& P = Params()) : P_(P) {}
    // One scan in this robot's frame; points beyond terrain_radius_m of the sensor and within body_clear_m (xy) of
    // any robot in robots_xy (itself and teammates at that time) are left out.
    void addScan(const std::vector<Eigen::Vector3f>& pts, const Eigen::Vector3d& sensor,
                 const std::vector<Eigen::Vector2d>& robots_xy);
    // Recompute the cells the scans since the last call touched (gradients: also the cells within the fit radius of
    // them). Returns the new cells and those whose ground or step is terrain_resend_m or more, or whose gradient is
    // terrain_resend_grad or more, from the value last returned, or that gained or lost a gradient (what to send). cells() always holds the
    // current values; sent() what the teammates have.
    TerrainCells update();
    // the ground of a 0.2 m cell (10th percentile of its heights), false if it has none
    bool fineGround(int ix, int iy, float& z) const;
    const TerrainCells& cells() const { return cells_; }
    const TerrainCells& sent() const { return sent_; }

private:
    Params P_;
    std::unordered_map<std::int64_t, std::vector<float>> z_;  // 0.2 m cell -> heights
    std::set<CellKey> dirty_;
    TerrainCells cells_, sent_;
};

// Terrain plane as ART fits it (exploration/patches/art_planner.patch, estimateSlope): least squares over the cells
// within `radius` of cell (ci, cj) of a grid of resolution `res` that have a height, relative to that cell's own
// height; cells farther than off_plane from the plane are left out and the plane is fitted again (at most three
// times); no plane (false) with fewer than max(4, min(cells of a disc of min_radius, half of the fit disc)) cells, or
// without a height at (ci, cj). gx, gy: dz/dx, dz/dy in the grid's frame.
bool planeSlope(const std::function<bool(int, int, float&)>& height, double res, int ci, int cj, double radius,
                double off_plane, double min_radius, double& gx, double& gy);
// The same plane around a point (cx, cy) in metres (cell (i, j) has its centre at ((i + 0.5) res, (j + 0.5) res)):
// cells whose centre is within `radius`; the minimum-cell count is ART's (from the grid disc). The layer fits it at
// the centre of each 0.4 m cell.
bool planeSlopeAt(const std::function<bool(int, int, float&)>& height, double res, double cx, double cy,
                  double radius, double off_plane, double min_radius, double& gx, double& gy);

// Wire encoding of terrain cells (new or changed ones): tiles of 16 x 16 cells, a presence bitmap per tile, ground in
// cm (int16), step in cm (uint8) and the gradient (int8 each, 0.01 units, saturated at +-1.27 = 52 deg; -128: none)
// per present cell. Little endian.
std::vector<std::uint8_t> encodeTerrain(const std::string& sender, double stamp, const TerrainCells& cells);
// Throws std::runtime_error on a cut or malformed message. Values are the quantised ones.
TerrainCells decodeTerrain(const std::vector<std::uint8_t>& b, std::string* sender = nullptr, double* stamp = nullptr);

}  // namespace coop
}  // namespace skid_slam
