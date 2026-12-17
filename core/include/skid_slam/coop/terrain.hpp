// The terrain layer a robot shares with its teammates (ROS-free). DESIGN.md, "Terrain layer between robots"
// (approved 2026-12-17).
//
// Each robot computes, from its OWN scans on its own 0.2 m grid, per 0.4 m cell of its own frame:
//   ground  the ground height (median of the 10th-percentile heights of its 0.2 m cells)
//   step    the largest step inside the cell: per 0.2 m cell, the height above the lowest ground within 0.6 m that at
//           least max(3, 40 %) of its points under 1.2 m exceed (so a cell is an obstacle for a body exactly when
//           this step is above the body's obstacle height: the rule of the offline test, ter.py block()), the largest
//           of its four 0.2 m cells.
// Numbers, not "passable": the receiver applies its own limits. A step is never derived by comparing heights of two
// robots (the merge error, 3-8 cm, is close to the ANYmal's 0.10 m). Unseen stays unseen. Only new or changed cells
// are sent.
#pragma once

#include <cstdint>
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
    // Recompute the cells the scans since the last call touched. Returns the cells whose quantised value changed
    // since they were last returned (what to send).
    TerrainCells update();
    const TerrainCells& cells() const { return cells_; }

private:
    Params P_;
    std::unordered_map<std::int64_t, std::vector<float>> z_;  // 0.2 m cell -> heights
    std::set<CellKey> dirty_;
    TerrainCells cells_, sent_;
};

// Wire encoding of terrain cells (new or changed ones): tiles of 16 x 16 cells, a presence bitmap per tile, ground in
// cm (int16) and step in cm (uint8) per present cell. Little endian.
std::vector<std::uint8_t> encodeTerrain(const std::string& sender, double stamp, const TerrainCells& cells);
// Throws std::runtime_error on a cut or malformed message. Values are the quantised ones.
TerrainCells decodeTerrain(const std::vector<std::uint8_t>& b, std::string* sender = nullptr, double* stamp = nullptr);

}  // namespace coop
}  // namespace skid_slam
