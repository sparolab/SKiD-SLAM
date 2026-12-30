// HEHA's start cells (patches/heha.patch, SKID_HEHA_START_HEIGHT): occupancy_map() seeds a robot's free
// cells with the terrain surfaces within 0.3 m of it that are at most Mobility::start_height above or below its
// floor. Upstream this was the constant 0.2 m; 0.2 must still give that behaviour.
#include <gtest/gtest.h>

#include <vector>

#include "occupancy_map.hpp"

namespace
{

constexpr float kCell = 0.3f;  // HEHA's map resolution in our configs
constexpr int kSize = 5;

// A kSize x kSize patch of flat ground: in every column the surfaces at the given heights (Ground::Flat).
Terrain flat_terrain(const std::vector<float> & heights)
{
  Terrain t;
  t.columns.resolution = kCell;
  t.columns.size = Cell(kSize, kSize, 1);
  t.first.push_back(0);
  for (int x = 0; x < kSize; ++x) {
    for (int y = 0; y < kSize; ++y) {
      for (const float z : heights) {
        t.surfaces.push_back({x, y, z, 0.0f, Ground::Flat});
      }
      t.first.push_back(static_cast<int>(t.surfaces.size()));
    }
  }
  return t;
}

OccupancyMap map_from(const Terrain & t, float floor_z, float start_height)
{
  Grid grid;  // no voxels: nothing above the ground
  grid.resolution = kCell;
  Mobility m;
  m.max_step = 0.25f;
  m.start_height = start_height;
  const Vec start(2.5f * kCell, 2.5f * kCell, floor_z);  // centre of the middle column
  return occupancy_map(grid, t, TerrainParameters(), m, start);
}

}  // namespace

TEST(StartHeight, DefaultIsUpstreamConstant)
{
  EXPECT_FLOAT_EQ(Mobility().start_height, 0.2f);
}

TEST(StartHeight, FloorWithinOldToleranceSeedsAllCells)
{
  const Terrain t = flat_terrain({0.0f});
  EXPECT_EQ(map_from(t, 0.15f, 0.2f).places.size(), static_cast<size_t>(kSize * kSize));
  EXPECT_EQ(map_from(t, 0.15f, 0.35f).places.size(), static_cast<size_t>(kSize * kSize));
}

TEST(StartHeight, FloorOffByMoreThanOldTolerance)
{
  // The robot's floor 0.3 m above the cell height (mean-height cell + merge z error): 0.2 is too small,
  // no start cell ("is not on its map ... 0 free cells"); 0.35 finds the ground.
  const Terrain t = flat_terrain({0.0f});
  EXPECT_TRUE(map_from(t, 0.3f, 0.2f).places.empty());
  const OccupancyMap m = map_from(t, 0.3f, 0.35f);
  EXPECT_EQ(m.places.size(), static_cast<size_t>(kSize * kSize));
  for (const Surface & s : m.places) {
    EXPECT_FLOAT_EQ(s.z, 0.0f);
  }
  // A floor 0.4 m off is not taken for the robot's ground.
  EXPECT_TRUE(map_from(t, 0.4f, 0.35f).places.empty());
}

TEST(StartHeight, ClosestSurfaceWins)
{
  // Two levels 0.6 m apart in every column: the robot near the lower one starts on it, not on the upper one,
  // and the flood fill stays on its level.
  const Terrain t = flat_terrain({0.0f, 0.6f});
  for (const float floor_z : {0.1f, 0.25f}) {
    const OccupancyMap m = map_from(t, floor_z, 0.35f);
    ASSERT_EQ(m.places.size(), static_cast<size_t>(kSize * kSize));
    for (const Surface & s : m.places) {
      EXPECT_FLOAT_EQ(s.z, 0.0f);
    }
  }
  const OccupancyMap upper = map_from(t, 0.45f, 0.35f);
  ASSERT_EQ(upper.places.size(), static_cast<size_t>(kSize * kSize));
  for (const Surface & s : upper.places) {
    EXPECT_FLOAT_EQ(s.z, 0.6f);
  }
}
