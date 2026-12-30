// MGGPlanner.patch: getScanStatus's ray start grid (mgg_planner_common/ray_start_grid.h). For the ray grids of our
// three LiDAR models, every index the ray loop of voxblox_alt_impl.cpp (RAY_CAST_METHOD 1) reads or writes stays
// inside the grid. Upstream's (height, width) allocation indexes past its rows for all three and past its storage
// (heap corruption) for the Avia. The Mid-360 pair is the drone's, which runs GBPlanner 3 here; it is checked too.
// Eigen's bounds assertions are on in this file (NDEBUG undefined), so an index outside the grid aborts the test.
#undef NDEBUG
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include <mgg_planner_common/ray_start_grid.h>

namespace {

// Ray grid size as SensorParamsBase::loadParams computes it for a kLidar (planner_common/src/params.cpp).
std::pair<int, int> lidarGrid(double fov_h_deg, double fov_v_deg, double res_deg) {
  const double h_lim_2 = fov_h_deg * M_PI / 180.0 / 2, v_lim_2 = fov_v_deg * M_PI / 180.0 / 2;
  const double res = res_deg * M_PI / 180.0;
  int w = 0, h = 0, width = 0;
  for (double dv = -v_lim_2; dv < v_lim_2; dv += res) {
    ++h;
    for (double dh = -h_lim_2; dh < h_lim_2; dh += res) {
      if (width == 0) ++w;
    }
    if (width == 0) width = w;
  }
  return {width, h};
}

// Every (x, y) the ray loop of getScanStatus touches: the read (x, y) and the writes guarded as upstream does.
std::vector<std::pair<int, int>> touched(int width, int height) {
  std::vector<std::pair<int, int>> idx;
  for (int y = height - 1; y >= 0; --y) {
    for (int x = 0; x < width; ++x) {
      idx.emplace_back(x, y);
      if (x < width) idx.emplace_back(x + 1, y);
      if (y > 0) idx.emplace_back(x, y - 1);
      if (x < width && y > 0) idx.emplace_back(x + 1, y - 1);
    }
  }
  return idx;
}

bool inside(int rows, int cols, const std::vector<std::pair<int, int>>& idx) {
  for (const auto& i : idx)
    if (i.first < 0 || i.first >= rows || i.second < 0 || i.second >= cols) return false;
  return true;
}

struct Sensor {
  const char* name;
  double fov_h, fov_v;
  int width, height;
  bool upstream_inside;  // upstream (height, width) allocation: indices inside its storage bounds as a matrix
};

// OS1 (Scout): 360 x 45 deg; Avia (ANYmal C): 70.4 x 77.2 deg; Mid-360 pair (drone): 360 x 104.4 deg; all at 5 deg.
// 360 deg gives 73 columns (the float loop of params.cpp).
const Sensor kSensors[] = {
    {"OS1", 360.0, 45.0, 73, 9, false},
    {"AVIA", 70.4, 77.2, 15, 16, false},
    {"MID360x2", 360.0, 104.4, 73, 21, false},
};

}  // namespace

TEST(RayStartGrid, GridSizesOfOurSensors) {
  for (const auto& s : kSensors) {
    const auto wh = lidarGrid(s.fov_h, s.fov_v, 5.0);
    EXPECT_EQ(wh.first, s.width) << s.name;
    EXPECT_EQ(wh.second, s.height) << s.name;
  }
}

TEST(RayStartGrid, EveryIndexInsideTheGrid) {
  for (const auto& s : kSensors) {
    Eigen::MatrixXd g = mgg_raycast::rayStartGrid(s.width, s.height);
    EXPECT_EQ(g.rows(), s.width + 1) << s.name;
    EXPECT_EQ(g.cols(), s.height) << s.name;
    const auto idx = touched(s.width, s.height);
    ASSERT_TRUE(inside(g.rows(), g.cols(), idx)) << s.name;
    for (const auto& i : idx) g(i.first, i.second) = 1.0;  // Eigen asserts on an index outside the grid
    EXPECT_EQ(g.sum(), g.size()) << s.name;  // and every cell is a ray or its x + 1 neighbour
  }
}

TEST(RayStartGrid, UpstreamAllocationLeftTheGrid) {
  // Upstream: Eigen::MatrixXd starting_points(height, width), indexed (x, y).
  for (const auto& s : kSensors) {
    EXPECT_EQ(inside(s.height, s.width, touched(s.width, s.height)), s.upstream_inside) << s.name;
    // Column-major storage: (x, y) is element x + height * y. Beyond height * width it is outside the allocation.
    int max_lin = 0;
    for (const auto& i : touched(s.width, s.height)) max_lin = std::max(max_lin, i.first + s.height * i.second);
    const bool past_storage = max_lin >= s.height * s.width;
    EXPECT_EQ(past_storage, std::string(s.name) == "AVIA") << s.name << " max element " << max_lin;
  }
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
