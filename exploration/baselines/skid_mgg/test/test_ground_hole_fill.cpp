// MGGPlanner.patch: the second ground step for MGG's sample projection (mgg_planner_common/ground_hole_fill.h), the
// port of fill_holes in GBPlanner 3's elevation map (skid_exploration/scripts/gbplanner_elevation_map.py).
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

#include <mgg_planner_common/footprint_ground.h>
#include <mgg_planner_common/ground_hole_fill.h>

using mgg_ground::FootprintGround;
using mgg_ground::GroundHoleFill;

namespace {

// Scout: OS1 at 0.75 m, lowest beam -22.5 deg: the nearest measured ground is 0.75 / tan(22.5 deg) = 1.81 m away.
const double kSensorHeight = 0.75;
const double kNearestGround = kSensorHeight / std::tan(22.5 * M_PI / 180.0);
const double kFootprint = 1.5;

// Flat ground at z = 0 around a robot at the origin; measured from kNearestGround out to 10 m, except in `hole`.
struct Scene {
  FootprintGround foot{kFootprint};
  double hx0 = 1e9, hx1 = -1e9, hy0 = 1e9, hy1 = -1e9;  // a square never measured (x0 <= x < x1, y0 <= y < y1)
  Scene() { foot.add(0.0, 0.0, 0.0); }
  bool measured(double x, double y) const {
    const double d = std::hypot(x, y);
    const bool in_hole = x >= hx0 && x < hx1 && y >= hy0 && y < hy1;
    return d >= kNearestGround && d <= 10.0 && !in_hole;
  }
  GroundHoleFill::Base base() const {
    return [this](double x, double y, double& z) {
      if (measured(x, y)) {
        z = 0.0;
        return true;
      }
      return foot.groundAt(x, y, z);
    };
  }
};

std::string read(const std::string& path) {
  std::ifstream f(path);
  std::stringstream s;
  s << f.rdbuf();
  return s.str();
}

// fill_holes of gbplanner_elevation_map.py, transcribed on a dense grid (NaN = empty).
void fillHolesDense(std::vector<std::vector<double>>& e, int iterations) {
  const int n = e.size(), m = e[0].size();
  for (int it = 0; it < iterations; ++it) {
    auto prev = e;
    for (int i = 0; i < n; ++i) {
      for (int j = 0; j < m; ++j) {
        if (std::isfinite(prev[i][j])) continue;
        double total = 0.0;
        int count = 0;
        for (int di = -1; di <= 1; ++di)
          for (int dj = -1; dj <= 1; ++dj) {
            if (!di && !dj) continue;
            const int a = i + di, b = j + dj;
            if (a < 0 || b < 0 || a >= n || b >= m || !std::isfinite(prev[a][b])) continue;
            total += prev[a][b];
            ++count;
          }
        if (count >= 2) e[i][j] = total / count;
      }
    }
  }
}

}  // namespace

TEST(GroundHoleFill, PassesAndCellAsGbplanner3) {
  EXPECT_EQ(mgg_ground::kGb3FillPasses, 3);
  EXPECT_DOUBLE_EQ(mgg_ground::kGb3CellSize, 0.4);
  const std::string py = read(GB3_ELEVATION_MAP_PY);
  ASSERT_FALSE(py.empty()) << GB3_ELEVATION_MAP_PY;
  EXPECT_NE(py.find("def fill_holes(elevation, iterations=3):"), std::string::npos);
  EXPECT_NE(py.find("elevation = fill_holes(elevation)"), std::string::npos);
  EXPECT_NE(py.find("fill = ~valid & (count >= 2)"), std::string::npos);
  EXPECT_NE(py.find("gp('~resolution_m', 0.4)"), std::string::npos);
  for (const char* platform : {"scout", "anymal_c"}) {
    const std::string yaml = read(std::string(GB3_CONFIG_DIR) + "/" + platform + "/gbplanner3/skid_bridge.yaml");
    ASSERT_FALSE(yaml.empty()) << platform;
    EXPECT_TRUE(std::regex_search(yaml, std::regex("\\nresolution_m: 0\\.4\\b"))) << platform;
  }
}

TEST(GroundHoleFill, SameCellsAsTheDenseFillHoles) {
  Scene s;
  s.hx0 = 3.2, s.hx1 = 6.8, s.hy0 = -1.6, s.hy1 = 2.0;
  const double c = mgg_ground::kGb3CellSize;
  const int lo = -30, hi = 30;  // cells -12 m .. 12 m
  std::vector<std::vector<double>> dense(hi - lo, std::vector<double>(hi - lo, NAN));
  auto base = s.base();
  for (int i = lo; i < hi; ++i)
    for (int j = lo; j < hi; ++j) {
      double z;
      if (base((i + 0.5) * c, (j + 0.5) * c, z)) dense[i - lo][j - lo] = z;
    }
  fillHolesDense(dense, 3);
  GroundHoleFill fill(base);
  for (int i = lo + 4; i < hi - 4; ++i)  // 3 passes reach 3 cells: away from the dense grid's border
    for (int j = lo + 4; j < hi - 4; ++j) {
      double z;
      const bool ok = fill.groundAt((i + 0.5) * c, (j + 0.5) * c, z);
      ASSERT_EQ(ok, std::isfinite(dense[i - lo][j - lo])) << i << " " << j;
      if (ok) EXPECT_NEAR(z, dense[i - lo][j - lo], 1e-12) << i << " " << j;
    }
}

TEST(GroundHoleFill, RingBetweenFootprintAndMeasuredGroundIsFilled) {
  Scene s;
  GroundHoleFill none(s.base(), mgg_ground::kGb3CellSize, 0);  // the footprint and measured ground only
  GroundHoleFill fill(s.base());
  // Along an edge from the root outwards (x axis and diagonal), every 0.2 m: ground everywhere after the passes,
  // and the ring 1.5-1.81 m has none before them.
  int ring_empty_before = 0;
  for (double dir : {0.0, M_PI / 4, M_PI / 3}) {
    for (double r = 0.0; r <= 3.0; r += 0.2) {
      const double x = r * std::cos(dir), y = r * std::sin(dir);
      double z = 99.0;
      EXPECT_TRUE(fill.groundAt(x, y, z)) << "dir " << dir << " r " << r;
      EXPECT_NEAR(z, 0.0, 1e-12);
      if (!none.groundAt(x, y, z)) ++ring_empty_before;
    }
  }
  EXPECT_GT(ring_empty_before, 0);
}

TEST(GroundHoleFill, WideHoleFurtherOutStaysEmpty) {
  Scene s;
  s.hx0 = 3.2, s.hx1 = 6.8, s.hy0 = -1.6, s.hy1 = 2.0;  // 9 x 9 cells around 4-6.8 m
  GroundHoleFill fill(s.base());
  double z;
  EXPECT_FALSE(fill.groundAt(5.0, 0.2, z));   // the hole's 5th cell from the near edge
  EXPECT_FALSE(fill.groundAt(4.6, 0.2, z));   // its 4th cell: one pass per cell, 3 passes
  EXPECT_TRUE(fill.groundAt(4.2, 0.2, z));    // its 3rd cell is filled, as GBPlanner 3 does
  // Beyond the measured ground (> 10 m) only 3 cells are added.
  EXPECT_TRUE(fill.groundAt(11.0, 0.0, z));
  EXPECT_FALSE(fill.groundAt(11.4, 0.0, z));
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
