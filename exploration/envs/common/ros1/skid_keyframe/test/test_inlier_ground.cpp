// InLiER's measured ground (skid_keyframe/inlier_measured_ground.hpp, SKID_INLIER_GROUND=measured) on synthetic
// scans: flat ground, a slope, a step inside the ring, canopy over the ground, the drone's blind cone, the fallbacks.
#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <vector>

#include "skid_keyframe/inlier_ground.hpp"
#include "skid_keyframe/inlier_measured_ground.hpp"

namespace g = skid_keyframe::ground;
using Points = Eigen::Matrix<double, Eigen::Dynamic, 3>;

namespace {

// Sensor at `pos` (level), ground z = ground(x, y) in the map, sampled every 0.25 m within [rmin, rmax] of the sensor;
// returned in the sensor frame, with T.
Points scan(const Eigen::Vector3d& pos, const std::function<double(double, double)>& ground, double rmin, double rmax,
            Eigen::Matrix4d& T, const std::function<bool(double, double)>& canopy = nullptr) {
  T = Eigen::Matrix4d::Identity();T.topRightCorner<3, 1>() = pos;
  std::vector<Eigen::Vector3d> v;
  for (double x = -rmax; x <= rmax; x += 0.25)
    for (double y = -rmax; y <= rmax; y += 0.25) {
      const double r = std::hypot(x, y);
      if (r < rmin || r > rmax) continue;
      const double X = pos.x() + x, Y = pos.y() + y;
      v.emplace_back(x, y, ground(X, Y) - pos.z());
      if (canopy && canopy(X, Y)) for (double z = 3.0; z <= 6.0; z += 0.25) v.emplace_back(x, y, ground(X, Y) + z - pos.z());
    }
  Points P(v.size(), 3);
  for (size_t i = 0; i < v.size(); ++i) P.row(long(i)) = v[i].transpose();
  return P;
}

g::MeasuredSetting robot(double configured) { g::MeasuredSetting s; s.configured_height_m = configured; return s; }

}  // namespace

TEST(InlierGround, MeasuredModeParses) {
  EXPECT_EQ(g::mode("measured"), g::Mode::kMeasured);
  EXPECT_THROW(g::mode("measure"), std::runtime_error);
}

TEST(MeasuredGround, GroundRobotFlatUsesConfiguredFor3sThenMeasured) {
  g::MeasuredGround m(robot(0.88));
  auto flat = [](double, double) { return 0.0; };
  Eigen::Matrix4d T;
  for (int k = 0; k <= 5; ++k) {
    const Points P = scan({k * 0.5, 0, 1.01}, flat, 1.0, 9.0, T);
    m.add(k * 1.0, T, P);
    const g::MeasuredResult r = m.measure(k * 1.0, T);
    ASSERT_TRUE(r.has_height);
    if (k < 3) { EXPECT_DOUBLE_EQ(r.height_m, 0.88) << k; EXPECT_EQ(r.source, g::Source::kConfigured); }
    else EXPECT_NEAR(r.height_m, 1.01, 0.02) << k;
  }
}

// A slope: each cell's 10th percentile lies on its downhill side, so the height comes out about 0.4 m x tan(slope)
// too high (3 deg: 0.02 m; 10 deg: 0.07 m). Campus slopes under the robots are a few degrees.
TEST(MeasuredGround, SlopeUnderTheRobot) {
  for (const double deg : {3.0, 10.0}) {
    g::MeasuredGround m(robot(0.75));
    auto slope = [deg](double x, double) { return std::tan(deg * M_PI / 180) * x; };
    Eigen::Matrix4d T;g::MeasuredResult r;
    for (int k = 0; k <= 4; ++k) {
      const double x = k * 0.5;
      const Points P = scan({x, 0, slope(x, 0) + 0.722}, slope, 1.0, 9.0, T);
      m.add(k * 1.0, T, P);r = m.measure(k * 1.0, T);
    }
    EXPECT_NEAR(r.height_m, 0.722 + 0.4 * std::tan(deg * M_PI / 180), 0.02) << deg;
  }
}

// A 0.4 m step inside the ring: the fit's RMS gate rejects the keyframe (no wrong height); a ground robot keeps the
// median of its earlier measurements, the drone falls back.
TEST(MeasuredGround, StepInsideTheRingIsRejected) {
  auto flat = [](double, double) { return 0.0; };
  auto step = [](double x, double) { return x > 3.5 ? 0.4 : 0.0; };
  g::MeasuredGround m(robot(0.88));
  Eigen::Matrix4d T;g::MeasuredResult r;
  for (int k = 0; k <= 3; ++k) { m.add(k * 1.0, T, scan({0, 0, 1.0}, flat, 1.0, 9.0, T)); r = m.measure(k * 1.0, T); }
  ASSERT_NEAR(r.height_m, 1.0, 0.02);
  g::MeasuredGround fresh(robot(0.88));
  fresh.add(0.0, T, scan({0, 0, 1.0}, step, 1.0, 9.0, T));
  r = fresh.measure(0.0, T);
  EXPECT_NE(r.why.find("rms"), std::string::npos) << r.why;
  EXPECT_EQ(r.source, g::Source::kConfigured);
  g::MeasuredSetting s; s.per_keyframe = true;
  g::MeasuredGround drone(s);
  drone.add(0.0, T, scan({0, 0, 1.0}, step, 0.0, 9.0, T));
  EXPECT_FALSE(drone.measure(0.0, T, 1.0).has_height);
}

TEST(MeasuredGround, CanopyOverTheGroundIsIgnored) {
  g::MeasuredSetting s; s.per_keyframe = true;
  g::MeasuredGround m(s);
  auto flat = [](double, double) { return 0.0; };
  auto trees = [](double x, double y) { return std::fmod(std::abs(x) + std::abs(y), 4.0) < 1.5; };
  Eigen::Matrix4d T;
  const Points P = scan({0, 0, 1.5}, flat, 0.0, 9.0, T, trees);
  m.add(0.0, T, P);
  const g::MeasuredResult r = m.measure(0.0, T, 1.5);
  ASSERT_TRUE(r.has_height) << r.why;
  EXPECT_NEAR(r.height_m, 1.5, 0.03);
}

TEST(MeasuredGround, DroneAboveTheBlindCone) {
  g::MeasuredSetting s; s.per_keyframe = true;
  g::MeasuredGround m(s);
  auto flat = [](double, double) { return 0.0; };
  Eigen::Matrix4d T;
  const Points P = scan({0, 0, 4.0}, flat, 0.78 * 4.0, 12.0, T);     // nothing under it inside the cone
  m.add(0.0, T, P);
  const g::MeasuredResult r = m.measure(0.0, T, 4.0);
  ASSERT_TRUE(r.has_height) << r.why;
  EXPECT_EQ(r.source, g::Source::kMeasured);
  EXPECT_NEAR(r.height_m, 4.0, 0.03);
}

TEST(MeasuredGround, DroneFallbacksInOrder) {
  g::MeasuredSetting s; s.per_keyframe = true;
  g::MeasuredGround m(s);
  auto flat = [](double, double) { return 0.0; };
  Eigen::Matrix4d T;
  const Points first = scan({0, 0, 2.0}, flat, 0.0, 3.0, T);        // ground seen within 3 m of x = 0 only
  m.add(0.0, T, first);
  g::MeasuredResult r = m.measure(0.0, T, 2.0);
  ASSERT_EQ(r.source, g::Source::kMeasured) << r.why;
  // nothing seen now, 1 m higher over the same place: the earlier cells -> grid
  Points none(0, 3);
  T(2, 3) = 3.0;m.add(1.0, T, none);
  r = m.measure(1.0, T, NAN);
  ASSERT_EQ(r.source, g::Source::kGrid) << r.why;
  EXPECT_NEAR(r.height_m, 3.0, 0.03);
  // 9.5 m on (old cells on one side only: the gate fails), 0.5 m lower: the last height carried by odometry
  T(0, 3) = 9.5;T(2, 3) = 2.5;m.add(2.0, T, none);
  r = m.measure(2.0, T, NAN);
  ASSERT_EQ(r.source, g::Source::kCarried) << r.why;
  EXPECT_NEAR(r.height_m, 2.5, 0.03);
  EXPECT_FALSE(r.why.empty());
  // more than 10 m from the last measurement: the caller's fallback (level_scan)
  T(0, 3) = 21.0;m.add(3.0, T, none);
  r = m.measure(3.0, T, NAN);
  EXPECT_FALSE(r.has_height);
  EXPECT_EQ(r.source, g::Source::kFallback);
}

TEST(MeasuredGround, PercentileIsNumpyLinear) {
  std::vector<double> v{4, 1, 3, 2};
  EXPECT_DOUBLE_EQ(g::percentile(v, 10), 1.3);
  EXPECT_DOUBLE_EQ(g::percentile(v, 50), 2.5);
}
