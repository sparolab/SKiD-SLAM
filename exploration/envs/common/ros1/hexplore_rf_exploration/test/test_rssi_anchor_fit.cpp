// Unit test of rssi_anchor_fit.hpp (ROS-free).
#include "hexplore_rf_exploration/rssi_anchor_fit.hpp"

#include <gtest/gtest.h>

using namespace hexplore_rf_exploration::anchor_fit;

namespace {
double Level(double x, double y, double ax, double ay) { return -28.1 - 20. * std::log10(std::hypot(x - ax, y - ay)); }
}  // namespace

TEST(RssiAnchorFit, TooFewSamplesGiveNoEstimate) {
  std::vector<Sample> s;
  for (int i = 0; i < 10; ++i) s.push_back({1. * i, 0., Level(i, 0, 114, 66)});
  EXPECT_FALSE(Fit(s, 0, 0).valid);
}

TEST(RssiAnchorFit, ACorridorWithABendLocatesTheSource) {
  // 35 m east, then 25 m south-east: the far-start corridor, 105-132 m from the source.
  std::vector<Sample> s;
  for (int i = 0; i <= 35; ++i) s.push_back({1. * i, 0., Level(i, 0, 114, 66)});
  for (int i = 1; i <= 25; ++i) s.push_back({35. + .4 * i, -.9 * i, Level(35. + .4 * i, -.9 * i, 114, 66)});
  const Estimate e = Fit(s, 20, -10);
  ASSERT_TRUE(e.valid);
  EXPECT_LT(std::hypot(e.x - 114, e.y - 66), 3.);
  EXPECT_NEAR(e.p0, -28.1, .3);
  EXPECT_LT(e.rms, .05);
  EXPECT_LT(e.spread, 40.);
}

TEST(RssiAnchorFit, AStraightLineLeavesTheMirrorSideOpen) {
  // On a straight line the source and its mirror image fit equally: the spread must say so.
  std::vector<Sample> s;
  for (int i = 0; i <= 60; ++i) s.push_back({1. * i, 0., Level(i, 0, 114, 66)});
  const Estimate e = Fit(s, 30, 0);
  ASSERT_TRUE(e.valid);
  EXPECT_NEAR(std::abs(e.y), 66., 3.);
  EXPECT_GT(e.spread, 100.);
}

TEST(RssiAnchorFit, NoiseWidensTheSpread) {
  std::vector<Sample> clean, noisy;
  for (int i = 0; i <= 35; ++i) clean.push_back({1. * i, 0., Level(i, 0, 114, 66)});
  for (int i = 1; i <= 25; ++i) clean.push_back({35. + .4 * i, -.9 * i, Level(35. + .4 * i, -.9 * i, 114, 66)});
  unsigned state = 7;
  for (auto p : clean) {
    state = state * 1664525u + 1013904223u;
    p.dbm += 1.0 * ((state >> 8) % 2001 / 1000. - 1.);   // +-1 dB
    noisy.push_back(p);
  }
  const Estimate e = Fit(noisy, 20, -10);
  EXPECT_GT(e.spread, Fit(clean, 20, -10).spread);
  EXPECT_LT(std::hypot(e.x - 114, e.y - 66), e.spread + 10.);   // the truth lies inside the stated region
  EXPECT_NEAR(Baseline(clean), std::hypot(45., 22.5), .1);
}
