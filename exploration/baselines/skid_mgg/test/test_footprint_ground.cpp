// MGGPlanner.patch: PlanningParams/footprint_ground_radius (mgg_planner_common/footprint_ground.h). Where every
// projection ray ends in unknown space, a point near a place the robot stood on gets that place's ground height.
#include <cmath>

#include <gtest/gtest.h>

#include <mgg_planner_common/footprint_ground.h>

using mgg_ground::FootprintGround;

TEST(FootprintGround, OffByDefault) {
  FootprintGround g;  // radius 0 = upstream
  g.add(0.0, 0.0, -0.75);
  double z = 99.0;
  EXPECT_FALSE(g.enabled());
  EXPECT_FALSE(g.groundAt(0.0, 0.0, z));
  EXPECT_EQ(z, 99.0);
  EXPECT_EQ(g.size(), 0u);
}

TEST(FootprintGround, WithinRadiusOfAPlaceOnly) {
  FootprintGround g(1.5);
  g.add(0.0, 0.0, -0.75);  // odometry z 0 at robot_height 0.75
  double z = 0.0;
  ASSERT_TRUE(g.groundAt(0.0, 0.0, z));
  EXPECT_DOUBLE_EQ(z, -0.75);
  EXPECT_TRUE(g.groundAt(1.0, -1.0, z));   // 1.41 m
  EXPECT_FALSE(g.groundAt(1.2, 1.2, z));   // 1.70 m: measured ground is needed there (LiDAR sees it)
  EXPECT_FALSE(g.groundAt(-30.0, 4.0, z));
}

TEST(FootprintGround, NearestPlaceAcrossCells) {
  FootprintGround g(1.5);
  g.add(0.0, 0.0, -0.75);
  g.add(2.9, 0.0, -0.25);  // the robot drove up a slope
  double z = 0.0;
  ASSERT_TRUE(g.groundAt(1.2, 0.0, z));
  EXPECT_DOUBLE_EQ(z, -0.75);
  ASSERT_TRUE(g.groundAt(1.6, 0.0, z));
  EXPECT_DOUBLE_EQ(z, -0.25);
  ASSERT_TRUE(g.groundAt(-1.4, -0.1, z));  // negative coordinates, neighbouring cell
  EXPECT_DOUBLE_EQ(z, -0.75);
}

TEST(FootprintGround, CloseRepeatsAreNotStored) {
  FootprintGround g(1.5, 0.25);
  for (int i = 0; i < 100; ++i) g.add(0.001 * i, 0.0, -0.75);  // standing still, odometry noise
  EXPECT_EQ(g.size(), 1u);
  g.add(1.0, 0.0, -0.75);
  EXPECT_EQ(g.size(), 2u);
}

// PlanningParams/footprint_ground_start_m: the Scout's body, 2 m
FootprintGround atStart() {
  FootprintGround g(1.5);
  g.onlyAtStart(2.0, 0.925, 0.70);
  return g;
}

TEST(FootprintGroundAtStart, TheRadiusEndsAfterTheFirstMetres) {
  FootprintGround g = atStart();
  double z = 0.0;
  for (int i = 0; i <= 19; ++i) g.add(0.1 * i + 1e-9 * i, 0.0, -0.75);
  EXPECT_NEAR(g.driven(), 1.9, 1e-6);
  EXPECT_TRUE(g.filling());
  EXPECT_TRUE(g.groundAt(1.9, 1.4, z));    // beside the robot, never seen: as before
  g.add(2.01, 0.0, -0.75);
  EXPECT_FALSE(g.filling());
  EXPECT_FALSE(g.groundAt(1.9, 1.4, z));
  EXPECT_FALSE(g.groundAt(2.01, 0.40, z));  // 5 cm beside the body
  EXPECT_FALSE(g.groundAt(2.55, 0.0, z));   // 8 cm ahead of it
  ASSERT_TRUE(g.groundAt(2.4, 0.3, z));     // under it
  EXPECT_DOUBLE_EQ(z, -0.75);
  EXPECT_TRUE(g.groundAt(0.0, 0.0, z));     // where it stood at the start
}

TEST(FootprintGroundAtStart, ATurnedBodyCoversItsOwnOutline) {
  FootprintGround g = atStart();
  double z = 0.0;
  for (int i = 0; i <= 30; ++i) g.add(0.1 * i, 0.0, -0.75);
  EXPECT_FALSE(g.groundAt(3.0, 0.42, z));
  g.add(3.0, 0.0, -0.5, M_PI / 2);          // turned on the spot: now its length lies across
  ASSERT_TRUE(g.groundAt(3.0, 0.42, z));
  EXPECT_DOUBLE_EQ(z, -0.5);
}

TEST(FootprintGroundAtStart, StandingNoiseIsNoWay) {
  FootprintGround g = atStart();
  for (int i = 0; i < 2000; ++i) g.add(i % 2 ? 0.04 : -0.04, 0.0, -0.75);
  EXPECT_LT(g.driven(), 0.2);
  EXPECT_TRUE(g.filling());
}

TEST(FootprintGroundAtStart, AJumpIsNoWayAndForgetsThePlaces) {
  FootprintGround g = atStart();
  double z = 0.0;
  for (int i = 0; i <= 10; ++i) g.add(0.1 * i, 0.0, -0.75);
  const double before = g.driven();
  g.add(8.0, 3.0, -0.75);
  EXPECT_DOUBLE_EQ(g.driven(), before);
  EXPECT_FALSE(g.groundAt(0.5, 0.0, z));
  EXPECT_TRUE(g.groundAt(8.0, 3.0, z));
}

TEST(FootprintGroundAtStart, OffIsTheRadiusAllRunLong) {
  FootprintGround before(1.5), off(1.5);
  off.onlyAtStart(0.0, 0.925, 0.70);
  for (int i = 0; i <= 100; ++i) {
    before.add(0.1 * i, 0.0, -0.75);
    off.add(0.1 * i, 0.0, -0.75, 0.3);
  }
  EXPECT_TRUE(off.filling());
  EXPECT_EQ(off.size(), before.size());
  for (double x = -2.0; x < 12.0; x += 0.13) {
    for (double y = -2.0; y < 2.0; y += 0.13) {
      double a = 9.0, b = 9.0;
      EXPECT_EQ(before.groundAt(x, y, a), off.groundAt(x, y, b));
      EXPECT_EQ(a, b);
    }
  }
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
