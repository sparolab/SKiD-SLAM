// MGGPlanner.patch: PlanningParams/footprint_ground_radius (mgg_planner_common/footprint_ground.h). Where every
// projection ray ends in unknown space, a point near a place the robot stood on gets that place's ground height.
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

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
