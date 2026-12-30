// MGGPlanner.patch: placing a teammate's vertices with its SE(3) transform (mgg_planner_common/teammate_frames.h).
#include <gtest/gtest.h>

#include <cmath>

#include <mgg_planner_common/teammate_frames.h>

namespace {

Eigen::Isometry3d make(double yaw, double pitch, const Eigen::Vector3d& t) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY())).toRotationMatrix();
  T.translation() = t;
  return T;
}

}  // namespace

TEST(TeammateFrames, RobotIdFromFrame) {
  EXPECT_EQ(mgg_frames::robotIdFromFrame("robot2/map"), 2);
  EXPECT_EQ(mgg_frames::robotIdFromFrame("/robot3/map"), 3);
  EXPECT_EQ(mgg_frames::robotIdFromFrame("robot12"), 12);
  EXPECT_EQ(mgg_frames::robotIdFromFrame("7"), 7);
  EXPECT_EQ(mgg_frames::robotIdFromFrame("world"), -1);
  EXPECT_EQ(mgg_frames::robotIdFromFrame("robot/map"), -1);
  EXPECT_EQ(mgg_frames::robotIdFromFrame(""), -1);
}

TEST(TeammateFrames, IdentityKeepsState) {
  const Eigen::Vector4d s(1.0, -2.0, 0.5, 0.3);
  const Eigen::Vector4d r = mgg_frames::transformState(Eigen::Isometry3d::Identity(), s);
  EXPECT_NEAR((r - s).norm(), 0.0, 1e-12);
}

TEST(TeammateFrames, PlanarTransform) {
  // teammate frame rotated by 90 deg and shifted (10, 5, 1): its point (1, 0, 0) is at (10, 6, 1) here
  const Eigen::Isometry3d T = make(M_PI / 2, 0.0, Eigen::Vector3d(10.0, 5.0, 1.0));
  const Eigen::Vector4d r = mgg_frames::transformState(T, Eigen::Vector4d(1.0, 0.0, 0.0, 0.2));
  EXPECT_NEAR(r[0], 10.0, 1e-9);
  EXPECT_NEAR(r[1], 6.0, 1e-9);
  EXPECT_NEAR(r[2], 1.0, 1e-9);
  EXPECT_NEAR(r[3], 0.2 + M_PI / 2, 1e-9);
}

TEST(TeammateFrames, FullSE3MovesZ) {
  // a pitched frame moves the height of a vertex too (upstream offsets only added x and y)
  const Eigen::Isometry3d T = make(0.0, -0.1, Eigen::Vector3d(0.0, 0.0, 0.0));
  const Eigen::Vector4d r = mgg_frames::transformState(T, Eigen::Vector4d(10.0, 0.0, 0.0, 0.0));
  EXPECT_NEAR(r[0], 10.0 * std::cos(0.1), 1e-9);
  EXPECT_NEAR(r[2], 10.0 * std::sin(0.1), 1e-9);
  EXPECT_NEAR(r[3], 0.0, 1e-9);
}

TEST(TeammateFrames, YawWrapsAndMatchesComposition) {
  const Eigen::Isometry3d T = make(3.0, 0.0, Eigen::Vector3d(1.0, 2.0, 3.0));
  const Eigen::Vector4d r = mgg_frames::transformState(T, Eigen::Vector4d(0.0, 0.0, 0.0, 3.0));
  EXPECT_LE(std::abs(r[3]), M_PI + 1e-12);
  EXPECT_NEAR(std::cos(r[3]), std::cos(6.0), 1e-9);
  EXPECT_NEAR(std::sin(r[3]), std::sin(6.0), 1e-9);
}

TEST(TeammateFrames, ChangedThresholds) {
  const Eigen::Isometry3d a = make(0.5, 0.0, Eigen::Vector3d(1.0, 1.0, 0.0));
  EXPECT_FALSE(mgg_frames::changed(a, a, 0.05, 0.5));
  EXPECT_FALSE(mgg_frames::changed(a, make(0.5, 0.0, Eigen::Vector3d(1.04, 1.0, 0.0)), 0.05, 0.5));
  EXPECT_TRUE(mgg_frames::changed(a, make(0.5, 0.0, Eigen::Vector3d(1.06, 1.0, 0.0)), 0.05, 0.5));
  EXPECT_FALSE(mgg_frames::changed(a, make(0.5 + 0.4 * M_PI / 180, 0.0, Eigen::Vector3d(1.0, 1.0, 0.0)), 0.05, 0.5));
  EXPECT_TRUE(mgg_frames::changed(a, make(0.5 + 0.6 * M_PI / 180, 0.0, Eigen::Vector3d(1.0, 1.0, 0.0)), 0.05, 0.5));
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
