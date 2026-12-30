// mgg_planner_common/projection_ray.h: Rrg::projectSample's side rays (start 0.5 m above the sample) must project
// the sample to the ground + max_ground_height, as the central ray does.
#include <gtest/gtest.h>

#include <cmath>

#include "mgg_planner_common/projection_ray.h"

namespace {
constexpr double kMaxGroundHeight = 0.6;  // mggplanner_config.yaml
// MGGPlanner's projectSample ray offsets (x, z): the central ray and the four side rays.
constexpr double kSideDz = 0.5;

// What the callers do with the returned distance (e.g. Rrg::expandGraph): sample.z -= distance - max_ground_height.
double projectedZ(double sample_z, double ray_dz, double ground_z) {
  const double d = mgg_ground::groundDistanceFromSample(sample_z + ray_dz, ground_z, ray_dz);
  return sample_z - (d - kMaxGroundHeight);
}
}  // namespace

TEST(ProjectionRay, CentralAndSideRaysLandOnTheSameGround) {
  const double ground = -0.26, sample = 0.49;  // the Scout at the Campus start: LiDAR 0.75 m above the ground
  EXPECT_NEAR(projectedZ(sample, 0.0, ground), ground + kMaxGroundHeight, 1e-9);
  EXPECT_NEAR(projectedZ(sample, kSideDz, ground), ground + kMaxGroundHeight, 1e-9);
}

TEST(ProjectionRay, UpstreamFormulaWasHalfAMetreLow) {
  const double ground = 0.0, sample = 0.75;
  const double upstream_d = std::abs((sample + kSideDz) - ground);  // as upstream returned it
  EXPECT_NEAR(sample - (upstream_d - kMaxGroundHeight), ground + kMaxGroundHeight - kSideDz, 1e-9);
  EXPECT_NEAR(projectedZ(sample, kSideDz, ground) - (sample - (upstream_d - kMaxGroundHeight)), kSideDz, 1e-9);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
