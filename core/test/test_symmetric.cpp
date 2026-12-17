// matching: symmetric. Robot 0 matches too, and frame transforms are oriented whichever robot number is larger.
#include <gtest/gtest.h>

#include "pair_runner.hpp"

namespace {

void expectPose(const skid_slam::Pose6D& p, const Eigen::Isometry3f& T, float tol_t, float tol_r)
{
    float x, y, z, roll, pitch, yaw;
    synthetic::toXYZRPY(T, x, y, z, roll, pitch, yaw);
    EXPECT_NEAR(p.x, x, tol_t);
    EXPECT_NEAR(p.y, y, tol_t);
    EXPECT_NEAR(p.z, z, tol_t);
    EXPECT_NEAR(p.yaw, yaw, tol_r);
}

skid_slam::MapFusionConfig symmetricConfig(const std::string& robot, const std::string& dir)
{
    auto cfg = synthetic::baseConfig(robot, synthetic::tempDir(dir));
    cfg.matching = "symmetric";
    return cfg;
}

}  // namespace

TEST(Matching, ParseAndSendPolicy)
{
    using skid_slam::MatchingPolicy;
    EXPECT_EQ(skid_slam::parseMatchingPolicy("asymmetric"), MatchingPolicy::Asymmetric);
    EXPECT_EQ(skid_slam::parseMatchingPolicy("symmetric"), MatchingPolicy::Symmetric);
    EXPECT_THROW(skid_slam::parseMatchingPolicy("both"), std::invalid_argument);

    // asymmetric = the ROS nodes' rule before: send only to higher-numbered peers
    EXPECT_TRUE(skid_slam::sendsKeyframesTo(MatchingPolicy::Asymmetric, "jackal0", "jackal1"));
    EXPECT_FALSE(skid_slam::sendsKeyframesTo(MatchingPolicy::Asymmetric, "jackal1", "jackal0"));
    EXPECT_FALSE(skid_slam::sendsKeyframesTo(MatchingPolicy::Asymmetric, "jackal2", "jackal2"));
    EXPECT_TRUE(skid_slam::sendsKeyframesTo(MatchingPolicy::Symmetric, "jackal1", "jackal0"));
    EXPECT_TRUE(skid_slam::sendsKeyframesTo(MatchingPolicy::Symmetric, "jackal0", "jackal1"));
    EXPECT_FALSE(skid_slam::sendsKeyframesTo(MatchingPolicy::Symmetric, "jackal0", "jackal0"));

    synthetic::Transcript t;
    skid_slam::MapFusion def(synthetic::baseConfig("jackal1", synthetic::tempDir("policy")), synthetic::recordInto(t));
    EXPECT_EQ(def.matchingPolicy(), MatchingPolicy::Asymmetric);  // the default
    EXPECT_FALSE(def.sendsKeyframesTo("jackal0"));
    EXPECT_TRUE(def.sendsKeyframesTo("jackal2"));
}

TEST(Matching, SymmetricRobot0EstimatesRobot1)
{
    synthetic::Pair pair;
    synthetic::Transcript t;
    skid_slam::MapFusion fusion(symmetricConfig("jackal0", "sym0"), synthetic::recordInto(t));
    synthetic::run(pair, fusion, 0, [](int other) { return other == 1; });
    ASSERT_GT(t.verified, 1);
    ASSERT_GT(t.robot_transforms, 0);
    EXPECT_EQ(t.last_robot_name, "jackal1");
    // robot 0 holds robot 0's frame in robot 1's frame: T_o1_o0 = T_w_o1^-1
    expectPose(t.last_robot, pair.T_w_o1.inverse(), 0.2f, 0.02f);
    EXPECT_EQ(t.map_transforms, 0);  // robot 0 anchors the map
}

TEST(Matching, SymmetricRobot1SameAsAsymmetric)
{
    synthetic::Pair pair;
    synthetic::Transcript t;
    skid_slam::MapFusion fusion(symmetricConfig("jackal1", "sym1"), synthetic::recordInto(t));
    synthetic::run(pair, fusion, 1, [](int other) { return other == 0; });
    ASSERT_TRUE(t.has_map);
    expectPose(t.last_map, pair.T_w_o1, 0.2f, 0.02f);
}

TEST(Matching, SymmetricOrientsTransformFromLowerRobot)
{
    // Robot 0 shares its estimate (robot 0's frame in robot 1's) with robot 1, which has no loop of its own.
    synthetic::Pair pair;
    synthetic::Transcript t;
    skid_slam::MapFusion fusion(symmetricConfig("jackal1", "orient"), synthetic::recordInto(t));
    fusion.addRobotTransform("jackal0", "jackal1", synthetic::toPose6D(pair.T_w_o1.inverse(), 0));
    ASSERT_TRUE(t.has_map);
    expectPose(t.last_map, pair.T_w_o1, 1e-3f, 1e-4f);
}
