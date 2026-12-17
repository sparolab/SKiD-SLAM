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

TEST(Matching, PairwiseEstimatesComposeOverThreeRobots)
{
    // jackal2 estimates its frame in jackal1's (a Commerge++ join); jackal1 shares its frame in jackal0's.
    Eigen::Isometry3f T_1_2 = Eigen::Isometry3f::Identity(), T_0_1 = Eigen::Isometry3f::Identity();
    T_1_2.linear() = Eigen::AngleAxisf(-0.7f, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    T_1_2.translation() = Eigen::Vector3f(10, 4, 0.5f);
    T_0_1.linear() = Eigen::AngleAxisf(0.3f, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    T_0_1.translation() = Eigen::Vector3f(-6, 2, 0);

    synthetic::Transcript t;
    auto callbacks = synthetic::recordInto(t);
    skid_slam::MapFusion::FrameGraph graph;
    callbacks.frame_graph = [&graph](const skid_slam::MapFusion::FrameGraph& g) { graph = g; };
    skid_slam::MapFusion fusion(symmetricConfig("jackal2", "compose"), callbacks);
    fusion.addPairwiseEstimate("jackal1", synthetic::toPose6D(T_1_2, 0));
    EXPECT_FALSE(t.has_map);  // no path to jackal0 yet
    ASSERT_EQ(t.robot_transforms, 1);  // shared with the others
    EXPECT_EQ(t.last_robot_name, "jackal1");
    fusion.addRobotTransform("jackal1", "jackal0", synthetic::toPose6D(T_0_1, 0));
    ASSERT_TRUE(t.has_map);
    expectPose(t.last_map, T_0_1 * T_1_2, 1e-3f, 1e-4f);
    // the frame graph after the optimization: three frames, the own estimate and the received one
    ASSERT_EQ(graph.frames.size(), 3u);
    ASSERT_EQ(graph.edges.size(), 2u);
    EXPECT_TRUE(graph.edges[0].own);
    EXPECT_EQ(graph.edges[0].a, 1);
    EXPECT_EQ(graph.edges[0].b, 2);
    EXPECT_FALSE(graph.edges[1].own);
    expectPose(graph.frames.at(2), T_0_1 * T_1_2, 1e-3f, 1e-4f);

    // the lower-numbered side: jackal0 holds jackal1's frame -> its own (asymmetric needs the higher robot)
    synthetic::Transcript t0;
    skid_slam::MapFusion f0(symmetricConfig("jackal0", "compose0"), synthetic::recordInto(t0));
    EXPECT_NO_THROW(f0.addPairwiseEstimate("jackal1", synthetic::toPose6D(T_0_1.inverse(), 0)));
    EXPECT_THROW(f0.addPairwiseEstimate("jackal0", synthetic::toPose6D(T_0_1, 0)), std::invalid_argument);
    synthetic::Transcript ta;
    skid_slam::MapFusion asym(synthetic::baseConfig("jackal0", synthetic::tempDir("compose_asym")), synthetic::recordInto(ta));
    EXPECT_THROW(asym.addPairwiseEstimate("jackal1", synthetic::toPose6D(T_0_1, 0)), std::invalid_argument);
}
