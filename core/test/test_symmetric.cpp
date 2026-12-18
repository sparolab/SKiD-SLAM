// matching: symmetric. Robot 0 matches too, and frame transforms are oriented whichever robot number is larger.
#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <map>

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

TEST(Matching, InterRobotLoopsThroughPcm)
{
    // jackal1's keyframes seen from jackal0's (Commerge++ registrations): four right loops and one 10 m off
    Eigen::Isometry3f T_0_1 = Eigen::Isometry3f::Identity();
    T_0_1.linear() = Eigen::AngleAxisf(0.5f, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    T_0_1.translation() = Eigen::Vector3f(7, -3, 0.2f);
    synthetic::Pair pair;
    synthetic::Transcript t;
    skid_slam::MapFusion fusion(symmetricConfig("jackal1", "loops"), synthetic::recordInto(t));
    auto loop = [&](int k, float off) {
        const Eigen::Isometry3f X1 = pair.odomPose(0, k);                          // own keyframe, own frame
        Eigen::Isometry3f X0 = T_0_1 * X1;                                          // other's keyframe near it
        X0.translation() += Eigen::Vector3f(0.5f, -0.3f, 0);
        Eigen::Isometry3f rel = X0.inverse() * T_0_1 * X1;                          // own kf in other's kf frame
        rel.translation() += Eigen::Vector3f(off, 0, 0);
        skid_slam::MapFusion::InterRobotLoop l;
        l.other = "jackal0";
        l.own_index = k;
        l.other_index = 100 + k;
        l.own_pose = synthetic::toPose6D(X1, k);
        l.other_pose = synthetic::toPose6D(X0, 100 + k);
        l.T_otherkf_ownkf = synthetic::toPose6D(rel, 0);
        l.noise_variance = 0.01f;
        return fusion.addInterRobotLoop(l);
    };
    const auto v0 = loop(2, 0);
    EXPECT_EQ(v0.index, 0);
    EXPECT_FALSE(v0.pcm_ran);  // pcm_start_threshold 2
    EXPECT_FALSE(v0.updated);
    EXPECT_EQ(t.robot_transforms, 0);
    loop(8, 0);
    const auto bad = loop(12, 10.0f);
    loop(16, 0);
    const auto v = loop(22, 0);
    ASSERT_TRUE(v.pcm_ran);
    EXPECT_EQ(std::count(v.accepted.begin(), v.accepted.end(), bad.index), 0) << "the 10 m outlier passed PCM";
    EXPECT_EQ(v.accepted.size(), 4u);
    ASSERT_GT(t.robot_transforms, 0);
    EXPECT_EQ(t.last_robot_name, "jackal0");
    expectPose(t.last_robot, T_0_1, 0.01f, 0.001f);  // this robot's frame in jackal0's
    EXPECT_THROW(fusion.addInterRobotLoop(skid_slam::MapFusion::InterRobotLoop{"jackal1"}), std::invalid_argument);

    // a first loop to a third robot (PCM not run yet: no factor for it), then a graph update from a received
    // estimate: the third robot stays out of the graph and the transform to jackal0 is kept (it threw before)
    skid_slam::MapFusion::InterRobotLoop l2;
    l2.other = "jackal2";
    l2.own_index = 30;
    l2.other_index = 5;
    l2.own_pose = synthetic::toPose6D(pair.odomPose(0, 30), 30);
    l2.other_pose = synthetic::toPose6D(Eigen::Isometry3f::Identity(), 5);
    l2.T_otherkf_ownkf = synthetic::toPose6D(Eigen::Isometry3f::Identity(), 0);
    const auto p2 = fusion.addInterRobotLoop(l2);
    EXPECT_FALSE(p2.pcm_ran);
    const int before = t.map_transforms;
    EXPECT_NO_THROW(fusion.addRobotTransform("jackal0", "jackal1", synthetic::toPose6D(T_0_1.inverse(), 0)));
    EXPECT_GT(t.map_transforms, before);
    expectPose(t.last_map, T_0_1, 0.01f, 0.001f);
}

TEST(Matching, CollinearLoopsKeepRotationWithSeparateSigmas)
{
    // five loops along a straight line 30 m from the frame origin, exact rotations, +-0.2 m of translation scatter
    // across the line: with one variance on all six components the fit takes its yaw from the scattered translations;
    // with rotation 0.01 rad / translation 0.3 m it keeps the loops' rotation
    Eigen::Isometry3f T_0_1 = Eigen::Isometry3f::Identity();
    T_0_1.linear() = Eigen::AngleAxisf(0.3f, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    T_0_1.translation() = Eigen::Vector3f(5, -2, 0);
    auto yawError = [&](double rot_sigma, double trans_sigma, const std::string& dir) {
        synthetic::Transcript t;
        skid_slam::MapFusion fusion(symmetricConfig("jackal1", dir), synthetic::recordInto(t));
        size_t accepted = 0;
        for (int k = 0; k < 5; ++k) {
            Eigen::Isometry3f X1 = Eigen::Isometry3f::Identity();
            X1.translation() = Eigen::Vector3f(30.0f + 0.5f * k, 0, 0);
            Eigen::Isometry3f X0 = T_0_1 * X1;
            X0.translation() += Eigen::Vector3f(0.4f, 0.2f, 0);
            Eigen::Isometry3f rel = X0.inverse() * T_0_1 * X1;
            rel.translation() += Eigen::Vector3f(0, (k % 2 ? -0.2f : 0.2f) + (k == 4 ? 0.2f : 0.0f), 0);
            skid_slam::MapFusion::InterRobotLoop l;
            l.other = "jackal0";
            l.own_index = k;
            l.other_index = 100 + k;
            l.own_pose = synthetic::toPose6D(X1, k);
            l.other_pose = synthetic::toPose6D(X0, 100 + k);
            l.T_otherkf_ownkf = synthetic::toPose6D(rel, 0);
            l.noise_variance = 0.01f;
            l.rot_sigma_rad = rot_sigma;
            l.trans_sigma_m = trans_sigma;
            accepted = fusion.addInterRobotLoop(l).accepted.size();
        }
        EXPECT_EQ(accepted, 5u);
        EXPECT_GT(t.robot_transforms, 0);
        return std::abs(std::remainder(t.last_robot.yaw - 0.3, 2 * M_PI));
    };
    const double before = yawError(0, 0, "collinear_before");
    const double sigmas = yawError(0.01, 0.3, "collinear_sigmas");
    EXPECT_GT(before, 0.005) << "the case does not show the effect";
    EXPECT_LT(sigmas, 0.001) << "the rotation of the loops was not kept";
}

TEST(Matching, PcmFilePerInstance)
{
    // two instances with the same robot id and pcm_matrix_dir, alive at once, PCM run in turns: each keeps its own
    // graph file (before: one consistency_matrix_<robot>.clq.mtx for both), and both files go with the instances
    const std::string dir = synthetic::tempDir("pcm_per_instance");
    for (const auto& f : std::filesystem::directory_iterator(dir))
        std::filesystem::remove_all(f.path());  // left by an earlier, killed run
    Eigen::Isometry3f T_0_1 = Eigen::Isometry3f::Identity();
    T_0_1.translation() = Eigen::Vector3f(4, 1, 0);
    synthetic::Pair pair;
    {
        synthetic::Transcript ta, tb;
        skid_slam::MapFusion a(symmetricConfig("jackal1", "pcm_per_instance"), synthetic::recordInto(ta));
        skid_slam::MapFusion b(symmetricConfig("jackal1", "pcm_per_instance"), synthetic::recordInto(tb));
        std::vector<skid_slam::MapFusion::LoopVerdict> va, vb;
        for (int k = 0; k < 6; ++k) {
            const Eigen::Isometry3f X1 = pair.odomPose(0, 3 * k), X0 = T_0_1 * X1;
            skid_slam::MapFusion::InterRobotLoop l;
            l.other = "jackal0";
            l.own_index = 3 * k;
            l.other_index = 3 * k;
            l.own_pose = synthetic::toPose6D(X1, 3 * k);
            l.other_pose = synthetic::toPose6D(X0, 3 * k);
            l.T_otherkf_ownkf = synthetic::toPose6D(Eigen::Isometry3f::Identity(), 0);
            l.noise_variance = 0.01f;
            va.push_back(a.addInterRobotLoop(l));
            if (k == 5) l.T_otherkf_ownkf = synthetic::toPose6D(Eigen::Isometry3f(Eigen::Translation3f(30, 0, 0)), 0);
            vb.push_back(b.addInterRobotLoop(l));
        }
        EXPECT_EQ(va.back().accepted.size(), 6u);
        EXPECT_EQ(vb.back().accepted.size(), 5u);  // b's own outlier, not a's graph
        EXPECT_EQ(std::distance(std::filesystem::directory_iterator(dir), std::filesystem::directory_iterator()), 2);
    }
    EXPECT_EQ(std::distance(std::filesystem::directory_iterator(dir), std::filesystem::directory_iterator()), 0);
}

TEST(Matching, IntraPoseUpdateRefitsFrame)
{
    // SKID_INTRA_LOOP retro-update: jackal1's keyframes were sent with odometry drifting up (+5 cm per keyframe index),
    // the registrations are exact between the true keyframes, so the frame fit is off; once the intra loop closing
    // moves the keyframes back (updateKeyframePoses), the fit is right again.
    Eigen::Isometry3f T_0_1 = Eigen::Isometry3f::Identity();
    T_0_1.linear() = Eigen::AngleAxisf(0.5f, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    T_0_1.translation() = Eigen::Vector3f(7, -3, 0.2f);
    synthetic::Pair pair;
    synthetic::Transcript t;
    skid_slam::MapFusion fusion(symmetricConfig("jackal1", "intra_update"), synthetic::recordInto(t));
    const auto drifted = [&](int k) {
        Eigen::Isometry3f X = pair.odomPose(0, k);
        X.translation().z() += 0.05f * k;
        return X;
    };
    for (int k : {2, 8, 16, 22, 30}) {
        const Eigen::Isometry3f X1 = pair.odomPose(0, k);  // true
        Eigen::Isometry3f X0 = T_0_1 * X1;
        X0.translation() += Eigen::Vector3f(0.5f, -0.3f, 0);
        skid_slam::MapFusion::InterRobotLoop l;
        l.other = "jackal0";
        l.own_index = k;
        l.other_index = 100 + k;
        l.own_pose = synthetic::toPose6D(drifted(k), k);
        l.other_pose = synthetic::toPose6D(X0, 100 + k);
        l.T_otherkf_ownkf = synthetic::toPose6D(X0.inverse() * T_0_1 * X1, 0);
        l.noise_variance = 0.01f;
        fusion.addInterRobotLoop(l);
    }
    ASSERT_GT(t.robot_transforms, 0);
    // the drift (growing along the path) biases the fit: it shows as a tilt and an offset of the frame transform
    const auto off = [&](const skid_slam::Pose6D& p) {
        return std::abs(p.roll) + std::abs(p.pitch)
               + (Eigen::Vector3f(p.x, p.y, p.z) - T_0_1.translation()).norm() / 10.0f;
    };
    EXPECT_GT(off(t.last_robot), 0.02f) << "the drift should bias the fit";
    const int before = t.robot_transforms;
    std::map<int, skid_slam::Pose6D> fixed;
    for (int k : {2, 8, 16, 22, 30}) fixed[k] = synthetic::toPose6D(pair.odomPose(0, k), k);
    fixed[99] = synthetic::toPose6D(Eigen::Isometry3f::Identity(), 99);  // not in any loop: ignored
    const auto redone = fusion.updateKeyframePoses("jackal1", fixed);
    ASSERT_EQ(redone.size(), 1u);
    EXPECT_EQ(redone[0], "jackal0");
    EXPECT_GT(t.robot_transforms, before);
    expectPose(t.last_robot, T_0_1, 0.02f, 0.002f);
    EXPECT_TRUE(fusion.updateKeyframePoses("jackal2", fixed).empty());  // a robot with no keyframes here
}
