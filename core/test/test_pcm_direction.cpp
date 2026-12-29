// PCM's direction. The loop queue holds the pose of the target keyframe in the frame of this robot's keyframe; loops
// of MapFusion's own search (processKeyframe) have this robot's keyframe as id_1.
// Robot 1's sensor is turned by 90 deg against robot 0's: with nearly equal keyframe poses a loop
// and its inverse are nearly the same, and a wrong direction stays hidden.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

#include "pair_runner.hpp"

namespace {

struct TurnedPair : synthetic::Pair
{
    static Eigen::Isometry3f quarter()
    {
        Eigen::Isometry3f T = Eigen::Isometry3f::Identity();
        T.linear() = Eigen::AngleAxisf(float(M_PI) / 2, Eigen::Vector3f::UnitZ()).toRotationMatrix();
        return T;
    }
    Eigen::Isometry3f turnedWorldPose(int robot, int k) const
    {
        return robot == 0 ? worldPose(0, k) : worldPose(1, k) * quarter();
    }
    Eigen::Isometry3f turnedOdomPose(int robot, int k) const
    {
        return robot == 0 ? turnedWorldPose(0, k) : T_w_o1.inverse() * turnedWorldPose(1, k);
    }
};

struct Drive
{
    TurnedPair pair;
    synthetic::Transcript t;
    int kept = -1, total = -1;  // PCM's last result
    int right = 0, wrong = 0;   // verified loops with a right / a wrong odometry pose
    std::vector<skid_slam::LoopConstraint> local, global;   // constraints for the back ends of jackal1 / of its peers

    skid_slam::MapFusion::Callbacks callbacks()
    {
        auto cb = synthetic::recordInto(t);
        const auto record = cb.log;
        cb.log = [this, record](bool debug, const std::string& s) {
            const auto p = s.find("PCM: ");
            int a, b;
            if (p != std::string::npos && std::sscanf(s.c_str() + p, "PCM: %d / %d loops", &a, &b) == 2) {
                kept = a;
                total = b;
            }
            record(debug, s);
        };
        cb.local_loop = [this](const skid_slam::LoopConstraint& c) { local.push_back(c); };
        cb.global_loop = [this](const skid_slam::LoopConstraint& c) { global.push_back(c); };
        return cb;
    }

    // One keyframe of `robot`; `off`: error of its odometry position (the scan is taken at the true place)
    void feed(skid_slam::MapFusion& fusion, int robot, int k, const Eigen::Vector3f& off = Eigen::Vector3f::Zero())
    {
        const auto cloud = synthetic::scan(pair.world_points, pair.turnedWorldPose(robot, k));
        Eigen::Isometry3f T = pair.turnedOdomPose(robot, k);
        T.translation() += off;
        auto kf = fusion.makeKeyframe(*cloud, cloud, synthetic::toPose6D(T, k), k);
        kf.robotname = robot == 0 ? "jackal0" : "jackal1";
        const int before = t.verified;
        fusion.processKeyframe(kf);
        (off.norm() > 0 ? wrong : right) += t.verified - before;
    }

    // jackal1's fusion: first all keyframes of one robot, then the other robot's, which find all the loops
    void drive(skid_slam::MapFusion& fusion, int first)
    {
        for (int k = 0; k < pair.keyframes; ++k)
            feed(fusion, first, k);
        ASSERT_EQ(t.verified, 0);
        for (int k = 0; k < pair.keyframes; ++k)
            feed(fusion, 1 - first, k,
                 k == 9 ? Eigen::Vector3f(12, 0, 0) : k == 18 ? Eigen::Vector3f(0, -15, 0) : Eigen::Vector3f::Zero());
    }

    void expectAllRightLoopsKept() const
    {
        ASSERT_GE(right, 10);
        ASSERT_GE(wrong, 2);
        EXPECT_EQ(total, right + wrong);
        EXPECT_EQ(kept, right) << "of " << right << " right and " << wrong << " wrong loops";
    }
    void expectTransform() const
    {
        ASSERT_TRUE(t.has_map);
        float x, y, z, roll, pitch, yaw;
        synthetic::toXYZRPY(pair.T_w_o1, x, y, z, roll, pitch, yaw);
        EXPECT_NEAR(t.last_map.x, x, 0.2f);
        EXPECT_NEAR(t.last_map.y, y, 0.2f);
        EXPECT_NEAR(t.last_map.yaw, yaw, 0.02f);
    }

    // Every constraint names the robot whose keyframes it holds and has their true relative pose
    int wrongConstraints() const
    {
        int n = 0;
        for (const auto* list : {&local, &global})
            for (const auto& c : *list) {
                const int robot = list == &local ? 1 : 0;
                EXPECT_EQ(c.robot, robot == 1 ? "jackal1" : "jackal0");
                const Eigen::Isometry3f T = pair.turnedOdomPose(robot, c.index_from).inverse() * pair.turnedOdomPose(robot, c.index_to);
                float x, y, z, roll, pitch, yaw;
                synthetic::toXYZRPY(T, x, y, z, roll, pitch, yaw);
                n += std::hypot(c.relative.x - x, c.relative.y - y) > 0.3f || std::abs(std::remainder(c.relative.yaw - yaw, 2 * M_PI)) > 0.03;
            }
        return n;
    }
};

}  // namespace

TEST(PcmDirection, OwnKeyframeFindsTheOther)
{
    Drive r;
    skid_slam::MapFusion fusion(synthetic::baseConfig("jackal1", synthetic::tempDir("pcmdir_own")), r.callbacks());
    r.drive(fusion, 0);
    r.expectAllRightLoopsKept();
    r.expectTransform();
}

TEST(PcmDirection, OtherKeyframeFindsTheOwn)
{
    Drive r;
    skid_slam::MapFusion fusion(synthetic::baseConfig("jackal1", synthetic::tempDir("pcmdir_other")), r.callbacks());
    r.drive(fusion, 1);
    r.expectAllRightLoopsKept();
    r.expectTransform();
}

TEST(PcmDirection, BackEndConstraints)
{
    Drive r;
    skid_slam::MapFusion fusion(synthetic::baseConfig("jackal1", synthetic::tempDir("pcmdir_con1")), r.callbacks());
    for (int k = 0; k < r.pair.keyframes; ++k)
        r.feed(fusion, 0, k);
    for (int k = 0; k < r.pair.keyframes; ++k)
        r.feed(fusion, 1, k);
    EXPECT_GE(r.local.size(), 2u);
    EXPECT_EQ(r.global.size(), r.local.size());
    EXPECT_EQ(r.wrongConstraints(), 0);
}
