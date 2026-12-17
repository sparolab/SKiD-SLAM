// robot_graph_noise: the Betweens of the robot-frame graph. constant (default) gives every Between variance 1 on all
// six components and adds every estimate so far; marginal adds the latest estimate per pair and source with its
// covariance (own fit: the marginal of the expression-graph fit; received: the covariance sent with it).
#include <gtest/gtest.h>

#include <cmath>

#include "pair_runner.hpp"

namespace {

using skid_slam::MapFusion;
using skid_slam::Pose6D;

Eigen::Isometry3f pose(float x, float y, float yaw)
{
    Eigen::Isometry3f T = Eigen::Isometry3f::Identity();
    T.linear() = Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    T.translation() = Eigen::Vector3f(x, y, 0);
    return T;
}

// GT robot frames in jackal0's frame: three robots 40-57 m apart
const Eigen::Isometry3f F1 = pose(40, 0, 0.4f), F2 = pose(0, 40, -0.7f);

struct Result
{
    std::map<int, Pose6D> frames;  // the last robot-frame graph (in jackal0's frame)
    MapFusion::Covariance6 reported;
    bool has_reported = false;
};

// jackal2 (this robot) registers 12 of its keyframes against jackal0's and 4 against jackal1's (exact rotations,
// +-0.2 m translation scatter, sigmas 0.01 rad / 0.3 m), then receives jackal1's estimate of its frame in jackal0's
// `repeats` times (0.28 m off across the line from jackal1 to jackal2, exact rotation, as a fit of a few loops).
Result run(const std::string& noise, int repeats, const std::string& dir)
{
    auto cfg = synthetic::baseConfig("jackal2", synthetic::tempDir(dir));
    cfg.matching = "symmetric";
    cfg.robot_graph_noise = noise;
    synthetic::Transcript t;
    Result r;
    auto cb = synthetic::recordInto(t);
    cb.frame_graph = [&r](const MapFusion::FrameGraph& g) { r.frames = g.frames; };
    MapFusion fusion(cfg, cb);
    auto loop = [&](const std::string& other, const Eigen::Isometry3f& F_other, int k) {
        Eigen::Isometry3f X2 = pose(2.0f * k, 1.0f + 0.5f * (k % 3), 0.1f * k);  // own keyframe, own frame
        const Eigen::Isometry3f T_other_2 = F_other.inverse() * F2;
        Eigen::Isometry3f Xo = T_other_2 * X2;  // the other's keyframe near it
        Xo.translation() += Eigen::Vector3f(0.4f, -0.3f, 0);
        Eigen::Isometry3f rel = Xo.inverse() * T_other_2 * X2;
        rel.translation() += Eigen::Vector3f(0.2f * std::sin(1.3f * k + 0.5f), 0.2f * std::cos(2.1f * k),
                                             0.05f * std::sin(float(k)));
        MapFusion::InterRobotLoop l;
        l.other = other;
        l.own_index = k;
        l.other_index = 100 + k;
        l.own_pose = synthetic::toPose6D(X2, k);
        l.other_pose = synthetic::toPose6D(Xo, 100 + k);
        l.T_otherkf_ownkf = synthetic::toPose6D(rel, 0);
        l.noise_variance = 0.01f;
        l.rot_sigma_rad = 0.01;
        l.trans_sigma_m = 0.3;
        return fusion.addInterRobotLoop(l);
    };
    MapFusion::LoopVerdict v;
    for (int k = 0; k < 12; ++k)
        v = loop("jackal0", Eigen::Isometry3f::Identity(), k);
    EXPECT_EQ(v.accepted.size(), 12u);
    for (int k = 0; k < 4; ++k)
        v = loop("jackal1", F1, 20 + k);
    EXPECT_EQ(v.accepted.size(), 4u);
    Eigen::Isometry3f F1_est = F1;
    F1_est.translation() += Eigen::Vector3f(0.2f, 0.2f, 0);  // across the 57 m from jackal1 to jackal2
    MapFusion::Covariance6 c = MapFusion::Covariance6::Zero();
    c.diagonal() << 3e-6, 3e-6, 3e-6, 0.03, 0.03, 0.03;  // ~0.1 deg, ~0.17 m: a fit of a few loops
    for (int i = 0; i < repeats; ++i)
        fusion.addRobotTransform("jackal1", "jackal0", synthetic::toPose6D(F1_est, 0), c);
    r.has_reported = fusion.reportedCovariance("jackal1", r.reported);
    return r;
}

double yawError(const Pose6D& p, const Eigen::Isometry3f& T)
{
    float x, y, z, roll, pitch, yaw;
    synthetic::toXYZRPY(T, x, y, z, roll, pitch, yaw);
    return std::abs(std::remainder(double(p.yaw) - yaw, 2 * M_PI));
}

Eigen::Isometry3f toIsometry(const Pose6D& p)
{
    Eigen::Isometry3f T = Eigen::Isometry3f::Identity();
    T.linear() = (Eigen::AngleAxisf(p.yaw, Eigen::Vector3f::UnitZ()) * Eigen::AngleAxisf(p.pitch, Eigen::Vector3f::UnitY())
                  * Eigen::AngleAxisf(p.roll, Eigen::Vector3f::UnitX())).toRotationMatrix();
    T.translation() = Eigen::Vector3f(p.x, p.y, p.z);
    return T;
}

double xyError(const Pose6D& p, const Eigen::Isometry3f& T)
{
    return std::hypot(p.x - T.translation().x(), p.y - T.translation().y());
}

}  // namespace

TEST(RobotGraphNoise, ParseAndDefault)
{
    EXPECT_EQ(skid_slam::MapFusionConfig().robot_graph_noise, "constant");
    auto cfg = synthetic::baseConfig("jackal1", synthetic::tempDir("graph_noise_parse"));
    cfg.robot_graph_noise = "sigma";
    synthetic::Transcript t;
    EXPECT_THROW(MapFusion(cfg, synthetic::recordInto(t)), std::invalid_argument);
}

TEST(RobotGraphNoise, MarginalRemovesRadVsMetreAndRefitCountBias)
{
    const Result c1 = run("constant", 1, "graph_noise_c1"), c10 = run("constant", 10, "graph_noise_c10");
    const Result m1 = run("marginal", 1, "graph_noise_m1"), m10 = run("marginal", 10, "graph_noise_m10");
    for (const Result* r : {&c1, &c10, &m1, &m10}) {
        ASSERT_EQ(r->frames.count(1), 1u);
        ASSERT_EQ(r->frames.count(2), 1u);
    }
    const double yaw_c = std::max(yawError(c1.frames.at(1), F1), yawError(c1.frames.at(2), F2));
    const double yaw_m = std::max(yawError(m1.frames.at(1), F1), yawError(m1.frames.at(2), F2));
    const double xy_c = std::max(xyError(c1.frames.at(1), F1), xyError(c1.frames.at(2), F2));
    const double xy_m = std::max(xyError(m1.frames.at(1), F1), xyError(m1.frames.at(2), F2));
    RecordProperty("yaw_constant_deg", std::to_string(yaw_c * 180 / M_PI));
    RecordProperty("yaw_marginal_deg", std::to_string(yaw_m * 180 / M_PI));
    RecordProperty("xy_constant_m", std::to_string(xy_c));
    RecordProperty("xy_marginal_m", std::to_string(xy_m));
    std::printf("frames, max over robots 1 and 2: constant yaw %.3f deg xy %.3f m; marginal yaw %.3f deg xy %.3f m\n",
                yaw_c * 180 / M_PI, xy_c, yaw_m * 180 / M_PI, xy_m);

    // rad vs m: with variance 1 everywhere the 0.3 m cycle inconsistency is taken up by rotating the frames
    EXPECT_GT(yaw_c, 2 * yaw_m) << "constant does not show the rotation bias here";
    EXPECT_LT(yaw_m, 0.2 * M_PI / 180);

    // re-fit count: the received estimate repeated 10 times weighs 10 times in constant, once in marginal
    const double shift_c = std::max(xyError(c10.frames.at(1), toIsometry(c1.frames.at(1))),
                                    xyError(c10.frames.at(2), toIsometry(c1.frames.at(2))));
    const double shift_m = std::max(xyError(m10.frames.at(1), toIsometry(m1.frames.at(1))),
                                    xyError(m10.frames.at(2), toIsometry(m1.frames.at(2))));
    std::printf("received estimate x10 instead of x1 moves the frames: constant %.4f m, marginal %.6f m\n", shift_c,
                shift_m);
    EXPECT_GT(shift_c, 0.02) << "constant does not show the re-fit count bias here";
    EXPECT_LT(shift_m, 1e-4);

    // the shared estimate carries the covariance of the own fit in marginal only
    EXPECT_FALSE(c1.has_reported);
    ASSERT_TRUE(m1.has_reported);
    EXPECT_GT(m1.reported(0, 0), 0);
    EXPECT_LT(std::sqrt(m1.reported(5, 5)), 0.3);  // 4 loops of 0.3 m: tighter than one loop
}
