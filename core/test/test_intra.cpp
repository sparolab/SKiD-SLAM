// Intra-robot loop closing (core/src/intra + solid::backend::LoopCloser): a synthetic scene, a closed square drive
// with odometry drifting in z and yaw; the revisit closes a loop and the end error drops.
#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

#include <solid/backend/loop_closer.hpp>

#include "skid_slam/intra/intra_detector.hpp"

namespace {

using Cloud = solid::backend::LoopCloser::Cloud;

// ground + 4 walls (60 m square) + 40 boxes, as points
std::vector<Eigen::Vector3d> makeWorld()
{
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> u(0, 1);
    std::vector<Eigen::Vector3d> w;
    for (double x = -30; x <= 30; x += 0.4)
        for (double y = -30; y <= 30; y += 0.4)
            w.emplace_back(x, y, 0.0);
    for (double s = -30; s <= 30; s += 0.3)
        for (double z = 0; z <= 6; z += 0.3) {
            w.emplace_back(s, -30, z), w.emplace_back(s, 30, z), w.emplace_back(-30, s, z), w.emplace_back(30, s, z);
        }
    for (int b = 0; b < 40; ++b) {
        const double cx = -27 + 54 * u(rng), cy = -27 + 54 * u(rng), sx = 0.5 + 2.5 * u(rng), sy = 0.5 + 2.5 * u(rng),
                     h = 0.5 + 4 * u(rng);
        if (std::abs(std::abs(cx) - 10) < 3 || std::abs(std::abs(cy) - 10) < 3)
            continue;  // keep the drive (the 20 m square) clear
        for (double a = -sx; a <= sx; a += 0.2)
            for (double z = 0; z <= h; z += 0.2) {
                w.emplace_back(cx + a, cy - sy, z), w.emplace_back(cx + a, cy + sy, z);
            }
        for (double a = -sy; a <= sy; a += 0.2)
            for (double z = 0; z <= h; z += 0.2) {
                w.emplace_back(cx - sx, cy + a, z), w.emplace_back(cx + sx, cy + a, z);
            }
    }
    return w;
}

// the drive: a 20 m square, keyframes every 1 m, sensor 1.5 m above ground, heading along the edge
std::vector<Eigen::Isometry3d> makeTruth()
{
    std::vector<Eigen::Isometry3d> T;
    const Eigen::Vector2d c[5] = {{-10, -10}, {10, -10}, {10, 10}, {-10, 10}, {-10, -10}};
    for (int e = 0; e < 4; ++e)
        for (int k = 0; k < 20; ++k) {
            const Eigen::Vector2d p = c[e] + (c[e + 1] - c[e]) * (k / 20.0);
            Eigen::Isometry3d X = Eigen::Isometry3d::Identity();
            X.translation() = Eigen::Vector3d(p.x(), p.y(), 1.5);
            X.linear() = Eigen::AngleAxisd(M_PI / 2 * e, Eigen::Vector3d::UnitZ()).toRotationMatrix();
            T.push_back(X);
        }
    T.push_back(T.front());  // back at the start
    T.back().translation() += Eigen::Vector3d(0.5, 0.3, 0);
    return T;
}

std::vector<Eigen::Vector3f> scanAt(const std::vector<Eigen::Vector3d>& world, const Eigen::Isometry3d& X)
{
    const Eigen::Isometry3d inv = X.inverse();
    std::vector<Eigen::Vector3f> s;
    for (const auto& p : world)
        if ((p - X.translation()).head<2>().norm() < 25)
            s.push_back((inv * p).cast<float>());
    return s;
}

Cloud toCloud(const std::vector<Eigen::Vector3f>& pts)
{
    Cloud c;
    for (const auto& q : pts) {
        pcl::PointXYZI x;
        x.x = q.x(), x.y = q.y(), x.z = q.z(), x.intensity = 0;
        c.push_back(x);
    }
    return c;
}

// odometry: per step, the true motion with +1 cm z and +0.1 deg yaw
std::vector<Eigen::Isometry3d> drift(const std::vector<Eigen::Isometry3d>& truth)
{
    std::vector<Eigen::Isometry3d> o{truth.front()};
    for (size_t i = 1; i < truth.size(); ++i) {
        Eigen::Isometry3d d = truth[i - 1].inverse() * truth[i];
        Eigen::Isometry3d e = Eigen::Isometry3d::Identity();
        e.translation().z() = 0.01;
        e.linear() = Eigen::AngleAxisd(0.1 * M_PI / 180, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        o.push_back(o.back() * d * e);
    }
    return o;
}

struct Drive
{
    std::vector<Eigen::Vector3d> world = makeWorld();
    std::vector<Eigen::Isometry3d> truth = makeTruth(), odom = drift(truth);
};

double endError(const Eigen::Isometry3d& est, const Eigen::Isometry3d& truth)
{
    return (est.translation() - truth.translation()).norm();
}

}  // namespace

TEST(Intra, LoopCloserRemovesDriftAtRevisit)
{
    Drive d;
    solid::backend::LoopClosingParams lc;
    lc.enable = true;
    solid::backend::LoopCloser closer(lc);
    for (size_t i = 0; i < d.truth.size(); ++i)
        closer.add_keyframe(i, d.odom[i], toCloud(scanAt(d.world, d.truth[i])));
    const size_t q = d.truth.size() - 1;
    const double before = endError(closer.poses()[q], d.truth[q]);
    ASSERT_GT(before, 0.5);  // 0.8 m z + the yaw drift
    const auto r = closer.try_loop(q, 0, 0.0);
    ASSERT_TRUE(r.accepted) << "fitness " << r.fitness;
    const double after = endError(closer.poses()[q], d.truth[q]);
    EXPECT_LT(after, before / 5) << "before " << before << " after " << after;
    // z: 0.8 m of drift; the loop (sigma 0.5 m) against 80 odometry steps (0.1 m each) removes most of it
    EXPECT_LT(std::abs(closer.poses()[q].translation().z() - d.truth[q].translation().z()), 0.25);
}

TEST(Intra, LoopCloserRejectsFarCandidate)
{
    Drive d;
    solid::backend::LoopClosingParams lc;
    lc.enable = true;
    solid::backend::LoopCloser closer(lc);
    for (size_t i = 0; i < d.truth.size(); ++i)
        closer.add_keyframe(i, d.odom[i], toCloud(scanAt(d.world, d.truth[i])));
    // keyframe 40 is the opposite corner (20 m x 20 m away): GICP from identity must not pass
    const auto r = closer.try_loop(d.truth.size() - 1, 40, 0.0);
    EXPECT_FALSE(r.accepted) << "fitness " << r.fitness;
    EXPECT_TRUE(closer.accepted_loops().empty());
}

TEST(Intra, DetectorKeyframeRuleAndExcludeRecent)
{
    Drive d;
    skid_slam::intra::Params p;
    p.base.keyframe_dist = 1.0;
    p.base.exclude_recent = 30;
    p.base.min_score = 0.0;  // every candidate (SOLiD)
    skid_slam::intra::IntraDetector det(p);
    std::vector<skid_slam::intra::Candidate> out;
    // the same pose twice: one keyframe
    EXPECT_TRUE(det.process(0, d.odom[0], scanAt(d.world, d.truth[0]), out));
    EXPECT_FALSE(det.process(0.1, d.odom[0], scanAt(d.world, d.truth[0]), out));
    for (size_t i = 1; i < d.truth.size(); ++i)
        det.process(i, d.odom[i], scanAt(d.world, d.truth[i]), out);
    EXPECT_EQ(det.size(), d.truth.size());
    for (const auto& c : out)
        EXPECT_GE(c.query_id, c.match_id + 30) << "a candidate younger than exclude_recent";
}

#ifdef SKID_WITH_INLIER
TEST(Intra, InlierDetectorFindsTheRevisit)
{
    Drive d;
    skid_slam::intra::Params p;
    p.descriptor = "inlier";
    p.base.exclude_recent = 30;
    p.base.max_candidates = 3;
    p.inlier.min_score = 0.0;
    skid_slam::intra::IntraDetector det(p);
    std::vector<skid_slam::intra::Candidate> out;
    for (size_t i = 0; i < d.truth.size(); ++i)
        det.process(i, d.odom[i], scanAt(d.world, d.truth[i]), out);
    bool revisit = false;
    for (const auto& c : out)
        if (c.query_id == d.truth.size() - 1 && c.match_id <= 2)
            revisit = true;
    EXPECT_TRUE(revisit) << out.size() << " candidates";
}
#endif
