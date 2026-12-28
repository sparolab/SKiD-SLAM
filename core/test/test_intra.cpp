// Intra-robot loop closing (core/src/intra + solid::backend::LoopCloser): a synthetic scene, a closed square drive
// with odometry drifting in z and yaw; the revisit closes a loop and the end error drops.
#include <gtest/gtest.h>

#include <sys/stat.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <solid/backend/loop_closer.hpp>

#include "skid_slam/intra/intra_detector.hpp"
#include "skid_slam/intra/level_pose_graph.hpp"
#include "skid_slam/intra/loop_check.hpp"
#include "skid_slam/intra/odom_consistency.hpp"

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

// ---- SKID_INTRA_ODOM_CONSISTENCY (core/intra/odom_consistency.hpp, loop_check.hpp) ----
namespace {

using skid_slam::intra::checkOdomTranslation;
using skid_slam::intra::checkOdomYaw;
using skid_slam::intra::OdomConsistencyParams;

const double kDeg = M_PI / 180.0;

Eigen::Isometry3d poseOf(double x, double y, double z, double qx, double qy, double qz, double qw)
{
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = Eigen::Quaterniond(qw, qx, qy, qz).normalized().toRotationMatrix();
    T.translation() = Eigen::Vector3d(x, y, z);
    return T;
}

Eigen::Isometry3d planar(double x, double y, double yaw_deg)
{
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = Eigen::AngleAxisd(yaw_deg * kDeg, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    T.translation() = Eigen::Vector3d(x, y, 0);
    return T;
}

Eigen::Isometry3d loopAt(double x, double y, double z)
{
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = Eigen::Vector3d(x, y, z);
    return T;
}

// One logged candidate: the two keyframes' poses (kfdump, the odometry estimate), the descriptor's yaw and the
// accepted loop's translation (skid_intra/intra_<robot>.jsonl T_match_query_t).
struct Logged
{
    Eigen::Isometry3d query, match;
    double yaw_rad;
    Eigen::Isometry3d loop;
};

// in a recorded run, robot2 (ANYmal, Livox Avia): the two false loops, 677 <-> 510 and 678 <-> 509
const Logged kFalse[2] = {
    {poseOf(97.17788387461961, -3.444130258244344, -0.2858387507577618, 0.03420093700898607, -0.007044297509557093,
            0.7436566065573597, 0.6676492532040282),
     poseOf(96.75491963291212, -11.669492902853296, -0.28988611409032716, -0.0265391641637841, -0.004314038923281262,
            -0.6667923340936396, 0.7447583803003578),
     0.0, loopAt(-0.2782184184, -0.07510802895, -0.009803312831)},
    {poseOf(97.12890571997522, -2.978203791290074, -0.2694014591150635, 0.03970510568212918, -0.002955130425775915,
            0.7409190027015815, 0.6704131585989577),
     poseOf(96.73045878574263, -11.505571510633757, -0.291612508949861, -0.031928274195373516, -0.004622681030974935,
            -0.6707109089399226, 0.7410169314907545),
     0.0, loopAt(-0.1661248058, -0.2070503384, -0.01100154594)}};

// the same run, robot1 (Scout, 360 deg LiDAR): a true revisit driven the other way, 680 <-> 339
const Logged kReverse = {
    poseOf(-43.892159209338494, 44.487484341033586, -0.038385239439035546, -0.02251567477157484, 0.021586373421127986,
           -0.05498458564601591, 0.9979998838744623),
    poseOf(-44.025640385388705, 44.57112903823939, -0.04055413274011105, 0.025780540968802303, 0.017482732090176013,
           0.9874771586089585, -0.1546563254820086),
    2.722713709, loopAt(-0.09806475788, 0.1230849624, 0.006405789405)};

OdomConsistencyParams consistencyOn()
{
    OdomConsistencyParams p;
    p.enable = true;
    return p;
}

}  // namespace

TEST(IntraOdomConsistency, DefaultsAreOffThirtyDegTwoMetres)
{
    const OdomConsistencyParams p;
    EXPECT_FALSE(p.enable);
    EXPECT_DOUBLE_EQ(p.max_yaw_diff_deg, 30.0);
    EXPECT_DOUBLE_EQ(p.max_trans_diff_m, 2.0);
}

// The relative pose is the query keyframe in the match keyframe's frame, the frame of T_match_query (GICP: source =
// the query's submap in the query frame, target = the match's submap in the match frame).
TEST(IntraOdomConsistency, RelativePoseIsQueryInMatchFrame)
{
    const Eigen::Isometry3d match = planar(10, 5, 90), query = planar(10, 8, 120);  // 3 m ahead of the match, +30 deg
    const Eigen::Isometry3d T = skid_slam::intra::odomMatchQuery(query, match);
    EXPECT_NEAR(T.translation().x(), 3.0, 1e-12);
    EXPECT_NEAR(T.translation().y(), 0.0, 1e-12);
    EXPECT_NEAR(skid_slam::intra::yawOf(T), 30 * kDeg, 1e-12);
    // a loop that equals the relative pose differs by nothing
    const auto t = checkOdomTranslation(consistencyOn(), T, query, match);
    EXPECT_NEAR(t.diff_m, 0.0, 1e-12);
    EXPECT_TRUE(t.ok);
}

TEST(IntraOdomConsistency, HvnWslFalseLoopsRejectedByYaw)
{
    const auto p = consistencyOn();
    const double odom_dist[2] = {8.24, 8.54};
    for (int i = 0; i < 2; ++i) {
        const Logged& f = kFalse[i];
        EXPECT_NEAR((f.query.translation() - f.match.translation()).norm(), odom_dist[i], 0.01);  // inside the 10 m radius
        const auto y = checkOdomYaw(p, f.yaw_rad, f.query, f.match);
        EXPECT_FALSE(y.ok) << "pair " << i;
        EXPECT_NEAR(std::abs(y.odom_yaw_rad) / kDeg, 179.9, 0.1);
        EXPECT_NEAR(y.diff_rad / kDeg, 179.9, 0.1);
    }
}

TEST(IntraOdomConsistency, HvnWslFalseLoopsRejectedByTranslationAlone)
{
    const auto p = consistencyOn();
    const double diff[2] = {7.98, 8.41};
    for (int i = 0; i < 2; ++i) {
        const Logged& f = kFalse[i];
        const auto t = checkOdomTranslation(p, f.loop, f.query, f.match);
        EXPECT_FALSE(t.ok) << "pair " << i;
        EXPECT_NEAR(t.diff_m, diff[i], 0.01);
    }
}

TEST(IntraOdomConsistency, ReverseHeadingRevisitIsKept)
{
    const auto p = consistencyOn();
    // logged: Scout drives back through keyframe 339 at 680, descriptor yaw 156 deg, odometry yaw 155.9 deg
    const auto y = checkOdomYaw(p, kReverse.yaw_rad, kReverse.query, kReverse.match);
    EXPECT_TRUE(y.ok);
    EXPECT_NEAR(y.odom_yaw_rad / kDeg, 155.9, 0.1);
    EXPECT_LT(y.diff_rad / kDeg, 1.0);
    const auto t = checkOdomTranslation(p, kReverse.loop, kReverse.query, kReverse.match);
    EXPECT_TRUE(t.ok);
    EXPECT_LT(t.diff_m, 0.01);
    // exactly opposite: descriptor yaw 180 deg, odometry yaw 180 deg, 1 m apart
    const Eigen::Isometry3d match = planar(0, 0, 0), query = planar(1.0, 0.2, 180);
    EXPECT_TRUE(checkOdomYaw(p, M_PI, query, match).ok);
    EXPECT_TRUE(checkOdomYaw(p, 174 * kDeg, query, match).ok);
    EXPECT_TRUE(checkOdomTranslation(p, loopAt(0.9, 0.3, 0), query, match).ok);
    // the same place seen with yaw 0 by the descriptor is not that revisit
    EXPECT_FALSE(checkOdomYaw(p, 0.0, query, match).ok);
}

TEST(IntraOdomConsistency, YawWrapsAndEitherSignCounts)
{
    const auto p = consistencyOn();
    const Eigen::Isometry3d match = planar(0, 0, 0);
    // 179 against -179 is 2 deg, not 358
    EXPECT_NEAR(skid_slam::intra::wrapAngle(179 * kDeg - (-179 * kDeg)) / kDeg, -2.0, 1e-9);
    EXPECT_NEAR(skid_slam::intra::wrapAngle(-179 * kDeg - 179 * kDeg) / kDeg, 2.0, 1e-9);
    // descriptor 175 against odometry -178: 7 deg as given, 3 deg with the other sign (-175); never 353
    auto y = checkOdomYaw(p, 175 * kDeg, planar(0, 0, -178), match);
    EXPECT_TRUE(y.ok);
    EXPECT_NEAR(y.diff_rad / kDeg, 3.0, 1e-9);
    // descriptor -170 against odometry 160: 30 deg as given across the wrap, 10 deg with the other sign
    y = checkOdomYaw(p, -170 * kDeg, planar(0, 0, 160), match);
    EXPECT_NEAR(y.diff_rad / kDeg, 10.0, 1e-9);
    // 179 against -179: the other sign is the same angle
    y = checkOdomYaw(p, 179 * kDeg, planar(0, 0, -179), match);
    EXPECT_TRUE(y.ok);
    EXPECT_NEAR(y.diff_rad / kDeg, 0.0, 1e-9);
    // across the wrap with a descriptor yaw whose sign does not matter (180): 180 against -175 is 5 deg, not 355
    y = checkOdomYaw(p, M_PI, planar(0, 0, -175), match);
    EXPECT_TRUE(y.ok);
    EXPECT_NEAR(y.diff_rad / kDeg, 5.0, 1e-9);
    // absolute headings across the wrap: match at 170, query at -170 = +20 relative
    y = checkOdomYaw(p, 20 * kDeg, planar(0, 0, -170), planar(0, 0, 170));
    EXPECT_NEAR(y.odom_yaw_rad / kDeg, 20.0, 1e-9);
    EXPECT_NEAR(y.diff_rad / kDeg, 0.0, 1e-9);
    // a descriptor yaw beyond +-180 is the same angle
    EXPECT_NEAR(checkOdomYaw(p, 380 * kDeg, planar(0, 0, 20), match).diff_rad / kDeg, 0.0, 1e-9);
    // either sign: the descriptor's sign depends on which scan is the reference (LoopCloser tries both)
    y = checkOdomYaw(p, 132 * kDeg, planar(0, 0, -133), match);
    EXPECT_TRUE(y.ok);
    EXPECT_NEAR(y.diff_rad / kDeg, 1.0, 1e-9);
    EXPECT_TRUE(checkOdomYaw(p, -90 * kDeg, planar(0, 0, 90), match).ok);
    // the limit: 30 deg kept, beyond rejected, in both directions
    EXPECT_TRUE(checkOdomYaw(p, 0.0, planar(0, 0, 29.99), match).ok);
    EXPECT_TRUE(checkOdomYaw(p, 0.0, planar(0, 0, -29.99), match).ok);
    EXPECT_FALSE(checkOdomYaw(p, 0.0, planar(0, 0, 30.01), match).ok);
    EXPECT_FALSE(checkOdomYaw(p, 0.0, planar(0, 0, -30.01), match).ok);
    EXPECT_FALSE(checkOdomYaw(p, 90 * kDeg, planar(0, 0, 0), match).ok);
    // the limits are parameters
    OdomConsistencyParams wide = p;
    wide.max_yaw_diff_deg = 95;
    wide.max_trans_diff_m = 9;
    EXPECT_TRUE(checkOdomYaw(wide, 90 * kDeg, planar(0, 0, 0), match).ok);
    EXPECT_TRUE(checkOdomTranslation(wide, kFalse[0].loop, kFalse[0].query, kFalse[0].match).ok);
    // translation limit: 2.0 m
    EXPECT_TRUE(checkOdomTranslation(p, loopAt(1.99, 0, 0), match, match).ok);
    EXPECT_FALSE(checkOdomTranslation(p, loopAt(2.01, 0, 0), match, match).ok);
}

TEST(IntraOdomConsistency, OffRejectsNothing)
{
    const OdomConsistencyParams off;
    for (const Logged& f : kFalse) {
        const auto y = checkOdomYaw(off, f.yaw_rad, f.query, f.match);
        EXPECT_TRUE(y.ok);
        EXPECT_NEAR(y.diff_rad / kDeg, 179.9, 0.1);  // still measured
        const auto t = checkOdomTranslation(off, f.loop, f.query, f.match);
        EXPECT_TRUE(t.ok);
        EXPECT_GT(t.diff_m, 7.9);
    }
    EXPECT_TRUE(checkOdomYaw(off, 90 * kDeg, planar(0, 0, 0), planar(0, 0, 0)).ok);
    EXPECT_TRUE(checkOdomTranslation(off, loopAt(50, 0, 0), planar(0, 0, 0), planar(0, 0, 0)).ok);
}

namespace {

// the Drive in a LoopCloser and a LoopChecker, as skid_intra_node feeds them
struct Closed
{
    Drive d;
    solid::backend::LoopClosingParams lc;
    std::unique_ptr<solid::backend::LoopCloser> closer;
    std::unique_ptr<skid_slam::intra::LoopChecker> checker;
    std::size_t last = 0;

    explicit Closed(const OdomConsistencyParams& oc, const std::vector<Eigen::Isometry3d>* odom = nullptr)
    {
        lc.enable = true;
        closer = std::make_unique<solid::backend::LoopCloser>(lc);
        checker = std::make_unique<skid_slam::intra::LoopChecker>(skid_slam::intra::Params(), oc, lc);
        for (size_t i = 0; i < d.truth.size(); ++i) {
            const Cloud scan = toCloud(scanAt(d.world, d.truth[i]));
            closer->add_keyframe(i, odom ? (*odom)[i] : d.odom[i], scan);
            checker->addKeyframe(scan);
        }
        last = d.truth.size() - 1;
    }
};

}  // namespace

// Off: LoopChecker::tryLoop is the radius test and LoopCloser::try_loop, nothing else (the same numbers, bit for bit).
TEST(IntraOdomConsistency, OffIsTryLoop)
{
    Closed a{OdomConsistencyParams()}, b{OdomConsistencyParams()};
    const auto ref = a.closer->try_loop(a.last, 0, 0.0);
    const auto got = b.checker->tryLoop(*b.closer, {b.last, 0, 1.0, 0.0});
    ASSERT_TRUE(ref.accepted);
    EXPECT_TRUE(got.within_radius);
    EXPECT_TRUE(got.result.accepted);
    EXPECT_STREQ(got.rejected, "");
    EXPECT_EQ(got.result.fitness, ref.fitness);
    EXPECT_TRUE(got.result.T_match_query.matrix() == ref.T_match_query.matrix());
    ASSERT_EQ(a.closer->poses().size(), b.closer->poses().size());
    for (size_t i = 0; i < a.closer->poses().size(); ++i)
        EXPECT_TRUE(a.closer->poses()[i].matrix() == b.closer->poses()[i].matrix()) << "keyframe " << i;
    // outside the radius (keyframe 40: the opposite corner, 28 m): not registered
    const auto far = b.checker->tryLoop(*b.closer, {b.last, 40, 1.0, 0.0});
    EXPECT_FALSE(far.within_radius);
    EXPECT_FALSE(far.result.accepted);
    EXPECT_EQ(far.result.fitness, -1.0);
    EXPECT_EQ(b.closer->accepted_loops().size(), 1u);
}

// On: the checker's own registration is LoopCloser::try_loop's (the same fitness and transform, bit for bit), so the
// translation checked is the one that enters the pose graph.
TEST(IntraOdomConsistency, RegisterLoopIsTryLoop)
{
    Closed c{consistencyOn()};
    const auto mine = c.checker->registerLoop(c.closer->poses(), c.last, 0, 0.0);
    EXPECT_TRUE(c.closer->accepted_loops().empty());  // registration only
    const auto ref = c.closer->try_loop(c.last, 0, 0.0);
    ASSERT_TRUE(ref.accepted);
    EXPECT_TRUE(mine.accepted);
    EXPECT_EQ(mine.fitness, ref.fitness);
    EXPECT_TRUE(mine.T_match_query.matrix() == ref.T_match_query.matrix());
}

// On: the true revisit is accepted as with the switch off (the same loop, the same corrected poses). Odometry: half
// the Drive's drift per step (the Drive's own ends 2.0006 m from the loop, just past the 2.0 m limit).
TEST(IntraOdomConsistency, OnKeepsTheTrueRevisit)
{
    Drive d;
    std::vector<Eigen::Isometry3d> odom{d.truth.front()};
    for (size_t i = 1; i < d.truth.size(); ++i) {
        Eigen::Isometry3d e = Eigen::Isometry3d::Identity();
        e.translation().z() = 0.005;
        e.linear() = Eigen::AngleAxisd(0.05 * kDeg, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        odom.push_back(odom.back() * (d.truth[i - 1].inverse() * d.truth[i]) * e);
    }
    Closed off{OdomConsistencyParams(), &odom}, on{consistencyOn(), &odom};
    const auto ref = off.checker->tryLoop(*off.closer, {off.last, 0, 1.0, 0.0});
    const auto got = on.checker->tryLoop(*on.closer, {on.last, 0, 1.0, 0.0});
    ASSERT_TRUE(ref.result.accepted);
    EXPECT_TRUE(got.result.accepted);
    EXPECT_STREQ(got.rejected, "");
    EXPECT_TRUE(got.yaw.ok);
    EXPECT_LT(got.yaw.diff_rad / kDeg, 5.0);  // 4 deg of yaw drift over the 80 steps
    ASSERT_TRUE(got.has_translation);
    EXPECT_TRUE(got.translation.ok) << got.translation.diff_m;  // 0.4 m of z drift and the yaw drift
    EXPECT_GT(got.translation.diff_m, 0.4);
    EXPECT_EQ(got.result.fitness, ref.result.fitness);
    EXPECT_TRUE(got.result.T_match_query.matrix() == ref.result.T_match_query.matrix());
    for (size_t i = 0; i < on.closer->poses().size(); ++i)
        EXPECT_TRUE(on.closer->poses()[i].matrix() == off.closer->poses()[i].matrix()) << "keyframe " << i;
    EXPECT_EQ(on.closer->accepted_loops().size(), 1u);
}

// On: a descriptor yaw the odometry contradicts is rejected before GICP; nothing enters the pose graph.
TEST(IntraOdomConsistency, OnRejectsYawBeforeGicp)
{
    Closed c{consistencyOn()};
    const std::vector<Eigen::Isometry3d> before = c.closer->poses();
    const auto got = c.checker->tryLoop(*c.closer, {c.last, 0, 1.0, M_PI / 2});
    EXPECT_TRUE(got.within_radius);
    EXPECT_FALSE(got.result.accepted);
    EXPECT_STREQ(got.rejected, "odom_yaw_inconsistent");
    EXPECT_EQ(got.result.fitness, -1.0);  // GICP not run
    EXPECT_FALSE(got.has_translation);
    EXPECT_TRUE(c.closer->accepted_loops().empty());
    for (size_t i = 0; i < before.size(); ++i)
        EXPECT_TRUE(c.closer->poses()[i].matrix() == before[i].matrix());
}

// On: a loop GICP accepts (the true revisit) while the odometry puts the two keyframes 5 m apart is rejected after
// GICP; off, the same candidate is accepted. Nothing enters the pose graph when rejected.
TEST(IntraOdomConsistency, OnRejectsTranslationAfterGicp)
{
    Drive d;
    // no drift, but the odometry jumps 5 m before the last six keyframes (the query's submap stays consistent)
    std::vector<Eigen::Isometry3d> odom = d.truth;
    for (size_t i = odom.size() - 6; i < odom.size(); ++i)
        odom[i].translation() += Eigen::Vector3d(5.0, 0, 0);
    Closed on{consistencyOn(), &odom}, off{OdomConsistencyParams(), &odom};
    const auto ref = off.checker->tryLoop(*off.closer, {off.last, 0, 1.0, 0.0});
    ASSERT_TRUE(ref.result.accepted) << "fitness " << ref.result.fitness;
    const auto got = on.checker->tryLoop(*on.closer, {on.last, 0, 1.0, 0.0});
    EXPECT_TRUE(got.within_radius);
    EXPECT_TRUE(got.yaw.ok);
    EXPECT_FALSE(got.result.accepted);
    EXPECT_STREQ(got.rejected, "odom_translation_inconsistent");
    ASSERT_TRUE(got.has_translation);
    EXPECT_NEAR(got.translation.diff_m, 5.0, 0.5);
    EXPECT_EQ(got.result.fitness, ref.result.fitness);  // GICP did accept it
    EXPECT_LT(got.result.fitness, on.lc.icp_max_fitness);
    EXPECT_TRUE(on.closer->accepted_loops().empty());
}

// ---- SKID_INTRA_4DOF (core/intra/level_pose_graph.hpp) ----
namespace {

double rollDeg(const Eigen::Matrix3d& R) { return std::atan2(R(2, 1), R(2, 2)) / kDeg; }
double pitchDeg(const Eigen::Matrix3d& R) { return std::asin(-R(2, 0)) / kDeg; }

// The turn map <- odom of keyframe i.
Eigen::Matrix3d correctionTurn(const std::vector<Eigen::Isometry3d>& poses, const std::vector<Eigen::Isometry3d>& odom,
                               std::size_t i)
{
    return poses[i].linear() * odom[i].linear().transpose();
}

// The Drive with exact odometry; the scans of the last keyframes are taken in a world tilted about the query by
// `tilt_deg`, so GICP registers the revisit with that tilt although the odometry is level.
struct TiltedRevisit
{
    Drive d;
    solid::backend::LoopClosingParams lc;
    solid::backend::LoopCloser closer;
    skid_slam::intra::LevelPoseGraph level;
    skid_slam::intra::LoopChecker checker6, checker4;
    std::size_t last;

    explicit TiltedRevisit(double tilt_deg)
        : closer(lc), level(lc), checker6(skid_slam::intra::Params(), OdomConsistencyParams(), lc),
          checker4(skid_slam::intra::Params(), OdomConsistencyParams(), lc, true), last(d.truth.size() - 1)
    {
        Eigen::Isometry3d G = Eigen::Isometry3d::Identity();
        G.translate(d.truth[last].translation());
        G.rotate(Eigen::AngleAxisd(tilt_deg * kDeg, Eigen::Vector3d::UnitX()));
        G.translate(Eigen::Vector3d(-d.truth[last].translation()));
        for (std::size_t i = 0; i <= last; ++i) {
            const Cloud scan = toCloud(scanAt(d.world, i + 10 > last ? G * d.truth[i] : d.truth[i]));
            closer.add_keyframe(i, d.truth[i], scan);
            level.addKeyframe(d.truth[i]);
            checker6.addKeyframe(scan);
            checker4.addKeyframe(scan);
        }
    }
};

}  // namespace

// A loop 0.85 deg off level: six degrees of freedom tilt the map with it, four leave roll and pitch as they were.
TEST(IntraFourDof, TiltedLoopLeavesRollAndPitch)
{
    TiltedRevisit t(0.85);
    const auto six = t.checker6.tryLoop(t.closer, {t.last, 0, 1.0, 0.0});
    const auto four = t.checker4.tryLoop(t.level, {t.last, 0, 1.0, 0.0});
    ASSERT_TRUE(six.result.accepted) << six.result.fitness;
    ASSERT_TRUE(four.result.accepted) << four.result.fitness;
    EXPECT_TRUE(six.result.T_match_query.matrix() == four.result.T_match_query.matrix());  // the same registration
    const auto turn = skid_slam::intra::loopTurn(four.result.T_match_query, t.d.truth[t.last], t.d.truth[0]);
    EXPECT_NEAR(turn.tilt_deg, 0.85, 0.1);
    double most = 0;
    for (std::size_t i = 0; i <= t.last; ++i) {
        const Eigen::Matrix3d C6 = correctionTurn(t.closer.poses(), t.d.truth, i);
        const Eigen::Matrix3d C4 = correctionTurn(t.level.poses(), t.d.truth, i);
        most = std::max({most, std::abs(rollDeg(C6)), std::abs(pitchDeg(C6))});
        EXPECT_NEAR(rollDeg(C4), 0.0, 1e-9) << "keyframe " << i;
        EXPECT_NEAR(pitchDeg(C4), 0.0, 1e-9) << "keyframe " << i;
    }
    EXPECT_GT(most, 0.1);
    EXPECT_NEAR(rollDeg(t.level.correction().linear()), 0.0, 1e-9);
    EXPECT_NEAR(pitchDeg(t.level.correction().linear()), 0.0, 1e-9);
    EXPECT_EQ(t.level.acceptedLoops().size(), 1u);
}

// What four degrees of freedom repair and what they leave. Drive: 80 steps with 0.8 m of height drift and 8 deg of yaw
// drift (2.03 m of 3-D end error), a swaying body, one correct loop at the end. Both graphs, at once after the loop
// and after three more keyframes (the Cauchy kernel needs a few updates; online each new keyframe is one).
//   - roll and pitch stay the odometry's;
//   - horizontal position and yaw are repaired as with six degrees of freedom;
//   - height drift is repaired LESS: it can only be spread over the odometry's height steps, while the 6-DoF graph also
//     tilts keyframes a little to absorb it. What stays is what the noise model gives: of a drift D over N steps,
//     D v / (v + N s_odom^2) with v = s_loop^2 / w, w the Cauchy weight of the loop.
TEST(IntraFourDof, RepairsHorizontalAndYawButLessHeightDrift)
{
    Drive d;
    std::vector<Eigen::Isometry3d> truth = d.truth, odom = d.odom;
    for (std::size_t i = 0; i < truth.size(); ++i) {  // a swaying body, the same in truth and odometry
        Eigen::Isometry3d s = Eigen::Isometry3d::Identity();
        s.linear() = (Eigen::AngleAxisd(3 * kDeg * std::sin(1.1 * i), Eigen::Vector3d::UnitY())
                      * Eigen::AngleAxisd(2 * kDeg * std::cos(0.7 * i), Eigen::Vector3d::UnitX())).toRotationMatrix();
        truth[i] = truth[i] * s;
        odom[i] = odom[i] * s;
    }
    const std::size_t q = truth.size() - 1;
    solid::backend::LoopClosingParams lc;
    solid::backend::LoopCloser six(lc);
    skid_slam::intra::LevelPoseGraph four(lc);
    skid_slam::intra::LoopChecker checker(skid_slam::intra::Params(), OdomConsistencyParams(), lc, true);
    Cloud scan;
    for (std::size_t i = 0; i <= q; ++i) {
        scan = toCloud(scanAt(d.world, truth[i]));
        six.add_keyframe(i, odom[i], scan);
        four.addKeyframe(odom[i]);
        checker.addKeyframe(scan);
    }
    for (std::size_t i = 0; i <= q; ++i)  // no loop: the odometry itself
        EXPECT_LT((four.poses()[i].matrix() - odom[i].matrix()).norm(), 1e-6) << "keyframe " << i;

    struct Left { double horizontal, height, all, yaw_deg; };
    const auto left = [&](const Eigen::Isometry3d& P) {
        const Eigen::Vector3d e = P.translation() - truth[q].translation();
        const Eigen::Matrix3d R = P.linear() * truth[q].linear().transpose();
        return Left{e.head<2>().norm(), std::abs(e.z()), e.norm(), std::abs(std::atan2(R(1, 0), R(0, 0))) / kDeg};
    };
    const auto print = [](const char* what, const Left& l) {
        std::printf("  %-22s horizontal %.3f m  height %.3f m  3-D %.3f m  yaw %.2f deg\n", what, l.horizontal, l.height,
                    l.all, l.yaw_deg);
    };
    const Left before = left(odom[q]);
    ASSERT_NEAR(before.height, 0.8, 0.05);
    const auto loop = checker.tryLoop(four, {q, 0, 1.0, 0.0});
    ASSERT_TRUE(loop.result.accepted);
    ASSERT_TRUE(six.try_loop(q, 0, 0.0).accepted);
    print("before the loop", before);
    print("6-DoF at once", left(six.poses()[q]));
    print("4-DoF at once", left(four.poses()[q]));
    for (int k = 1; k <= 3; ++k) {
        six.add_keyframe(q + k, odom[q], scan);
        four.addKeyframe(odom[q]);
    }
    const Left l6 = left(six.poses()[q]), l4 = left(four.poses()[q]);
    print("6-DoF 3 keyframes on", l6);
    print("4-DoF 3 keyframes on", l4);

    // horizontal and yaw: as with six degrees of freedom, within 2 cm and 0.2 deg
    EXPECT_NEAR(l4.horizontal, l6.horizontal, 0.02);
    EXPECT_NEAR(l4.yaw_deg, l6.yaw_deg, 0.2);
    // height: what the noise model leaves, and more than six degrees of freedom leave
    const Eigen::Isometry3d r = loop.result.T_match_query.inverse() * (four.poses()[0].inverse() * four.poses()[q]);
    const double e2 = std::pow(r.translation().norm() / lc.loop_sigma_trans, 2)
        + std::pow(Eigen::AngleAxisd(r.linear()).angle() / (lc.loop_sigma_rot_deg * kDeg), 2);
    const double v = lc.loop_sigma_trans * lc.loop_sigma_trans * (1 + e2);
    const double share = v / (v + q * lc.odom_sigma_trans * lc.odom_sigma_trans);
    std::printf("  4-DoF height by the noise model %.3f m\n", share * before.height);
    EXPECT_NEAR(l4.height, share * before.height, 0.05);  // 5 cm: the registration's own error
    EXPECT_GT(l4.height, l6.height);
    for (std::size_t i = 0; i <= q; ++i) {
        EXPECT_NEAR(rollDeg(four.poses()[i].linear()), rollDeg(odom[i].linear()), 1e-9);
        EXPECT_NEAR(pitchDeg(four.poses()[i].linear()), pitchDeg(odom[i].linear()), 1e-9);
    }
    EXPECT_LT((four.correction().matrix() * odom[q].matrix() - four.poses().back().matrix()).norm(), 1e-9);
}

// The odometry checks work on the level graph as on LoopCloser; a rejected loop changes nothing.
TEST(IntraFourDof, OdometryChecksStillReject)
{
    Drive d;
    solid::backend::LoopClosingParams lc;
    skid_slam::intra::LevelPoseGraph level(lc);
    skid_slam::intra::LoopChecker checker(skid_slam::intra::Params(), consistencyOn(), lc, true);
    std::vector<Eigen::Isometry3d> odom = d.truth;
    for (std::size_t i = odom.size() - 6; i < odom.size(); ++i) odom[i].translation() += Eigen::Vector3d(5.0, 0, 0);
    for (std::size_t i = 0; i < odom.size(); ++i) {
        level.addKeyframe(odom[i]);
        checker.addKeyframe(toCloud(scanAt(d.world, d.truth[i])));
    }
    const std::size_t q = odom.size() - 1;
    const auto before = level.poses();
    EXPECT_STREQ(checker.tryLoop(level, {q, 0, 1.0, M_PI / 2}).rejected, "odom_yaw_inconsistent");
    EXPECT_STREQ(checker.tryLoop(level, {q, 0, 1.0, 0.0}).rejected, "odom_translation_inconsistent");
    EXPECT_FALSE(checker.tryLoop(level, {q, 40, 1.0, 0.0}).within_radius);
    EXPECT_TRUE(level.acceptedLoops().empty());
    for (std::size_t i = 0; i <= q; ++i) EXPECT_TRUE(level.poses()[i].matrix() == before[i].matrix());
}

TEST(IntraFourDof, LoopTurnAgainstTheOdometry)
{
    const Eigen::Isometry3d match = planar(1, 2, 70), query = planar(4, 1, -160);
    const Eigen::Isometry3d rel = match.inverse() * query;
    auto t = skid_slam::intra::loopTurn(rel, query, match);
    EXPECT_NEAR(t.tilt_deg, 0.0, 1e-6);
    EXPECT_NEAR(t.yaw_deg, 0.0, 1e-9);
    // the query turned by 2 deg of yaw, then 0.85 deg of roll, in the odometry frame
    Eigen::Isometry3d q = query;
    q.linear() = Eigen::AngleAxisd(2 * kDeg, Eigen::Vector3d::UnitZ()).toRotationMatrix()
        * Eigen::AngleAxisd(0.85 * kDeg, Eigen::Vector3d::UnitX()).toRotationMatrix() * query.linear();
    t = skid_slam::intra::loopTurn(match.inverse() * q, query, match);
    EXPECT_NEAR(t.roll_deg, 0.85, 1e-9);
    EXPECT_NEAR(t.pitch_deg, 0.0, 1e-9);
    EXPECT_NEAR(t.yaw_deg, 2.0, 1e-9);
    EXPECT_NEAR(t.tilt_deg, 0.85, 1e-9);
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

// ---- SKID_INTRA_REGISTRATION=kiss (core/intra/kiss_process.hpp, LevelPoseGraph with level = false) ----
TEST(IntraKiss, SixDofGraphIsLoopCloser)
{
    const Drive d;
    const solid::backend::LoopClosingParams lc;
    solid::backend::LoopCloser closer(lc);
    skid_slam::intra::LevelPoseGraph graph(lc, false);
    for (std::size_t i = 0; i < d.odom.size(); ++i) {
        closer.add_keyframe(i, d.odom[i], toCloud(scanAt(d.world, d.truth[i])));
        graph.addKeyframe(d.odom[i]);
    }
    const auto loop = closer.try_loop(d.odom.size() - 1, 0, 0.0);
    ASSERT_TRUE(loop.accepted);
    graph.addLoop(loop);
    for (std::size_t i = 0; i < d.odom.size(); ++i)
        EXPECT_TRUE(graph.poses()[i].isApprox(closer.poses()[i], 1e-9)) << i;
    EXPECT_TRUE(graph.correction().isApprox(closer.correction(), 1e-9));
}

// A loop that is added when later keyframes are in the graph already (a slow registration) gives the same path. iSAM2 does a step or two per
// update, so both get the updates of the keyframes that follow before they are compared, as in a run.
TEST(IntraKiss, ALateLoopGivesTheSamePath)
{
    const Drive d;
    const solid::backend::LoopClosingParams lc;
    const std::size_t n = d.odom.size(), query = n / 2;
    solid::backend::LoopResult loop;
    loop.query = query, loop.match = 0, loop.accepted = true;
    loop.T_match_query = d.truth[0].inverse() * d.truth[query];
    for (const bool level : {false, true}) {
        skid_slam::intra::LevelPoseGraph at_once(lc, level, 1.0), late(lc, level, 1.0);
        for (std::size_t i = 0; i < n; ++i) {
            at_once.addKeyframe(d.odom[i]), late.addKeyframe(d.odom[i]);
            if (i == query)
                at_once.addLoop(loop);
            if (i == query + 5)
                late.addLoop(loop);
        }
        double off = 0;
        for (std::size_t i = 0; i < n; ++i)
            off = std::max(off, (at_once.poses()[i].translation() - late.poses()[i].translation()).norm());
        EXPECT_LT(off, 0.01) << level;
        EXPECT_GT((late.poses()[query].translation() - d.odom[query].translation()).norm(), 0.1) << level;
    }
}

// One step of an otherwise exact odometry turns the robot by 6 deg; loops from after it to before it are exact. With the
// odometry trusted as measured (0.02 m, 0.02 deg) the plain graph spreads the turn over the whole path; with the Cauchy edge
// one step near the slip takes it. Which one is open between the last place before the slip that a loop reaches and the
// first one after it, so those keyframes are left out.
TEST(IntraOdomEdge, CauchyGivesWayAtTheSlip)
{
    const std::vector<Eigen::Isometry3d> truth = makeTruth();
    const std::size_t slip = 40;
    Eigen::Isometry3d turn = Eigen::Isometry3d::Identity();
    turn.linear() = Eigen::AngleAxisd(6 * kDeg, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    std::vector<Eigen::Isometry3d> odom = truth;
    for (std::size_t i = slip; i < odom.size(); ++i)
        odom[i] = odom[slip - 1] * (truth[slip - 1].inverse() * truth[slip]) * turn * (truth[slip].inverse() * truth[i]);
    solid::backend::LoopClosingParams lc;
    lc.odom_sigma_trans = 0.02;
    lc.odom_sigma_rot_deg = 0.02;
    double worst_before[2], worst_after[2];
    for (const int cauchy : {0, 1}) {
        skid_slam::intra::LevelPoseGraph graph(lc, false, cauchy);
        for (std::size_t i = 0; i < odom.size(); ++i) {
            graph.addKeyframe(odom[i]);
            for (std::size_t m = 0; i >= slip + 5 && m < slip; m += 5) {
                solid::backend::LoopResult loop;
                loop.query = i;
                loop.match = m;
                loop.accepted = true;
                loop.T_match_query = truth[m].inverse() * truth[i];
                graph.addLoop(loop);
            }
        }
        worst_before[cauchy] = worst_after[cauchy] = 0;
        for (std::size_t i = 0; i < odom.size(); ++i) {
            if (i > slip - 5 && i < slip + 5)
                continue;
            double& w = i < slip ? worst_before[cauchy] : worst_after[cauchy];
            w = std::max(w, endError(graph.poses()[i], truth[i]));
        }
    }
    EXPECT_LT(worst_before[1], 0.02);
    EXPECT_LT(worst_after[1], 0.1);
    EXPECT_GT(std::max(worst_before[0], worst_after[0]), 3 * std::max(worst_before[1], worst_after[1]));
}

TEST(IntraKiss, NoExecutableIsNoLoop)
{
    skid_slam::intra::KissProcess none("/nowhere/skid_kiss_register");
    EXPECT_FALSE(none.align({}, {}).answered);
    EXPECT_EQ(none.unanswered(), 1);
    EXPECT_EQ(none.replaced(), 0);
}

// A child that lives but reads nothing: the clouds are larger than the pipe, so without a limit on the writes align() would never return.
// One that reads but says nothing, and one that ends at once, are no answer either.
TEST(IntraKiss, AChildThatDoesNotReadOrAnswerIsReplacedInTime)
{
    skid_slam::intra::JoinedCloud c;
    c.points.assign(100000, Eigen::Vector3f::Zero());
    c.n_far = c.points.size();
    char dir[] = "/tmp/skid_kiss_XXXXXX";
    ASSERT_NE(mkdtemp(dir), nullptr);
    const std::string exe = std::string(dir) + "/child";
    for (const char* body : {"exec sleep 60", "cat > /dev/null; exec sleep 60", "exit 0"}) {
        std::ofstream(exe) << "#!/bin/sh\n" << body << "\n";
        ASSERT_EQ(chmod(exe.c_str(), 0755), 0);
        const auto t0 = std::chrono::steady_clock::now();
        {
            skid_slam::intra::KissProcess kiss(exe, 400, 0.5);
            for (int i = 1; i <= 2; ++i) {
                EXPECT_FALSE(kiss.align(c, c).answered) << body;
                EXPECT_EQ(kiss.unanswered(), i) << body;
                EXPECT_EQ(kiss.replaced(), i) << body;
            }
        }
        EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), 5.0) << body;
    }
    std::remove(exe.c_str());
    rmdir(dir);
}

#ifdef SKID_TEST_KISS_REGISTER
TEST(IntraKiss, RegistersTheRevisitAndKeepsTheLimits)
{
    const Drive d;
    const solid::backend::LoopClosingParams lc;
    OdomConsistencyParams oc;
    oc.enable = true;
    oc.max_trans_diff_m = 4.0;  // the drive's drift is more than the default 2 m
    skid_slam::intra::LevelPoseGraph graph(lc, false);
    skid_slam::intra::LoopChecker checker(skid_slam::intra::Params(), oc, lc, true);
    checker.useKiss(std::make_unique<skid_slam::intra::KissProcess>(SKID_TEST_KISS_REGISTER));
    for (std::size_t i = 0; i < d.odom.size(); ++i) {
        graph.addKeyframe(d.odom[i]);
        checker.addKeyframe(toCloud(scanAt(d.world, d.truth[i])));
    }
    const std::size_t last = d.odom.size() - 1;
    const double before = endError(graph.poses()[last], d.truth[last]);
    const auto far = checker.tryLoop(graph, {last, 40, 1.0, 0.0});
    EXPECT_FALSE(far.within_radius);
    const auto turned = checker.tryLoop(graph, {last, 0, 1.0, 0.0 + M_PI / 2});  // the descriptor's yaw is refused first
    EXPECT_STREQ(turned.rejected, "odom_yaw_inconsistent");
    const auto got = checker.tryLoop(graph, {last, 0, 1.0, (d.truth[0].inverse() * d.truth[last]).linear().eulerAngles(0, 1, 2)(2)});
    ASSERT_TRUE(got.result.accepted) << got.result.fitness << " " << got.rejected;
    EXPECT_LT((got.result.T_match_query.translation() - (d.truth[0].inverse() * d.truth[last]).translation()).norm(), 0.1);
    EXPECT_LT(endError(graph.poses()[last], d.truth[last]), 0.5 * before);
    EXPECT_GT(checker.kiss()->largestMb(), 1.0);
}

TEST(IntraKiss, ChildIsReplacedByMemory)
{
    const Drive d;
    skid_slam::intra::JoinedCloud c;
    c.points = scanAt(d.world, d.truth[0]);
    c.n_far = c.points.size();
    skid_slam::intra::KissProcess kiss(SKID_TEST_KISS_REGISTER, 1.0);  // 1 MB: after every call
    for (int i = 1; i <= 3; ++i) {
        const auto r = kiss.align(c, c);
        ASSERT_TRUE(r.answered);
        EXPECT_TRUE(r.accepted);
        EXPECT_LT(r.T_target_source.translation().norm(), 0.02);
        EXPECT_EQ(kiss.replaced(), i);
    }
}
#endif
