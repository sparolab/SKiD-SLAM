// Intra-robot loop closing (core/src/intra + solid::backend::LoopCloser): a synthetic scene, a closed square drive
// with odometry drifting in z and yaw; the revisit closes a loop and the end error drops.
#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <random>
#include <vector>

#include <solid/backend/loop_closer.hpp>

#include "skid_slam/intra/intra_detector.hpp"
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
