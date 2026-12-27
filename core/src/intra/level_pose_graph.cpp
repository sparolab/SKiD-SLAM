#include "skid_slam/intra/level_pose_graph.hpp"

#include <cmath>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/ExpressionFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/expressions.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/expressions.h>

namespace skid_slam {
namespace intra {

namespace {

using gtsam::Pose3;
using gtsam::Pose3_;
using gtsam::Vector4;  // yaw correction (rad, not wrapped), translation

gtsam::SharedNoiseModel diag(double trans, double rot_deg)
{
    const double r = rot_deg * M_PI / 180.0;
    return gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << r, r, r, trans, trans, trans).finished());
}

Eigen::Matrix3d turned(double yaw, const Eigen::Matrix3d& R_odom)
{
    return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * R_odom;
}

// The keyframe pose of a state, for the keyframe with odometry rotation R_odom.
Pose3_ pose(gtsam::Key key, const Eigen::Matrix3d& R_odom)
{
    const auto f = [R_odom](const Vector4& s, gtsam::OptionalJacobian<6, 4> H) {
        const Eigen::Matrix3d R = turned(s(0), R_odom);
        if (H) {  // Pose3 tangent: rotation first, in the body frame
            H->setZero();
            H->block<3, 1>(0, 0) = R.transpose() * Eigen::Vector3d::UnitZ();
            H->block<3, 3>(3, 1) = R.transpose();
        }
        return Pose3(gtsam::Rot3(R), gtsam::Point3(s(1), s(2), s(3)));
    };
    return Pose3_(typename gtsam::Expression<Pose3>::UnaryFunction<Vector4>::type(f), gtsam::Expression<Vector4>(key));
}

}  // namespace

struct LevelPoseGraph::Impl
{
    solid::backend::LoopClosingParams p;
    bool level;
    gtsam::SharedNoiseModel odom_noise;
    std::vector<Eigen::Isometry3d> odom, poses;
    std::vector<Vector4, Eigen::aligned_allocator<Vector4>> states;
    std::vector<solid::backend::LoopResult> loops;
    gtsam::ISAM2 isam;
    gtsam::NonlinearFactorGraph pending;
    gtsam::Values pending_values;

    Impl(const solid::backend::LoopClosingParams& params, bool level_only, double odom_cauchy)
        : p(params), level(level_only), odom_noise(diag(params.odom_sigma_trans, params.odom_sigma_rot_deg))
    {
        if (odom_cauchy > 0)
            odom_noise = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(odom_cauchy), odom_noise);
        gtsam::ISAM2Params ip;
        ip.relinearizeThreshold = 0.01;
        ip.relinearizeSkip = 1;
        isam = gtsam::ISAM2(ip);
    }

    static gtsam::Key key(std::size_t i) { return gtsam::Symbol('x', i); }

    void between(std::size_t a, std::size_t b, const Eigen::Isometry3d& T_a_b, const gtsam::SharedNoiseModel& noise)
    {
        if (!level) {
            pending.add(gtsam::BetweenFactor<Pose3>(key(a), key(b), Pose3(T_a_b.matrix()), noise));
            return;
        }
        pending.push_back(gtsam::ExpressionFactor<Pose3>(
            noise, Pose3(T_a_b.matrix()),
            gtsam::between(pose(key(a), odom[a].linear()), pose(key(b), odom[b].linear()))));
    }

    Eigen::Isometry3d poseOf(std::size_t i) const
    {
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.linear() = turned(states[i](0), odom[i].linear());
        T.translation() = states[i].tail<3>();
        return T;
    }

    void update()
    {
        isam.update(pending, pending_values);
        pending.resize(0);
        pending_values.clear();
        if (!loops.empty()) isam.update();  // extra iterations after a loop, as LoopCloser
        const gtsam::Values est = isam.calculateEstimate();
        if (!level) {
            for (std::size_t i = 0; i < poses.size(); ++i) poses[i].matrix() = est.at<Pose3>(key(i)).matrix();
            return;
        }
        for (std::size_t i = 0; i < states.size(); ++i) {
            states[i] = est.at<Vector4>(key(i));
            poses[i] = poseOf(i);
        }
    }
};

LevelPoseGraph::LevelPoseGraph(const solid::backend::LoopClosingParams& p, bool level, double odom_cauchy)
    : impl_(new Impl(p, level, odom_cauchy))
{
}
LevelPoseGraph::~LevelPoseGraph() = default;

void LevelPoseGraph::addKeyframe(const Eigen::Isometry3d& odom_pose)
{
    Impl& m = *impl_;
    const std::size_t id = m.odom.size();
    if (!m.level) {  // as LoopCloser::add_keyframe
        Eigen::Isometry3d guess = odom_pose;
        if (id == 0)
            m.pending.add(gtsam::PriorFactor<Pose3>(m.key(0), Pose3(guess.matrix()), diag(1e-4, 1e-4)));
        else {
            const Eigen::Isometry3d rel = m.odom.back().inverse() * odom_pose;
            m.between(id - 1, id, rel, m.odom_noise);
            guess = m.poses.back() * rel;
        }
        m.pending_values.insert(m.key(id), Pose3(guess.matrix()));
        m.odom.push_back(odom_pose);
        m.poses.push_back(guess);
        m.update();
        return;
    }
    Vector4 guess;
    if (id == 0) {
        guess << 0, odom_pose.translation();
        const double r = 1e-4 * M_PI / 180.0;  // LoopCloser's prior: 1e-4 m, 1e-4 deg
        m.pending.add(gtsam::PriorFactor<Vector4>(
            m.key(0), guess, gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(4) << r, 1e-4, 1e-4, 1e-4).finished())));
        m.odom.push_back(odom_pose);
    } else {
        const Eigen::Isometry3d rel = m.odom.back().inverse() * odom_pose;
        guess << m.states.back()(0), (m.poses.back() * rel).translation();
        m.odom.push_back(odom_pose);
        m.between(id - 1, id, rel, m.odom_noise);
    }
    m.pending_values.insert(m.key(id), guess);
    m.states.push_back(guess);
    m.poses.push_back(m.poseOf(id));
    m.update();
}

void LevelPoseGraph::addLoop(const solid::backend::LoopResult& loop)
{
    Impl& m = *impl_;
    m.between(loop.match, loop.query, loop.T_match_query,
              gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(1.0),
                                                diag(m.p.loop_sigma_trans, m.p.loop_sigma_rot_deg)));
    m.loops.push_back(loop);
    m.update();
}

const std::vector<Eigen::Isometry3d>& LevelPoseGraph::poses() const { return impl_->poses; }
const std::vector<Eigen::Isometry3d>& LevelPoseGraph::odometry() const { return impl_->odom; }

Eigen::Isometry3d LevelPoseGraph::correction() const
{
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    if (!impl_->level && !impl_->poses.empty())
        return impl_->poses.back() * impl_->odom.back().inverse();
    if (impl_->states.empty())
        return T;
    const Vector4& s = impl_->states.back();
    T.linear() = Eigen::AngleAxisd(s(0), Eigen::Vector3d::UnitZ()).toRotationMatrix();
    T.translation() = s.tail<3>() - T.linear() * impl_->odom.back().translation();
    return T;
}

const std::vector<solid::backend::LoopResult>& LevelPoseGraph::acceptedLoops() const { return impl_->loops; }

}  // namespace intra
}  // namespace skid_slam
