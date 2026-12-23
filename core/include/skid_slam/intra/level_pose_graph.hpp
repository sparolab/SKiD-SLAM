// The intra-robot pose graph with four degrees of freedom per keyframe (SKID_INTRA_4DOF, default off): an accepted
// loop corrects x, y, z and yaw; roll and pitch stay the raw odometry's. A keyframe's pose is
//     rotation Rz(yaw correction) * R_odometry,  translation free
// so map <- odom is a turn about the vertical and a shift. This holds as far as the odometry is level (its frame is
// aligned with gravity): a tilt of the odometry itself is kept, not repaired.
//
// Edges, noise, the Cauchy kernel, the prior on the first keyframe and iSAM2 are those of solid::backend::LoopCloser
// (LoopClosingParams), measurements stay full relative poses; only the parametrization differs. The registration is
// not done here (LoopChecker::registerLoop).
#pragma once

#include <cstddef>
#include <memory>
#include <vector>

#include <Eigen/Geometry>
#include <solid/backend/loop_closer.hpp>

namespace skid_slam {
namespace intra {

class LevelPoseGraph
{
public:
    explicit LevelPoseGraph(const solid::backend::LoopClosingParams& p);
    ~LevelPoseGraph();

    void addKeyframe(const Eigen::Isometry3d& odom_pose);
    // An accepted loop (T_match_query: the query keyframe in the match keyframe's frame), then the optimization.
    void addLoop(const solid::backend::LoopResult& loop);

    const std::vector<Eigen::Isometry3d>& poses() const;
    Eigen::Isometry3d correction() const;  // map <- odom at the newest keyframe: Rz and a translation
    const std::vector<solid::backend::LoopResult>& acceptedLoops() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace intra
}  // namespace skid_slam
