// Odometry consistency of an intra-robot loop candidate (SKID_INTRA_ODOM_CONSISTENCY, default off = no check).
// GICP fitness alone accepts a look-alike place: in a recorded run, robot2 (ANYmal, Livox Avia forward cone) closed
// keyframes 677 <-> 510 and 678 <-> 509, 8 m apart and facing opposite ways, at fitness 0.26 / 0.25 from the
// descriptor's yaw 0. Two checks against the relative pose of the two keyframes in the estimate the odometry radius
// (intra_detector.hpp withinLoopRadius) already uses, T_odom = match^-1 * query (the query keyframe in the match
// keyframe's frame, the frame of LoopResult::T_match_query):
//   yaw (before GICP):         the descriptor's yaw, either sign (LoopCloser tries both), within max_yaw_diff_deg of
//                              the yaw of T_odom
//   translation (after GICP):  the translation of T_match_query within max_trans_diff_m of that of T_odom
// Eigen only (no ROS, no PCL).
#pragma once

#include <algorithm>
#include <cmath>

#include <Eigen/Geometry>

namespace skid_slam {
namespace intra {

struct OdomConsistencyParams
{
    bool enable = false;             // off: every candidate passes both checks
    double max_yaw_diff_deg = 30.0;  // descriptor yaw against the odometry relative yaw
    double max_trans_diff_m = 2.0;   // loop translation against the odometry relative translation
};

// an angle in [-pi, pi]
inline double wrapAngle(double rad) { return std::remainder(rad, 2.0 * M_PI); }

// The query keyframe in the match keyframe's frame (as LoopResult::T_match_query).
inline Eigen::Isometry3d odomMatchQuery(const Eigen::Isometry3d& query, const Eigen::Isometry3d& match)
{
    return match.inverse() * query;
}

// Rotation about z of a relative pose (rad, in [-pi, pi]).
inline double yawOf(const Eigen::Isometry3d& T) { return std::atan2(T.linear()(1, 0), T.linear()(0, 0)); }

struct OdomYawCheck
{
    bool ok = true;
    double odom_yaw_rad = 0;  // yaw of match^-1 * query
    double diff_rad = 0;      // the smaller of |yaw - odom| and |-yaw - odom|, wrapped
};

// Before GICP: the descriptor's yaw (either sign) against the odometry relative yaw of the two keyframes.
inline OdomYawCheck checkOdomYaw(const OdomConsistencyParams& p, double descriptor_yaw_rad,
                                 const Eigen::Isometry3d& query, const Eigen::Isometry3d& match)
{
    OdomYawCheck c;
    c.odom_yaw_rad = yawOf(odomMatchQuery(query, match));
    c.diff_rad = std::min(std::abs(wrapAngle(descriptor_yaw_rad - c.odom_yaw_rad)),
                          std::abs(wrapAngle(-descriptor_yaw_rad - c.odom_yaw_rad)));
    c.ok = !p.enable || c.diff_rad <= p.max_yaw_diff_deg * M_PI / 180.0;
    return c;
}

struct OdomTranslationCheck
{
    bool ok = true;
    Eigen::Vector3d odom_t = Eigen::Vector3d::Zero();  // translation of match^-1 * query
    double diff_m = 0;                                 // |loop translation - odom_t|
};

// After GICP: the loop's translation (T_match_query) against the odometry relative translation.
inline OdomTranslationCheck checkOdomTranslation(const OdomConsistencyParams& p, const Eigen::Isometry3d& T_match_query,
                                                 const Eigen::Isometry3d& query, const Eigen::Isometry3d& match)
{
    OdomTranslationCheck c;
    c.odom_t = odomMatchQuery(query, match).translation();
    c.diff_m = (T_match_query.translation() - c.odom_t).norm();
    c.ok = !p.enable || c.diff_m <= p.max_trans_diff_m;
    return c;
}

}  // namespace intra
}  // namespace skid_slam
