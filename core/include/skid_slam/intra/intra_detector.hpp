// Intra-robot loop candidates for SOLiD-FAST-LIO's back end (thirdparty/SOLiD slam/common/ros1/src/solid_node.cpp)
// with the descriptor as a choice: "solid" runs solid::slam::LoopDetector unchanged (the default); "inlier" keeps the
// same keyframe rule (keyframe_dist / keyframe_angle_deg, submap_scans), exclude_recent and max_candidates, but
// describes each keyframe with InLiER (encodeInlier) and retrieves with the InLiER token database (BEAM score,
// makeInlierDatabase). The candidates go to solid::backend::LoopCloser (GICP check + iSAM2) as SOLiD's do.
#pragma once

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <solid/slam/loop_detector.hpp>

#include "skid_slam/core/descriptor.hpp"
#include "skid_slam/core/retrieval.hpp"

namespace skid_slam {
namespace intra {

struct Params
{
    solid::slam::Params base;       // keyframe rule, submap, exclude_recent, max_candidates (+ SOLiD's own config)
    std::string descriptor = "solid";  // solid | inlier
    InlierRetrievalConfig inlier;   // inlier: min_score (BEAM), min_shared_bins, min_shared_az_cols, num_candidates
    double inlier_voxel = 0.5;      // inlier: voxel of the encoded scan (m), as the keyframe adapter
    // Odometry radius (LIO-SAM's historyKeyframeSearchRadius): a candidate whose two keyframes are farther apart than
    // this in the current (loop-corrected) estimate is not checked; 0 = off. Descriptor + GICP alone accept a 28 m
    // false loop on ZyEzh4 robot2 (GICP from a yaw-only guess fits a look-alike corridor); the drift between a
    // keyframe and its revisit is far below 10 m there.
    double max_loop_dist = 10.0;
};

// Whether a candidate passes the odometry radius (Params::max_loop_dist) with the two keyframes' current poses.
inline bool withinLoopRadius(const Params& p, const Eigen::Isometry3d& query, const Eigen::Isometry3d& match)
{
    return p.max_loop_dist <= 0 || (query.translation() - match.translation()).norm() <= p.max_loop_dist;
}

struct Candidate
{
    std::size_t query_id = 0, match_id = 0;
    double score = 0, yaw_rad = 0;
};

class IntraDetector
{
public:
    explicit IntraDetector(const Params& p);
    ~IntraDetector();

    const Params& params() const { return p_; }
    bool inlier() const { return p_.descriptor == "inlier"; }

    // Every scan: sensor-frame points with the body's odometry pose (sensor pose = odom * extrinsic). True when a
    // keyframe was added; its candidates are appended to out.
    bool process(double stamp, const Eigen::Isometry3d& odom_pose, const std::vector<Eigen::Vector3f>& pts,
                 std::vector<Candidate>& out);
    // A keyframe given directly (sensor pose, sensor-frame points); inlier: `descriptor` (e.g. a recorded one) is
    // used instead of encoding pts when given. Returns its candidates.
    std::vector<Candidate> addKeyframe(double stamp, const Eigen::Isometry3d& sensor_pose,
                                       const std::vector<Eigen::Vector3f>& pts,
                                       const InlierDescriptor* descriptor = nullptr);
    bool isKeyframe(const Eigen::Isometry3d& sensor_pose) const;

    std::size_t size() const { return poses_.size(); }
    const std::vector<Eigen::Isometry3d>& keyframePoses() const { return poses_; }
    const std::vector<double>& keyframeStamps() const { return stamps_; }
    // the latest keyframe's points (sensor frame; the merged submap when submap_scans > 1)
    const std::vector<Eigen::Vector3f>& lastPoints() const { return last_pts_; }

private:
    Params p_;
    std::unique_ptr<solid::slam::LoopDetector> solid_;  // descriptor solid
    std::unique_ptr<RetrievalDatabase> db_;              // descriptor inlier
    std::vector<Eigen::Isometry3d> poses_;
    std::vector<double> stamps_;
    std::vector<Eigen::Vector3f> last_pts_;
    struct Scan
    {
        Eigen::Isometry3d pose;
        std::vector<Eigen::Vector3f> pts;
    };
    std::vector<Scan> buffer_;
    std::vector<std::pair<std::size_t, KeyframeDescriptor>> pending_;  // not yet exclude_recent old
};

}  // namespace intra
}  // namespace skid_slam
