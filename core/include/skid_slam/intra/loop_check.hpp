// One intra-robot loop candidate through the odometry radius, the odometry consistency checks
// (odom_consistency.hpp, SKID_INTRA_ODOM_CONSISTENCY) and solid::backend::LoopCloser, for skid_intra_node and
// intra_replay alike.
//
// Consistency off (default): withinLoopRadius, then LoopCloser::try_loop, as before; nothing else runs or is stored.
// Consistency on: LoopCloser::try_loop registers and adds the loop to the pose graph in one call, so the translation
// check cannot sit between the two. The checker therefore keeps its own copy of the keyframe scans and runs the same
// registration first (registerLoop: LoopCloser's submaps and GICP, on the poses given); only a candidate that passes
// the yaw check, the fitness limit and the translation check goes to try_loop, which registers it again (the same
// result) and adds it. An accepted loop costs two registrations; the scans are stored twice.
//
// With a LevelPoseGraph (SKID_INTRA_4DOF) in place of LoopCloser: the same radius, checks, registration (registerLoop
// on the level graph's poses) and fitness limit; an accepted loop is added once. Construct with keep_scans = true.
//
// useKiss (SKID_INTRA_REGISTRATION=kiss), with a LevelPoseGraph only: the registration between robots in place of PCL's
// GICP from the descriptor's yaw. Each side: the keyframes within 5 m of path, 0.3 m apart, at most ten, one point per
// 0.5 m cell and scan, joined by the raw odometry as there: a graph that a slip has bent would smear them
// (commergepp_solid.py around(), commergepp_guided.py distinct(), the adapter's scan). KISS-Matcher
// does not start from the descriptor's yaw, so the yaw limit is applied to its result as well. LoopResult::fitness is then
// the larger GICP error per inlier of the two ways, not the mean squared distance.
#pragma once

#include <cstddef>
#include <memory>
#include <vector>

#include <Eigen/Geometry>
#include <solid/backend/loop_closer.hpp>

#include "skid_slam/intra/intra_detector.hpp"
#include "skid_slam/intra/kiss_process.hpp"
#include "skid_slam/intra/level_pose_graph.hpp"
#include "skid_slam/intra/odom_consistency.hpp"

namespace skid_slam {
namespace intra {

struct CheckedLoop
{
    bool within_radius = false;
    solid::backend::LoopResult result;  // accepted: in the pose graph. fitness -1: GICP not run (or not converged)
    const char* rejected = "";          // "" | odom_yaw_inconsistent | odom_translation_inconsistent
    bool has_translation = false;       // the translation check ran (GICP passed the fitness limit)
    OdomYawCheck yaw;                   // filled when the consistency is on and the candidate is within the radius
    OdomTranslationCheck translation;   // filled when has_translation
};

class LoopChecker
{
public:
    LoopChecker(const Params& p, const OdomConsistencyParams& oc, const solid::backend::LoopClosingParams& lc,
                bool keep_scans = false);
    ~LoopChecker();

    const OdomConsistencyParams& consistency() const { return oc_; }

    void useKiss(std::unique_ptr<KissProcess> kiss) { kiss_ = std::move(kiss); }
    const KissProcess* kiss() const { return kiss_.get(); }

    // Every keyframe, in the order of LoopCloser::add_keyframe (sensor-frame scan). Nothing is kept when off
    // (unless keep_scans).
    void addKeyframe(const solid::backend::LoopCloser::Cloud& scan);

    // LoopCloser::try_loop's registration without the pose graph: GICP between the two keyframes' submaps built on
    // `poses`, from the yaw and its negative; accepted = fitness below icp_max_fitness. Needs the consistency on or
    // keep_scans.
    solid::backend::LoopResult registerLoop(const std::vector<Eigen::Isometry3d>& poses, std::size_t query,
                                            std::size_t match, double yaw_rad) const;

    // The candidate against closer.poses(); closer.try_loop only when every check passes.
    CheckedLoop tryLoop(solid::backend::LoopCloser& closer, const Candidate& c) const;
    CheckedLoop tryLoop(LevelPoseGraph& graph, const Candidate& c) const;

private:
    solid::backend::LoopResult registerKiss(const std::vector<Eigen::Isometry3d>& poses, std::size_t query,
                                            std::size_t match) const;

    Params p_;
    OdomConsistencyParams oc_;
    solid::backend::LoopClosingParams lc_;
    bool keep_scans_;
    struct Scans;
    std::unique_ptr<Scans> scans_;
    std::unique_ptr<KissProcess> kiss_;
};

}  // namespace intra
}  // namespace skid_slam
