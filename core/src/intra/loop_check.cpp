#include "skid_slam/intra/loop_check.hpp"

#include <algorithm>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/gicp.h>

namespace skid_slam {
namespace intra {

namespace {

using Cloud = solid::backend::LoopCloser::Cloud;

// as thirdparty/SOLiD cpp/src/backend/loop_closer.cpp voxel()
Cloud::Ptr voxel(const Cloud::ConstPtr& in, double leaf)
{
    Cloud::Ptr out(new Cloud);
    if (leaf <= 0.0) {
        *out = *in;
        return out;
    }
    pcl::VoxelGrid<pcl::PointXYZI> vg;
    vg.setLeafSize(leaf, leaf, leaf);
    vg.setInputCloud(in);
    vg.filter(*out);
    return out;
}

}  // namespace

struct LoopChecker::Scans
{
    std::vector<Cloud::Ptr> scans;  // voxel scan_voxel, as LoopCloser keeps them
};

LoopChecker::LoopChecker(const Params& p, const OdomConsistencyParams& oc,
                         const solid::backend::LoopClosingParams& lc, bool keep_scans)
    : p_(p), oc_(oc), lc_(lc), keep_scans_(keep_scans || oc.enable), scans_(new Scans)
{
}

LoopChecker::~LoopChecker() = default;

void LoopChecker::addKeyframe(const Cloud& scan)
{
    if (keep_scans_)
        scans_->scans.push_back(voxel(Cloud::ConstPtr(new Cloud(scan)), lc_.scan_voxel));
}

// LoopCloser::try_loop up to its acceptance (loop_closer.cpp: Impl::submap and the GICP of both yaw signs), line by
// line, so the result is the one try_loop gets from the same poses (test_intra.cpp RegisterLoopIsTryLoop).
solid::backend::LoopResult LoopChecker::registerLoop(const std::vector<Eigen::Isometry3d>& poses, std::size_t query,
                                                     std::size_t match, double yaw_rad) const
{
    const auto& scans = scans_->scans;
    solid::backend::LoopResult r;
    r.query = query;
    r.match = match;
    if (query >= scans.size() || match >= scans.size() || poses.size() < scans.size())
        return r;
    const auto submap = [&](std::size_t i, int n) {
        Cloud::Ptr out(new Cloud);
        const Eigen::Isometry3d inv = poses[i].inverse();
        const long lo = std::max<long>(0, static_cast<long>(i) - n);
        const long hi = std::min<long>(static_cast<long>(scans.size()) - 1, static_cast<long>(i) + n);
        for (long k = lo; k <= hi; ++k) {
            Cloud tmp;
            pcl::transformPointCloud(*scans[k], tmp, (inv * poses[k]).matrix().cast<float>());
            *out += tmp;
        }
        return voxel(out, lc_.icp_voxel);
    };
    pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI> gicp;
    gicp.setMaxCorrespondenceDistance(lc_.icp_max_dist);
    gicp.setMaximumIterations(50);
    gicp.setTransformationEpsilon(1e-6);
    gicp.setInputSource(submap(query, lc_.submap_keyframes));
    gicp.setInputTarget(submap(match, lc_.submap_keyframes));
    for (double yaw : {yaw_rad, -yaw_rad}) {
        Cloud aligned;
        gicp.align(aligned,
                   Eigen::Affine3f(Eigen::AngleAxisf(static_cast<float>(yaw), Eigen::Vector3f::UnitZ())).matrix());
        if (!gicp.hasConverged())
            continue;
        const double fit = gicp.getFitnessScore(lc_.icp_max_dist);
        if (r.fitness < 0.0 || fit < r.fitness) {
            r.fitness = fit;
            r.T_match_query.matrix() = gicp.getFinalTransformation().cast<double>();
        }
    }
    r.accepted = r.fitness >= 0.0 && r.fitness < lc_.icp_max_fitness;
    return r;
}

CheckedLoop LoopChecker::tryLoop(solid::backend::LoopCloser& closer, const Candidate& c) const
{
    CheckedLoop out;
    out.result.query = c.query_id;
    out.result.match = c.match_id;
    // by value: try_loop re-optimizes closer.poses()
    const Eigen::Isometry3d query = closer.poses()[c.query_id], match = closer.poses()[c.match_id];
    out.within_radius = withinLoopRadius(p_, query, match);
    if (!out.within_radius)
        return out;
    if (!oc_.enable) {  // as before
        out.result = closer.try_loop(c.query_id, c.match_id, c.yaw_rad);
        return out;
    }
    out.yaw = checkOdomYaw(oc_, c.yaw_rad, query, match);
    if (!out.yaw.ok) {
        out.rejected = "odom_yaw_inconsistent";
        return out;
    }
    out.result = registerLoop(closer.poses(), c.query_id, c.match_id, c.yaw_rad);
    if (!out.result.accepted)  // GICP did not converge, or the fitness limit: as try_loop
        return out;
    out.has_translation = true;
    out.translation = checkOdomTranslation(oc_, out.result.T_match_query, query, match);
    if (!out.translation.ok) {
        out.result.accepted = false;
        out.rejected = "odom_translation_inconsistent";
        return out;
    }
    out.result = closer.try_loop(c.query_id, c.match_id, c.yaw_rad);  // registers again and adds the loop
    return out;
}

CheckedLoop LoopChecker::tryLoop(LevelPoseGraph& graph, const Candidate& c) const
{
    CheckedLoop out;
    out.result.query = c.query_id;
    out.result.match = c.match_id;
    const Eigen::Isometry3d query = graph.poses()[c.query_id], match = graph.poses()[c.match_id];
    out.within_radius = withinLoopRadius(p_, query, match);
    if (!out.within_radius)
        return out;
    if (oc_.enable) {
        out.yaw = checkOdomYaw(oc_, c.yaw_rad, query, match);
        if (!out.yaw.ok) {
            out.rejected = "odom_yaw_inconsistent";
            return out;
        }
    }
    out.result = registerLoop(graph.poses(), c.query_id, c.match_id, c.yaw_rad);
    if (!out.result.accepted)
        return out;
    if (oc_.enable) {
        out.has_translation = true;
        out.translation = checkOdomTranslation(oc_, out.result.T_match_query, query, match);
        if (!out.translation.ok) {
            out.result.accepted = false;
            out.rejected = "odom_translation_inconsistent";
            return out;
        }
    }
    graph.addLoop(out.result);
    return out;
}

}  // namespace intra
}  // namespace skid_slam
