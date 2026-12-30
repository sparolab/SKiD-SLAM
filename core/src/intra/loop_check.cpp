#include "skid_slam/intra/loop_check.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <tuple>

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
    std::vector<JoinedCloud> kiss;  // useKiss: one point per 0.5 m cell, in the keyframe's frame
};

LoopChecker::LoopChecker(const Params& p, const OdomConsistencyParams& oc,
                         const solid::backend::LoopClosingParams& lc, bool keep_scans)
    : p_(p), oc_(oc), lc_(lc), keep_scans_(keep_scans || oc.enable), scans_(new Scans)
{
}

LoopChecker::~LoopChecker() = default;

void LoopChecker::addKeyframe(const Cloud& scan)
{
    if (kiss_) {
        JoinedCloud c;
        std::set<std::tuple<int, int, int>> seen;
        std::vector<Eigen::Vector3f> near;
        const auto cell = [](float v) { return int(std::floor(v / 0.5f)); };
        for (const auto& p : scan)
            if (seen.emplace(cell(p.x), cell(p.y), cell(p.z)).second) {
                const Eigen::Vector3f q(p.x, p.y, p.z);
                (q.norm() >= 3.0f ? c.points : near).push_back(q);
            }
        c.n_far = c.points.size();
        c.points.insert(c.points.end(), near.begin(), near.end());
        scans_->kiss.push_back(std::move(c));
        return;
    }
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

solid::backend::LoopResult LoopChecker::registerKiss(const std::vector<Eigen::Isometry3d>& poses, std::size_t query,
                                                     std::size_t match) const
{
    const auto& scans = scans_->kiss;
    solid::backend::LoopResult r;
    r.query = query;
    r.match = match;
    if (query >= scans.size() || match >= scans.size() || poses.size() < scans.size())
        return r;
    const auto joined = [&](std::size_t i) {
        std::vector<std::size_t> ks;
        const auto add = [&](std::size_t k) {
            for (const std::size_t j : ks)
                if ((poses[j].translation() - poses[k].translation()).norm() < 0.3)
                    return;
            ks.push_back(k);
        };
        add(i);
        for (const int step : {-1, 1}) {
            double path = 0;
            for (long k = long(i) + step; k >= 0 && k < long(scans.size()); k += step) {
                path += (poses[k].translation() - poses[k - step].translation()).norm();
                if (path > 5.0)
                    break;
                add(std::size_t(k));
            }
        }
        std::sort(ks.begin(), ks.end());
        std::set<std::size_t> use;  // at most ten, evenly, the first and the last kept
        const std::size_t n = ks.size();
        for (std::size_t k = 0; k < std::min<std::size_t>(n, 10); ++k)
            use.insert(n <= 10 ? ks[k] : ks[std::size_t(std::lround(double(k) * double(n - 1) / 9.0))]);
        JoinedCloud out;
        std::vector<Eigen::Vector3f> near;
        const Eigen::Isometry3d inv = poses[i].inverse();
        for (const std::size_t k : use) {
            const Eigen::Isometry3f T = (inv * poses[k]).cast<float>();
            for (std::size_t j = 0; j < scans[k].points.size(); ++j)
                (j < scans[k].n_far ? out.points : near).push_back(T * scans[k].points[j]);
        }
        out.n_far = out.points.size();
        out.points.insert(out.points.end(), near.begin(), near.end());
        return out;
    };
    const KissResult k = kiss_->align(joined(match), joined(query));
    if (!k.answered || k.error_forward < 0)
        return r;  // no transform, or the share of points was too small
    r.fitness = std::max(k.error_forward, k.error_backward);
    r.accepted = k.accepted;
    r.T_match_query = k.T_target_source;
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
    if (!oc_.enable) {  // the radius and LoopCloser only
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
    out.result = kiss_ ? registerKiss(graph.odometry(), c.query_id, c.match_id)
                       : registerLoop(graph.poses(), c.query_id, c.match_id, c.yaw_rad);
    if (!out.result.accepted)
        return out;
    if (kiss_ && oc_.enable) {
        const double yaw = yawOf(out.result.T_match_query);
        out.yaw.diff_rad = std::abs(wrapAngle(yaw - out.yaw.odom_yaw_rad));
        out.yaw.ok = out.yaw.diff_rad <= oc_.max_yaw_diff_deg * M_PI / 180.0;
        if (!out.yaw.ok) {
            out.result.accepted = false;
            out.rejected = "odom_yaw_inconsistent";
            return out;
        }
    }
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
