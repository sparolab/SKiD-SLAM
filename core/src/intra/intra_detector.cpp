#include "skid_slam/intra/intra_detector.hpp"

#include <cmath>
#include <stdexcept>

namespace skid_slam {
namespace intra {

IntraDetector::IntraDetector(const Params& p) : p_(p)
{
    if (p_.descriptor == "solid")
        solid_ = std::make_unique<solid::slam::LoopDetector>(p_.base);
    else if (p_.descriptor == "inlier")
        db_ = makeInlierDatabase(p_.inlier);
    else
        throw std::invalid_argument("intra descriptor must be solid or inlier, not '" + p_.descriptor + "'");
}

IntraDetector::~IntraDetector() = default;

bool IntraDetector::isKeyframe(const Eigen::Isometry3d& pose) const
{
    if (poses_.empty())
        return true;
    const Eigen::Isometry3d d = poses_.back().inverse() * pose;
    const double angle = Eigen::AngleAxisd(d.rotation()).angle() * 180.0 / M_PI;
    return d.translation().norm() >= p_.base.keyframe_dist || angle >= p_.base.keyframe_angle_deg;
}

bool IntraDetector::process(double stamp, const Eigen::Isometry3d& odom_pose, const std::vector<Eigen::Vector3f>& pts,
                            std::vector<Candidate>& out)
{
    if (solid_) {
        std::vector<solid::slam::Loop> loops;
        if (!solid_->process(stamp, odom_pose, pts, nullptr, nullptr, loops))
            return false;
        const auto& k = solid_->keyframes().back();
        poses_.push_back(k.pose);
        stamps_.push_back(k.stamp);
        last_pts_ = solid_->last_points();
        for (const auto& l : loops)
            out.push_back({l.query_id, l.match_id, l.score, l.yaw_rad});
        return true;
    }
    const Eigen::Isometry3d pose = odom_pose * p_.base.extrinsic;
    if (p_.base.submap_scans > 1) {
        buffer_.push_back({pose, pts});
        while ((int)buffer_.size() > p_.base.submap_scans)
            buffer_.erase(buffer_.begin());
        if (p_.base.submap_max_dist > 0)
            while (buffer_.size() > 1
                   && (buffer_.front().pose.translation() - pose.translation()).norm() > p_.base.submap_max_dist)
                buffer_.erase(buffer_.begin());
    }
    if (!isKeyframe(pose))
        return false;
    std::vector<Eigen::Vector3f> merged;
    if (p_.base.submap_scans > 1) {
        const Eigen::Isometry3d inv = pose.inverse();
        for (const auto& s : buffer_) {
            const Eigen::Isometry3f T = (inv * s.pose).cast<float>();
            for (const auto& q : s.pts)
                merged.push_back(T * q);
        }
    }
    const auto c = addKeyframe(stamp, pose, p_.base.submap_scans > 1 ? merged : pts);
    out.insert(out.end(), c.begin(), c.end());
    return true;
}

std::vector<Candidate> IntraDetector::addKeyframe(double stamp, const Eigen::Isometry3d& pose,
                                                  const std::vector<Eigen::Vector3f>& pts,
                                                  const InlierDescriptor* descriptor)
{
    std::vector<Candidate> out;
    if (solid_) {  // the SOLiD detector keeps its own keyframes (its add_keyframe takes the sensor pose)
        const auto loops = solid_->add_keyframe(stamp, pose, pts);
        poses_.push_back(pose);
        stamps_.push_back(stamp);
        last_pts_ = pts;
        for (const auto& l : loops)
            out.push_back({l.query_id, l.match_id, l.score, l.yaw_rad});
        return out;
    }
    const std::size_t id = poses_.size();
    poses_.push_back(pose);
    stamps_.push_back(stamp);
    last_pts_ = pts;
    KeyframeDescriptor d;
    d.type = DescriptorType::InLiER;
    d.inlier = descriptor ? *descriptor : encodeInlier(pts, p_.inlier_voxel);
    if (!d.inlier.empty() && db_->size() > 0) {
        for (const auto& c : db_->query(d)) {  // sorted by score, gated by min_score
            out.push_back({id, (std::size_t)c.id, c.score, c.yaw_rad});
            if ((int)out.size() >= p_.base.max_candidates)
                break;
        }
    }
    // searchable once exclude_recent keyframes old (as solid::slam::LoopDetector)
    pending_.emplace_back(id, d);
    while ((int)pending_.size() > p_.base.exclude_recent) {
        if (!pending_.front().second.inlier.empty())
            db_->add((int)pending_.front().first, pending_.front().second);
        pending_.erase(pending_.begin());
    }
    return out;
}

}  // namespace intra
}  // namespace skid_slam
