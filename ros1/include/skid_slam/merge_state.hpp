#pragma once
// The per-robot merge state (/robotN/skid/map_merge/state) as skidMergeNode publishes it, header only so the
// controller's acceptance test can build the same message. Rows as the central Commerge frame manager filled them:
// one per aligned robot with its pose reference mode, origin epoch, origin stamp and local map frame. The own row
// carries this robot's origin from its latest keyframe descriptor (what the per-robot controller compares against);
// teammate rows carry their map frame only (their origin identity does not cross the link).
#include <Eigen/Geometry>
#include <map>
#include <string>
#include <vector>
#include <skid_msgs/CommergeDescriptor.h>
#include <skid_msgs/CommergeMapMergeState.h>

namespace skid_slam::ros1 {

inline geometry_msgs::Transform transformMsg(const Eigen::Matrix4d& T)
{
    geometry_msgs::Transform m;
    m.translation.x = T(0, 3); m.translation.y = T(1, 3); m.translation.z = T(2, 3);
    const Eigen::Quaterniond q(Eigen::Matrix3d(T.topLeftCorner<3, 3>()));
    m.rotation.x = q.x(); m.rotation.y = q.y(); m.rotation.z = q.z(); m.rotation.w = q.w();
    return m;
}

// frames: robot -> T_own_robot (this robot's estimate of each mate's map frame); local_map_frames: robot -> frame
// name; own: this robot's latest keyframe descriptor (null before the first).
inline skid_msgs::CommergeMapMergeState mergeState(const std::string& robot, std::size_t fleet_size,
                                                   const std::map<std::string, Eigen::Matrix4d>& frames,
                                                   const std::map<std::string, std::string>& local_map_frames,
                                                   const skid_msgs::CommergeDescriptor* own, const ros::Time& now)
{
    skid_msgs::CommergeMapMergeState s;
    s.header.stamp = now;
    auto frame = [&](const std::string& r) {
        if (r == robot && own)
            return own->local_map_frame;
        const auto f = local_map_frames.find(r);
        return f != local_map_frames.end() ? f->second : r + "/map";
    };
    s.header.frame_id = frame(robot);
    s.anchor_robot = robot;
    auto add = [&](const std::string& r, const Eigen::Matrix4d& T) {
        const bool mine = r == robot && own;
        s.aligned_robots.push_back(r);
        s.pose_reference_modes.push_back(mine ? own->pose_reference_mode : "");
        s.origin_epochs.push_back(mine ? own->origin_epoch : 0);
        s.origin_source_stamps.push_back(mine ? own->origin_source_stamp : ros::Time());
        s.local_map_frames.push_back(frame(r));
        s.transforms_common_from_local.push_back(transformMsg(T));
    };
    add(robot, Eigen::Matrix4d::Identity());
    for (const auto& [r, T] : frames)
        if (r != robot)
            add(r, T);
    s.accepted_alignment_count = s.aligned_robots.size() - 1;
    s.rejected_alignment_count = 0;
    s.all_configured_robots_aligned = s.aligned_robots.size() == fleet_size;
    s.implementation_source = "skid_merge";
    return s;
}

}  // namespace skid_slam::ros1
