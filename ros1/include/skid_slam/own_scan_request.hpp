#pragma once
// The request skidMergeNode sends its own keyframe node (/<robot>/skid/scan_req) for the dense scan of one of its own
// keyframes, filled from that keyframe's descriptor. The keyframe node (skid_keyframe official_keyframe_adapter)
// answers only if every identity field matches its cache entry (skid_keyframe/scan_match.hpp): keyframe id, origin
// epoch, source stamp, origin source stamp, local map frame, sensor frame, pose reference "local_origin".
#include <cstdint>
#include <string>
#include <skid_msgs/CommergeDescriptor.h>
#include <skid_msgs/CommergeScanRequest.h>

namespace skid_slam::ros1 {

inline skid_msgs::CommergeScanRequest ownScanRequest(const skid_msgs::CommergeDescriptor& d, std::uint64_t request_id,
                                                     const std::string& robot, const ros::Time& now)
{
    skid_msgs::CommergeScanRequest q;
    q.header.stamp = now;
    q.header.frame_id = d.local_map_frame;
    q.request_id = request_id;
    q.target_robot_id = robot;
    q.target_keyframe_id = d.keyframe_id;
    q.target_source_stamp = d.source_stamp;
    q.target_map_frame = d.local_map_frame;
    q.target_sensor_frame = d.sensor_frame;
    q.target_origin_epoch = d.origin_epoch;
    q.target_origin_source_stamp = d.origin_source_stamp;
    q.target_pose_reference_mode = d.pose_reference_mode;
    return q;
}

}  // namespace skid_slam::ros1
