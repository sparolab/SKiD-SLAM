#pragma once
// Does a cached keyframe scan answer a scan request? The adapter's check, unchanged, as a function a test can call:
// the request's side (target or source, by robot id) must name the cached keyframe with the same origin epoch,
// source stamp, origin source stamp, local map frame and sensor frame, pose reference "local_origin".
#include <string>
#include <skid_msgs/CommergeScanRequest.h>
#include <skid_msgs/CommergeScanResponse.h>

namespace skid_keyframe {

inline bool scanMatches(const skid_msgs::CommergeScanResponse& cached, const skid_msgs::CommergeScanRequest& r,
                        bool target)
{
  const auto epoch = target ? r.target_origin_epoch : r.source_origin_epoch;
  const auto stamp = target ? r.target_source_stamp : r.source_source_stamp;
  const auto origin = target ? r.target_origin_source_stamp : r.source_origin_source_stamp;
  const auto& frame = target ? r.target_map_frame : r.source_map_frame;
  const auto& sensor = target ? r.target_sensor_frame : r.source_sensor_frame;
  const auto& mode = target ? r.target_pose_reference_mode : r.source_pose_reference_mode;
  return cached.origin_epoch == epoch && cached.source_stamp == stamp && cached.origin_source_stamp == origin &&
         cached.local_map_frame == frame && cached.sensor_frame == sensor && mode == "local_origin";
}

}  // namespace skid_keyframe
