#pragma once
// ROS 2 copy of exploration/envs/common/ros1/skid_rendezvous/include/skid_rendezvous/own_merge_check.hpp: the ROS 2
// CommergeMapMergeState, and the origin stamp in seconds as ROS 1's toSec() (stamp.hpp). Otherwise unchanged.
// Per-robot mode: does this robot's own merge state hold the whole team in its own frame? Empty = yes, otherwise
// the reason. The controller's check, as a free function so a test can feed it a state from the merge node.
#include <set>
#include <string>
#include <skid_msgs/msg/commerge_map_merge_state.hpp>
#include "skid_rendezvous/rssi_gradient.hpp"
#include "skid_rendezvous/stamp.hpp"

namespace skid_rendezvous {
namespace rssi {

inline std::string ownMergeHoldsTeam(const skid_msgs::msg::CommergeMapMergeState& m, const std::string& self,
                                     const std::set<std::string>& team, bool origin_valid,
                                     const FrameIdentity& origin, const std::string& frame) {
  const auto n = m.aligned_robots.size();
  if (m.anchor_robot != self) return "anchor_is_not_this_robot";
  if (m.pose_reference_modes.size() != n || m.origin_epochs.size() != n || m.origin_source_stamps.size() != n ||
      m.local_map_frames.size() != n || m.transforms_common_from_local.size() != n)
    return "malformed_map_relationship_rows";
  if (!m.all_configured_robots_aligned) return "not_all_configured_robots_aligned";
  if (std::set<std::string>(m.aligned_robots.begin(), m.aligned_robots.end()) != team)
    return "aligned_robots_are_not_the_team";
  if (!origin_valid) return "own_origin_not_valid";
  for (std::size_t i = 0; i < n; ++i)
    if (m.aligned_robots[i] == self &&
        (m.origin_epochs[i] != origin.origin_epoch || stampSec(m.origin_source_stamps[i]) != origin.origin_source_stamp_s ||
         m.local_map_frames[i] != frame || m.pose_reference_modes[i] != "local_origin"))
      return "own_origin_mismatch";
  return {};
}

}  // namespace rssi
}  // namespace skid_rendezvous
