// ROS 2 copy of the ROS 1 skid_energy header of the same name: identical except the ROS 2 message types (nav_msgs::msg::Path, geometry_msgs::msg::Pose*).
#pragma once

#include <string>

#include <nav_msgs/msg/path.hpp>

namespace skid_energy {

// Functional frame IDs are global identifiers even when their ROS topics are
// namespaced.  Keep this validation deliberately strict so a leading slash or
// an accidental empty/duplicated namespace cannot silently become a second
// spelling of the configured mission frame.
bool ValidFunctionalFrameId(const std::string& frame_id);

bool ValidPoseReferenceMode(const std::string& pose_reference_mode);

// In local-origin mode the functional frame must be owned by the node's ROS
// namespace (for example /robot1 -> robot1/map). This prevents several
// namespaced robots from accidentally accepting one shared `map` frame.
bool ValidPoseReferenceContract(const std::string& pose_reference_mode,
                                const std::string& expected_frame_id,
                                const std::string& robot_namespace);

bool FrameMatchesExpected(const std::string& frame_id,
                          const std::string& expected_frame_id);

// A mission path is usable only when the container and every PoseStamped agree
// on one explicit frame and all pose fields are finite.  TARE uses quaternion
// fields as metadata in a few paths, so finite zero quaternions remain valid.
bool ValidFramedPath(const nav_msgs::msg::Path& path,
                     const std::string& expected_frame_id,
                     bool require_nonzero_segment = true);

}  // namespace skid_energy
