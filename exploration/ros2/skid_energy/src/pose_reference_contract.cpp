// ROS 2 copy of the ROS 1 skid_energy source of the same name: identical except the ROS 2 message types (nav_msgs::msg::Path, geometry_msgs::msg::Pose*).
#include "skid_energy/ros2/pose_reference_contract.hpp"

#include <cctype>
#include <cmath>
#include <cstddef>
#include <string>

namespace skid_energy {

namespace {

bool Finite(double value) { return std::isfinite(value); }

bool FinitePose(const geometry_msgs::msg::Pose& pose) {
  return Finite(pose.position.x) && Finite(pose.position.y) &&
         Finite(pose.position.z) && Finite(pose.orientation.x) &&
         Finite(pose.orientation.y) && Finite(pose.orientation.z) &&
         Finite(pose.orientation.w);
}

}  // namespace

bool ValidFunctionalFrameId(const std::string& frame_id) {
  if (frame_id.empty() || frame_id.front() == '/' ||
      frame_id.back() == '/') {
    return false;
  }
  bool previous_was_slash = false;
  for (const unsigned char character : frame_id) {
    if (std::isspace(character) || std::iscntrl(character)) return false;
    const bool slash = character == '/';
    if (slash && previous_was_slash) return false;
    previous_was_slash = slash;
  }
  return true;
}

bool ValidPoseReferenceMode(const std::string& pose_reference_mode) {
  return pose_reference_mode == "global_known" ||
         pose_reference_mode == "local_origin";
}

bool ValidPoseReferenceContract(const std::string& pose_reference_mode,
                                const std::string& expected_frame_id,
                                const std::string& robot_namespace) {
  if (!ValidPoseReferenceMode(pose_reference_mode) ||
      !ValidFunctionalFrameId(expected_frame_id)) {
    return false;
  }
  if (pose_reference_mode == "global_known") return true;

  std::size_t first = 0U;
  while (first < robot_namespace.size() && robot_namespace[first] == '/') {
    ++first;
  }
  std::size_t last = robot_namespace.size();
  while (last > first && robot_namespace[last - 1U] == '/') --last;
  if (first == last) return false;
  const std::string canonical_namespace =
      robot_namespace.substr(first, last - first);
  if (!ValidFunctionalFrameId(canonical_namespace)) return false;
  const std::string prefix = canonical_namespace + "/";
  return expected_frame_id.size() > prefix.size() &&
         expected_frame_id.compare(0U, prefix.size(), prefix) == 0;
}

bool FrameMatchesExpected(const std::string& frame_id,
                          const std::string& expected_frame_id) {
  return ValidFunctionalFrameId(frame_id) &&
         ValidFunctionalFrameId(expected_frame_id) &&
         frame_id == expected_frame_id;
}

bool ValidFramedPath(const nav_msgs::msg::Path& path,
                     const std::string& expected_frame_id,
                     bool require_nonzero_segment) {
  if (!FrameMatchesExpected(path.header.frame_id, expected_frame_id) ||
      path.poses.size() < 2U) {
    return false;
  }
  bool have_nonzero_segment = false;
  for (std::size_t index = 0; index < path.poses.size(); ++index) {
    const auto& pose = path.poses[index];
    if (pose.header.frame_id != path.header.frame_id ||
        !FinitePose(pose.pose)) {
      return false;
    }
    if (index > 0U) {
      const auto& point = pose.pose.position;
      const auto& previous = path.poses[index - 1U].pose.position;
      const double dx = point.x - previous.x;
      const double dy = point.y - previous.y;
      const double dz = point.z - previous.z;
      const double length_squared = dx * dx + dy * dy + dz * dz;
      if (!Finite(length_squared)) return false;
      have_nonzero_segment =
          have_nonzero_segment || length_squared > 1.0e-18;
    }
  }
  return !require_nonzero_segment || have_nonzero_segment;
}

}  // namespace skid_energy
