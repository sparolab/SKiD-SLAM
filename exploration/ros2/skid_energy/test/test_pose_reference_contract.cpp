// ROS 2 copy of the ROS 1 test of the same name: identical except the ROS 2 message types (nav_msgs::msg::Path, geometry_msgs::msg::Pose*).
#include <limits>
#include <string>

#include <gtest/gtest.h>
#include <nav_msgs/msg/path.hpp>

#include "skid_energy/ros2/pose_reference_contract.hpp"

namespace skid_energy {
namespace {

nav_msgs::msg::Path MakePath(const std::string& frame_id) {
  nav_msgs::msg::Path path;
  path.header.frame_id = frame_id;
  for (double x : {0.0, 1.0}) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = x;
    // Official TARE may leave this quaternion at zero; the contract requires
    // finite pose values, not an orientation semantic it does not provide.
    path.poses.push_back(pose);
  }
  return path;
}

TEST(PoseReferenceContract, AcceptsOnlyCanonicalFunctionalFrames) {
  EXPECT_TRUE(ValidFunctionalFrameId("map"));
  EXPECT_TRUE(ValidFunctionalFrameId("robot_1/map"));
  EXPECT_FALSE(ValidFunctionalFrameId(""));
  EXPECT_FALSE(ValidFunctionalFrameId("/map"));
  EXPECT_FALSE(ValidFunctionalFrameId("robot_1//map"));
  EXPECT_FALSE(ValidFunctionalFrameId("robot_1/map/"));
  EXPECT_FALSE(ValidFunctionalFrameId("scout 1/map"));
}

TEST(PoseReferenceContract, PoseReferenceModeIsClosedEnumeration) {
  EXPECT_TRUE(ValidPoseReferenceMode("global_known"));
  EXPECT_TRUE(ValidPoseReferenceMode("local_origin"));
  EXPECT_FALSE(ValidPoseReferenceMode("map"));
  EXPECT_FALSE(ValidPoseReferenceMode(""));
}

TEST(PoseReferenceContract, LocalFrameMustBelongToRobotNamespace) {
  EXPECT_TRUE(ValidPoseReferenceContract("global_known", "map", "/robot1"));
  EXPECT_TRUE(ValidPoseReferenceContract("global_known", "world_map",
                                         "/fleet/robot1"));
  EXPECT_TRUE(ValidPoseReferenceContract("local_origin", "robot1/map",
                                         "/robot1"));
  EXPECT_TRUE(ValidPoseReferenceContract("local_origin",
                                         "fleet/robot1/local_map",
                                         "/fleet/robot1/"));
  EXPECT_FALSE(
      ValidPoseReferenceContract("local_origin", "map", "/robot1"));
  EXPECT_FALSE(ValidPoseReferenceContract("local_origin", "robot2/map",
                                          "/robot1"));
  EXPECT_FALSE(ValidPoseReferenceContract("local_origin", "robot1/map", "/"));
}

TEST(PoseReferenceContract, LocalPathRequiresConsistentPoseHeaders) {
  nav_msgs::msg::Path path = MakePath("robot_1/map");
  EXPECT_TRUE(ValidFramedPath(path, "robot_1/map"));
  EXPECT_FALSE(ValidFramedPath(path, "map"));

  path.poses[1].header.frame_id = "map";
  EXPECT_FALSE(ValidFramedPath(path, "robot_1/map"));
  path.poses[1].header.frame_id.clear();
  EXPECT_FALSE(ValidFramedPath(path, "robot_1/map"));
}

TEST(PoseReferenceContract, RejectsNonFiniteAndDegeneratePaths) {
  nav_msgs::msg::Path path = MakePath("map");
  path.poses[1].pose.orientation.z =
      std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(ValidFramedPath(path, "map"));

  path = MakePath("map");
  path.poses[1].pose.position = path.poses[0].pose.position;
  EXPECT_FALSE(ValidFramedPath(path, "map"));
  EXPECT_TRUE(ValidFramedPath(path, "map", false));
}

}  // namespace
}  // namespace skid_energy
