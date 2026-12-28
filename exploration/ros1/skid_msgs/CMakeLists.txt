cmake_minimum_required(VERSION 3.16)
project(skid_msgs)
# SKiD-SLAM++ messages, taken over unchanged from the source stack (see exploration/README): the merge messages
# (descriptors, scan requests and responses, registration results, map merge state, pose reference status) and the
# exploration messages the aerial navigation reads (RevisionedCloud and its companions).

find_package(catkin REQUIRED COMPONENTS geometry_msgs message_generation nav_msgs sensor_msgs std_msgs)

add_message_files(FILES
  CommergeDescriptor.msg
  CommergeMapDisplaySnapshot.msg
  CommergeMapMergeState.msg
  CommergeMapStatus.msg
  CommergeMapUpdate.msg
  CommergeRegistrationResult.msg
  CommergeScanRequest.msg
  CommergeScanResponse.msg
  PoseReferenceStatus.msg
  Edge.msg
  Cell.msg
  ExplorationInfo.msg
  ValidatedRoadmap.msg
  ObservedVoxels.msg
  RevisionedOdometry.msg
  RevisionedPoint.msg
  RevisionedCloud.msg
  CooperativePlan.msg
)
generate_messages(DEPENDENCIES geometry_msgs nav_msgs sensor_msgs std_msgs)

catkin_package(CATKIN_DEPENDS geometry_msgs message_runtime nav_msgs sensor_msgs std_msgs)
