cmake_minimum_required(VERSION 3.16)
project(hexplore_merge)
# Hexplore's merge messages only (copied from Hexplore 8cd9999, ros1/server/merge/hexplore_merge/msg). The central
# frame manager and fleet map accumulator of that package are not used here: each robot merges on its own.

find_package(catkin REQUIRED COMPONENTS geometry_msgs message_generation sensor_msgs std_msgs)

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
)
generate_messages(DEPENDENCIES geometry_msgs sensor_msgs std_msgs)

catkin_package(CATKIN_DEPENDS geometry_msgs message_runtime sensor_msgs std_msgs)
