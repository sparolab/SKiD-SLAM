cmake_minimum_required(VERSION 3.16)
project(skid_msgs)
# SKiD-SLAM++ messages (ROS 2 twin of exploration/envs/common/ros1/skid_msgs): the same 18 messages with the same
# names and fields. The only change is ROS 1's builtin `time`, which is builtin_interfaces/Time here.

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CommergeDescriptor.msg"
  "msg/CommergeMapDisplaySnapshot.msg"
  "msg/CommergeMapMergeState.msg"
  "msg/CommergeMapStatus.msg"
  "msg/CommergeMapUpdate.msg"
  "msg/CommergeRegistrationResult.msg"
  "msg/CommergeScanRequest.msg"
  "msg/CommergeScanResponse.msg"
  "msg/PoseReferenceStatus.msg"
  "msg/Edge.msg"
  "msg/Cell.msg"
  "msg/ExplorationInfo.msg"
  "msg/ValidatedRoadmap.msg"
  "msg/ObservedVoxels.msg"
  "msg/RevisionedOdometry.msg"
  "msg/RevisionedPoint.msg"
  "msg/RevisionedCloud.msg"
  "msg/CooperativePlan.msg"
  DEPENDENCIES builtin_interfaces geometry_msgs nav_msgs sensor_msgs std_msgs
)

if(BUILD_TESTING)
  # Every ROS 1 message exists here with the same field names and types (time -> builtin_interfaces/Time).
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_msg_parity test/test_msg_parity.py
    ENV SKID_MSGS_ROS1_DIR=${CMAKE_CURRENT_SOURCE_DIR}/../../envs/common/ros1/skid_msgs/msg)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
