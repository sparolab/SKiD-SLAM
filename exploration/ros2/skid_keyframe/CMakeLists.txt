# ROS 2 port of the robot-side keyframe adapter (ROS 1: exploration/ros1/skid_keyframe).
# Builds against SKiD-SLAM's thirdparty/ as the ROS 1 package does: SOLiD (solid::core) and InLiER (inlier_core).
# The ROS-free headers (commerge_types, inlier_ground, inlier_measured_ground, inlierpp_uplink) and
# test_inlier_ground.cpp are read from exploration/common/skid_keyframe, the config from the ROS 1 package;
# include/skid_keyframe/ros2/ has the two
# headers that are bound to ROS messages (contract.hpp, scan_match.hpp) on ROS 2 types.
cmake_minimum_required(VERSION 3.16)
project(skid_keyframe LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(skid_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ZLIB REQUIRED)

# The SKiD-SLAM repository root (exploration/ros2/<package>) and the ROS 1 package.
get_filename_component(SKID_PACKAGE_REAL "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
get_filename_component(SKID_REPO_ROOT "${SKID_PACKAGE_REAL}/../../.." ABSOLUTE)
set(SKID_KEYFRAME_ROS1 "${SKID_REPO_ROOT}/exploration/ros1/skid_keyframe")
set(SKID_COMMON "${SKID_REPO_ROOT}/exploration/common/skid_keyframe")
set(SKID_THIRDPARTY "${SKID_REPO_ROOT}/thirdparty")
foreach(_dep SOLiD InLiER)
  if(NOT EXISTS "${SKID_THIRDPARTY}/${_dep}/README.md")
    message(FATAL_ERROR "thirdparty/${_dep} is empty. Run: git submodule update --init thirdparty/${_dep}")
  endif()
endforeach()

set(SOLID_BUILD_BACKEND OFF CACHE BOOL "No second SLAM back end" FORCE)
set(SOLID_USE_PCL ON CACHE BOOL "" FORCE)
set(BUILD_SOLID_VERIFY OFF CACHE BOOL "" FORCE)
set(BUILD_SOLID_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory("${SKID_THIRDPARTY}/SOLiD/cpp" solid EXCLUDE_FROM_ALL)
add_subdirectory("${SKID_THIRDPARTY}/InLiER/cpp/inlier_core" inlier EXCLUDE_FROM_ALL)
set_target_properties(inlier_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# This package's include/ first: skid_keyframe/ros2/*.hpp; then the ROS-free headers, one copy for ROS 1 and ROS 2.
set(SKID_KEYFRAME_INCLUDES
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${SKID_COMMON}/include"
  "${SKID_REPO_ROOT}/core/include")
set(ros_deps rclcpp builtin_interfaces std_msgs sensor_msgs nav_msgs geometry_msgs message_filters skid_msgs)

add_executable(official_keyframe_adapter src/official_keyframe_adapter.cpp)
target_include_directories(official_keyframe_adapter PRIVATE ${SKID_KEYFRAME_INCLUDES})
ament_target_dependencies(official_keyframe_adapter ${ros_deps})
# zlib: inlierpp_uplink.hpp's deflate.
target_link_libraries(official_keyframe_adapter solid::core inlier_core Eigen3::Eigen ZLIB::ZLIB)

install(TARGETS official_keyframe_adapter DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
# The ROS 1 package's config (plain YAML, loaded by launch/adapter.launch.py).
install(DIRECTORY "${SKID_KEYFRAME_ROS1}/config" DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  # The own-scan request against the adapter's cache match, and the ROS 1 time/serialization semantics.
  ament_add_gtest(test_scan_match test/test_scan_match.cpp)
  target_include_directories(test_scan_match PRIVATE ${SKID_KEYFRAME_INCLUDES})
  ament_target_dependencies(test_scan_match std_msgs sensor_msgs geometry_msgs builtin_interfaces skid_msgs)
  target_link_libraries(test_scan_match Eigen3::Eigen)
  # InLiER's measured ground (the common test file, ROS-free).
  ament_add_gtest(test_inlier_ground "${SKID_COMMON}/test/test_inlier_ground.cpp")
  target_include_directories(test_inlier_ground PRIVATE "${SKID_COMMON}/include")
  target_link_libraries(test_inlier_ground inlier_core Eigen3::Eigen)
  # The adapter started by its launch file turns synchronized clouds and odometry into descriptors and serves a scan.
  add_launch_test(test/test_adapter_launch.py TIMEOUT 120)
  add_launch_test(test/test_shared_solid_launch.py TIMEOUT 180)
endif()

ament_package()
