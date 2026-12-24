# SKiD-SLAM++ link relay (ROS 2, simulation side). Twin of exploration/envs/common/ros1/skid_link_relay: the routing,
# the hold and the positions are that package's ROS-free headers (read through the include path, not copied), the
# link decision is SKiD core's LinkModel (core/src/link/link_model.cpp), built here as a small static library.
cmake_minimum_required(VERSION 3.16)
project(skid_link_relay LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

get_filename_component(SKID_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
set(SKID_CORE "${SKID_REPO_ROOT}/core")
set(SKID_ROS1_PKG "${SKID_REPO_ROOT}/exploration/envs/common/ros1/skid_link_relay")
if(NOT EXISTS "${SKID_CORE}/src/link/link_model.cpp")
  message(FATAL_ERROR "SKiD core link model not found under ${SKID_CORE}")
endif()

add_library(skid_link_model STATIC "${SKID_CORE}/src/link/link_model.cpp")
target_include_directories(skid_link_model PUBLIC "${SKID_CORE}/include" ${EIGEN3_INCLUDE_DIR})
set_target_properties(skid_link_model PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(skid_link_relay_node src/skid_link_relay_node.cpp)
target_include_directories(skid_link_relay_node PRIVATE "${SKID_ROS1_PKG}/include")
target_link_libraries(skid_link_relay_node skid_link_model)
ament_target_dependencies(skid_link_relay_node rclcpp tf2_msgs)
install(TARGETS skid_link_relay_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # The ROS 1 package's ROS-free tests, run on the same headers (routing and link_log.csv; rssi mode)
  ament_add_gtest(relay_core_test "${SKID_ROS1_PKG}/test/relay_core_test.cpp")
  target_include_directories(relay_core_test PRIVATE "${SKID_ROS1_PKG}/include")
  target_link_libraries(relay_core_test skid_link_model)
  ament_add_gtest(relay_rssi_test "${SKID_ROS1_PKG}/test/relay_rssi_test.cpp")
  target_include_directories(relay_rssi_test PRIVATE "${SKID_ROS1_PKG}/include")
  target_link_libraries(relay_rssi_test skid_link_model)
  # The two rostests as launch tests: three fake robots through the node; a burst on a new topic arrives whole
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_relay_launch.py TIMEOUT 120)
  add_launch_test(test/test_burst_launch.py TIMEOUT 120)
endif()

ament_package()
