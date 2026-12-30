# SKiD-SLAM++ link relay (ROS 1, simulation side). The link decision is SKiD core's LinkModel
# (core/src/link/link_model.cpp, no ROS), built here as a small static library from the core sources: the full
# skid_core target would also build GTSAM-dependent map fusion and the registration back ends, which the relay does
# not use.
cmake_minimum_required(VERSION 3.16)
project(skid_link_relay LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(catkin REQUIRED COMPONENTS roscpp topic_tools gazebo_msgs)
find_package(Eigen3 REQUIRED)
catkin_package()

# The SKiD-SLAM repository root, through the workspace symlink (exploration/ros1/<package>).
get_filename_component(SKID_PACKAGE_REAL "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
get_filename_component(SKID_REPO_ROOT "${SKID_PACKAGE_REAL}/../../.." ABSOLUTE)
set(SKID_CORE "${SKID_REPO_ROOT}/core")
# Routing, the hold of new topics and the positions (no ROS): one copy for ROS 1 and ROS 2, with their two gtests
set(SKID_COMMON "${SKID_REPO_ROOT}/exploration/common/skid_link_relay")
if(NOT EXISTS "${SKID_COMMON}/include/skid_link_relay/relay.hpp")
  message(FATAL_ERROR "skid_link_relay's headers not found under ${SKID_COMMON}")
endif()
if(NOT EXISTS "${SKID_CORE}/src/link/link_model.cpp")
  message(FATAL_ERROR "SKiD core link model not found under ${SKID_CORE}")
endif()

add_library(skid_link_model STATIC "${SKID_CORE}/src/link/link_model.cpp")
target_include_directories(skid_link_model PUBLIC "${SKID_CORE}/include" ${EIGEN3_INCLUDE_DIR})
set_target_properties(skid_link_model PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(skid_link_relay_node src/skid_link_relay_node.cpp)
target_include_directories(skid_link_relay_node PRIVATE "${SKID_COMMON}/include" ${catkin_INCLUDE_DIRS})
target_link_libraries(skid_link_relay_node PRIVATE skid_link_model ${catkin_LIBRARIES})
install(TARGETS skid_link_relay_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  # Routing and link_log.csv without ROS
  catkin_add_gtest(relay_core_test "${SKID_COMMON}/test/relay_core_test.cpp")
  target_include_directories(relay_core_test PRIVATE "${SKID_COMMON}/include")
  target_link_libraries(relay_core_test skid_link_model)
  # rssi link mode: positions, drops and link state, two robots driving apart
  catkin_add_gtest(relay_rssi_test "${SKID_COMMON}/test/relay_rssi_test.cpp")
  target_include_directories(relay_rssi_test PRIVATE "${SKID_COMMON}/include")
  target_link_libraries(relay_rssi_test skid_link_model)
  # Three fake robots through the node
  find_package(rostest REQUIRED)
  add_rostest(test/relay.test DEPENDENCIES skid_link_relay_node)
  # A burst on a new delivered topic arrives whole (new_topic_hold_s)
  add_rostest(test/relay_burst.test DEPENDENCIES skid_link_relay_node)
  # extra_broadcast: a further name is carried and logged like a fixed one, another name still is not
  add_rostest(test/relay_extra.test DEPENDENCIES skid_link_relay_node)
endif()
