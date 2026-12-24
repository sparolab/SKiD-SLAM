# skid_rendezvous (ROS 2): RSSI-gradient exploration before the maps are merged. Twin of
# exploration/envs/common/ros1/skid_rendezvous: the same library and nodes (rssi_gradient_policy,
# rssi_gradient_exploration_node, rssi_planner_inlet_node) with the same names, topics and parameters.
#
# The ROS 1 package's ROS-free sources, headers and tests are compiled in place (SKID_RENDEZVOUS_ROS1_DIR), not
# copied. Only the files that include ROS 1 messages have ROS 2 copies here: active_merge_policy.hpp/.cpp and
# own_merge_check.hpp (the merge messages, skid_msgs) and test_active_merge_policy.cpp. include/ comes BEFORE the ROS 1
# include directory, so the ROS 1 fleet_merge_evidence.hpp (read in place) includes the ROS 2 active_merge_policy.hpp.
cmake_minimum_required(VERSION 3.16)
project(skid_rendezvous LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(skid_msgs REQUIRED)
find_package(skid_rf_sim REQUIRED)
find_package(skid_aerial_navigation REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)

get_filename_component(SKID_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
set(SKID_RENDEZVOUS_ROS1_DIR "${SKID_REPO_ROOT}/exploration/envs/common/ros1/skid_rendezvous")
# TARE's arrival judge and cue contract (header only), as the ROS 1 package reads them
set(SKIDPP_RENDEZVOUS_INCLUDE "${SKID_REPO_ROOT}/exploration/envs/common/rendezvous/include")
foreach(required "${SKID_RENDEZVOUS_ROS1_DIR}/src/rssi_gradient.cpp"
                 "${SKIDPP_RENDEZVOUS_INCLUDE}/local_coverage_planner/rf_arrival_state.h")
  if(NOT EXISTS "${required}")
    message(FATAL_ERROR "skid_rendezvous: ${required} not found")
  endif()
endforeach()

# The ROS 1 rssi_gradient_policy: three ROS-free sources in place, the active-merge policy from its ROS 2 copy
add_library(rssi_gradient_policy
  ${SKID_RENDEZVOUS_ROS1_DIR}/src/rssi_gradient.cpp
  ${SKID_RENDEZVOUS_ROS1_DIR}/src/rssi_grid.cpp
  ${SKID_RENDEZVOUS_ROS1_DIR}/src/gradient_paths.cpp
  src/active_merge_policy.cpp)
set_target_properties(rssi_gradient_policy PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(rssi_gradient_policy BEFORE PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${SKID_RENDEZVOUS_ROS1_DIR}/include
  ${JSONCPP_INCLUDE_DIRS})
target_link_libraries(rssi_gradient_policy Eigen3::Eigen ${JSONCPP_LIBRARIES})
ament_target_dependencies(rssi_gradient_policy builtin_interfaces geometry_msgs sensor_msgs skid_msgs)

add_executable(rssi_gradient_exploration_node src/rssi_gradient_exploration_node.cpp)
target_link_libraries(rssi_gradient_exploration_node rssi_gradient_policy)
ament_target_dependencies(rssi_gradient_exploration_node rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs
  visualization_msgs skid_msgs skid_rf_sim skid_aerial_navigation)

# RSSI inlet of a GBPlanner 3 / CUTE robot: the ROS 1 package's wait_excursion.hpp / whole_team_hold.hpp and TARE's
# two headers, all header only; no policy library (as in ROS 1)
add_executable(rssi_planner_inlet_node src/rssi_planner_inlet_node.cpp)
target_include_directories(rssi_planner_inlet_node BEFORE PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${SKID_RENDEZVOUS_ROS1_DIR}/include
  "${SKIDPP_RENDEZVOUS_INCLUDE}"
  ${JSONCPP_INCLUDE_DIRS})
target_link_libraries(rssi_planner_inlet_node ${JSONCPP_LIBRARIES})
ament_target_dependencies(rssi_planner_inlet_node rclcpp builtin_interfaces geometry_msgs nav_msgs std_msgs)

install(TARGETS rssi_gradient_policy
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS rssi_gradient_exploration_node rssi_planner_inlet_node RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  # The ROS 1 package's ROS-free gtests, in place (ament_add_gtest links gtest_main; none has its own main)
  foreach(test_name test_rssi_gradient test_rssi_grid test_rssi_viewpoint_cue test_gradient_paths
                    test_experiment_controls test_controller_log_guard test_rssi_anchor_fit test_whole_team_hold
                    test_wait_excursion)
    ament_add_gtest(${test_name} ${SKID_RENDEZVOUS_ROS1_DIR}/test/${test_name}.cpp)
    target_link_libraries(${test_name} rssi_gradient_policy)
  endforeach()
  # Its ROS 2 copy: the same tests on the ROS 2 merge messages. The recorded-run replays skip unless
  # ACTIVE_MERGE_REPLAY_ROOT / ACTIVE_MERGE_CAMPUS_REPLAY_RUN are set, as in ROS 1.
  ament_add_gtest(test_active_merge_policy test/test_active_merge_policy.cpp)
  target_link_libraries(test_active_merge_policy rssi_gradient_policy)
  # test_own_merge_check is not ported: it builds the state with skid_slam/merge_state.hpp, which is ROS 1 code
  # (ros1/include/skid_slam, ros::Time and ROS 1 messages) and has no ROS 2 twin yet. README.md.

  # Each node on synthetic inputs (wall time, no simulator)
  add_launch_test(test/test_rssi_gradient_exploration_launch.py TIMEOUT 120)
  add_launch_test(test/test_rssi_planner_inlet_launch.py TIMEOUT 120)
endif()

ament_package()
