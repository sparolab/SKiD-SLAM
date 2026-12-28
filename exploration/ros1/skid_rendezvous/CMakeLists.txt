cmake_minimum_required(VERSION 3.16)
project(skid_rendezvous)
# RSSI-gradient exploration before the maps are merged: RSSI gradient estimation, the TARE viewpoint cue,
# the active merge policy, and the exploration node that drives the robots toward each other.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS geometry_msgs skid_aerial_navigation skid_msgs skid_rf_sim nav_msgs roscpp
                                        sensor_msgs std_msgs visualization_msgs)
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES rssi_gradient_policy
  CATKIN_DEPENDS geometry_msgs skid_aerial_navigation skid_msgs skid_rf_sim nav_msgs roscpp sensor_msgs std_msgs
                 visualization_msgs
)
include_directories(include ${catkin_INCLUDE_DIRS} ${JSONCPP_INCLUDE_DIRS})

add_library(rssi_gradient_policy src/rssi_gradient.cpp src/rssi_grid.cpp src/gradient_paths.cpp
  src/active_merge_policy.cpp)
add_dependencies(rssi_gradient_policy ${catkin_EXPORTED_TARGETS})
target_link_libraries(rssi_gradient_policy ${JSONCPP_LIBRARIES} ${catkin_LIBRARIES})

add_executable(rssi_gradient_exploration_node src/rssi_gradient_exploration_node.cpp)
add_dependencies(rssi_gradient_exploration_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(rssi_gradient_exploration_node rssi_gradient_policy ${catkin_LIBRARIES})

# RSSI inlet of a GBPlanner 3 / CUTE robot (SKID_RSSI_GBPLANNER): TARE's arrival judge and cue contract, compiled
# in unchanged. The two headers come from exploration/common/rendezvous (taken unchanged out of the source stack's TARE
# patch), not from a TARE tree. The real path is used: the workspace links this folder.
get_filename_component(_this_dir "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
set(SKIDPP_RENDEZVOUS_INCLUDE "${_this_dir}/../../common/rendezvous/include")
if(NOT EXISTS "${SKIDPP_RENDEZVOUS_INCLUDE}/local_coverage_planner/rf_arrival_state.h")
  message(FATAL_ERROR "rendezvous headers not found in ${SKIDPP_RENDEZVOUS_INCLUDE}")
endif()
add_executable(rssi_planner_inlet_node src/rssi_planner_inlet_node.cpp)
add_dependencies(rssi_planner_inlet_node ${catkin_EXPORTED_TARGETS})
target_include_directories(rssi_planner_inlet_node PRIVATE "${SKIDPP_RENDEZVOUS_INCLUDE}")
target_link_libraries(rssi_planner_inlet_node ${JSONCPP_LIBRARIES} ${catkin_LIBRARIES})
install(TARGETS rssi_planner_inlet_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  foreach(test_name test_rssi_gradient test_rssi_grid test_rssi_viewpoint_cue test_gradient_paths test_active_merge_policy test_experiment_controls test_controller_log_guard test_rssi_anchor_fit
                    test_whole_team_hold test_wait_excursion)
    catkin_add_gtest(${test_name} test/${test_name}.cpp)
    if(TARGET ${test_name})
      add_dependencies(${test_name} ${catkin_EXPORTED_TARGETS})
      target_link_libraries(${test_name} rssi_gradient_policy gtest_main ${catkin_LIBRARIES})
    endif()
  endforeach()
  # the controller's own-merge check fed with the per-robot merge node's state (skid_slam/merge_state.hpp, header only)
  find_package(skid_slam REQUIRED)
  catkin_add_gtest(test_own_merge_check test/test_own_merge_check.cpp)
  if(TARGET test_own_merge_check)
    add_dependencies(test_own_merge_check ${catkin_EXPORTED_TARGETS})
    target_include_directories(test_own_merge_check PRIVATE ${skid_slam_INCLUDE_DIRS})
    target_link_libraries(test_own_merge_check gtest_main ${catkin_LIBRARIES})
  endif()
endif()

install(TARGETS rssi_gradient_policy rssi_gradient_exploration_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
