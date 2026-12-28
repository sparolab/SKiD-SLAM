cmake_minimum_required(VERSION 3.16)
project(skid_energy)

# ROS 2 port of exploration/ros1/skid_energy: the messages and services, and the per-robot gates that sit between
# the planner and the path follower (stop_arbiter_node, speed_arbiter_node, energy_waypoint_mux, tare_exploration_input_gate).
# Of the optional battery model (exploration/ros1/skid_energy_model) only the ROS-free core is built here, from the
# ROS 1 sources, so that its unit tests run on ROS 2 too. Not ported: energy_system_node and the runtime state providers
# (Gazebo Classic), tare_graph_return_planner.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

set(SKID_ENERGY_ROS1_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../ros1/skid_energy)
set(SKID_ENERGY_MODEL_ROS1_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../ros1/skid_energy_model)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/EnergyState.msg
  msg/PathEnergyPrediction.msg
  msg/PowerBreakdown.msg
  srv/AcknowledgeTaskRelay.srv
  srv/EnableCharging.srv
  srv/EstimatePathEnergy.srv
  srv/RequestEnergyReturn.srv
  srv/ResetBattery.srv
  srv/SetBatterySoc.srv
  srv/SetCharger.srv
  srv/SetExplorationAssignment.srv
  srv/SetTerrainProfile.srv
  DEPENDENCIES geometry_msgs nav_msgs std_msgs)

# What the gates share, the same source as ROS 1's scout_energy_core; pose_reference_contract takes ROS messages, so
# its ROS 2 copy is in src/.
add_library(scout_energy_core STATIC
  ${SKID_ENERGY_ROS1_DIR}/src/stop_arbiter.cpp
  src/pose_reference_contract.cpp)
set_target_properties(scout_energy_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(scout_energy_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include ${SKID_ENERGY_ROS1_DIR}/include)
ament_target_dependencies(scout_energy_core nav_msgs geometry_msgs)

foreach(node stop_arbiter_node speed_arbiter_node energy_waypoint_mux tare_exploration_input_gate)
  add_executable(${node} src/${node}.cpp)
  target_link_libraries(${node} scout_energy_core)
  ament_target_dependencies(${node} rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs)
  install(TARGETS ${node} DESTINATION lib/${PROJECT_NAME})
endforeach()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  # the ROS 1 packages' ROS-free tests, in place: the gates' part, and the battery model's ROS-free core, which is
  # built only for these tests (no node of this package links it)
  ament_add_gtest(test_stop_arbiter ${SKID_ENERGY_ROS1_DIR}/test/test_stop_arbiter.cpp)
  target_link_libraries(test_stop_arbiter scout_energy_core)
  add_library(scout_energy_model STATIC
    ${SKID_ENERGY_MODEL_ROS1_DIR}/src/energy_mission_manager.cpp
    ${SKID_ENERGY_MODEL_ROS1_DIR}/src/exploration_assignment_ledger.cpp
    ${SKID_ENERGY_MODEL_ROS1_DIR}/src/path_energy_predictor.cpp
    ${SKID_ENERGY_MODEL_ROS1_DIR}/src/scout_skid_steer_power_model.cpp
    ${SKID_ENERGY_MODEL_ROS1_DIR}/src/tremblay_li_ion_battery_model.cpp)
  target_include_directories(scout_energy_model PUBLIC ${SKID_ENERGY_MODEL_ROS1_DIR}/include)
  foreach(test_name test_power_model test_battery_model test_path_energy_predictor test_energy_mission_manager
                    test_exploration_assignment_ledger)
    ament_add_gtest(${test_name} ${SKID_ENERGY_MODEL_ROS1_DIR}/test/${test_name}.cpp)
    target_link_libraries(${test_name} scout_energy_model)
  endforeach()
  ament_add_gtest(test_pose_reference_contract test/test_pose_reference_contract.cpp)
  target_link_libraries(test_pose_reference_contract scout_energy_core)
  add_launch_test(test/test_stop_arbiter_launch.py TIMEOUT 60)
  add_launch_test(test/test_waypoint_mux_launch.py TIMEOUT 90)
  add_launch_test(test/test_speed_gate_launch.py TIMEOUT 60)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
