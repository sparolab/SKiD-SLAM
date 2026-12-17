cmake_minimum_required(VERSION 3.0.2)
project(hexplore_energy)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  gazebo_msgs
  geometry_msgs
  message_generation
  nav_msgs
  roscpp
  sensor_msgs
  std_msgs
  tf2
  visualization_msgs
)
find_package(gazebo REQUIRED)

# gazebo_ros_battery is not released as a Noetic binary package.  Keep the
# standalone Gazebo consumer buildable by default, but automatically use the
# actual CTU BatteryConsumerBase/cras_msgs ABI when both source dependencies
# are present in the overlay. Set this cache variable to ON to make absence a
# configuration error, or OFF to force the standalone transport adapter.

add_message_files(FILES
  EnergyState.msg
  PathEnergyPrediction.msg
  PowerBreakdown.msg
)

add_service_files(FILES
  AcknowledgeTaskRelay.srv
  EnableCharging.srv
  EstimatePathEnergy.srv
  RequestEnergyReturn.srv
  ResetBattery.srv
  SetBatterySoc.srv
  SetCharger.srv
  SetExplorationAssignment.srv
  SetTerrainProfile.srv
)

generate_messages(DEPENDENCIES geometry_msgs nav_msgs std_msgs)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES scout_energy_core scout_energy_runtime
  CATKIN_DEPENDS gazebo_msgs geometry_msgs message_runtime nav_msgs roscpp
                 sensor_msgs std_msgs tf2 visualization_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${GAZEBO_INCLUDE_DIRS}
)
link_directories(${GAZEBO_LIBRARY_DIRS})

add_library(scout_energy_core
  src/energy_mission_manager.cpp
  src/exploration_assignment_ledger.cpp
  src/path_energy_predictor.cpp
  src/pose_reference_contract.cpp
  src/scout_skid_steer_power_model.cpp
  src/stop_arbiter.cpp
  src/tremblay_li_ion_battery_model.cpp
)
add_dependencies(scout_energy_core ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_library(scout_energy_runtime
  src/aede_kinematic_state_provider.cpp
  src/gazebo_dynamics_state_provider.cpp
  src/runtime_state_provider.cpp
)
add_dependencies(scout_energy_runtime ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(scout_energy_runtime scout_energy_core ${catkin_LIBRARIES})

add_executable(energy_system_node src/energy_system_node.cpp)
add_dependencies(energy_system_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(energy_system_node scout_energy_runtime scout_energy_core ${catkin_LIBRARIES})

add_executable(stop_arbiter_node src/stop_arbiter_node.cpp)
add_dependencies(stop_arbiter_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(stop_arbiter_node scout_energy_core ${catkin_LIBRARIES})

add_executable(speed_arbiter_node src/speed_arbiter_node.cpp)
add_dependencies(speed_arbiter_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(speed_arbiter_node ${catkin_LIBRARIES})

add_executable(energy_waypoint_mux src/energy_waypoint_mux.cpp)
add_dependencies(energy_waypoint_mux ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(energy_waypoint_mux scout_energy_core ${catkin_LIBRARIES})

add_executable(tare_graph_return_planner src/tare_graph_return_planner.cpp)
add_dependencies(tare_graph_return_planner ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(tare_graph_return_planner scout_energy_core ${catkin_LIBRARIES})

add_executable(tare_exploration_input_gate
  src/tare_exploration_input_gate.cpp)
add_dependencies(tare_exploration_input_gate
  ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(tare_exploration_input_gate ${catkin_LIBRARIES})


if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)

  foreach(test_name
      test_power_model
      test_battery_model
      test_path_energy_predictor
      test_pose_reference_contract
      test_runtime_state_provider
      test_energy_mission_manager
      test_exploration_assignment_ledger
      test_stop_arbiter)
    catkin_add_gtest(${test_name}
      test/${test_name}.cpp
      test/gtest_main.cpp)
    if(TARGET ${test_name})
      add_dependencies(${test_name} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
      target_link_libraries(${test_name} scout_energy_runtime scout_energy_core ${catkin_LIBRARIES})
    endif()
  endforeach()

  add_rostest(test/energy_three_robot_integration.test)
  add_rostest(test/energy_graph_return_integration.test)
  add_rostest(test/tare_graph_refresh_diagnostics.test)
  add_rostest(test/energy_local_frame_contract.test)
  add_rostest(test/gazebo_inertial_service_contract.test)
  add_rostest(test/stop_arbiter_node_integration.test)
  add_rostest(test/runtime_state_fail_safe.test)
endif()


install(TARGETS
    scout_energy_core scout_energy_runtime
    energy_system_node stop_arbiter_node speed_arbiter_node
    energy_waypoint_mux tare_graph_return_planner
    tare_exploration_input_gate
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
