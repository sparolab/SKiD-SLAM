cmake_minimum_required(VERSION 3.0.2)
project(skid_energy)

# The four gates in every robot's command path (stop_arbiter_node, speed_arbiter_node, energy_waypoint_mux,
# tare_exploration_input_gate), their launch file, and the energy messages and services.
# The battery model that can drive the gates is the optional package skid_energy_model (SKID_BATTERY=on).

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  nav_msgs
  roscpp
  sensor_msgs
  std_msgs
)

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
  LIBRARIES scout_energy_core
  CATKIN_DEPENDS geometry_msgs message_runtime nav_msgs roscpp sensor_msgs std_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

# What the gates share: the stop arbitration and the pose-reference contract. skid_energy_model links it too.
add_library(scout_energy_core
  src/pose_reference_contract.cpp
  src/stop_arbiter.cpp
)
add_dependencies(scout_energy_core ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(scout_energy_core ${catkin_LIBRARIES})

add_executable(stop_arbiter_node src/stop_arbiter_node.cpp)
add_dependencies(stop_arbiter_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(stop_arbiter_node scout_energy_core ${catkin_LIBRARIES})

add_executable(speed_arbiter_node src/speed_arbiter_node.cpp)
add_dependencies(speed_arbiter_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(speed_arbiter_node ${catkin_LIBRARIES})

add_executable(energy_waypoint_mux src/energy_waypoint_mux.cpp)
add_dependencies(energy_waypoint_mux ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(energy_waypoint_mux scout_energy_core ${catkin_LIBRARIES})

add_executable(tare_exploration_input_gate
  src/tare_exploration_input_gate.cpp)
add_dependencies(tare_exploration_input_gate
  ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(tare_exploration_input_gate ${catkin_LIBRARIES})


if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)

  foreach(test_name
      test_pose_reference_contract
      test_stop_arbiter)
    catkin_add_gtest(${test_name}
      test/${test_name}.cpp
      test/gtest_main.cpp)
    if(TARGET ${test_name})
      add_dependencies(${test_name} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
      target_link_libraries(${test_name} scout_energy_core ${catkin_LIBRARIES})
    endif()
  endforeach()

  add_rostest(test/stop_arbiter_node_integration.test)
endif()


install(TARGETS
    scout_energy_core
    stop_arbiter_node speed_arbiter_node
    energy_waypoint_mux
    tare_exploration_input_gate
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
