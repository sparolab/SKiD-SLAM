cmake_minimum_required(VERSION 3.0.2)
project(skid_energy_model)

# The Scout's battery model: locomotion power, Tremblay battery, mission energy and the return to the charger.
# Optional: skid_energy's launch file starts its two nodes only with enable_energy (SKID_BATTERY=on).
# The messages, the gates and the library the gates share stay in skid_energy.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  gazebo_msgs
  geometry_msgs
  nav_msgs
  roscpp
  sensor_msgs
  skid_energy
  std_msgs
  tf2
  visualization_msgs
)
find_package(gazebo REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES scout_energy_model scout_energy_runtime
  CATKIN_DEPENDS gazebo_msgs geometry_msgs nav_msgs roscpp sensor_msgs skid_energy
                 std_msgs tf2 visualization_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${GAZEBO_INCLUDE_DIRS}
)
link_directories(${GAZEBO_LIBRARY_DIRS})

add_library(scout_energy_model
  src/energy_mission_manager.cpp
  src/exploration_assignment_ledger.cpp
  src/path_energy_predictor.cpp
  src/scout_skid_steer_power_model.cpp
  src/tremblay_li_ion_battery_model.cpp
)
add_dependencies(scout_energy_model ${catkin_EXPORTED_TARGETS})

add_library(scout_energy_runtime
  src/aede_kinematic_state_provider.cpp
  src/gazebo_dynamics_state_provider.cpp
  src/runtime_state_provider.cpp
)
add_dependencies(scout_energy_runtime ${catkin_EXPORTED_TARGETS})
target_link_libraries(scout_energy_runtime scout_energy_model ${catkin_LIBRARIES})

add_executable(energy_system_node src/energy_system_node.cpp)
add_dependencies(energy_system_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(energy_system_node scout_energy_runtime scout_energy_model ${catkin_LIBRARIES})

add_executable(tare_graph_return_planner src/tare_graph_return_planner.cpp)
add_dependencies(tare_graph_return_planner ${catkin_EXPORTED_TARGETS})
target_link_libraries(tare_graph_return_planner scout_energy_model ${catkin_LIBRARIES})


if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)

  foreach(test_name
      test_power_model
      test_battery_model
      test_path_energy_predictor
      test_runtime_state_provider
      test_energy_mission_manager
      test_exploration_assignment_ledger)
    catkin_add_gtest(${test_name}
      test/${test_name}.cpp
      test/gtest_main.cpp)
    if(TARGET ${test_name})
      add_dependencies(${test_name} ${catkin_EXPORTED_TARGETS})
      target_link_libraries(${test_name} scout_energy_runtime scout_energy_model ${catkin_LIBRARIES})
    endif()
  endforeach()

  add_rostest(test/energy_three_robot_integration.test)
  add_rostest(test/energy_graph_return_integration.test)
  add_rostest(test/tare_graph_refresh_diagnostics.test)
  add_rostest(test/energy_local_frame_contract.test)
  add_rostest(test/gazebo_inertial_service_contract.test)
  add_rostest(test/runtime_state_fail_safe.test)
endif()


install(TARGETS
    scout_energy_model scout_energy_runtime
    energy_system_node tare_graph_return_planner
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
