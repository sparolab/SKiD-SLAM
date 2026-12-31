cmake_minimum_required(VERSION 3.16)
project(skid_heha)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# HEHA's planner package: a clone at the pinned commit with patches/heha.patch, made by
# exploration/baselines/setup_baselines.sh heha (thirdparty/ is not part of this repository).
get_filename_component(SKID_PACKAGE_REAL "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
set(HEHA_PLANNER_DIR "${SKID_PACKAGE_REAL}/thirdparty/heha/src/planner" CACHE PATH "HEHA planner package")
if(NOT EXISTS "${HEHA_PLANNER_DIR}/src/planner_node.cpp")
  message(FATAL_ERROR "HEHA missing at ${HEHA_PLANNER_DIR}; run exploration/baselines/setup_baselines.sh heha")
endif()

find_package(catkin REQUIRED COMPONENTS roscpp geometry_msgs nav_msgs sensor_msgs std_msgs
  visualization_msgs message_generation)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
execute_process(COMMAND ${Python3_EXECUTABLE} -m pybind11 --cmakedir
  OUTPUT_VARIABLE pybind11_DIR OUTPUT_STRIP_TRAILING_WHITESPACE)
find_package(pybind11 CONFIG REQUIRED)

# The same .msg files as HEHA's ROS 2 package.
add_message_files(DIRECTORY thirdparty/heha/src/planner/msg FILES VoxelGrid.msg PlannerStatus.msg RobotStatus.msg FrontierStatus.msg)
generate_messages(DEPENDENCIES geometry_msgs std_msgs)
catkin_package(CATKIN_DEPENDS message_runtime geometry_msgs std_msgs)

set(HEHA_SRC "${HEHA_PLANNER_DIR}/src")
function(heha_node name)
  add_executable(${name} ${ARGN})
  target_include_directories(${name} PRIVATE shim "${HEHA_PLANNER_DIR}/include" ${catkin_INCLUDE_DIRS})
  target_compile_options(${name} PRIVATE -Wall -Wextra)
  target_link_libraries(${name} Eigen3::Eigen OpenMP::OpenMP_CXX ${YAML_CPP_LIBRARIES} ${catkin_LIBRARIES})
  add_dependencies(${name} ${PROJECT_NAME}_generate_messages_cpp ${catkin_EXPORTED_TARGETS})
endfunction()

heha_node(mapping_node ${HEHA_SRC}/mapping_node.cpp ${HEHA_SRC}/mapping.cpp)
heha_node(planner_node ${HEHA_SRC}/planner_node.cpp ${HEHA_SRC}/mapping.cpp
  ${HEHA_SRC}/terrain_analysis.cpp ${HEHA_SRC}/occupancy_map.cpp ${HEHA_SRC}/frontier_detection.cpp
  ${HEHA_SRC}/frontier_vertices.cpp ${HEHA_SRC}/path_planning.cpp ${HEHA_SRC}/local_planning.cpp
  ${HEHA_SRC}/global_planning.cpp)
target_link_libraries(planner_node pybind11::embed)
heha_node(waypoint_converter ${HEHA_SRC}/waypoint_converter.cpp)

install(TARGETS mapping_node planner_node waypoint_converter
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
catkin_install_python(PROGRAMS scripts/heha_robot_bridge.py scripts/heha_instance.py scripts/heha_team_link.py
  scripts/teammate_mask.py scripts/waypoint_owner.py scripts/heha_link.py scripts/team_frames.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_teammate_mask.py)
  catkin_add_nosetests(test/test_waypoint_owner.py)
  # the link's names and topics (SKID_HEHA_LINK), the newest-waypoint rule; the team frame from a robot's merge state
  catkin_add_nosetests(test/test_heha_link.py)
  catkin_add_nosetests(test/test_team_frames.py)
  # config/*.yaml differ in the box only; the box's cells, and its limit
  catkin_add_nosetests(test/test_config_files.py)
  # heha_team_link.py as a node: the server's adapter, and the ideal link with its log
  find_package(rostest REQUIRED)
  add_rostest(test/team_link.test)
  add_rostest(test/team_link_relay.test)
  add_rostest(test/team_park.test)
  # heha_robot_bridge.py as a node: a robot that is not the server, before and after its merge, over the link
  add_rostest(test/bridge_merge.test)
  # HEHA's start cells (patches/heha.patch, SKID_HEHA_START_HEIGHT): HEHA's core files, no ROS
  catkin_add_gtest(heha_start_height_test test/test_start_height.cpp ${HEHA_SRC}/occupancy_map.cpp
    ${HEHA_SRC}/terrain_analysis.cpp ${HEHA_SRC}/mapping.cpp)
  if(TARGET heha_start_height_test)
    target_include_directories(heha_start_height_test PRIVATE "${HEHA_PLANNER_DIR}/include")
    target_link_libraries(heha_start_height_test gtest_main Eigen3::Eigen OpenMP::OpenMP_CXX)
  endif()
endif()
