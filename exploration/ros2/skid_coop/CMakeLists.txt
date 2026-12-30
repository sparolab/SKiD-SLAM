# skid_coop (ROS 2): coop_node, the region agreement after the merge, on SKiD core's ROS-free coop library
# (core/src/coop). Twin of exploration/ros1/skid_coop. The natural-meeting coordinator and the first-auction
# gate are ROS-free headers of exploration/common/skid_coop, and the wait at P is skid_rendezvous's WaitExcursion (header only): both are
# read through the include path, not copied.
cmake_minimum_required(VERSION 3.16)
project(skid_coop LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(skid_msgs REQUIRED)
find_package(skid_rf_sim REQUIRED)
find_package(ament_cmake_python REQUIRED)

get_filename_component(SKID_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
set(SKID_ROS1 "${SKID_REPO_ROOT}/exploration/ros1")
set(SKID_COMMON "${SKID_REPO_ROOT}/exploration/common/skid_coop")
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
# SKID_COOP_BUILD_TESTS: the core coop gtests, coop_replay and the other stored-run replays, built from the same sources
add_subdirectory("${SKID_REPO_ROOT}/core/src/coop" "${CMAKE_CURRENT_BINARY_DIR}/skid_core_coop")

add_executable(coop_node src/coop_node.cpp)
target_include_directories(coop_node PRIVATE "${SKID_REPO_ROOT}/exploration/common/skid_rendezvous/include" "${SKID_COMMON}/include")
target_link_libraries(coop_node skid_coop)
ament_target_dependencies(coop_node rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs trajectory_msgs builtin_interfaces
  skid_msgs skid_rf_sim)
install(TARGETS coop_node RUNTIME DESTINATION lib/${PROJECT_NAME})
if(TARGET coop_replay)
  install(TARGETS coop_replay region_extent_replay rekey_replay meet_replay RUNTIME DESTINATION lib/${PROJECT_NAME})
endif()
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
# coop_view: the common ROS-free python (coop_logic, release_trigger, teammate_crop) installed from that
# directory, and the rclpy wrapper of this package
ament_python_install_package(skid_coop PACKAGE_DIR "${SKID_COMMON}/python/skid_coop")
install(PROGRAMS scripts/coop_view.py scripts/teammate_crop.py scripts/map_dump.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  # The node on a scripted input timeline: team_known adds up (or replaces, with the test-only
  # test_replace_mate_map), the start line,
  # the fusion gate and the round it opens
  add_launch_test(test/test_coop_node_launch.py TIMEOUT 180)
  # The parameters and inputs of the route recheck, the region fence, the dropped-groups log and the drone's stuck word
  add_launch_test(test/test_coop_options_launch.py TIMEOUT 180)
  # coop_node through coop_node.launch.py, with the installed skid_hardware
  add_launch_test(test/test_coop_launch_file_launch.py TIMEOUT 180)
  # coop_view on a scripted merge and link: join, backlog, increments, the teammate's pose, the outbox, the logs
  add_launch_test(test/test_coop_view_launch.py TIMEOUT 120)
  # SKID_COOP_ASK_MISSING: coop_view's numbered announcements through the link relay, one of them lost
  add_launch_test(test/test_ask_missing_launch.py TIMEOUT 240)
  # the same variable through coop_node.launch.py and coop_view.launch.py: the terrain goes from one node to the other
  add_launch_test(test/test_ask_missing_wiring_launch.py TIMEOUT 180)
  # teammate_crop (a teammate body is cut from the cloud, the rest passes) and map_dump (the release opens the dump)
  add_launch_test(test/test_crop_dump_launch.py TIMEOUT 120)
  # QoS of every publisher-subscription pair of the ported nodes, started together (exploration/ros2/QOS.md)
  add_launch_test(test/test_qos_pairs_launch.py TIMEOUT 240)
  # the log written by its own thread: with the log file blocked (a full pipe) the node still serves its callbacks
  add_launch_test(test/test_slow_log_launch.py TIMEOUT 240)
  # the common ROS-free python tests, in place (no bytecode in the source tree); the recorded-run tests
  # skip without their recordings, as in ROS 1
  find_package(ament_cmake_pytest REQUIRED)
  foreach(_test test_coop_logic test_release_trigger test_teammate_crop test_coop_recorded test_coop_parts)
    ament_add_pytest_test(${_test} "${SKID_COMMON}/test/${_test}.py" ENV PYTHONDONTWRITEBYTECODE=1 TIMEOUT 300)
  endforeach()
endif()

ament_package()
