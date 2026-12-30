cmake_minimum_required(VERSION 3.0.2)
project(skid_muitare)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS message_generation std_msgs geometry_msgs)
# TARE with the team interface: built from upstream's source by setup_baselines.sh; its bundled or-tools is the
# solver of this package too (no second copy, no new dependency)
find_package(tare_team REQUIRED)
set(MUITARE_ORTOOLS ${tare_team_SOURCE_PREFIX}/or-tools)
if(NOT EXISTS ${MUITARE_ORTOOLS}/lib/libortools.so)
  message(FATAL_ERROR "skid_muitare: no or-tools under ${MUITARE_ORTOOLS} (tare_team must be built from its source in this workspace)")
endif()

catkin_python_setup()
add_message_files(FILES ActiveMerge.msg AgentState.msg TeamPlan.msg)
generate_messages(DEPENDENCIES std_msgs geometry_msgs)
catkin_package(CATKIN_DEPENDS message_runtime std_msgs geometry_msgs)

add_executable(minmax_vrp src/minmax_vrp.cpp)
target_include_directories(minmax_vrp SYSTEM PRIVATE ${MUITARE_ORTOOLS}/include)
target_link_libraries(minmax_vrp ${MUITARE_ORTOOLS}/lib/libortools.so)

catkin_install_python(PROGRAMS scripts/muitare_agent.py scripts/muitare_merge.py scripts/muitare_merge_report.py
  scripts/muitare_server.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(TARGETS minmax_vrp RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_add_nosetests(test/test_submap.py)
  catkin_add_nosetests(test/test_team.py)
  catkin_add_nosetests(test/test_minmax_vrp.py DEPENDENCIES minmax_vrp)
  # one planner with the team interface and its helper on stand-in inputs, the test as the server
  add_rostest(test/planner.test DEPENDENCIES ${PROJECT_NAME}_generate_messages)
  # SKID_TARE_END in the planner itself: three planners without a server on a clock ten times faster than the wall's
  add_rostest(test/end_rule.test DEPENDENCIES ${PROJECT_NAME}_generate_messages)
  # the server and two helpers as nodes, the test as the two planners and the merge stage
  add_rostest(test/server.test DEPENDENCIES ${PROJECT_NAME}_generate_messages minmax_vrp)
  # the merge stage: its library (test/merge, pytest files behind one unittest), the environment's registration
  # program behind this package's pipes, and the stage as a node between two stand-in robots
  catkin_add_nosetests(test/test_merge_library.py)
  catkin_add_nosetests(test/test_register_program.py)
  add_rostest(test/merge.test DEPENDENCIES ${PROJECT_NAME}_generate_messages)
endif()
