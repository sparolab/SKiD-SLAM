cmake_minimum_required(VERSION 3.0.2)
project(skid_coop)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(catkin REQUIRED COMPONENTS roscpp std_msgs geometry_msgs nav_msgs sensor_msgs trajectory_msgs skid_msgs skid_rf_sim)
# The module without ROS (coop_logic, coop_parts, release_trigger, teammate_crop), the two headers without ROS and
# their tests are one copy for ROS 1 and ROS 2 in exploration/common/skid_coop. src/skid_coop is a link to its
# python/skid_coop: setup.py is unchanged, and files of other packages that put <this package>/src on the Python
# path keep working.
catkin_python_setup()
catkin_package()
catkin_install_python(PROGRAMS scripts/coop_view.py scripts/map_dump.py scripts/teammate_crop.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
# tests: python3 -m pytest exploration/common/skid_coop/test   (no ROS needed; see its recorded.py for the recorded runs)

# coop_node (SKID_COOP_CBBA=on): SKiD core's ROS-free coop library (core/src/coop), reached from this package's real
# place in the repository (the workspace links to it)
get_filename_component(_skid_coop_real ${CMAKE_CURRENT_SOURCE_DIR} REALPATH)
set(_skid_core_coop ${_skid_coop_real}/../../../core/src/coop)
if(EXISTS ${_skid_core_coop}/CMakeLists.txt)
  set(CMAKE_POSITION_INDEPENDENT_CODE ON)
  add_subdirectory(${_skid_core_coop} ${CMAKE_CURRENT_BINARY_DIR}/skid_core_coop)
  add_executable(coop_node src/coop_node.cpp)
  # the wait at P (SKID_MEET) is skid_rendezvous's WaitExcursion (header only, ROS-free)
  target_include_directories(coop_node PRIVATE ${catkin_INCLUDE_DIRS} ${_skid_coop_real}/../../common/skid_rendezvous/include ${_skid_coop_real}/../../common/skid_coop/include)
  target_link_libraries(coop_node skid_coop ${catkin_LIBRARIES})
  # the generated headers of the message packages (skid_msgs, skid_rf_sim) come first
  add_dependencies(coop_node ${catkin_EXPORTED_TARGETS})
  install(TARGETS coop_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
else()
  message(WARNING "skid_coop: SKiD core's coop library not found at ${_skid_core_coop}; coop_node not built")
endif()
