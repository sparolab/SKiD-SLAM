cmake_minimum_required(VERSION 3.0.2)
project(skid_tbai)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# exploration/scripts/setup/setup_workspace.sh links tbai's message package into the workspace when the tbai environment is there
# (SKIDPP_TBAI_ENV). Without it this package builds nothing, the rest of the workspace still builds, and run_scene.sh
# refuses SKID_ANYMAL_CONTROLLER=tbai.
find_package(tbai_ros_msgs QUIET)
if(NOT tbai_ros_msgs_FOUND)
  find_package(catkin REQUIRED)
  catkin_package()
  message(STATUS "skid_tbai: tbai_ros_msgs is not in the workspace, nothing is built")
  return()
endif()

find_package(catkin REQUIRED COMPONENTS
  roscpp std_msgs controller_interface hardware_interface pluginlib realtime_tools urdf gazebo_ros tbai_ros_msgs)
find_package(gazebo REQUIRED)
find_package(Eigen3 REQUIRED)

catkin_package(CATKIN_DEPENDS roscpp std_msgs tbai_ros_msgs)

include_directories(${catkin_INCLUDE_DIRS} ${GAZEBO_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})

# ros_control controller, loaded by gazebo_ros_control inside gzserver
add_library(skid_tbai_joint_controller src/joint_controller.cpp)
target_link_libraries(skid_tbai_joint_controller ${catkin_LIBRARIES})
add_dependencies(skid_tbai_joint_controller ${catkin_EXPORTED_TARGETS})

# Gazebo model plugin: the base and joint state the tbai controller reads (simulator state)
add_library(skid_tbai_state SHARED src/state_publisher.cpp)
target_link_libraries(skid_tbai_state ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})
add_dependencies(skid_tbai_state ${catkin_EXPORTED_TARGETS})

# Gazebo sensor plugin: one Bool per foot
add_library(skid_tbai_contact SHARED src/contact_sensor.cpp)
target_link_libraries(skid_tbai_contact ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

install(TARGETS skid_tbai_joint_controller skid_tbai_state skid_tbai_contact
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
install(FILES controller_plugins.xml DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(DIRECTORY config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
catkin_install_python(PROGRAMS scripts/tbai_supervisor.py scripts/tbai_supervisor_anymal_d.py scripts/twist_log.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(PROGRAMS scripts/tbai_env.sh DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
