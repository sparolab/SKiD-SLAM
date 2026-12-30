cmake_minimum_required(VERSION 3.0.2)
project(skid_hardware)
# Robot models, their sensors and per-platform settings: URDF/xacro, controllers, navigation and
# TARE parameters, and the Gazebo IMU plugin the sensor heads mount.
find_package(catkin REQUIRED COMPONENTS roscpp sensor_msgs)
find_package(gazebo REQUIRED)
catkin_package(INCLUDE_DIRS include CATKIN_DEPENDS roscpp sensor_msgs)
include_directories(include ${catkin_INCLUDE_DIRS})

add_library(scout_ros_imu_sensor SHARED src/scout_ros_imu_sensor.cpp)
target_include_directories(scout_ros_imu_sensor SYSTEM PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_libraries(scout_ros_imu_sensor ${GAZEBO_LIBRARIES} ${catkin_LIBRARIES})
if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_imu_pose_model test/test_imu_pose_model.cpp)
  target_include_directories(test_imu_pose_model SYSTEM PRIVATE ${GAZEBO_INCLUDE_DIRS})
  target_link_libraries(test_imu_pose_model ${GAZEBO_LIBRARIES})
endif()

# generated/: the ANYmal C model built from the AEDE assets (exploration/scripts/setup/setup_anymal_c.py),
# linked here by setup_workspace.sh.
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/generated/anymal_c.urdf")
  message(FATAL_ERROR "Run python3 exploration/scripts/setup/setup_anymal_c.py first")
endif()
install(TARGETS scout_ros_imu_sensor LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY urdf config launch generated DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES LICENSE.scout_ros_imu_sensor DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
