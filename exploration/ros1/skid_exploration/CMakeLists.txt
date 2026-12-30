cmake_minimum_required(VERSION 3.0.2)
project(skid_exploration)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  gazebo_msgs
  geometry_msgs
  nav_msgs
  pcl_ros
  rosgraph_msgs
  roscpp
  rospy
  skid_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
  visualization_msgs
  xmlrpcpp
)
find_package(gazebo REQUIRED)

catkin_python_setup()   # src/skid_exploration: what the nodes in scripts/ decide, without ROS

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES pose_reference_transform gravity_frame_transform
  CATKIN_DEPENDS gazebo_msgs geometry_msgs nav_msgs pcl_ros roscpp
                 rosgraph_msgs rospy skid_msgs sensor_msgs
                 std_msgs tf2 tf2_ros visualization_msgs xmlrpcpp
)

include_directories(include ${catkin_INCLUDE_DIRS})

add_library(pose_reference_transform src/frames/pose_reference_transform.cpp)
add_dependencies(pose_reference_transform ${catkin_EXPORTED_TARGETS})
target_link_libraries(pose_reference_transform ${catkin_LIBRARIES})

add_library(gravity_frame_transform src/odometry/gravity_frame_transform.cpp)
add_dependencies(gravity_frame_transform ${catkin_EXPORTED_TARGETS})
target_link_libraries(gravity_frame_transform ${catkin_LIBRARIES})

# src/odometry: odometry input/output adapters
add_executable(fastlio_cloud_filter src/odometry/fastlio_cloud_filter.cpp)
target_link_libraries(fastlio_cloud_filter ${catkin_LIBRARIES})
add_executable(aerial_sensor_bridge src/odometry/aerial_sensor_bridge.cpp)
add_dependencies(aerial_sensor_bridge ${catkin_EXPORTED_TARGETS})
target_link_libraries(aerial_sensor_bridge ${catkin_LIBRARIES})
add_executable(aerial_gt_odom_bridge src/odometry/aerial_gt_odom_bridge.cpp)
add_dependencies(aerial_gt_odom_bridge ${catkin_EXPORTED_TARGETS})
target_link_libraries(aerial_gt_odom_bridge ${catkin_LIBRARIES})
add_executable(fastlio_gravity_adapter src/odometry/fastlio_gravity_adapter.cpp)
add_dependencies(fastlio_gravity_adapter ${catkin_EXPORTED_TARGETS})
target_link_libraries(fastlio_gravity_adapter gravity_frame_transform ${catkin_LIBRARIES})

# src/frames: local frame and AEDE/TARE glue
add_executable(world_offset_adapter src/frames/world_offset_adapter.cpp)
add_dependencies(world_offset_adapter ${catkin_EXPORTED_TARGETS})
target_link_libraries(world_offset_adapter pose_reference_transform ${catkin_LIBRARIES})
add_executable(frame_contract_relay src/frames/frame_contract_relay.cpp)
add_dependencies(frame_contract_relay ${catkin_EXPORTED_TARGETS})
target_link_libraries(frame_contract_relay ${catkin_LIBRARIES})
add_executable(twist_stamped_to_twist src/frames/twist_stamped_to_twist.cpp)
target_link_libraries(twist_stamped_to_twist ${catkin_LIBRARIES})
add_executable(finite_waypoint_guard src/frames/finite_waypoint_guard.cpp)
target_link_libraries(finite_waypoint_guard ${catkin_LIBRARIES})

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_add_gtest(test_pose_reference_transform test/frames/test_pose_reference_transform.cpp)
  if(TARGET test_pose_reference_transform)
    target_link_libraries(test_pose_reference_transform pose_reference_transform ${catkin_LIBRARIES})
  endif()
  catkin_add_gtest(test_stationary_variation test/odometry/test_stationary_variation.cpp)
  catkin_add_gtest(test_gravity_frame_transform test/odometry/test_gravity_frame_transform.cpp)
  if(TARGET test_gravity_frame_transform)
    target_link_libraries(test_gravity_frame_transform gravity_frame_transform ${catkin_LIBRARIES})
  endif()
  add_rostest(test/frames/pose_reference_adapter.test)
  add_rostest(test/odometry/gravity_frame_adapter.test)
  add_rostest(test/odometry/fastlio_input.test)
  add_rostest(test/terrain/anymal_terrain_history.test)
  add_rostest(test/odometry/lio_odom_adapter.test)
  add_rostest(test/odometry/lio_odom_adapter_relevel.test)
  add_rostest(test/odometry/bievr_odom_relay.test)
  catkin_add_nosetests(test/launch/test_robot_launch_flight_mode.py)
endif()

catkin_install_python(PROGRAMS
  scripts/art/art_nav_adapter.py
  scripts/odometry/bievr_odom_relay.py
  scripts/gbplanner_elevation_map.py
  scripts/planner/gbplanner_robot_bridge.py
  scripts/gbplanner_travel_fill.py
  scripts/planner/gbplanner_aerial_bridge.py
  scripts/planner/gbplanner_aerial_scan.py
  scripts/planner/rssi_aerial_arrival_level.py
  scripts/odometry/gt_odom_bridge.py
  scripts/scene_fence.py
  scripts/load_scene_profile.py
  scripts/odometry/plio_dense_cloud.py
  scripts/spawn_three_official_scouts.py
  scripts/planner/start_look_around.py
  scripts/planner/teammate_pose_link.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(TARGETS pose_reference_transform gravity_frame_transform
                fastlio_cloud_filter aerial_sensor_bridge aerial_gt_odom_bridge fastlio_gravity_adapter world_offset_adapter
                frame_contract_relay twist_stamped_to_twist finite_waypoint_guard
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
