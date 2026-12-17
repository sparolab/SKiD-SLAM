cmake_minimum_required(VERSION 3.0.2)
project(hexplore_rf_sim)

find_package(catkin REQUIRED COMPONENTS
  gazebo_msgs
  geometry_msgs
  message_generation
  rospy
  std_msgs
  visualization_msgs
)

catkin_python_setup()

add_message_files(FILES
  SionnaLinkObservation.msg
  SionnaObservationStatus.msg
)
generate_messages(DEPENDENCIES std_msgs)

catkin_package(
  CATKIN_DEPENDS gazebo_msgs geometry_msgs message_runtime rospy std_msgs
                 visualization_msgs
)

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_add_nosetests(test/test_ipc_contract.py)
  catkin_add_nosetests(test/test_campus_scene.py)
  catkin_add_nosetests(test/test_sionna_node_contract.py)
  catkin_add_nosetests(test/test_distance_only_worker.py)
  add_rostest(test/sionna_observation_fault.test)
  add_rostest(test/distance_only_observation.test)
endif()

catkin_install_python(PROGRAMS
  scripts/sionna_observation_node.py
  scripts/sionna_rt_worker.py
  scripts/convert_aede_scene.py
  scripts/prepare_campus_fence_slabs.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
