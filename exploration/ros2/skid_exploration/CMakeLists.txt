# skid_exploration (ROS 2), first part: the odometry backends and our nodes around them. Twin of exploration/envs/common/ros1/skid_exploration. The nodes' ROS-free logic is the ROS 1 scripts'
# own (their rospy imports are inside main), installed from that directory as python modules, not copied.
cmake_minimum_required(VERSION 3.16)
project(skid_exploration NONE)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

get_filename_component(SKID_ROS1 "${CMAKE_CURRENT_SOURCE_DIR}/../../envs/common/ros1/skid_exploration" ABSOLUTE)
ament_python_install_package(${PROJECT_NAME})
install(FILES "${SKID_ROS1}/scripts/lio_odom_adapter.py" "${SKID_ROS1}/scripts/bievr_odom_relay.py"
        DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}")
install(PROGRAMS scripts/lio_odom_adapter.py scripts/bievr_odom_relay.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_pytest_test(test_lio_config_parity test/test_lio_config_parity.py TIMEOUT 60)
  add_launch_test(test/test_lio_odom_adapter_launch.py TIMEOUT 120)
  add_launch_test(test/test_bievr_odom_relay_launch.py TIMEOUT 120)
  # the ROS 1 package's ROS-free tests, in place (no bytecode in the ROS 1 tree)
  foreach(_test test_lio_odom_adapter test_bievr_odom_relay)
    ament_add_pytest_test(${_test} "${SKID_ROS1}/test/${_test}.py" ENV PYTHONDONTWRITEBYTECODE=1 TIMEOUT 300)
  endforeach()
endif()
ament_package()
