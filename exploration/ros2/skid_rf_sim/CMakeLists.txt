cmake_minimum_required(VERSION 3.16)
project(skid_rf_sim)
# ROS 2 twin of exploration/envs/common/ros1/skid_rf_sim. The ROS-free contract modules, the worker and the
# configs are installed from the ROS 1 directory unchanged; only the messages, the node and the launch file are here.

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)

get_filename_component(SKID_RF_SIM_ROS1_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/../../envs/common/ros1/skid_rf_sim" ABSOLUTE)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SionnaLinkObservation.msg"
  "msg/SionnaObservationStatus.msg"
  DEPENDENCIES builtin_interfaces
)

# rosidl already installs the Python package skid_rf_sim (skid_rf_sim.msg) with
# ament_python_install_package, which refuses a second call for the same name.
# The contract modules go into that package directory; its empty __init__.py stays.
install(DIRECTORY "${SKID_RF_SIM_ROS1_DIR}/python/skid_rf_sim/"
  DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}"
  PATTERN "__init__.py" EXCLUDE
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

install(PROGRAMS
  scripts/sionna_observation_node.py
  "${SKID_RF_SIM_ROS1_DIR}/scripts/sionna_rt_worker.py"
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)
install(DIRECTORY "${SKID_RF_SIM_ROS1_DIR}/config/"
  DESTINATION share/${PROJECT_NAME}/config
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  # ROS-free tests of the ROS 1 package, run in place (read-only: no bytecode, pytest cache in the build dir).
  foreach(_test test_ipc_contract test_campus_scene test_distance_only_worker)
    ament_add_pytest_test(${_test} "${SKID_RF_SIM_ROS1_DIR}/test/${_test}.py"
      ENV PYTHONDONTWRITEBYTECODE=1
      TIMEOUT 120)
  endforeach()
  # The ROS 2 node's callbacks with fake rclpy modules (twin of the ROS 1 test_sionna_node_contract.py).
  ament_add_pytest_test(test_sionna_node_contract test/test_sionna_node_contract.py
    ENV PYTHONDONTWRITEBYTECODE=1 SKID_RF_SIM_ROS1_DIR=${SKID_RF_SIM_ROS1_DIR}
    TIMEOUT 120)
  # Twins of the two rostests: the real node and worker with synthetic poses and /clock.
  add_launch_test(test/test_distance_only_observation_launch.py TIMEOUT 150)
  add_launch_test(test/test_sionna_observation_fault_launch.py TIMEOUT 180)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
