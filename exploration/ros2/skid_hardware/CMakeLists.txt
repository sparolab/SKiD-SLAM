cmake_minimum_required(VERSION 3.16)
project(skid_hardware NONE)
# ROS 2 skid_hardware: installs the ROS 1 package's per-platform config/ (read only) as share/skid_hardware/config.
# The Gazebo Classic IMU plugin, URDF/xacro and launch files are not ported (README.md).
find_package(ament_cmake REQUIRED)

get_filename_component(SKID_PACKAGE_REAL "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
get_filename_component(SKID_REPO_ROOT "${SKID_PACKAGE_REAL}/../../.." ABSOLUTE)
set(SKID_HARDWARE_ROS1 "${SKID_REPO_ROOT}/exploration/envs/common/ros1/skid_hardware")
if(NOT IS_DIRECTORY "${SKID_HARDWARE_ROS1}/config")
  message(FATAL_ERROR "${SKID_HARDWARE_ROS1}/config not found")
endif()
install(DIRECTORY "${SKID_HARDWARE_ROS1}/config" DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # The installed config tree has the same files, with the same contents, as the ROS 1 config/.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_config_tree test/test_config_tree.py
    ENV SKID_HARDWARE_ROS1_CONFIG=${SKID_HARDWARE_ROS1}/config
        SKID_HARDWARE_INSTALLED_CONFIG=${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/config)
endif()

ament_package()
