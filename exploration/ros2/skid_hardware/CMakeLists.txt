cmake_minimum_required(VERSION 3.16)
project(skid_hardware NONE)
# ROS 2 skid_hardware: installs the ROS 1 package's per-platform config/ (read only) as share/skid_hardware/config.
# The Gazebo Classic IMU plugin, URDF/xacro and launch files are not ported (README.md).
find_package(ament_cmake REQUIRED)

get_filename_component(SKID_PACKAGE_REAL "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
get_filename_component(SKID_REPO_ROOT "${SKID_PACKAGE_REAL}/../../.." ABSOLUTE)
set(SKID_HARDWARE_ROS1 "${SKID_REPO_ROOT}/exploration/ros1/skid_hardware")
if(NOT IS_DIRECTORY "${SKID_HARDWARE_ROS1}/config")
  message(FATAL_ERROR "${SKID_HARDWARE_ROS1}/config not found")
endif()
install(DIRECTORY "${SKID_HARDWARE_ROS1}/config" DESTINATION share/${PROJECT_NAME})

# config/coop/<platform>.yaml names files outside config/ by paths relative to itself (the walking controller's slope
# defaults in skid_exploration's robot.launch, fit_object_m in patches/art_planner.patch), and SKiD core's coop library
# reads them when coop_node starts. So the same tree is installed a second time under share/skid_hardware/exploration
# with the repository's layout, with those two files at their places: coop_node.launch.py gives coop_node this one.
set(SKID_COOP_TREE share/${PROJECT_NAME}/exploration)
foreach(_file envs/common/ros1/skid_exploration/launch/include/robot.launch patches/art_planner.patch)
  if(NOT EXISTS "${SKID_REPO_ROOT}/exploration/${_file}")
    message(FATAL_ERROR "${SKID_REPO_ROOT}/exploration/${_file} not found")
  endif()
  get_filename_component(_dir "${_file}" DIRECTORY)
  install(FILES "${SKID_REPO_ROOT}/exploration/${_file}" DESTINATION ${SKID_COOP_TREE}/${_dir})
endforeach()
install(DIRECTORY "${SKID_HARDWARE_ROS1}/config" DESTINATION ${SKID_COOP_TREE}/envs/common/ros1/skid_hardware)

if(BUILD_TESTING)
  # The installed config tree has the same files, with the same contents, as the ROS 1 config/.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_config_tree test/test_config_tree.py
    ENV SKID_HARDWARE_ROS1_CONFIG=${SKID_HARDWARE_ROS1}/config
        SKID_HARDWARE_INSTALLED_CONFIG=${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/config
        SKID_HARDWARE_REPO_EXPLORATION=${SKID_REPO_ROOT}/exploration
        SKID_HARDWARE_INSTALLED_TREE=${CMAKE_INSTALL_PREFIX}/${SKID_COOP_TREE})
endif()

ament_package()
