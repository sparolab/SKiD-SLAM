cmake_minimum_required(VERSION 3.16)
project(skid_rerun)
# ROS 2 twin of exploration/envs/common/ros1/skid_rerun. The ROS-free modules (python/skid_rerun: frames, colors,
# models, grids, markers, team, tf_tree, layout) are installed from the ROS 1 directory unchanged; only the node
# script, the launch file and the tests are here.

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

get_filename_component(SKID_RERUN_ROS1_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/../../envs/common/ros1/skid_rerun" ABSOLUTE)

# No messages here, so the Python package skid_rerun is installed whole from the ROS 1 directory (the ROS 1
# setup.py's package_dir python/). The egg-info is generated in the build directory; nothing is written there.
ament_python_install_package(skid_rerun
  PACKAGE_DIR "${SKID_RERUN_ROS1_DIR}/python/skid_rerun")

install(PROGRAMS
  scripts/skid_rerun_logger.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  # ROS-free tests of the ROS 1 package, run in place (read-only: no bytecode, pytest cache in the build dir).
  # They need numpy only. test_layout.py is left out: it needs rerun-sdk, and its module-level skip makes pytest
  # exit with 5 (no tests collected), which ctest counts as a failure.
  foreach(_test test_colors test_frames test_grids test_markers test_models test_team)
    ament_add_pytest_test(${_test} "${SKID_RERUN_ROS1_DIR}/test/${_test}.py"
      ENV PYTHONDONTWRITEBYTECODE=1
      TIMEOUT 120)
  endforeach()
  # The ROS 2 logger's subscriptions and message-to-entity conversion with fake rclpy and rerun modules.
  ament_add_pytest_test(test_logger_contract test/test_logger_contract.py
    ENV PYTHONDONTWRITEBYTECODE=1 SKID_RERUN_ROS1_DIR=${SKID_RERUN_ROS1_DIR}
    TIMEOUT 120)
  # The launch file's parameters (ROS 1 rerun.launch's args and environment defaults).
  ament_add_pytest_test(test_rerun_launch_parameters test/test_rerun_launch_parameters.py
    ENV PYTHONDONTWRITEBYTECODE=1
    TIMEOUT 60)
  # Twin of test/smoke/run_smoke.sh: the real logger with synthetic publishers writes a .rrd. Its tests are
  # skipped when no interpreter with rerun-sdk is found ($SKID_RERUN_PYTHON, else the test's own Python).
  add_launch_test(test/test_smoke_launch.py TIMEOUT 180)
endif()

ament_package()
