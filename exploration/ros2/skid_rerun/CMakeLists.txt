cmake_minimum_required(VERSION 3.16)
project(skid_rerun)
# ROS 2 twin of exploration/ros1/skid_rerun. The ROS-free modules (frames, colors, models, grids, markers, team,
# tf_tree, layout) and their tests are in exploration/common/skid_rerun, one copy for both; only the node script, the
# launch file and the ROS 2 tests are here.

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

get_filename_component(SKID_COMMON
  "${CMAKE_CURRENT_SOURCE_DIR}/../../common/skid_rerun" ABSOLUTE)

# No messages here, so the Python package skid_rerun is installed whole from the common directory (the ROS 1
# package links to the same folder). The egg-info is generated in the build directory; nothing is written there.
ament_python_install_package(skid_rerun
  PACKAGE_DIR "${SKID_COMMON}/python/skid_rerun")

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
  # ROS-free tests of the common directory, run in place (read-only: no bytecode, pytest cache in the build dir).
  # They need numpy only. test_layout.py is left out: it needs rerun-sdk, and its module-level skip makes pytest
  # exit with 5 (no tests collected), which ctest counts as a failure.
  foreach(_test test_colors test_frames test_grids test_markers test_models test_team)
    ament_add_pytest_test(${_test} "${SKID_COMMON}/test/${_test}.py"
      ENV PYTHONDONTWRITEBYTECODE=1
      TIMEOUT 120)
  endforeach()
  # The ROS 2 logger's subscriptions and message-to-entity conversion with fake rclpy and rerun modules.
  ament_add_pytest_test(test_logger_contract test/test_logger_contract.py
    ENV PYTHONDONTWRITEBYTECODE=1 SKID_RERUN_COMMON_DIR=${SKID_COMMON}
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
