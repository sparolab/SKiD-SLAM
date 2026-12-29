cmake_minimum_required(VERSION 3.0.2)
project(skid_rerun)

# The logger runs with the interpreter of the Rerun environment (exploration/scripts/setup/setup_rerun.sh), not the system
# Python: rerun-sdk needs Python >= 3.10. The modules of skid_rerun need only numpy (tests run with the system Python).
# They and their tests are in exploration/common/skid_rerun (python/skid_rerun, test/), one copy for ROS 1 and ROS 2:
# python/ here is a link to that folder, so setup.py and whoever names <this package>/python find it as before.
# The real path is used below: the workspace links this folder.
find_package(catkin REQUIRED COMPONENTS rospy)
catkin_python_setup()
catkin_package(CATKIN_DEPENDS rospy)

get_filename_component(_this_dir "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
get_filename_component(SKID_COMMON "${_this_dir}/../../common/skid_rerun" ABSOLUTE)
if(NOT EXISTS "${SKID_COMMON}/python/skid_rerun/__init__.py")
  message(FATAL_ERROR "skid_rerun's module not found in ${SKID_COMMON}")
endif()

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(${SKID_COMMON}/test/test_frames.py)
  catkin_add_nosetests(${SKID_COMMON}/test/test_colors.py)
  catkin_add_nosetests(${SKID_COMMON}/test/test_models.py)
  catkin_add_nosetests(${SKID_COMMON}/test/test_grids.py)
  catkin_add_nosetests(${SKID_COMMON}/test/test_team.py)
  catkin_add_nosetests(${SKID_COMMON}/test/test_markers.py)
endif()

catkin_install_python(PROGRAMS scripts/skid_rerun_logger.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
