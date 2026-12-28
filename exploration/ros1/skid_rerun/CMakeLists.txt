cmake_minimum_required(VERSION 3.0.2)
project(skid_rerun)

# The logger runs with the interpreter of the Rerun environment (exploration/scripts/setup/setup_rerun.sh), not the system
# Python: rerun-sdk needs Python >= 3.10. The modules of python/skid_rerun need only numpy (tests run with the
# system Python).
find_package(catkin REQUIRED COMPONENTS rospy)
catkin_python_setup()
catkin_package(CATKIN_DEPENDS rospy)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_frames.py)
  catkin_add_nosetests(test/test_colors.py)
  catkin_add_nosetests(test/test_models.py)
  catkin_add_nosetests(test/test_grids.py)
  catkin_add_nosetests(test/test_team.py)
  catkin_add_nosetests(test/test_markers.py)
endif()

catkin_install_python(PROGRAMS scripts/skid_rerun_logger.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
