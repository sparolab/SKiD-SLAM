cmake_minimum_required(VERSION 3.0.2)
project(skid_mgg)
set(CMAKE_CXX_STANDARD 14)

find_package(catkin REQUIRED COMPONENTS roscpp mgg_planner_common)
find_package(Eigen3 REQUIRED)
catkin_package()

catkin_install_python(PROGRAMS scripts/mgg_frames_bridge.py scripts/mgg_graph_relay.py scripts/mgg_frames.py
  scripts/mgg_link.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  include_directories(${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR})
  # MGGPlanner's teammate placement (mgg_planner_common/teammate_frames.h, MGGPlanner.patch)
  catkin_add_gtest(test_teammate_frames test/test_teammate_frames.cpp)
  target_link_libraries(test_teammate_frames ${catkin_LIBRARIES})
  catkin_add_gtest(test_footprint_ground test/test_footprint_ground.cpp)
  target_link_libraries(test_footprint_ground ${catkin_LIBRARIES})
  # GBPlanner 3's fill_holes for MGG's ground (mgg_planner_common/ground_hole_fill.h), checked against the script
  get_filename_component(SKID_MGG_REAL ${CMAKE_CURRENT_SOURCE_DIR} REALPATH)
  catkin_add_gtest(test_ground_hole_fill test/test_ground_hole_fill.cpp)
  target_link_libraries(test_ground_hole_fill ${catkin_LIBRARIES})
  target_compile_definitions(test_ground_hole_fill PRIVATE
    GB3_ELEVATION_MAP_PY="${SKID_MGG_REAL}/../../ros1/skid_exploration/scripts/gbplanner_elevation_map.py"
    GB3_CONFIG_DIR="${SKID_MGG_REAL}/../../ros1/skid_hardware/config/gbplanner")
  # projectSample side-ray ground distance (fix), mgg_planner_common/projection_ray.h
  catkin_add_gtest(test_projection_ray test/test_projection_ray.cpp)
  target_link_libraries(test_projection_ray ${catkin_LIBRARIES})
  # getScanStatus's ray start grid (mgg_planner_common/ray_start_grid.h), Eigen bounds assertions on
  catkin_add_gtest(test_ray_start_grid test/test_ray_start_grid.cpp)
  target_link_libraries(test_ray_start_grid ${catkin_LIBRARIES})
  # MGGPlanner's seeded samplers (PlanningParams/seed): needs the parameter server
  add_rostest_gtest(test_seed test/test_seed.test test/test_seed.cpp)
  target_link_libraries(test_seed ${catkin_LIBRARIES})
  catkin_add_nosetests(test/test_mgg_body.py)
  catkin_add_nosetests(test/test_mgg_frames.py)
  catkin_add_nosetests(test/test_mgg_link.py)
endif()
