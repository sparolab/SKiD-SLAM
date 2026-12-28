# Robot-side keyframe adapter of SKiD-SLAM++, from the source stack ros1/server/merge/skid_keyframe (adapter only).
# Builds against SKiD-SLAM's thirdparty/: SOLiD (solid::core) and InLiER (inlier_core). SKiD pins Commerge's commergepp
# branch, which has no C++ library, so Commerge is not linked: its two Eigen types are in commerge_types.hpp and the
# InLiER++ uplink encoder is core/include/skid_slam/replay/inlierpp_uplink.hpp (the M2 replay's copy).
cmake_minimum_required(VERSION 3.16)
project(skid_keyframe LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(catkin REQUIRED COMPONENTS roscpp sensor_msgs nav_msgs std_msgs geometry_msgs message_filters skid_msgs)
find_package(Eigen3 REQUIRED)
catkin_package()

# The SKiD-SLAM repository root, through the workspace symlink (exploration/ros1/<package>).
get_filename_component(SKID_PACKAGE_REAL "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
get_filename_component(SKID_REPO_ROOT "${SKID_PACKAGE_REAL}/../../.." ABSOLUTE)
set(SKID_THIRDPARTY "${SKID_REPO_ROOT}/thirdparty")
# The headers without ROS (InLiER's ground, Commerge's two types, the uplink encoder) and their gtest: one copy for
# ROS 1 and ROS 2. include/ here keeps the two headers that name ROS message types (contract.hpp, scan_match.hpp).
set(SKID_COMMON "${SKID_REPO_ROOT}/exploration/common/skid_keyframe")
if(NOT EXISTS "${SKID_COMMON}/include/skid_keyframe/inlier_ground.hpp")
  message(FATAL_ERROR "skid_keyframe's headers not found under ${SKID_COMMON}")
endif()
foreach(_dep SOLiD InLiER)
  if(NOT EXISTS "${SKID_THIRDPARTY}/${_dep}/README.md")
    message(FATAL_ERROR "thirdparty/${_dep} is empty. Run: git submodule update --init thirdparty/${_dep}")
  endif()
endforeach()

set(SOLID_BUILD_BACKEND OFF CACHE BOOL "No second SLAM back end" FORCE)
set(SOLID_USE_PCL ON CACHE BOOL "" FORCE)
set(BUILD_SOLID_VERIFY OFF CACHE BOOL "" FORCE)
set(BUILD_SOLID_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory("${SKID_THIRDPARTY}/SOLiD/cpp" solid EXCLUDE_FROM_ALL)
add_subdirectory("${SKID_THIRDPARTY}/InLiER/cpp/inlier_core" inlier EXCLUDE_FROM_ALL)
set_target_properties(inlier_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(official_keyframe_adapter src/official_keyframe_adapter.cpp)
target_include_directories(official_keyframe_adapter PRIVATE include "${SKID_COMMON}/include" "${SKID_REPO_ROOT}/core/include"
  ${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR})
# zlib by name (inlierpp_uplink.hpp's deflate), as in the source stack.
target_link_libraries(official_keyframe_adapter PRIVATE solid::core inlier_core z ${catkin_LIBRARIES})
add_dependencies(official_keyframe_adapter ${catkin_EXPORTED_TARGETS})
install(TARGETS official_keyframe_adapter RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

# The merge node's own-scan request against the adapter's cache match (header only on both sides).
if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_own_scan_request test/test_own_scan_request.cpp)
  if(TARGET test_own_scan_request)
    target_include_directories(test_own_scan_request PRIVATE include "${SKID_COMMON}/include" "${SKID_REPO_ROOT}/ros1/include" ${catkin_INCLUDE_DIRS})
    target_link_libraries(test_own_scan_request gtest_main ${catkin_LIBRARIES})
    add_dependencies(test_own_scan_request ${catkin_EXPORTED_TARGETS})
  endif()
  # InLiER's measured ground (inlier_measured_ground.hpp, SKID_INLIER_GROUND=measured; header only, no ROS).
  catkin_add_gtest(test_inlier_ground "${SKID_COMMON}/test/test_inlier_ground.cpp")
  if(TARGET test_inlier_ground)
    target_include_directories(test_inlier_ground PRIVATE "${SKID_COMMON}/include" ${EIGEN3_INCLUDE_DIR})
    target_link_libraries(test_inlier_ground gtest_main inlier_core)
  endif()
endif()
