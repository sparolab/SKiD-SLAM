cmake_minimum_required(VERSION 3.16)
project(bievr_lio_ros1 LANGUAGES CXX)

# ROS 1 node of BIEVR-LIO (ethz-asl/BIEVR-LIO c604b70, BSD-3-Clause), the optional odometry backend
# SKID_R2_LIO_BACKEND=bievr. Neither the library nor the node's source is in this repository:
#   BIEVR_LIO_ROOT   prefix made by exploration/scripts/setup/setup_bievr_lio.sh: Ceres 2.2.0 (static), bievr_lio,
#                    bievr_ros_common and share/bievr_lio/ros1 (the upstream node's source and header, unmodified).
#                    Default /opt/bievr_lio; a CMake cache variable or an environment variable.
# Without it the package is SKIPPED (it configures, builds nothing and installs only its config files), so
# a workspace without BIEVR-LIO still builds.
set(_root_default "/opt/bievr_lio")
if(DEFINED ENV{BIEVR_LIO_ROOT} AND NOT "$ENV{BIEVR_LIO_ROOT}" STREQUAL "")
  set(_root_default "$ENV{BIEVR_LIO_ROOT}")
endif()
set(BIEVR_LIO_ROOT "${_root_default}" CACHE PATH "prefix of setup_bievr_lio.sh (lib/cmake/{Ceres,bievr_lio,bievr_ros_common}, share/bievr_lio/ros1)")

find_package(catkin REQUIRED)
set(_node_src "${BIEVR_LIO_ROOT}/share/bievr_lio/ros1")
set(_skip "")
foreach(_f lib/cmake/Ceres/CeresConfig.cmake lib/cmake/bievr_lio/bievr_lioConfig.cmake
           lib/cmake/bievr_ros_common/bievr_ros_commonConfig.cmake share/bievr_lio/ros1/src/process_topics.cpp
           share/bievr_lio/ros1/include/bievr_lio_ros/publisher.h)
  if(NOT _skip AND NOT EXISTS "${BIEVR_LIO_ROOT}/${_f}")
    set(_skip "no ${_f} under BIEVR_LIO_ROOT=${BIEVR_LIO_ROOT}")
  endif()
endforeach()

if(_skip)
  catkin_package()
  install(DIRECTORY config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
  message(STATUS "bievr_lio_ros1: SKIPPED, process_topics is not built (${_skip}). "
                 "Optional backend SKID_R2_LIO_BACKEND=bievr; exploration/scripts/setup/setup_bievr_lio.sh makes the prefix.")
  return()
endif()

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
# the same settings as upstream's interfaces/ros1/CMakeLists.txt: C++20 through CMake (Ceres carries cxx_std_17), -fconcepts for GCC 9
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fconcepts")
set(CMAKE_CXX_FLAGS_RELEASE "-O3")
find_package(catkin REQUIRED COMPONENTS roscpp sensor_msgs std_msgs nav_msgs tf tf_conversions rosbag topic_tools)
find_package(TBB REQUIRED)
find_package(yaml-cpp REQUIRED)
# only from the prefix: the system's Ceres is 1.14
set(Ceres_DIR "${BIEVR_LIO_ROOT}/lib/cmake/Ceres" CACHE PATH "" FORCE)
find_package(bievr_lio REQUIRED PATHS "${BIEVR_LIO_ROOT}" NO_DEFAULT_PATH)
find_package(bievr_ros_common REQUIRED PATHS "${BIEVR_LIO_ROOT}" NO_DEFAULT_PATH)
catkin_package()

# PointCloud2 input only: the Livox CustomMsg branches of the node stay compiled out (BIEVR_WITH_LIVOX undefined)
add_executable(process_topics "${_node_src}/src/process_topics.cpp")
target_include_directories(process_topics PRIVATE "${_node_src}/include" ${catkin_INCLUDE_DIRS} ${YAML_CPP_INCLUDE_DIR})
target_link_libraries(process_topics ${catkin_LIBRARIES} bievr_lio::bievr_lio bievr_ros_common::bievr_ros_common
                      ${YAML_CPP_LIBRARIES} TBB::tbb)
# the node finds libbievr_lio.so without LD_LIBRARY_PATH
set_target_properties(process_topics PROPERTIES
  BUILD_RPATH "${BIEVR_LIO_ROOT}/lib" INSTALL_RPATH "${BIEVR_LIO_ROOT}/lib" INSTALL_RPATH_USE_LINK_PATH TRUE)
install(DIRECTORY config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(TARGETS process_topics RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
file(READ "${BIEVR_LIO_ROOT}/share/bievr_lio/COMMIT" _commit)
string(STRIP "${_commit}" _commit)
message(STATUS "bievr_lio_ros1: process_topics of BIEVR-LIO ${_commit} with the prefix ${BIEVR_LIO_ROOT}")
