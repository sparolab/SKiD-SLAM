# bievr_lio_ros2: the ROS 2 node of BIEVR-LIO (ethz-asl/BIEVR-LIO c604b70, BSD-3-Clause), the optional odometry backend
# SKID_R2_LIO_BACKEND=bievr. Twin of exploration/envs/common/ros1/bievr_lio_ros1. Nothing of BIEVR-LIO is in this
# repository:
#   BIEVR_LIO_SRC    checkout of BIEVR-LIO at c604b70 (default: the submodule exploration/thirdparty/BIEVR-LIO); a CMake
#                    cache variable or an environment variable. Its interfaces/ros2 is copied into the build folder and
#                    patches/bievr_lio_ros2.patch is applied to the copy.
#   bievr_lio, bievr_ros_common   its library and shared headers, plain CMake packages that
#                    exploration/scripts/setup_odometry_ros2.sh puts into the workspace (Ceres 2.2 is Ubuntu 24.04's)
# Without them the package is SKIPPED (it configures, builds nothing and installs only the config files), as in ROS 1.
# The name is that of upstream's own interface package, which must not be in the same workspace.
cmake_minimum_required(VERSION 3.16)
project(bievr_lio_ros2 LANGUAGES CXX)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
find_package(ament_cmake REQUIRED)

get_filename_component(SKID_EXPLORATION "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(_src_default "${SKID_EXPLORATION}/thirdparty/BIEVR-LIO")
if(DEFINED ENV{BIEVR_LIO_SRC} AND NOT "$ENV{BIEVR_LIO_SRC}" STREQUAL "")
  set(_src_default "$ENV{BIEVR_LIO_SRC}")
endif()
set(BIEVR_LIO_SRC "${_src_default}" CACHE PATH "checkout of BIEVR-LIO c604b70 (interfaces/ros2)")

# the plain yaml-cpp files of the ROS 1 package: the node reads them itself, so they are the same files
install(DIRECTORY "${SKID_EXPLORATION}/envs/common/ros1/bievr_lio_ros1/config" DESTINATION share/${PROJECT_NAME})

find_package(bievr_lio QUIET)
find_package(bievr_ros_common QUIET)
set(_skip "")
if(NOT EXISTS "${BIEVR_LIO_SRC}/interfaces/ros2/src/process_topics.cpp")
  set(_skip "no interfaces/ros2/src/process_topics.cpp under BIEVR_LIO_SRC=${BIEVR_LIO_SRC}")
elseif(NOT bievr_lio_FOUND OR NOT bievr_ros_common_FOUND)
  set(_skip "the packages bievr_lio and bievr_ros_common are not in the workspace")
endif()
if(_skip)
  message(STATUS "bievr_lio_ros2: SKIPPED, process_topics is not built (${_skip}). Optional backend "
                 "SKID_R2_LIO_BACKEND=bievr; exploration/scripts/setup_odometry_ros2.sh fetches what it needs.")
  ament_package()
  return()
endif()

set(_node "${CMAKE_CURRENT_BINARY_DIR}/upstream")
set(_patch "${SKID_EXPLORATION}/patches/bievr_lio_ros2.patch")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_patch}")
file(REMOVE_RECURSE "${_node}")
file(COPY "${BIEVR_LIO_SRC}/interfaces/ros2" DESTINATION "${_node}/interfaces")
find_program(PATCH_EXECUTABLE patch REQUIRED)
execute_process(COMMAND "${PATCH_EXECUTABLE}" -p1 --forward --fuzz=0 -i "${_patch}" WORKING_DIRECTORY "${_node}"
                RESULT_VARIABLE _rc OUTPUT_VARIABLE _out ERROR_VARIABLE _out)
if(NOT _rc EQUAL 0)
  message(FATAL_ERROR "bievr_lio_ros2: ${_patch} does not apply to ${BIEVR_LIO_SRC} (is it at c604b70?):\n${_out}")
endif()

# as upstream's interfaces/ros2/CMakeLists.txt: C++20 through CMake (Ceres carries cxx_std_17), -fconcepts for GCC
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  add_compile_options(-fconcepts)
endif()
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(TBB REQUIRED)
find_package(yaml-cpp REQUIRED)

# PointCloud2 input only, as ROS 1: the Livox CustomMsg branch stays compiled out (BIEVR_WITH_LIVOX undefined)
add_executable(process_topics "${_node}/interfaces/ros2/src/process_topics.cpp")
target_include_directories(process_topics PRIVATE "${_node}/interfaces/ros2/include" ${YAML_CPP_INCLUDE_DIR})
ament_target_dependencies(process_topics rclcpp sensor_msgs nav_msgs geometry_msgs std_msgs tf2 tf2_ros)
target_link_libraries(process_topics bievr_lio::bievr_lio bievr_ros_common::bievr_ros_common TBB::tbb
                      ${YAML_CPP_LIBRARIES})
install(TARGETS process_topics RUNTIME DESTINATION lib/${PROJECT_NAME})
message(STATUS "bievr_lio_ros2: process_topics of BIEVR-LIO in ${BIEVR_LIO_SRC}")
ament_package()
