cmake_minimum_required(VERSION 3.16)
project(skid_slam)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -pthread")

find_package(catkin REQUIRED COMPONENTS
  tf
  roscpp
  rospy
  cv_bridge
  pcl_conversions
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
  message_generation
)

find_package(OpenMP REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree)
find_package(OpenCV REQUIRED QUIET)
find_package(GTSAM REQUIRED QUIET)
find_package(Eigen3 REQUIRED)

##########
## Core ##
##########
# ROS-independent fusion core and the third-party libraries (git submodules in ../thirdparty)
# skid_merge node (SKiD-SLAM++ distributed merge, src/skidMergeNode.cpp): OFF (default) = the build before. ON needs
# the skid_msgs and skid_rf_sim packages, jsoncpp (core/merge) and, at run time, the Commerge++ environment of
# core/commergepp/setup_env.sh. Also export SKID_MERGE_NODE=ON so catkin orders them first (package.xml).
option(SKID_BUILD_MERGE_NODE "Build the skid_merge node" OFF)
if(SKID_BUILD_MERGE_NODE)
  set(SKID_BUILD_MERGE ON CACHE BOOL "" FORCE)
endif()
# skid_intra node (SKID_INTRA_LOOP: intra-robot loop closing, src/skidIntraNode.cpp): OFF (default) = the build before.
# ON builds core/intra with SOLiD's solid::backend (GICP + iSAM2) and the InLiER descriptor (SKID_WITH_INLIER).
option(SKID_BUILD_INTRA_NODE "Build the skid_intra node" OFF)
if(SKID_BUILD_INTRA_NODE)
  set(SKID_BUILD_INTRA ON CACHE BOOL "" FORCE)
  set(SKID_WITH_INLIER ON CACHE BOOL "" FORCE)
endif()
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../core ${CMAKE_CURRENT_BINARY_DIR}/skid_core)

##############
## Messages ##
##############
add_message_files(
  DIRECTORY msg
  FILES
  cloud_info.msg
  context_info.msg
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  std_msgs
  nav_msgs
  sensor_msgs
)

catkin_package(
  INCLUDE_DIRS include
  DEPENDS PCL GTSAM
  CATKIN_DEPENDS
  std_msgs
  nav_msgs
  geometry_msgs
  sensor_msgs
  message_runtime
)

###########
## Build ##
###########
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${GTSAM_INCLUDE_DIR}
)

link_directories(
  ${PCL_LIBRARY_DIRS}
  ${OpenCV_LIBRARY_DIRS}
  ${GTSAM_LIBRARY_DIRS}
)

# Range image projection
add_executable(${PROJECT_NAME}_imageProjection src/imageProjection.cpp)
add_dependencies(${PROJECT_NAME}_imageProjection ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_generate_messages_cpp)
target_link_libraries(${PROJECT_NAME}_imageProjection ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})

# Feature extraction
add_executable(${PROJECT_NAME}_featureExtraction src/featureExtraction.cpp)
add_dependencies(${PROJECT_NAME}_featureExtraction ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_generate_messages_cpp)
target_link_libraries(${PROJECT_NAME}_featureExtraction ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})

# Mapping optimization
add_executable(${PROJECT_NAME}_mapOptmization src/mapOptmization.cpp)
add_dependencies(${PROJECT_NAME}_mapOptmization ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_generate_messages_cpp)
target_link_libraries(${PROJECT_NAME}_mapOptmization ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES} OpenMP::OpenMP_CXX gtsam)

# IMU preintegration
add_executable(${PROJECT_NAME}_imuPreintegration src/imuPreintegration.cpp)
add_dependencies(${PROJECT_NAME}_imuPreintegration ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_generate_messages_cpp)
target_link_libraries(${PROJECT_NAME}_imuPreintegration ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES} gtsam)

# Inter-robot map fusion (ROS wrapper around skid_core)
add_executable(${PROJECT_NAME}_mapFusion src/mapFusion.cpp)
add_dependencies(${PROJECT_NAME}_mapFusion ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_generate_messages_cpp)
target_link_libraries(${PROJECT_NAME}_mapFusion ${catkin_LIBRARIES} ${PCL_LIBRARIES} skid_core)

# Per-robot distributed merge (thin ROS wrapper around core/merge's RobotMerge), with SKID_BUILD_MERGE_NODE
if(SKID_BUILD_MERGE_NODE)
  find_package(skid_msgs REQUIRED)
  find_package(skid_rf_sim REQUIRED)
  add_executable(${PROJECT_NAME}_skidMerge src/skidMergeNode.cpp)
  target_include_directories(${PROJECT_NAME}_skidMerge PRIVATE ${skid_msgs_INCLUDE_DIRS} ${skid_rf_sim_INCLUDE_DIRS})
  add_dependencies(${PROJECT_NAME}_skidMerge ${catkin_EXPORTED_TARGETS} ${skid_msgs_EXPORTED_TARGETS}
    ${skid_rf_sim_EXPORTED_TARGETS})
  target_link_libraries(${PROJECT_NAME}_skidMerge ${catkin_LIBRARIES} skid_merge)
  # SKID_MATCHER=solid: the worker's registration process, beside the node (skidMergeNode.cpp ~kiss_register)
  set_target_properties(skid_kiss_register PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_BIN_DESTINATION})
endif()

# Intra-robot loop closing (thin ROS wrapper around core/intra + solid::backend::LoopCloser), with SKID_BUILD_INTRA_NODE
if(SKID_BUILD_INTRA_NODE)
  find_package(skid_msgs REQUIRED)
  add_executable(${PROJECT_NAME}_skidIntra src/skidIntraNode.cpp)
  target_include_directories(${PROJECT_NAME}_skidIntra PRIVATE ${skid_msgs_INCLUDE_DIRS})
  add_dependencies(${PROJECT_NAME}_skidIntra ${catkin_EXPORTED_TARGETS} ${skid_msgs_EXPORTED_TARGETS})
  target_link_libraries(${PROJECT_NAME}_skidIntra ${catkin_LIBRARIES} skid_intra)
endif()
